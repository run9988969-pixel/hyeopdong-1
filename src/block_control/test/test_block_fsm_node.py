"""End-to-end ROS 2 DDS integration tests for BlockFsmLifecycleNode.

Spins REAL ArbiterLifecycleNode(mock=True) + StationTfNode + BlockFsmLifecycleNode
together inside an isolated rclpy.context.Context() with MultiThreadedExecutor
and threading.Event synchronization (never spin_until_future_complete).
"""
from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

REPO = Path(__file__).resolve().parents[3]
for p in (REPO / 'src' / 'block_control', REPO / 'src' / 'robot_gateway'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from hyeopdong_interfaces.action import ExecuteMotion, RunOrder  # noqa: E402
from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus  # noqa: E402
from hyeopdong_interfaces.srv import (  # noqa: E402
    BrickDecision,
    CancelOrder,
    ConfirmPickup,
    Estop,
    GetOrderSteps,
    ManageLease,
    SubmitOrder,
    Transition,
)

from block_control.block_fsm import (  # noqa: E402
    ABORTED,
    IDLE,
    PAUSED_REFILL,
    PAUSED_VERIFY,
    WAITING_PICKUP,
)
from block_control.block_fsm_node import BlockFsmLifecycleNode  # noqa: E402
from block_control.skills import (  # noqa: E402
    MockSkills,
    REFILL,
    SkillResult,
    VERIFY_FAIL,
)
from block_control.state_db import StateDB  # noqa: E402
from block_control.station_tf_node import StationTfNode  # noqa: E402
from robot_gateway.arbiter_node import ArbiterLifecycleNode  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers & Fixtures
# ---------------------------------------------------------------------------

class _StubPlanner:
    def __init__(self, default_blocks: Optional[List[Dict[str, Any]]] = None):
        self._default_blocks = default_blocks or [
            {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0},
            {'order': 2, 'id': 'b2', 'type': '2x2', 'color': 'blue', 'x': 8, 'y': 20, 'w': 2, 'd': 2, 'layer': 0},
        ]

    def plan(self, map_design: Dict[str, Any]) -> Dict[str, Any]:
        blocks = map_design.get('blocks') or self._default_blocks
        return {
            'version': 1,
            'robot_ready': True,
            'ungrippable': [],
            'violations': [],
            'board': {'cols': 24, 'rows': 24},
            'blocks': blocks,
        }


def _call_srv(client: Any, req: Any, timeout_sec: float = 5.0) -> Any:
    assert client.wait_for_service(timeout_sec=timeout_sec), f'{client.srv_name} unavailable'
    ev = threading.Event()
    box: Dict[str, Any] = {'res': None, 'err': None}
    fut = client.call_async(req)

    def _done(f: Any) -> None:
        try:
            box['res'] = f.result()
        except Exception as exc:
            box['err'] = exc
        finally:
            ev.set()

    fut.add_done_callback(_done)
    assert ev.wait(timeout=timeout_sec), f'{client.srv_name} timed out'
    assert box['err'] is None, f'{client.srv_name} error: {box["err"]}'
    return box['res']


def _wait_until(pred, timeout_sec: float = 5.0, interval: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(interval)
    return bool(pred())


class _CellHarness:
    """Isolated ROS 2 DDS harness spinning Arbiter + StationTf + BlockFsm + TestClient."""

    def __init__(self, *, skills_factory=None, planner=None, tmp_path: Optional[Path] = None):
        self.ctx = Context()
        rclpy.init(context=self.ctx)

        db_path = str(tmp_path / 'test_state.db') if tmp_path is not None else ':memory:'
        self.arbiter = ArbiterLifecycleNode(mock=True, context=self.ctx)
        self.station_tf = StationTfNode(context=self.ctx)
        self.fsm_node = BlockFsmLifecycleNode(
            db_path=db_path,
            planner=planner or _StubPlanner(),
            skills_factory=skills_factory,
            context=self.ctx,
        )
        self.client_node = Node('test_hmi_client', context=self.ctx)
        self.cb_group = ReentrantCallbackGroup()

        self.executor = MultiThreadedExecutor(num_threads=8, context=self.ctx)
        self.executor.add_node(self.arbiter)
        self.executor.add_node(self.station_tf)
        self.executor.add_node(self.fsm_node)
        self.executor.add_node(self.client_node)

        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

        # Activate Arbiter first, then BlockFsm
        assert self.arbiter.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.arbiter.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.fsm_node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.fsm_node.trigger_activate() == TransitionCallbackReturn.SUCCESS

        # Status subscribers
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._lock = threading.Lock()
        self.fsm_statuses: List[FsmStatus] = []
        self.arbiter_statuses: List[ArbiterStatus] = []

        self.client_node.create_subscription(
            FsmStatus,
            '/cell/fsm/status',
            self._on_fsm_status,
            qos,
            callback_group=self.cb_group,
        )
        self.client_node.create_subscription(
            ArbiterStatus,
            '/cell/arbiter/status',
            self._on_arbiter_status,
            qos,
            callback_group=self.cb_group,
        )

        # Service & Action clients
        self.submit_cli = self.client_node.create_client(
            SubmitOrder, '/cell/fsm/submit_order', callback_group=self.cb_group
        )
        self.decision_cli = self.client_node.create_client(
            BrickDecision, '/cell/fsm/brick_decision', callback_group=self.cb_group
        )
        self.pickup_cli = self.client_node.create_client(
            ConfirmPickup, '/cell/fsm/confirm_pickup', callback_group=self.cb_group
        )
        self.cancel_cli = self.client_node.create_client(
            CancelOrder, '/cell/fsm/cancel_order', callback_group=self.cb_group
        )
        self.steps_cli = self.client_node.create_client(
            GetOrderSteps, '/cell/fsm/get_order_steps', callback_group=self.cb_group
        )
        self.run_order_cli = ActionClient(
            self.client_node,
            RunOrder,
            '/cell/fsm/run_order',
            callback_group=self.cb_group,
        )

        self.estop_cli = self.client_node.create_client(
            Estop, '/cell/arbiter/estop', callback_group=self.cb_group
        )
        self.transition_cli = self.client_node.create_client(
            Transition, '/cell/arbiter/transition', callback_group=self.cb_group
        )
        self.lease_cli = self.client_node.create_client(
            ManageLease, '/cell/arbiter/lease', callback_group=self.cb_group
        )
        self.motion_cli = ActionClient(
            self.client_node,
            ExecuteMotion,
            '/cell/arbiter/execute_motion',
            callback_group=self.cb_group,
        )

        # Wait for initial DDS status propagation and service discovery
        assert self.fsm_node.adapter is not None
        assert self.fsm_node.adapter.wait_for_status(timeout_sec=5.0)
        assert self.fsm_node.adapter._lease_cli.wait_for_service(timeout_sec=5.0)
        assert self.fsm_node.adapter._transition_cli.wait_for_service(timeout_sec=5.0)
        assert self.fsm_node.adapter._sync_cli.wait_for_service(timeout_sec=5.0)
        assert _wait_until(lambda: len(self.fsm_statuses) > 0, timeout_sec=5.0)
        assert _wait_until(lambda: self.fsm_node._station_version >= 1, timeout_sec=5.0)

    def _on_fsm_status(self, msg: FsmStatus) -> None:
        with self._lock:
            self.fsm_statuses.append(msg)

    def _on_arbiter_status(self, msg: ArbiterStatus) -> None:
        with self._lock:
            self.arbiter_statuses.append(msg)

    @property
    def latest_fsm_status(self) -> Optional[FsmStatus]:
        with self._lock:
            return self.fsm_statuses[-1] if self.fsm_statuses else None

    @property
    def latest_arbiter_status(self) -> Optional[ArbiterStatus]:
        with self._lock:
            return self.arbiter_statuses[-1] if self.arbiter_statuses else None

    def submit_order(self, map_design: Optional[Dict[str, Any]] = None) -> SubmitOrder.Response:
        req = SubmitOrder.Request()
        req.map_design_json = json.dumps(map_design if map_design is not None else {'blocks': []})
        req.requester = 'test_hmi'
        return _call_srv(self.submit_cli, req)

    def send_run_order(
        self,
        order_id: str = '',
        feedback_list: Optional[List[RunOrder.Feedback]] = None,
        timeout_sec: float = 5.0,
    ) -> Any:
        assert self.run_order_cli.wait_for_server(timeout_sec=timeout_sec)
        goal = RunOrder.Goal()
        goal.order_id = order_id

        ev = threading.Event()
        box: Dict[str, Any] = {'handle': None, 'err': None}

        def _fb_cb(fb_msg: Any) -> None:
            if feedback_list is not None:
                feedback_list.append(fb_msg.feedback)

        fut = self.run_order_cli.send_goal_async(goal, feedback_callback=_fb_cb)

        def _done(f: Any) -> None:
            try:
                box['handle'] = f.result()
            except Exception as exc:
                box['err'] = exc
            finally:
                ev.set()

        fut.add_done_callback(_done)
        assert ev.wait(timeout=timeout_sec), 'send_goal_async timed out'
        assert box['err'] is None
        return box['handle']

    def wait_result(self, goal_handle: Any, timeout_sec: float = 10.0) -> Tuple[int, Any]:
        ev = threading.Event()
        box: Dict[str, Any] = {'wrapped': None, 'err': None}
        fut = goal_handle.get_result_async()

        def _done(f: Any) -> None:
            try:
                box['wrapped'] = f.result()
            except Exception as exc:
                box['err'] = exc
            finally:
                ev.set()

        fut.add_done_callback(_done)
        assert ev.wait(timeout=timeout_sec), 'get_result_async timed out'
        assert box['err'] is None
        wrapped = box['wrapped']
        return int(wrapped.status), wrapped.result

    def cancel_goal(self, goal_handle: Any, timeout_sec: float = 5.0) -> Any:
        ev = threading.Event()
        box: Dict[str, Any] = {'res': None, 'err': None}
        fut = goal_handle.cancel_goal_async()

        def _done(f: Any) -> None:
            try:
                box['res'] = f.result()
            except Exception as exc:
                box['err'] = exc
            finally:
                ev.set()

        fut.add_done_callback(_done)
        assert ev.wait(timeout=timeout_sec), 'cancel_goal_async timed out'
        assert box['err'] is None
        return box['res']

    def shutdown(self) -> None:
        try:
            self.fsm_node.trigger_deactivate()
            self.fsm_node.trigger_cleanup()
        except Exception:
            pass
        try:
            self.arbiter.trigger_deactivate()
            self.arbiter.trigger_cleanup()
        except Exception:
            pass
        self.executor.shutdown(timeout_sec=2.0)
        for n in (self.client_node, self.fsm_node, self.station_tf, self.arbiter):
            try:
                n.destroy_node()
            except Exception:
                pass
        if self.ctx.ok():
            rclpy.shutdown(context=self.ctx)
        self._spin_thread.join(timeout=2.0)


# ---------------------------------------------------------------------------
# Scenario 1: SubmitOrder -> RunOrder -> Feedback -> WAITING_PICKUP ->
#             second RunOrder blocked -> ConfirmPickup -> IDLE
# ---------------------------------------------------------------------------

def test_scenario1_submit_run_feedback_waiting_pickup_and_confirm(tmp_path):
    class _SlowMockSkills(MockSkills):
        def pick(self, task):
            time.sleep(0.06)
            return super().pick(task)

        def place(self, task):
            time.sleep(0.06)
            return super().place(task)

    harness = _CellHarness(
        skills_factory=lambda _st, _sp: _SlowMockSkills(),
        tmp_path=tmp_path,
    )
    try:
        sub = harness.submit_order()
        assert sub.ok is True
        assert sub.http_equiv_code == 201
        assert sub.total_blocks == 2
        oid = sub.order_id

        feedbacks: List[RunOrder.Feedback] = []
        gh = harness.send_run_order(order_id=oid, feedback_list=feedbacks)
        assert gh.accepted is True

        status, res = harness.wait_result(gh, timeout_sec=10.0)
        assert status == GoalStatus.STATUS_SUCCEEDED
        assert res.ok is True
        assert res.final_fsm_state == WAITING_PICKUP
        assert res.completed_blocks == 2
        assert res.total_blocks == 2
        assert len(feedbacks) >= 2

        # Verify AUTO lease was released and FsmStatus published WAITING_PICKUP
        assert _wait_until(
            lambda: harness.latest_fsm_status is not None
            and harness.latest_fsm_status.fsm_state == WAITING_PICKUP
        )
        assert harness.arbiter.gateway.auto_owner is None

        # Second order submitted while WAITING_PICKUP -> RunOrder MUST be rejected
        sub2 = harness.submit_order()
        assert sub2.ok is True
        gh2 = harness.send_run_order(order_id=sub2.order_id)
        assert gh2.accepted is False

        # ConfirmPickup -> IDLE
        cp_req = ConfirmPickup.Request()
        cp_req.order_id = oid
        cp_req.operator_id = 'op1'
        cp_resp = _call_srv(harness.pickup_cli, cp_req)
        assert cp_resp.ok is True
        assert cp_resp.http_equiv_code == 200
        assert cp_resp.new_fsm_state == IDLE
        assert _wait_until(
            lambda: harness.latest_fsm_status is not None
            and harness.latest_fsm_status.fsm_state == IDLE
        )
    finally:
        harness.shutdown()


def test_get_order_steps_read_only_progress(tmp_path):
    """관전 화면용 읽기 전용 서비스: 주문 전 → 없음, 제출 후 → PENDING, 완료 후 → COMPLETED."""
    harness = _CellHarness(skills_factory=lambda _st, _sp: MockSkills(), tmp_path=tmp_path)
    try:
        req = GetOrderSteps.Request()
        resp = _call_srv(harness.steps_cli, req)
        assert resp.ok is False
        assert resp.message == 'no active order'
        assert json.loads(resp.steps_json) == []

        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        req = GetOrderSteps.Request()
        req.order_id = oid
        resp = _call_srv(harness.steps_cli, req)
        assert resp.ok is True
        assert resp.order_id == oid
        steps = json.loads(resp.steps_json)
        assert [s['step_order'] for s in steps] == list(range(1, len(steps) + 1))
        assert len(steps) == sub.total_blocks
        assert all(s['status'] == 'PENDING' for s in steps)
        assert all(isinstance(s['block'], dict) and s['block_id'] for s in steps)

        state_before = harness.fsm_node.fsm.state
        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True
        status, res = harness.wait_result(gh, timeout_sec=10.0)
        assert status == GoalStatus.STATUS_SUCCEEDED
        assert res.final_fsm_state == WAITING_PICKUP

        # order_id 비우면 완성품 대기(WAITING_PICKUP) 중인 주문을 돌려준다.
        resp = _call_srv(harness.steps_cli, GetOrderSteps.Request())
        assert resp.ok is True
        assert resp.order_id == oid
        assert resp.fsm_state == WAITING_PICKUP
        steps = json.loads(resp.steps_json)
        assert len(steps) == sub.total_blocks
        assert all(s['status'] == 'COMPLETED' for s in steps)

        # 읽기만 하므로 조회 전후 FSM 상태가 바뀌지 않는다.
        assert state_before == IDLE
        assert harness.fsm_node.fsm.state == WAITING_PICKUP

        req = GetOrderSteps.Request()
        req.order_id = 'ord-does-not-exist'
        resp = _call_srv(harness.steps_cli, req)
        assert resp.ok is False
        assert resp.message == 'order not found'
    finally:
        harness.shutdown()


# ---------------------------------------------------------------------------
# Scenario 2: PAUSED_REFILL / PAUSED_VERIFY -> RunOrder SUCCEEDED(ok=False) ->
#             AUTO lease released -> BrickDecision -> IDLE/PAUSED ->
#             second RunOrder resumes -> WAITING_PICKUP
# ---------------------------------------------------------------------------

def test_scenario2_paused_refill_and_verify_decision_then_resume(tmp_path):
    sk = MockSkills(fail={'pick': {1: REFILL}, 'press_and_verify': {2: VERIFY_FAIL}})
    harness = _CellHarness(
        skills_factory=lambda _st, _sp: sk,
        tmp_path=tmp_path,
    )
    try:
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        # 1) First RunOrder hits REFILL on step 1 -> SUCCEEDED with ok=False, PAUSED_REFILL
        gh1 = harness.send_run_order(order_id=oid)
        assert gh1.accepted is True
        st1, res1 = harness.wait_result(gh1, timeout_sec=10.0)
        assert st1 == GoalStatus.STATUS_SUCCEEDED
        assert res1.ok is False
        assert res1.final_fsm_state == PAUSED_REFILL
        assert harness.arbiter.gateway.auto_owner is None
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'PAUSED'

        # BrickDecision(REFILL_DONE, step_order=-1 auto-resolve) -> FSM IDLE, order PAUSED (no auto_resume)
        dec1 = BrickDecision.Request()
        dec1.order_id = oid
        dec1.decision = 'REFILL_DONE'
        dec1.step_order = -1
        dec1_resp = _call_srv(harness.decision_cli, dec1)
        assert dec1_resp.ok is True
        assert dec1_resp.new_fsm_state == IDLE
        assert dec1_resp.new_order_status == 'PAUSED'

        # 2) Second RunOrder resumes from step 1 -> completes step 1 -> hits VERIFY_FAIL on step 2
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=10.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is False
        assert res2.final_fsm_state == PAUSED_VERIFY
        assert res2.completed_blocks == 1
        assert harness.arbiter.gateway.auto_owner is None

        # BrickDecision(VERIFY_RETRY, step_order=-1) -> FSM IDLE, order PAUSED
        dec2 = BrickDecision.Request()
        dec2.order_id = oid
        dec2.decision = 'VERIFY_RETRY'
        dec2.step_order = -1
        dec2_resp = _call_srv(harness.decision_cli, dec2)
        assert dec2_resp.ok is True
        assert dec2_resp.new_fsm_state == IDLE
        assert dec2_resp.new_order_status == 'PAUSED'

        # 3) Third RunOrder resumes verify-only on step 2 -> WAITING_PICKUP
        calls_before = len(sk.calls)
        gh3 = harness.send_run_order(order_id=oid)
        assert gh3.accepted is True
        st3, res3 = harness.wait_result(gh3, timeout_sec=10.0)
        assert st3 == GoalStatus.STATUS_SUCCEEDED
        assert res3.ok is True
        assert res3.final_fsm_state == WAITING_PICKUP
        assert res3.completed_blocks == 2
        assert sk.calls[calls_before:] == [('press_and_verify', 2)]
    finally:
        harness.shutdown()


# ---------------------------------------------------------------------------
# Scenario 3: RunOrder CancelGoal mid-execution -> v3 B7 협조 일시정지:
#             파지 중 cancel → 현재 블록 완료 후 블록 경계에서 일시정지 (CANCELED,
#             order PAUSED, AUTO lease released) → RunOrder 재개로 주문 완주
# ---------------------------------------------------------------------------

def test_scenario3_cancel_goal_mid_execution_and_resume(tmp_path):
    step2_entered = threading.Event()
    allow_step2_finish = threading.Event()

    class _PausableMockSkills(MockSkills):
        def pick(self, task):
            if task['order'] == 2 and not allow_step2_finish.is_set():
                step2_entered.set()
                # Wait briefly so CancelGoal arrives mid-step-2
                allow_step2_finish.wait(timeout=1.0)
            return super().pick(task)

    harness = _CellHarness(
        skills_factory=lambda _st, _sp: _PausableMockSkills(),
        tmp_path=tmp_path,
    )
    try:
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh1 = harness.send_run_order(order_id=oid)
        assert gh1.accepted is True

        assert step2_entered.wait(timeout=5.0), 'step 2 did not start in time'
        harness.cancel_goal(gh1)
        # v3 B7: 협조 일시정지 요청 등록(RunOrder 루프 분기의 pause_order 실행)을 기다린다 —
        # pick이 아직 블록 중(state=PICKING)일 때 cancel이 도달함을 보장해 단계 전진 경합 제거.
        fsm_node = harness.fsm_node
        deadline = time.monotonic() + 5.0
        while not fsm_node.fsm._pause_requested.is_set() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert fsm_node.fsm._pause_requested.is_set(), '협조 일시정지 요청이 등록되지 않음'
        allow_step2_finish.set()

        st1, res1 = harness.wait_result(gh1, timeout_sec=10.0)
        assert st1 == GoalStatus.STATUS_CANCELED
        assert res1.ok is False
        assert res1.final_fsm_state == IDLE
        # v3 B7: 협조 일시정지 — 2번 블록이 리셋이 아니라 완료된 채로 경계 정지
        assert res1.completed_blocks == 2
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'PAUSED'
        assert harness.arbiter.gateway.auto_owner is None

        # Resume with a new RunOrder SendGoal: 남은 스텝 없음 → DONE → FINISH → WAITING_PICKUP
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=10.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
    finally:
        allow_step2_finish.set()
        harness.shutdown()


# ---------------------------------------------------------------------------
# Scenario 4: Mid-motion /cell/arbiter/estop -> 0-polling immediate ABORTED ->
#             UNKNOWN_INTERRUPTED & db_synced=False -> RETRY guards
#             (gripper_cleared + regrasp_station_cleared) -> CLEAR_FAULT +
#             safe home + EXIT_RECOVERY -> RunOrder resumes & finishes
# ---------------------------------------------------------------------------

def test_scenario4_mid_motion_estop_zero_polling_recovery_and_resume(tmp_path):
    regrasp_entered = threading.Event()
    release_regrasp = threading.Event()

    class _RegraspBlockSkills(MockSkills):
        def regrasp(self, task):
            if task['order'] == 1 and not release_regrasp.is_set():
                regrasp_entered.set()
                release_regrasp.wait(timeout=2.0)
            self.calls.append(('regrasp', task.get('order')))
            return SkillResult(True, 'OK')

    regrasp_blocks = [
        {
            'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red',
            'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0, 'regrasp': True,
        },
        {
            'order': 2, 'id': 'b2', 'type': '2x2', 'color': 'blue',
            'x': 8, 'y': 20, 'w': 2, 'd': 2, 'layer': 0,
        },
    ]

    harness = _CellHarness(
        skills_factory=lambda _st, _sp: _RegraspBlockSkills(),
        planner=_StubPlanner(default_blocks=regrasp_blocks),
        tmp_path=tmp_path,
    )
    try:
        # Confirm 0-polling: BlockFSM watcher thread is NOT started
        assert harness.fsm_node.fsm._watcher_thread is None

        sub = harness.submit_order({'blocks': regrasp_blocks})
        assert sub.ok is True
        oid = sub.order_id

        gh1 = harness.send_run_order(order_id=oid)
        assert gh1.accepted is True
        assert regrasp_entered.wait(timeout=5.0), 'REGRASPING substep not reached'

        # Trigger /cell/arbiter/estop mid-REGRASPING via ROS 2 DDS service
        estop_req = Estop.Request()
        estop_req.action = Estop.Request.ACTION_QSTOP
        estop_req.owner_id = 'hmi_safety'
        estop_req.reason = 'test_mid_regrasp_estop'
        estop_resp = _call_srv(harness.estop_cli, estop_req)
        assert estop_resp.ok is True

        # Wait for 0-polling propagation into BlockFSM BEFORE releasing the skill
        assert _wait_until(
            lambda: harness.fsm_node.fsm.state == ABORTED,
            timeout_sec=3.0,
        ), 'ABORTED did not propagate immediately without polling'

        release_regrasp.set()
        st1, res1 = harness.wait_result(gh1, timeout_sec=10.0)
        assert st1 == GoalStatus.STATUS_ABORTED
        assert res1.ok is False
        assert res1.final_fsm_state == ABORTED

        # Active step must be UNKNOWN_INTERRUPTED with substep == REGRASPING, db_synced == False
        interrupted = harness.fsm_node.state_db.get_interrupted_steps(oid)
        assert len(interrupted) == 1
        assert interrupted[0]['step_order'] == 1
        assert interrupted[0]['substep'] == 'REGRASPING'
        assert _wait_until(
            lambda: harness.arbiter.gateway.packml.db_synced is False,
            timeout_sec=3.0,
        )

        # Guard 1: RETRY rejected without gripper_cleared
        dec_no_grip = BrickDecision.Request()
        dec_no_grip.order_id = oid
        dec_no_grip.decision = 'RETRY'
        dec_no_grip.step_order = 1
        dec_no_grip.gripper_cleared = False
        dec_no_grip.regrasp_station_cleared = False
        r_ng = _call_srv(harness.decision_cli, dec_no_grip)
        assert r_ng.ok is False
        assert r_ng.http_equiv_code == 409

        # Guard 2: RETRY rejected when gripper_cleared=True but regrasp_station_cleared=False
        dec_no_rs = BrickDecision.Request()
        dec_no_rs.order_id = oid
        dec_no_rs.decision = 'RETRY'
        dec_no_rs.step_order = 1
        dec_no_rs.gripper_cleared = True
        dec_no_rs.regrasp_station_cleared = False
        r_nrs = _call_srv(harness.decision_cli, dec_no_rs)
        assert r_nrs.ok is False
        assert r_nrs.http_equiv_code == 409

        # Guard 3: RETRY succeeds with both gripper_cleared & regrasp_station_cleared
        dec_ok = BrickDecision.Request()
        dec_ok.order_id = oid
        dec_ok.decision = 'RETRY'
        dec_ok.step_order = 1
        dec_ok.gripper_cleared = True
        dec_ok.regrasp_station_cleared = True
        r_ok = _call_srv(harness.decision_cli, dec_ok)
        assert r_ok.ok is True
        assert r_ok.new_fsm_state == IDLE
        assert r_ok.new_order_status == 'PAUSED'
        assert r_ok.unresolved_count == 0
        assert _wait_until(
            lambda: harness.arbiter.gateway.packml.db_synced is True,
            timeout_sec=3.0,
        )

        # Arbiter recovery: CLEAR_FAULT -> safe home -> EXIT_RECOVERY
        tr_cf = Transition.Request()
        tr_cf.owner_id = 'hmi_safety'
        tr_cf.command = 'CLEAR_FAULT'
        r_cf = _call_srv(harness.transition_cli, tr_cf)
        assert r_cf.ok is True
        assert r_cf.packml_state == 'MANUAL_RECOVERY'

        # CLEAR_FAULT already granted an HMI_MANUAL lease to hmi_safety; move home via ExecuteMotion(TYPE_HOME)
        cf_data = json.loads(r_cf.data_json or '{}')
        lease_token = (
            (cf_data.get('lease') or {}).get('token')
            or getattr(harness.arbiter.gateway.leases.current, 'token', '')
        )
        assert lease_token

        assert harness.motion_cli.wait_for_server(timeout_sec=5.0)
        home_goal = ExecuteMotion.Goal()
        home_goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_HOME
        home_goal.lease_token = lease_token
        home_goal.owner_id = 'hmi_safety'
        home_goal.caller = 'manual'
        home_goal.vel = 30.0
        home_goal.acc = 30.0

        ev_h = threading.Event()
        box_h: Dict[str, Any] = {'gh': None}
        f_h = harness.motion_cli.send_goal_async(home_goal)
        f_h.add_done_callback(lambda f: (box_h.__setitem__('gh', f.result()), ev_h.set()))
        assert ev_h.wait(timeout=5.0)
        assert box_h['gh'] is not None and box_h['gh'].accepted
        st_h, res_h = harness.wait_result(box_h['gh'], timeout_sec=5.0)
        assert st_h == GoalStatus.STATUS_SUCCEEDED and res_h.ok is True

        rel_req = ManageLease.Request()
        rel_req.op = ManageLease.Request.OP_RELEASE
        rel_req.owner_id = 'hmi_safety'
        rel_req.role = 'HMI_MANUAL'
        rel_req.token = lease_token
        _call_srv(harness.lease_cli, rel_req)

        tr_ex = Transition.Request()
        tr_ex.owner_id = 'hmi_safety'
        tr_ex.command = 'EXIT_RECOVERY'
        r_ex = _call_srv(harness.transition_cli, tr_ex)
        assert r_ex.ok is True
        assert r_ex.packml_state == 'IDLE'

        # Resume order via RunOrder -> finishes to WAITING_PICKUP
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=10.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
    finally:
        release_regrasp.set()
        harness.shutdown()
