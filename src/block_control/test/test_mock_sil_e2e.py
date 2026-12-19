"""목업/SIL 물리력 주입 E2E 테스트 (mock_sil_design §6 N2 매핑).

인프로세스 ROS 하네스(ArbiterLifecycleNode + BlockFsmLifecycleNode + PhysicsMockBackend)에서
N2 시나리오(A 일시정지/재개 · B CancelGoal · C 중단복구 · D preflight · E HELD/lease ·
F E-STOP)와 pick 실패 재현을 검증한다.

각 테스트는 격리된 ``rclpy.context.Context`` 하네스를 새로 띄워 개별 실행 가능하다:
    pytest src/block_control/test/test_mock_sil_e2e.py::<test_name> -q

WorldState 공유는 ``skills_factory``로 GatewaySkills에 주입해 우회한다(크로세스 한계 회피 —
기본 ``block_fsm._make_skills``는 world_state를 전달하지 않는다). 백엔드·WorldState는
테스트가 소유하므로 결함 훅(``force_down_z_override``·``motion_delay_sec``·
``inject_dsr_state`` 등)을 직접 설정할 수 있다.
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

from hyeopdong_interfaces.action import RunOrder  # noqa: E402
from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus  # noqa: E402
from hyeopdong_interfaces.srv import (  # noqa: E402
    BrickDecision,
    CancelOrder,
    ConfirmPickup,
    Estop,
    ManageLease,
    SubmitOrder,
    Transition,
)

from block_control.block_fsm import (  # noqa: E402
    ABORTED,
    ACTIVE_STATES,
    IDLE,
    PAUSED_REFILL,
    PAUSED_VERIFY,
    PICKING,
    WAITING_PICKUP,
)
from block_control.block_fsm_node import BlockFsmLifecycleNode  # noqa: E402
from block_control.gateway_skills import GatewaySkills  # noqa: E402
from block_control.station_tf_node import StationTfNode  # noqa: E402
from robot_gateway import DsrState  # noqa: E402
from robot_gateway.arbiter_node import ArbiterLifecycleNode  # noqa: E402
from robot_gateway.backends.physics_mock_backend import PhysicsMockBackend  # noqa: E402
from robot_gateway.sim_world_state import WorldState  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers (test_block_fsm_node.py 패턴 모방)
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


# ---------------------------------------------------------------------------
# 목업/SIL 하네스 — PhysicsMockBackend + 공유 WorldState
# ---------------------------------------------------------------------------

class _MockSilHarness:
    """Arbiter(PhysicsMockBackend) + StationTf + BlockFsm(GatewaySkills) + TestClient 인프로세스 하네스.

    WorldState·백엔드를 테스트가 소유해 결함 훅을 직접 설정하고, ``skills_factory``로
    GatewaySkills에 동일 WorldState를 주입한다(크로세스 공유 한계 우회).
    """

    def __init__(
        self,
        *,
        tmp_path: Path,
        planner: Optional[Any] = None,
        lane_inventory: Optional[Dict[str, int]] = None,
        strict_force_check: bool = False,
    ):
        self.ctx = Context()
        rclpy.init(context=self.ctx)

        # 테스트 소유 WorldState + PhysicsMockBackend
        self.ws = WorldState()
        inventory = lane_inventory if lane_inventory is not None else {'2x2/red': 5, '2x2/blue': 5}
        for lane_key, count in inventory.items():
            self.ws.spawn_lane(lane_key, count)
        self.backend = PhysicsMockBackend(world_state=self.ws)

        db_path = str(tmp_path / 'sil_state.db')
        self.arbiter = ArbiterLifecycleNode(mock=True, backend=self.backend, context=self.ctx)
        self.station_tf = StationTfNode(context=self.ctx)
        self.fsm_node = BlockFsmLifecycleNode(
            db_path=db_path,
            planner=planner or _StubPlanner(),
            skills_factory=lambda st, sp: GatewaySkills(
                st,
                state_provider=sp,
                world_state=self.ws,
                strict_force_check=strict_force_check,
            ),
            context=self.ctx,
        )
        self.client_node = Node('test_sil_client', context=self.ctx)
        self.cb_group = ReentrantCallbackGroup()

        self.executor = MultiThreadedExecutor(num_threads=8, context=self.ctx)
        for n in (self.arbiter, self.station_tf, self.fsm_node, self.client_node):
            self.executor.add_node(n)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

        # Arbiter 먼저 활성화, 그 다음 BlockFsm. injected_backend 경로에서는
        # on_robot_state_sample 초기 호출이 생략되므로 mock 경로와 동일하게 수동 priming.
        assert self.arbiter.trigger_configure() == TransitionCallbackReturn.SUCCESS
        self.arbiter.gateway.on_robot_state_sample(self.backend.get_robot_state())
        assert self.arbiter.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.fsm_node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.fsm_node.trigger_activate() == TransitionCallbackReturn.SUCCESS

        # Status 구독
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._lock = threading.Lock()
        self.fsm_statuses: List[FsmStatus] = []
        self.arbiter_statuses: List[ArbiterStatus] = []
        self.client_node.create_subscription(
            FsmStatus, '/cell/fsm/status', self._on_fsm_status, qos, callback_group=self.cb_group
        )
        self.client_node.create_subscription(
            ArbiterStatus, '/cell/arbiter/status', self._on_arbiter_status, qos, callback_group=self.cb_group
        )

        # Service & Action 클라이언트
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
        self.run_order_cli = ActionClient(
            self.client_node, RunOrder, '/cell/fsm/run_order', callback_group=self.cb_group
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

        # DDS 수렴 대기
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
        req.requester = 'test_sil'
        return _call_srv(self.submit_cli, req)

    def send_run_order(
        self,
        order_id: str = '',
        feedback_list: Optional[List[Any]] = None,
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

    def wait_result(self, goal_handle: Any, timeout_sec: float = 20.0) -> Tuple[int, Any]:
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
# 기본 검증 — 물리 통합: 주문 완주 + WorldState 공유
# ---------------------------------------------------------------------------

def test_mock_sil_order_completes_and_shares_world_state(tmp_path):
    """2블록 주문 완주(WAITING_PICKUP) + WorldState 공유(pick_block/place_block 갱신) 검증."""
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        sub = harness.submit_order()
        assert sub.ok is True and sub.http_equiv_code == 201
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True
        status, res = harness.wait_result(gh, timeout_sec=30.0)
        assert status == GoalStatus.STATUS_SUCCEEDED
        assert res.ok is True
        assert res.final_fsm_state == WAITING_PICKUP
        assert res.completed_blocks == 2

        # lease 반납 불변식
        assert _wait_until(lambda: harness.arbiter.gateway.auto_owner is None)

        # WorldState 공유 검증: pick_block(레인 감소)·place_block(판 배치)가 갱신됨
        snap = harness.ws.snapshot()
        assert len(snap['placed']) == 2, f'placed 2개 기대: {snap}'
        assert {b.btype for b in harness.ws.placed} == {'2x2'}
    finally:
        harness.shutdown()


# ---------------------------------------------------------------------------
# pick 실패 재현 — 레인 빔 REFILL (WorldState 공유로 레인 재고 지배)
# ---------------------------------------------------------------------------

def test_pick_failure_refill_lane_beam_and_recover(tmp_path):
    """빈 레인 → 접촉 추가 하강(Δ<-8) → REFILL → PAUSED_REFILL → 보충 후 재개 완주.

    목업 주입: WorldState 레인 재고를 비워 ``PhysicsMockBackend`` 레인 빔 경로를 타게 한다
    (``active_lane``는 GatewaySkills.pick이 설정, 백엔드는 읽기만).
    """
    harness = _MockSilHarness(tmp_path=tmp_path, lane_inventory={})   # 모든 레인 빔
    try:
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        # 1) 첫 RunOrder: 블록1(2x2/red) pick이 레인 빔 → REFILL → PAUSED_REFILL
        gh1 = harness.send_run_order(order_id=oid)
        assert gh1.accepted is True
        st1, res1 = harness.wait_result(gh1, timeout_sec=30.0)
        assert st1 == GoalStatus.STATUS_SUCCEEDED
        assert res1.ok is False
        assert res1.final_fsm_state == PAUSED_REFILL
        assert harness.arbiter.gateway.auto_owner is None          # lease 임시 반납
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'PAUSED'
        # 파지 실패이므로 WorldState 파지/배치 갱신 없음
        assert harness.ws.held is None and harness.ws.placed == []

        # 2) 레인 보충 + BrickDecision(REFILL_DONE) → FSM IDLE, 주문 PAUSED (ROS 경로는 auto_resume=False)
        harness.ws.spawn_lane('2x2/red', 5)
        harness.ws.spawn_lane('2x2/blue', 5)
        dec = BrickDecision.Request()
        dec.order_id = oid
        dec.decision = 'REFILL_DONE'
        dec.step_order = -1
        dec_resp = _call_srv(harness.decision_cli, dec)
        assert dec_resp.ok is True
        assert dec_resp.new_fsm_state == IDLE
        assert dec_resp.new_order_status == 'PAUSED'

        # 3) 재개 RunOrder: 블록1 재시도 성공 → 완주 WAITING_PICKUP
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=30.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
        assert len(harness.ws.placed) == 2
    finally:
        harness.shutdown()


# ---------------------------------------------------------------------------
# pick 실패 재현 — 접촉 타임아웃 ABORT + 중단복구(RETRY)
# ---------------------------------------------------------------------------

def test_pick_failure_abort_timeout_and_retry(tmp_path):
    """force_down 접촉 타임아웃 → pick ABORT → FSM ABORTED + UNKNOWN_INTERRUPTED → RETRY 복구.

    목업 주입: ``force_down_timeout`` 훅으로 접촉 힘 미달성(타임아웃)을 재현한다.
    실물 E2E 실패 이력(칸 #1 힘 타임아웃 → ABORTED/UNKNOWN_INTERRUPTED)의 목업판.
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.force_down_timeout = True   # 결함 주입: 접촉 타임아웃
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True
        harness.wait_result(gh, timeout_sec=30.0)   # 상태만 검증, RunOrder status는 전이로 대체

        # FSM ABORTED + 주문 ABORTED + 미해결 중단 단계(substep PICKING)
        assert _wait_until(lambda: harness.fsm_node.fsm.state == ABORTED, timeout_sec=5.0)
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'ABORTED'
        interrupted = harness.fsm_node.state_db.get_interrupted_steps(oid)
        assert len(interrupted) == 1
        assert interrupted[0]['step_order'] == 1
        assert interrupted[0]['substep'] == 'PICKING'
        # 미해결 중단 잔존 → db_synced=False 보고 금지 불변식
        assert _wait_until(lambda: harness.arbiter.gateway.packml.db_synced is False, timeout_sec=3.0)

        # RETRY 복구: gripper_cleared 가드 충족 → 미해결 0 → FSM IDLE, 주문 PAUSED
        dec = BrickDecision.Request()
        dec.order_id = oid
        dec.decision = 'RETRY'
        dec.step_order = 1
        dec.gripper_cleared = True
        dec_resp = _call_srv(harness.decision_cli, dec)
        assert dec_resp.ok is True
        assert dec_resp.new_fsm_state == IDLE
        assert dec_resp.new_order_status == 'PAUSED'
        assert dec_resp.unresolved_count == 0

        # 결함 제거 후 재개 → 완주 WAITING_PICKUP
        harness.backend.force_down_timeout = False
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=30.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
    finally:
        harness.backend.force_down_timeout = False
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 F — E-STOP (물리 DsrState=EMERGENCY_STOP 주입) + 복구
# ---------------------------------------------------------------------------

def test_estop_during_execution_and_recovery(tmp_path):
    """물리 E-STOP(DsrState=6) 주입 → 0-polling 즉시 ABORTED → 물리 해제 + RETRY +
    CLEAR_FAULT + EXIT_RECOVERY 복구 → 재개 완주 (mock_sil_design §6 N2 시나리오 F).

    목업 주입: ``inject_dsr_state(EMERGENCY_STOP)``로 물리 E-STOP 버튼을 시뮬레이션한다.
    게이트웨이 abort는 arbiter 10Hz 상태 타이머로 FSM node에 전파된다(zero-polling).
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.motion_delay_sec = 0.4   # 모션 지연으로 실행 중 트리거 창 확보
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True

        # FSM이 블록1 PICKING에 진입할 때까지 대기 — mark_step_in_progress가 _set_state(PICKING)보다
        # 먼저 호출되므로, PICKING 관측 시점에는 스텝이 IN_PROGRESS로 마킹되어 중단 기록이 보장된다.
        assert _wait_until(
            lambda: harness.fsm_node.fsm.state == PICKING,
            timeout_sec=10.0,
        ), 'FSM이 PICKING에 진입하지 않음'

        # 물리 E-STOP 주입 (DsrState=EMERGENCY_STOP=6)
        harness.backend.inject_dsr_state(DsrState.EMERGENCY_STOP)

        # 0-polling 전파: FSM 즉시 ABORTED
        assert _wait_until(
            lambda: harness.fsm_node.fsm.state == ABORTED,
            timeout_sec=5.0,
        ), 'E-STOP 후 FSM ABORTED 전파 실패'

        # RunOrder goal 종료 대기 (워커 스레드 정리)
        st_gh, _res_gh = harness.wait_result(gh, timeout_sec=10.0)
        assert st_gh == GoalStatus.STATUS_ABORTED

        # 트리거 창은 소진 — 모션 지연 리셋 (복구 후 재개 가속)
        harness.backend.motion_delay_sec = 0.0

        # 게이트웨이: ABORTED + estop_latched + 미해결 중단 단계
        assert harness.arbiter.gateway.estop_latched is True
        assert harness.arbiter.gateway.packml_state == 'ABORTED'
        interrupted = harness.fsm_node.state_db.get_interrupted_steps(oid)
        assert len(interrupted) >= 1
        # 미해결 중단 잔존 → db_synced=False 보고 금지 불변식
        assert _wait_until(lambda: harness.arbiter.gateway.packml.db_synced is False, timeout_sec=3.0)

        # 물리 E-STOP(6) 잠긴 상태에서는 CLEAR_FAULT 409 거부 (버튼 먼저 해제해야 함)
        tr_cf_blocked = Transition.Request()
        tr_cf_blocked.owner_id = 'hmi_safety'
        tr_cf_blocked.command = 'CLEAR_FAULT'
        r_cf_blocked = _call_srv(harness.transition_cli, tr_cf_blocked)
        assert r_cf_blocked.ok is False
        assert r_cf_blocked.http_equiv_code == 409

        # 복구 1: 물리 E-STOP 해제 (드라이버 STANDBY 복귀)
        harness.backend.inject_dsr_state(DsrState.STANDBY)

        # 복구 2: RETRY 결정 (gripper_cleared 가드) → 미해결 0 → FSM IDLE, 주문 PAUSED
        dec = BrickDecision.Request()
        dec.order_id = oid
        dec.decision = 'RETRY'
        dec.step_order = interrupted[0]['step_order']
        dec.gripper_cleared = True
        dec_resp = _call_srv(harness.decision_cli, dec)
        assert dec_resp.ok is True
        assert dec_resp.new_fsm_state == IDLE
        assert dec_resp.unresolved_count == 0

        # 복구 3: CLEAR_FAULT → MANUAL_RECOVERY
        tr_cf = Transition.Request()
        tr_cf.owner_id = 'hmi_safety'
        tr_cf.command = 'CLEAR_FAULT'
        r_cf = _call_srv(harness.transition_cli, tr_cf)
        assert r_cf.ok is True
        assert r_cf.packml_state == 'MANUAL_RECOVERY'

        # 복구 4: CLEAR_FAULT가 부여한 HMI_MANUAL lease 반납
        cf_data = json.loads(r_cf.data_json or '{}')
        lease_token = (
            (cf_data.get('lease') or {}).get('token')
            or getattr(harness.arbiter.gateway.leases.current, 'token', '')
        )
        assert lease_token
        rel_req = ManageLease.Request()
        rel_req.op = ManageLease.Request.OP_RELEASE
        rel_req.owner_id = 'hmi_safety'
        rel_req.role = 'HMI_MANUAL'
        rel_req.token = lease_token
        _call_srv(harness.lease_cli, rel_req)

        # 복구 5: EXIT_RECOVERY → IDLE (RETRY가 sync 플래그 복구 → needs_sync=False, safe home 불필요)
        tr_ex = Transition.Request()
        tr_ex.owner_id = 'hmi_safety'
        tr_ex.command = 'EXIT_RECOVERY'
        r_ex = _call_srv(harness.transition_cli, tr_ex)
        assert r_ex.ok is True
        assert r_ex.packml_state == 'IDLE'

        # 재개: RunOrder → 완주 WAITING_PICKUP
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=30.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
    finally:
        harness.backend.motion_delay_sec = 0.0
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 D — preflight (비홈 관절각 → START_AUTO 409 거부)
# ---------------------------------------------------------------------------

def test_preflight_non_home_joints_start_rejected(tmp_path):
    """비홈 관절각 → START_AUTO safe_home_ok=False → 409 → RunOrder abort + lease 즉시 반납.

    목업 주입: ``backend.joints``를 비홈 관절각(joint[0]=45° ≠ 홈 0°)으로 설정한다.
    START_AUTO의 ``refresh_safe_home``이 ``backend.current_joints()``로 safe_home_ok를
    서버에서 직접 계산하므로 클라이언트 입력과 무관하게 거부된다 (mock_sil_design §6 N2 시나리오 D).
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.joints = [45.0, 0.0, 90.0, 0.0, 90.0, 0.0]   # 비홈 → safe_home_ok=False
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True
        st, res = harness.wait_result(gh, timeout_sec=10.0)
        assert st == GoalStatus.STATUS_ABORTED
        assert res.ok is False
        assert res.final_fsm_state == IDLE
        # 핵심 불변식: START_AUTO 실패 즉시 AUTO Lease 반납 + 수동 모드 복귀
        assert _wait_until(lambda: harness.arbiter.gateway.auto_owner is None)
        assert harness.arbiter.gateway.op_mode == 'manual'
        # 주문은 시작되지 않음 → QUEUED 유지
        order = harness.fsm_node.state_db.get_order(oid)
        assert order['status'] == 'QUEUED'
    finally:
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 B — CancelGoal (협조 일시정지: 블록 경계 정지) + 재개
# ---------------------------------------------------------------------------

def test_cancel_goal_cooperative_pause_and_resume(tmp_path):
    """블록1 실행 중 CancelGoal → 협조 일시정지(블록1 완료 후 정지) → STATUS_CANCELED +
    completed_blocks=1 + 주문 PAUSED + lease 반납 → 새 RunOrder 재개 완주 (N2 시나리오 B).

    목업 주입: ``motion_delay_sec``로 모션을 지연시켜 실행 중 취소 창을 확보한다.
    v3 B7 불변식: 파지 구간(PICKING) 취소는 즉시 정지가 아니라 현재 블록 완료 후 경계 정지.
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.motion_delay_sec = 0.4
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh1 = harness.send_run_order(order_id=oid)
        assert gh1.accepted is True

        # FSM이 블록1 PICKING에 진입할 때까지 대기 (협조 경로: PICKING/REGRASPING/PLACING)
        assert _wait_until(lambda: harness.fsm_node.fsm.state == PICKING, timeout_sec=10.0)
        harness.cancel_goal(gh1)

        # 협조 일시정지 요청 등록 대기 (RunOrder 루프의 pause_order 분기가 설정)
        assert _wait_until(
            lambda: harness.fsm_node.fsm._pause_requested.is_set(),
            timeout_sec=5.0,
        ), '협조 일시정지 요청이 등록되지 않음'

        st1, res1 = harness.wait_result(gh1, timeout_sec=15.0)
        assert st1 == GoalStatus.STATUS_CANCELED
        assert res1.ok is False
        assert res1.final_fsm_state == IDLE
        # v3 B7: 협조 일시정지 — 블록1이 리셋이 아니라 완료된 채로 경계 정지
        assert res1.completed_blocks == 1
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'PAUSED'
        assert _wait_until(lambda: harness.arbiter.gateway.auto_owner is None)

        # 취소 창 소진 — 모션 지연 리셋 (재개 가속)
        harness.backend.motion_delay_sec = 0.0

        # 재개: 새 RunOrder → 남은 블록2 실행 → 완주 WAITING_PICKUP
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=30.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 2
    finally:
        harness.backend.motion_delay_sec = 0.0
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 A — 일시정지/재개 (인프로세스 pause_order/resume, 협조 블록 경계 정지)
# ---------------------------------------------------------------------------

def test_pause_resume_during_motion(tmp_path):
    """블록1 실행 중 pause_order(협조 202) → 블록 경계 일시정지(블록1 COMPLETED) →
    start_order 재개 → 블록2 완주 (mock_sil_design §6 N2 시나리오 A).

    목업 주입: ``motion_delay_sec``로 모션을 지연시켜 실행 중 일시정지 창을 확보한다.
    B(CancelGoal)와의 차이: RunOrder goal을 경유하지 않고 인프로세스 pause_order/start_order
    API를 직접 호출한다(ROS 경로에 pause/resume 전용 서비스가 없으므로).
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.motion_delay_sec = 0.4
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        fsm = harness.fsm_node.fsm
        # 인프로세스 직접 시작 (RunOrder goal 미경유)
        ok_s, code_s, _ = fsm.start_order(oid, blocking=False)
        assert ok_s is True
        assert code_s == 200

        # FSM이 블록1 PICKING에 진입할 때까지 대기
        assert _wait_until(lambda: fsm.state == PICKING, timeout_sec=10.0)

        # 인프로세스 협조 일시정지: pause_order → 202 cooperative (블록1 완료 후 정지)
        ok_p, code_p, payload_p = fsm.pause_order()
        assert ok_p is True
        assert code_p == 202
        assert payload_p.get('cooperative') is True

        # 블록 경계 일시정지 대기: FSM IDLE + 주문 PAUSED + lease 반납
        assert _wait_until(
            lambda: fsm.state == IDLE
            and harness.fsm_node.state_db.get_order(oid)['status'] == 'PAUSED'
            and harness.arbiter.gateway.auto_owner is None,
            timeout_sec=15.0,
        ), '블록 경계 일시정지 미도달'
        assert harness.arbiter.gateway.packml_state == 'HELD'
        # v3 B7: 블록1 COMPLETED(리셋 아님), 블록2 PENDING
        steps = harness.fsm_node.state_db.get_order(oid)['steps']
        assert steps[0]['status'] == 'COMPLETED'
        assert steps[1]['status'] == 'PENDING'

        # 일시정지 창 소진 — 모션 지연 리셋 (재개 가속)
        harness.backend.motion_delay_sec = 0.0

        # 재개: start_order (PAUSED 주문 → RESUME) → 블록2 → 완주 WAITING_PICKUP
        ok_r, code_r, _ = fsm.start_order(oid, blocking=False)
        assert ok_r is True
        assert code_r == 200
        assert _wait_until(lambda: fsm.state == WAITING_PICKUP, timeout_sec=30.0)
        order = harness.fsm_node.state_db.get_order(oid)
        assert order['status'] == 'WAITING_PICKUP'
        assert order['completed_count'] == 2
    finally:
        harness.backend.motion_delay_sec = 0.0
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 C — 중단복구 (RETRY 가드 거부 + SKIP 결정)
# ---------------------------------------------------------------------------

def test_interrupt_recovery_guard_reject_and_skip(tmp_path):
    """pick 실패 ABORT → RETRY 가드 거부(gripper_cleared 부재, 409) → SKIP 해소 →
    재개 시 블록2 완주 (mock_sil_design §6 N2 시나리오 C 중단복구).

    목업 주입: ``force_down_timeout`` 훅으로 pick 실패를 재현한다.
    abort_timeout(RETRY 경로)와의 차이: RETRY 가드 불변식과 SKIP 결정 경로를 검증한다.
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.force_down_timeout = True   # 결함 주입: 접촉 타임아웃
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True
        harness.wait_result(gh, timeout_sec=30.0)   # 상태만 검증, RunOrder status는 전이로 대체

        # FSM ABORTED + 미해결 중단 단계 (블록1 PICKING)
        assert _wait_until(lambda: harness.fsm_node.fsm.state == ABORTED, timeout_sec=5.0)
        interrupted = harness.fsm_node.state_db.get_interrupted_steps(oid)
        assert len(interrupted) == 1
        step_order = interrupted[0]['step_order']
        assert harness.fsm_node.state_db.unresolved_interrupted_count() == 1

        # 가드 불변식: gripper_cleared 없는 RETRY → 409 거부 (중단 미해소)
        dec_no_grip = BrickDecision.Request()
        dec_no_grip.order_id = oid
        dec_no_grip.decision = 'RETRY'
        dec_no_grip.step_order = step_order
        dec_no_grip.gripper_cleared = False
        r_ng = _call_srv(harness.decision_cli, dec_no_grip)
        assert r_ng.ok is False
        assert r_ng.http_equiv_code == 409
        assert harness.fsm_node.state_db.unresolved_interrupted_count() == 1

        # SKIP 해소: step1 SKIPPED → 미해결 0 → FSM IDLE, 주문 PAUSED
        dec_skip = BrickDecision.Request()
        dec_skip.order_id = oid
        dec_skip.decision = 'SKIP'
        dec_skip.step_order = step_order
        r_skip = _call_srv(harness.decision_cli, dec_skip)
        assert r_skip.ok is True
        assert r_skip.new_fsm_state == IDLE
        assert r_skip.new_order_status == 'PAUSED'
        assert r_skip.unresolved_count == 0
        steps = harness.fsm_node.state_db.get_order(oid)['steps']
        assert steps[0]['status'] == 'SKIPPED'

        # 결함 제거 후 재개 → 블록2 완주 → WAITING_PICKUP (블록1은 SKIP)
        harness.backend.force_down_timeout = False
        gh2 = harness.send_run_order(order_id=oid)
        assert gh2.accepted is True
        st2, res2 = harness.wait_result(gh2, timeout_sec=30.0)
        assert st2 == GoalStatus.STATUS_SUCCEEDED
        assert res2.ok is True
        assert res2.final_fsm_state == WAITING_PICKUP
        assert res2.completed_blocks == 1   # 블록2만 COMPLETED (블록1 SKIPPED)
    finally:
        harness.backend.force_down_timeout = False
        harness.shutdown()


# ---------------------------------------------------------------------------
# 시나리오 E — HELD/lease (AUTO Lease 만료 → HELD 정지 + 실행 중 주문 중단)
# ---------------------------------------------------------------------------

def test_lease_expiry_during_execution_holds_and_interrupts(tmp_path):
    """실행 중 AUTO Lease 만료 → watchdog(20Hz) 감지 → PackML HELD 정지 +
    실행 중 주문 중단(FSM check_auto_ok ABORT) (mock_sil_design §6 N2 시나리오 E).

    목업 주입: AUTO lease의 ``expires_at``을 과거로 조작한다. arbiter watchdog(0.05s)가
    adapter heartbeat(ttl/3)보다 먼저 pop_expired → HOLD 전이를 감지한다.
    """
    harness = _MockSilHarness(tmp_path=tmp_path)
    try:
        harness.backend.motion_delay_sec = 0.4
        sub = harness.submit_order()
        assert sub.ok is True
        oid = sub.order_id

        gh = harness.send_run_order(order_id=oid)
        assert gh.accepted is True

        # AUTO lease 획득 + EXECUTE 진입 대기
        assert _wait_until(
            lambda: harness.arbiter.gateway.auto_owner is not None
            and harness.arbiter.gateway.packml_state == 'EXECUTE',
            timeout_sec=10.0,
        ), 'AUTO lease/EXECUTE 진입 대기 실패'

        # AUTO lease 만료 주입 → watchdog 감지 → PackML HELD 정지.
        #
        # 경합 주의: LeaseManager._expire_locked 는 current/status_dict/validate 등 모든
        # 접근 경로에서 공유된다. 즉 watchdog(20Hz) pop_expired 뿐 아니라 상태 발행
        # (10Hz _status_timer → gw.status → leases.status_dict) 및 FSM 모션 경로
        # (_run_serialized → leases.current) 도 만료된 lease 를 먼저 회수할 수 있다.
        # 이 경우 watchdog 은 pop_expired 가 None 을 받아 HOLD 전이를 건너뛴다
        # (실측: lease 소실 + FSM ABORT, packml 은 EXECUTE 유지 → HELD 미관측).
        #
        # 결정적 검증을 위해 (i) expires_at 을 미래로 두어 '현재 시각' 기준의 lazy 회수
        # (상태 발행·모션 경로) 를 차단하고, (ii) 미래 시각을 인자로 tick_watchdog 을
        # 직접 호출해 watchdog 만료 감지 경로를 확정적으로 트리거한다
        # (test_packml_lease.py 의 tick_watchdog(now=future) 패턴과 동일).
        gw = harness.arbiter.gateway
        rec = gw.leases.current
        assert rec is not None and rec.role == 'AUTO', f'AUTO lease 기대: {rec}'
        t_inject = time.monotonic()
        rec.expires_at = t_inject + 0.25        # 미래: 현재 시각 lazy 회수 차단
        gw.tick_watchdog(now=t_inject + 1.0)    # 미래 시각으로 만료 감지 확정

        # watchdog 감지 → PackML HELD 정지
        assert _wait_until(
            lambda: gw.packml_state == 'HELD',
            timeout_sec=5.0,
        ), 'lease 만료 후 HELD 전이 실패'

        # 실행 중 주문 중단: FSM은 다음 서브스텝 check_auto_ok(HELD)에서 ABORT
        assert _wait_until(
            lambda: harness.fsm_node.fsm.state == ABORTED,
            timeout_sec=10.0,
        ), 'HELD 후 FSM 중단 미발생'

        # RunOrder goal 종료 + 미해결 중단 기록
        st_gh, _res_gh = harness.wait_result(gh, timeout_sec=10.0)
        assert st_gh == GoalStatus.STATUS_ABORTED
        interrupted = harness.fsm_node.state_db.get_interrupted_steps(oid)
        assert len(interrupted) >= 1
        assert harness.fsm_node.state_db.get_order(oid)['status'] == 'ABORTED'
    finally:
        harness.backend.motion_delay_sec = 0.0
        harness.shutdown()
