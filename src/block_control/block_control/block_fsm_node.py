"""ROS 2 Native Lifecycle Block FSM Node (BlockFsmLifecycleNode).

- Manages the 11-state BlockFSM behind ROS 2 Lifecycle transitions
  (on_configure / on_activate / on_deactivate / on_cleanup / on_shutdown).
- Spun on MultiThreadedExecutor(num_threads=4) with:
  * lifecycle_cb_group = MutuallyExclusiveCallbackGroup()
  * io_cb_group = ReentrantCallbackGroup()
- Zero-polling event-driven architecture:
  * Does NOT start BlockFSM.start_watcher() 5 Hz thread.
  * Ros2GatewayAdapter subscribes to /cell/arbiter/status and pushes updates
    directly into BlockFSM.cached_state, triggering external abort immediately.
- Publishes /cell/fsm/status (FsmStatus, RELIABLE + TRANSIENT_LOCAL).
- Subscribes to /cell/station/config (StationConfig, RELIABLE + TRANSIENT_LOCAL).
- Provides Services:
  * /cell/fsm/submit_order (SubmitOrder)
  * /cell/fsm/brick_decision (BrickDecision, auto_resume=False)
  * /cell/fsm/confirm_pickup (ConfirmPickup)
  * /cell/fsm/cancel_order (CancelOrder)
  * /cell/fsm/get_order_steps (GetOrderSteps, 읽기 전용 — 관전 화면 블록 표시용)
- Provides ActionServer:
  * /cell/fsm/run_order (RunOrder)
"""
from __future__ import annotations

import argparse
import copy
import json
import signal
import threading
import time
from typing import Any, Callable, Dict, List, Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from hyeopdong_interfaces.action import RunOrder
from hyeopdong_interfaces.msg import FsmStatus, StationConfig
from hyeopdong_interfaces.srv import (
    BrickDecision,
    CancelOrder,
    ConfirmPickup,
    GetOrderSteps,
    SubmitOrder,
)
from robot_gateway.board_transform import compute_board_transform

from .block_fsm import (
    ABORTED,
    ACTIVE_STATES,
    IDLE,
    PAUSED_REFILL,
    PAUSED_VERIFY,
    WAITING_PICKUP,
    BlockFSM,
)
from .ros2_adapter import Ros2GatewayAdapter
from .skills import AssemblySkills
from .state_db import StateDB
from .station_loader import StationLoader, _deep_merge

STATUS_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

HOLDING_SUBSTEPS = frozenset({'PICKING', 'REGRASPING', 'TRANSPORT', 'PLACING'})


class BlockFsmLifecycleNode(LifecycleNode):
    """ROS 2 Native Lifecycle node wrapping BlockFSM and Ros2GatewayAdapter."""

    def __init__(
        self,
        node_name: str = 'block_fsm_node',
        *,
        db_path: Optional[str] = None,
        station_config: Optional[str] = None,
        owner: str = 'block_fsm',
        planner: Any = None,
        skills_factory: Optional[
            Callable[[StationLoader, Callable[[], Dict[str, Any]]], AssemblySkills]
        ] = None,
        state_db: Optional[StateDB] = None,
        station_loader: Optional[StationLoader] = None,
        context: Any = None,
    ):
        super().__init__(node_name, context=context)
        self._db_path = db_path
        self._station_config = station_config
        self._owner = str(owner)
        self._planner = planner
        self._skills_factory = skills_factory
        self._injected_db = state_db
        self._injected_station_loader = station_loader

        self._lifecycle_cb_group = MutuallyExclusiveCallbackGroup()
        self._io_cb_group = ReentrantCallbackGroup()

        self._active: bool = False
        self._station_version: int = 0
        self._goal_lock = threading.Lock()
        self._order_goal_active: bool = False
        self._last_driver_connected: Optional[bool] = None
        self._last_resync_ts: float = 0.0
        self._cancel_ev = threading.Event()
        self._abort_lock = threading.Lock()
        self._pub_lock = threading.RLock()

        # Runtime components (initialized in on_configure)
        self.state_db: Optional[StateDB] = None
        self.station_loader: Optional[StationLoader] = None
        self.adapter: Optional[Ros2GatewayAdapter] = None
        self.fsm: Optional[BlockFSM] = None

        # ROS interfaces
        self._status_pub: Any = None
        self._station_sub: Any = None
        self._submit_srv: Any = None
        self._decision_srv: Any = None
        self._pickup_srv: Any = None
        self._cancel_srv: Any = None
        self._run_order_server: Any = None

    # ---- Lifecycle Callbacks ------------------------------------------------
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        try:
            self.state_db = (
                self._injected_db
                if self._injected_db is not None
                else StateDB(self._db_path)
            )
            self.station_loader = (
                self._injected_station_loader
                if self._injected_station_loader is not None
                else StationLoader(station_path=self._station_config)
            )
            self.adapter = Ros2GatewayAdapter(
                self,
                owner=self._owner,
                callback_group=self._io_cb_group,
                on_status_callback=self._on_arbiter_status,
                on_abort_callback=self._on_arbiter_abort,
            )
            self.fsm = BlockFSM(
                self.state_db,
                planner=self._planner,
                gateway=self.adapter,
                skills_factory=self._skills_factory,
                sync_reporter=self._report_sync_status,
                state_provider=self.adapter.get_state,
                station_loader=self.station_loader,
                owner=self._owner,
                on_progress=self._on_fsm_progress,
            )
            # Zero-polling: deliberately do NOT call self.fsm.start_watcher()

            self._status_pub = self.create_lifecycle_publisher(
                FsmStatus,
                '/cell/fsm/status',
                STATUS_QOS,
                callback_group=self._io_cb_group,
            )
            self._station_sub = self.create_subscription(
                StationConfig,
                '/cell/station/config',
                self._on_station_config,
                STATUS_QOS,
                callback_group=self._io_cb_group,
            )

            self._submit_srv = self.create_service(
                SubmitOrder,
                '/cell/fsm/submit_order',
                self._handle_submit_order,
                callback_group=self._io_cb_group,
            )
            self._decision_srv = self.create_service(
                BrickDecision,
                '/cell/fsm/brick_decision',
                self._handle_brick_decision,
                callback_group=self._io_cb_group,
            )
            self._pickup_srv = self.create_service(
                ConfirmPickup,
                '/cell/fsm/confirm_pickup',
                self._handle_confirm_pickup,
                callback_group=self._io_cb_group,
            )
            self._cancel_srv = self.create_service(
                CancelOrder,
                '/cell/fsm/cancel_order',
                self._handle_cancel_order,
                callback_group=self._io_cb_group,
            )
            # 읽기 전용: 관전 화면이 블록 쌓이는 모습을 그리도록 주문 단계 목록만 돌려준다.
            self._steps_srv = self.create_service(
                GetOrderSteps,
                '/cell/fsm/get_order_steps',
                self._handle_get_order_steps,
                callback_group=self._io_cb_group,
            )
            self._run_order_server = ActionServer(
                self,
                RunOrder,
                '/cell/fsm/run_order',
                execute_callback=self._execute_run_order,
                goal_callback=self._on_run_order_goal,
                cancel_callback=self._on_run_order_cancel,
                callback_group=self._io_cb_group,
            )
            return TransitionCallbackReturn.SUCCESS
        except Exception as exc:
            self.get_logger().error(f'on_configure failed: {exc}')
            self._destroy_interfaces()
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        if self.state_db is not None and self.adapter is not None:
            interrupted = self.state_db.get_interrupted_steps()
            if len(interrupted) == 0:
                self.adapter.report_sync_status(True, True, None)
            else:
                self.adapter.report_sync_status(False, False, interrupted[0])
        self.publish_status()
        return TransitionCallbackReturn.SUCCESS

    def _safe_halt_for_lifecycle(self) -> None:
        self._active = False
        if self.fsm is not None and self.fsm.state in ACTIVE_STATES:
            if self.adapter is not None:
                try:
                    self.adapter.cancel_active_motion(timeout_sec=1.0)
                except Exception:
                    pass
            try:
                # lifecycle halt(shutdown)는 즉시 정지 — 협조 대기 없음
                self.fsm.pause_order(cooperative=False)
            except Exception:
                pass
        elif self.adapter is not None and self.adapter.lease_token:
            try:
                self.adapter.release_auto_lease(owner=self._owner)
            except Exception:
                pass

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._safe_halt_for_lifecycle()
        return super().on_deactivate(state)

    def _destroy_interfaces(self) -> None:
        if self._run_order_server is not None:
            try:
                self._run_order_server.destroy()
            except Exception:
                pass
            self._run_order_server = None
        for attr in ('_submit_srv', '_decision_srv', '_pickup_srv', '_cancel_srv', '_steps_srv'):
            srv = getattr(self, attr, None)
            if srv is not None:
                try:
                    self.destroy_service(srv)
                except Exception:
                    pass
                setattr(self, attr, None)
        if self._station_sub is not None:
            try:
                self.destroy_subscription(self._station_sub)
            except Exception:
                pass
            self._station_sub = None
        if self._status_pub is not None:
            try:
                self.destroy_lifecycle_publisher(self._status_pub)
            except Exception:
                pass
            self._status_pub = None
        if self.adapter is not None:
            try:
                self.adapter.shutdown()
            except Exception:
                pass
            self.adapter = None
        if self.state_db is not None and self._injected_db is None:
            try:
                self.state_db.close()
            except Exception:
                pass
        self.state_db = None
        self.fsm = None

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._destroy_interfaces()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._safe_halt_for_lifecycle()
        self._destroy_interfaces()
        return TransitionCallbackReturn.SUCCESS

    # ---- Event-driven Callbacks (0-polling) ---------------------------------
    def _report_sync_status(
        self,
        db_synced: bool,
        scene_synced: bool,
        interrupted_block: Optional[dict],
    ) -> None:
        if self.adapter is not None:
            self.adapter.report_sync_status(db_synced, scene_synced, interrupted_block)

    def _trigger_resync_async(self) -> None:
        now = time.monotonic()
        if now - self._last_resync_ts < 2.0:
            return
        self._last_resync_ts = now

        def _do_resync() -> None:
            if not self._active or self.state_db is None or self.adapter is None:
                return
            try:
                interrupted = self.state_db.get_interrupted_steps()
                if not interrupted:
                    self.adapter.report_sync_status(True, True, None)
                else:
                    self.adapter.report_sync_status(False, False, interrupted[0])
                self.publish_status()
            except Exception as exc:
                self.get_logger().warning(f'Auto resync failed: {exc}')

        threading.Thread(target=_do_resync, daemon=True).start()

    def _on_arbiter_status(self, st: Dict[str, Any]) -> None:
        fsm = self.fsm
        if fsm is None:
            return
        with fsm._cache_lock:
            fsm.cached_state.update(st)

        # 브링업 재연결(offline -> online) 또는 아비터 재시작(db_synced 리셋) 시 자동 재동기화
        now_connected = st.get('driver_connected')
        prev_connected = self._last_driver_connected
        if isinstance(now_connected, bool):
            self._last_driver_connected = now_connected

        reconnected = (prev_connected is False and now_connected is True)
        arbiter_unsynced = (
            self._active
            and st.get('db_synced') is False
            and self.state_db is not None
            and not self.state_db.get_interrupted_steps()
        )
        if reconnected or arbiter_unsynced:
            self._trigger_resync_async()

    def _on_arbiter_abort(self, st: Dict[str, Any]) -> None:
        fsm = self.fsm
        if fsm is None:
            return
        with self._abort_lock:
            with fsm._cache_lock:
                fsm.cached_state['packml_state'] = 'ABORTED'
                if 'estop_latched' in st:
                    fsm.cached_state['estop_latched'] = bool(st['estop_latched'])
            with fsm._lock:
                active_now = fsm.state in ACTIVE_STATES
            if not active_now:
                return
            if self.adapter is not None:
                threading.Thread(
                    target=self.adapter.cancel_active_motion,
                    args=(0.5,),
                    daemon=True,
                ).start()
            fsm.poll_once()

    def _on_station_config(self, msg: StationConfig) -> None:
        self._station_version = int(msg.station_version)
        loader = self.station_loader
        if loader is not None:
            try:
                loader.reload_if_changed()
                if msg.station_yaml_json:
                    parsed = json.loads(msg.station_yaml_json)
                    if isinstance(parsed, dict):
                        loader.apply_station_override(
                            parsed,
                            plate_top_z_mm=float(msg.plate_top_z_mm) if msg.plate_top_z_mm != 0.0 else None,
                        )
            except Exception as exc:
                self.get_logger().warning(f'Failed to apply StationConfig update: {exc}')
        self.publish_status()

    def _on_fsm_progress(self, _status: Dict[str, Any]) -> None:
        self.publish_status()

    # ---- Status Publisher ---------------------------------------------------
    def _build_fsm_status_msg(self) -> FsmStatus:
        msg = FsmStatus()
        msg.stamp = self.get_clock().now().to_msg()
        if self.fsm is None or self.state_db is None:
            msg.fsm_state = IDLE
            msg.station_version = int(self._station_version)
            return msg

        st = self.fsm.status()
        oid = str(st.get('active_order_id') or '')
        step = st.get('active_step')
        substep = str(step.get('substep') or '') if isinstance(step, dict) else ''

        msg.fsm_state = str(st.get('fsm_state') or IDLE)
        msg.active_order_id = oid
        msg.current_step_order = int(step['step_order']) if isinstance(step, dict) else 0
        msg.active_block_id = str(step.get('block_id') or '') if isinstance(step, dict) else ''
        msg.substep = substep
        if isinstance(step, dict) and substep in HOLDING_SUBSTEPS:
            msg.holding_block_json = json.dumps(step.get('block') or {}, ensure_ascii=False)
        else:
            msg.holding_block_json = ''

        order = self.state_db.get_order(oid) if oid else None
        msg.completed_blocks = int(order['completed_count']) if order else 0
        msg.total_blocks = int(order['total_steps']) if order else 0
        msg.placed_count = int(st.get('placed_count') or 0)
        msg.queued_count = int(st.get('queued_count') or 0)
        msg.unresolved_count = int(st.get('unresolved_interrupted_count') or 0)
        msg.interrupted_steps_json = json.dumps(
            st.get('interrupted_steps') or [], ensure_ascii=False
        )
        raw_orders = self.state_db.list_orders(limit=50)
        norm_orders = []
        for o in raw_orders:
            row = dict(o)
            row['completed_blocks'] = int(row.get('completed_blocks', row.get('completed_count', 0)) or 0)
            row['total_blocks'] = int(row.get('total_blocks', row.get('total_steps', 0)) or 0)
            row['skipped_blocks'] = int(row.get('skipped_blocks', row.get('skipped_count', 0)) or 0)
            row['last_error'] = str(row.get('last_error') or '')
            norm_orders.append(row)
        msg.orders_summary_json = json.dumps(norm_orders, ensure_ascii=False)
        msg.station_version = int(self._station_version)
        msg.alert = str(st.get('alert') or '')
        return msg

    def publish_status(self) -> None:
        with self._pub_lock:
            pub = self._status_pub
            if pub is None or not pub.is_activated:
                return
            try:
                pub.publish(self._build_fsm_status_msg())
            except Exception as exc:
                self.get_logger().warning(f'publish_status failed: {exc}')

    # ---- Services -----------------------------------------------------------
    def _handle_submit_order(
        self,
        req: SubmitOrder.Request,
        resp: SubmitOrder.Response,
    ) -> SubmitOrder.Response:
        if not self._active or self.fsm is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'block_fsm_node is not active'
            return resp

        try:
            map_design = json.loads(req.map_design_json or '')
        except Exception as exc:
            resp.ok = False
            resp.http_equiv_code = 400
            resp.message = f'invalid map_design_json: {exc}'
            return resp

        ok, code, res = self.fsm.submit_order(map_design)
        resp.ok = bool(ok)
        resp.http_equiv_code = int(code)
        if ok:
            order = res.get('order') or {}
            resp.order_id = str(order.get('order_id') or '')
            resp.total_blocks = int(order.get('total_steps') or 0)
            resp.order_json = json.dumps(order, ensure_ascii=False)
            resp.violations_json = '[]'
            resp.message = 'OK'
            self.publish_status()
        else:
            resp.order_id = ''
            resp.total_blocks = 0
            resp.order_json = ''
            resp.violations_json = json.dumps(res.get('violations') or [], ensure_ascii=False)
            resp.message = str(res.get('error') or 'submit_order failed')
        return resp

    def _handle_get_order_steps(
        self,
        req: GetOrderSteps.Request,
        resp: GetOrderSteps.Response,
    ) -> GetOrderSteps.Response:
        """주문의 블록 단계 목록을 읽기 전용으로 돌려준다 (DB 조회만, 상태 변경 없음)."""
        resp.steps_json = '[]'
        if not self._active or self.fsm is None or self.state_db is None:
            resp.ok = False
            resp.message = 'block_fsm_node is not active'
            return resp
        resp.fsm_state = str(self.fsm.state)
        oid = (req.order_id or '').strip() or str(self.fsm.active_order_id or '')
        if not oid:
            # 진행 중 주문이 없으면 완성품 대기·일시정지·실행 중인 가장 최근 주문을 보여준다.
            for status in ('RUNNING', 'PAUSED', 'WAITING_PICKUP'):
                rows = self.state_db.list_orders(status=status, limit=100)
                if rows:
                    oid = str(rows[-1]['order_id'])
                    break
        if not oid:
            resp.ok = False
            resp.message = 'no active order'
            return resp
        try:
            order = self.state_db.get_order(oid)
        except Exception as exc:
            resp.ok = False
            resp.order_id = oid
            resp.message = f'get_order failed: {exc}'
            return resp
        if order is None:
            resp.ok = False
            resp.order_id = oid
            resp.message = 'order not found'
            return resp
        steps = [
            {
                'step_order': int(st['step_order']),
                'block_id': str(st['block_id']),
                'status': str(st['status']),
                'substep': str(st['substep']),
                'block': st['block'],
            }
            for st in order.get('steps') or []
        ]
        resp.ok = True
        resp.order_id = oid
        resp.steps_json = json.dumps(steps, ensure_ascii=False)
        resp.message = 'OK'
        return resp

    def _resolve_decision_target(self, req_order_id: str, req_step_order: int) -> tuple[str, Optional[int]]:
        assert self.fsm is not None and self.state_db is not None
        oid = (req_order_id or '').strip()
        if not oid:
            oid = str(self.fsm.active_order_id or '')
        if not oid:
            interrupted = self.state_db.get_interrupted_steps()
            if interrupted:
                oid = str(interrupted[0]['order_id'])
        if not oid:
            paused = self.state_db.list_orders(status='PAUSED', limit=1)
            if paused:
                oid = str(paused[0]['order_id'])

        if req_step_order >= 0:
            return oid, int(req_step_order)

        # Auto-resolve step_order when req.step_order < 0
        with self.fsm._lock:
            step = copy.deepcopy(self.fsm.active_step)
        if isinstance(step, dict) and (not oid or step.get('order_id') == oid):
            return oid or str(step.get('order_id') or ''), int(step['step_order'])

        interrupted = self.state_db.get_interrupted_steps(order_id=oid or None)
        if interrupted:
            return oid or str(interrupted[0]['order_id']), int(interrupted[0]['step_order'])

        if oid:
            nxt = self.state_db.get_next_pending_step(oid)
            if nxt is not None:
                return oid, int(nxt['step_order'])

        return oid, None

    def _handle_brick_decision(
        self,
        req: BrickDecision.Request,
        resp: BrickDecision.Response,
    ) -> BrickDecision.Response:
        if not self._active or self.fsm is None or self.state_db is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'block_fsm_node is not active'
            return resp

        oid, step_order = self._resolve_decision_target(req.order_id, int(req.step_order))
        if not oid or step_order is None:
            resp.ok = False
            resp.http_equiv_code = 404
            resp.new_fsm_state = str(self.fsm.state)
            resp.unresolved_count = int(self.state_db.unresolved_interrupted_count())
            resp.message = '대상 주문/단계를 찾을 수 없습니다'
            return resp

        ok, code, res = self.fsm.brick_decision(
            oid,
            step_order,
            req.decision,
            gripper_cleared=bool(req.gripper_cleared),
            regrasp_station_cleared=bool(req.regrasp_station_cleared),
            gripper_open_verified=bool(req.gripper_open_verified),
            auto_resume=False,
        )
        order = self.state_db.get_order(oid)
        resp.ok = bool(ok)
        resp.http_equiv_code = int(code)
        resp.new_fsm_state = str(self.fsm.state)
        resp.new_order_status = str(order['status']) if order else ''
        resp.unresolved_count = int(self.state_db.unresolved_interrupted_count())
        resp.message = str(res.get('message') or res.get('error') or '')
        self.publish_status()
        return resp

    def _handle_confirm_pickup(
        self,
        req: ConfirmPickup.Request,
        resp: ConfirmPickup.Response,
    ) -> ConfirmPickup.Response:
        if not self._active or self.fsm is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'block_fsm_node is not active'
            return resp

        oid = (req.order_id or '').strip() or None
        ok, code, res = self.fsm.confirm_pickup(order_id=oid)
        resp.ok = bool(ok)
        resp.http_equiv_code = int(code)
        resp.new_fsm_state = str(self.fsm.state)
        resp.message = str(res.get('error') or 'OK')
        self.publish_status()
        return resp

    def _handle_cancel_order(
        self,
        req: CancelOrder.Request,
        resp: CancelOrder.Response,
    ) -> CancelOrder.Response:
        if not self._active or self.fsm is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'block_fsm_node is not active'
            return resp

        oid = (req.order_id or '').strip() or None
        reason = (req.reason or '').strip()
        if reason == '__DELETE__':
            ok, code, res = self.fsm.delete_order(oid or '')
        elif reason == '__PRUNE__':
            ok, code, res = self.fsm.prune_orders()
        else:
            if self.adapter is not None and (oid is None or oid == self.fsm.active_order_id):
                self.adapter.cancel_active_motion(timeout_sec=1.0)
            ok, code, res = self.fsm.cancel_order(order_id=oid)
        resp.ok = bool(ok)
        resp.http_equiv_code = int(code)
        resp.new_order_status = str(res.get('status') or '')
        resp.message = str(res.get('error') or res.get('status') or 'CANCELLED')
        self.publish_status()
        return resp

    # ---- RunOrder ActionServer ----------------------------------------------
    def _on_run_order_goal(self, goal_request: RunOrder.Goal) -> GoalResponse:
        if not self._active or self.fsm is None or self.state_db is None:
            return GoalResponse.REJECT
        if self.fsm.state != IDLE:
            return GoalResponse.REJECT
        if self.state_db.unresolved_interrupted_count() > 0:
            return GoalResponse.REJECT
        with self._goal_lock:
            if self._order_goal_active:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_run_order_cancel(self, goal_handle: Any) -> CancelResponse:
        # v3 B7: 여기서 _stop_worker를 설정하지 않는다 — 정지 판정(협조/즉시)은 RunOrder 루프
        # 분기의 pause_order()가 일임한다. 콜백은 executor 스레드에서 수락 handshake만 담당
        # (블록 완료 대기는 루프 폴링에서 — executor 기아 방지).
        self._cancel_ev.set()
        return CancelResponse.ACCEPT

    def _make_feedback(self, order_id: str) -> tuple[RunOrder.Feedback, tuple]:
        assert self.fsm is not None and self.state_db is not None
        st = self.fsm.status()
        order = self.state_db.get_order(order_id) if order_id else None
        step = st.get('active_step')
        completed = int(order['completed_count']) if order else 0
        total = int(order['total_steps']) if order else 0
        step_order = int(step['step_order']) if isinstance(step, dict) else 0
        block_id = str(step.get('block_id') or '') if isinstance(step, dict) else ''
        substep = str(step.get('substep') or '') if isinstance(step, dict) else ''
        fsm_state = str(st.get('fsm_state') or IDLE)

        fb = RunOrder.Feedback()
        fb.fsm_state = fsm_state
        fb.current_step_order = step_order
        fb.completed_blocks = completed
        fb.total_blocks = total
        fb.active_block_id = block_id
        fb.substep = substep
        sig = (fsm_state, step_order, completed, total, block_id, substep)
        return fb, sig

    def _execute_run_order(self, goal_handle: Any) -> RunOrder.Result:
        res = RunOrder.Result()
        if not self._active or self.fsm is None or self.state_db is None:
            goal_handle.abort()
            res.ok = False
            res.final_fsm_state = str(self.fsm.state) if self.fsm else IDLE
            res.message = 'block_fsm_node is not active'
            return res

        with self._goal_lock:
            if self._order_goal_active:
                goal_handle.abort()
                res.ok = False
                res.final_fsm_state = str(self.fsm.state)
                res.message = 'another RunOrder goal is already active'
                return res
            self._order_goal_active = True

        try:
            self._cancel_ev.clear()
            if self.fsm.state != IDLE or self.state_db.unresolved_interrupted_count() > 0:
                goal_handle.abort()
                res.ok = False
                res.final_fsm_state = str(self.fsm.state)
                res.message = f'Cannot start order in state {self.fsm.state}'
                return res

            req_oid = (goal_handle.request.order_id or '').strip() or None
            ok_s, _code_s, start_res = self.fsm.start_order(order_id=req_oid, blocking=False)
            if not ok_s:
                goal_handle.abort()
                res.ok = False
                res.final_fsm_state = str(self.fsm.state) if self.fsm is not None else IDLE
                res.message = str(start_res.get('error') or 'start_order failed')
                self.publish_status()
                return res

            oid = str(start_res.get('order_id') or req_oid or '')
            last_sig = None

            def _maybe_publish_fb() -> None:
                nonlocal last_sig
                fb, sig = self._make_feedback(oid)
                if sig != last_sig:
                    last_sig = sig
                    goal_handle.publish_feedback(fb)

            _maybe_publish_fb()

            cancel_pending = False

            def _finalize_canceled(message: str) -> None:
                goal_handle.canceled()
                self.publish_status()
                order = self.state_db.get_order(oid) if oid else None
                res.ok = False
                res.final_fsm_state = str(self.fsm.state)
                res.completed_blocks = int(order['completed_count']) if order else 0
                res.total_blocks = int(order['total_steps']) if order else 0
                res.message = message

            while True:
                worker = self.fsm._worker_thread
                alive = worker is not None and worker.is_alive()

                if goal_handle.is_cancel_requested and not cancel_pending:
                    cancel_pending = True
                    # v3 B7: pause_order가 협조/즉시를 판정 — 협조면 모션을 취소하지 않고
                    # 폴링 루프에서 블록 경계 일시정지 완료 대기 후 finalize (goal은 그까지 CANCELING).
                    # v3 B7 결함수정(결함 2-b): 취소 콜백을 pause_order에 전달 — 즉시 경로에서
                    # join 전에 모션을 먼저 취소한다(기존 pause_order→join(2s)→cancel 순서는
                    # 모션 취소까지 최대 ~2초 지연을 초래했음). 콜백은 즉시 경로에서만 호출됨.
                    _cancel_fn = (
                        (lambda: self.adapter.cancel_active_motion(timeout_sec=1.0))
                        if self.adapter is not None else None
                    )
                    _ok_p, _code_p, payload_p = self.fsm.pause_order(cancel_motion=_cancel_fn)
                    if not payload_p.get('cooperative'):
                        _finalize_canceled('Order canceled by client')
                        return res
                    # 협조: 폴링으로 fall-through — 블록 경계 대기 (아래 cancel_pending 분기)

                if cancel_pending:
                    # v3 B7: 협조 일시정지 완료(워커 종료 또는 IDLE 도달) → finalize
                    if (not alive) or str(self.fsm.state) == IDLE:
                        _finalize_canceled('Order canceled by client (paused at block boundary)')
                        return res

                _maybe_publish_fb()
                if not alive:
                    break
                self._cancel_ev.wait(timeout=0.05)

            _maybe_publish_fb()
            self.publish_status()

            order = self.state_db.get_order(oid) if oid else None
            completed = int(order['completed_count']) if order else 0
            total = int(order['total_steps']) if order else 0
            final_state = str(self.fsm.state)

            res.completed_blocks = completed
            res.total_blocks = total
            res.final_fsm_state = final_state

            if final_state == WAITING_PICKUP:
                goal_handle.succeed()
                res.ok = True
                res.message = 'Order completed; waiting for pickup'
                return res

            if final_state in (PAUSED_REFILL, PAUSED_VERIFY):
                goal_handle.succeed()
                res.ok = False
                res.message = str(self.fsm.alert or final_state)
                return res

            goal_handle.abort()
            res.ok = False
            res.message = str(self.fsm.alert or f'Order ended in state {final_state}')
            return res
        finally:
            with self._goal_lock:
                self._order_goal_active = False


def main(args: Optional[List[str]] = None) -> None:
    parser = argparse.ArgumentParser(description='ROS 2 Native Lifecycle Block FSM Node')
    parser.add_argument('--db-path', default=None, help='SQLite WAL DB file path')
    parser.add_argument('--station-config', default=None, help='station.yaml path')
    parser.add_argument(
        '--auto-activate',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='Automatically configure and activate on startup (default: True)',
    )
    parser.add_argument(
        '--skills',
        choices=['gateway', 'script'],
        default='gateway',
        help='gateway: GatewaySkills (기본, 아비터 경유) / script: block_world_game build_with_roof.py 로 주문 조립 (12/16)',
    )
    parser.add_argument('--script-dry', action='store_true',
                        help='--skills script 에서 로봇 없이 build_with_roof --dry 로 진행 (시험용)')
    parser.add_argument('--script-args', default='',
                        help='--skills script 에서 build_with_roof.py 에 더 넘길 옵션 (예: "--no-jig")')
    parsed, ros_args = parser.parse_known_args(args=args)

    rclpy.init(args=ros_args)
    planner = factory = None
    holder: Dict[str, Any] = {}
    if parsed.skills == 'script':
        import shlex
        from .script_skills import ScriptPlanner, make_script_factory
        extra = shlex.split(parsed.script_args or '')
        planner = ScriptPlanner(extra_args=extra)
        factory = make_script_factory(lambda: holder['node'].fsm, dry=parsed.script_dry, extra_args=extra,
                                      echo=lambda m: holder['node'].get_logger().info(m))
    node = BlockFsmLifecycleNode(
        db_path=parsed.db_path,
        station_config=parsed.station_config,
        planner=planner,
        skills_factory=factory,
    )
    holder['node'] = node
    if parsed.skills == 'script':
        node.get_logger().warn(
            f"스킬 모드: script (build_with_roof.py{' --dry' if parsed.script_dry else ''}) — "
            '실기면 스크립트가 DSR 을 직접 부름. 아비터는 AUTO 권한·E-STOP 감시만')
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    def _sig_handler(_signum: int, _frame: Any) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)

    if parsed.auto_activate:
        def _auto_up() -> None:
            time.sleep(0.1)
            if not rclpy.ok():
                return
            if node.trigger_configure() == TransitionCallbackReturn.SUCCESS:
                node.trigger_activate()

        threading.Thread(target=_auto_up, name='block_fsm_auto_activate', daemon=True).start()

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.trigger_shutdown()
        except Exception:
            pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
