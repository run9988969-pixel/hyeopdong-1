"""ROS 2 Native Lifecycle Arbiter 노드 (ArbiterLifecycleNode).

Dual-Executor Jazzy Fix:
- mock=False(실기/가상 DSR 드라이버): 100 Hz joint_states, error, robot_disconnection,
  2 Hz GetRobotState 폴링과 DoosanBackend는 별도 경량 노드(m0609_arbiter_dsr_io) +
  전용 SingleThreadedExecutor 데몬 스레드에서 처리한다.
- ArbiterLifecycleNode(m0609_arbiter_node)는 100 Hz 구독이 전혀 없는 상태로
  MultiThreadedExecutor(num_threads=4)에서 스핀하며,
  /cell/arbiter/* 토픽·서비스·액션과 Lifecycle 상태 전이를 담당한다.
"""
import argparse
import json
import math
import signal
import threading
import time
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from hyeopdong_interfaces.action import ExecuteMotion
from hyeopdong_interfaces.msg import ArbiterStatus, JogCommand
from hyeopdong_interfaces.srv import (
    Estop,
    ManageLease,
    SetForceControl,
    SetGripper,
    SyncStatus,
    SystemCommand,
    Transition,
)

from .arbiter_server import ARM_JOINTS, DEFAULT_ERROR_LOG_PATH, ErrorLogWriter, _rec_dict
from .backend import CommandResult, RobotBackend
from .backends.mock_backend import FaultInjectableMockBackend
from .backends.physics_mock_backend import PhysicsMockBackend
from .gateway import RobotGateway
from .packml import PackMLState

GRIPPER_FRESH_SEC = 2.0

STATUS_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

JOG_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def _http_code_from_result(res: CommandResult, default_err: int = 400) -> int:
    if res.ok:
        return 200
    if 'http_code' in res.data:
        return int(res.data['http_code'])
    if res.data.get('locked'):
        return 423
    if res.data.get('conflict'):
        return 409
    return default_err


class ArbiterLifecycleNode(LifecycleNode):
    """RobotGateway를 감싸는 ROS 2 Native Lifecycle Arbiter 노드."""

    def __init__(
        self,
        node_name: str = 'm0609_arbiter_node',
        *,
        mock: bool = False,
        physics_mock: bool = False,
        ns: str = 'dsr01',
        controller: str = 'dsr_controller2',
        debug: bool = False,
        error_log_path: str = DEFAULT_ERROR_LOG_PATH,
        gateway: Optional[RobotGateway] = None,
        backend: Optional[RobotBackend] = None,
        context=None,
    ):
        super().__init__(node_name, context=context)
        self._mock = bool(mock)
        self._physics_mock = bool(physics_mock)
        self._ns = str(ns or 'dsr01').strip('/')
        self._controller = str(controller or 'dsr_controller2').strip('/')
        self._debug = bool(debug)
        self._error_log_path = str(error_log_path or DEFAULT_ERROR_LOG_PATH)
        self._injected_gateway = gateway
        self._injected_backend = backend

        self.gateway: Optional[RobotGateway] = None
        self._active: bool = False
        self._state_lock = threading.Lock()

        # DSR IO 전용 SingleThreadedExecutor 리소스 (mock=False 시 사용)
        self._dsr_io_node = None
        self._dsr_io_executor: Optional[SingleThreadedExecutor] = None
        self._dsr_io_thread: Optional[threading.Thread] = None
        self._error_logger: Optional[ErrorLogWriter] = None

        # 실시간 조인트 / 그리퍼 캐시 (dsr_io_node에서 갱신)
        self._io_lock = threading.Lock()
        self._latest_q: dict[str, float] = {}
        self._gripper_rad: float = 0.0
        self._gripper_ts: float = 0.0

        # ROS 인터페이스 핸들
        self._safety_cb_group: Optional[ReentrantCallbackGroup] = None
        self._ctrl_cb_group: Optional[ReentrantCallbackGroup] = None
        self._status_pub = None
        self._estop_srv = None
        self._lease_srv = None
        self._transition_srv = None
        self._system_cmd_srv = None
        self._sync_status_srv = None
        self._force_srv = None
        self._gripper_srv = None
        self._jog_sub = None
        self._motion_server: Optional[ActionServer] = None
        self._watchdog_timer = None
        self._status_timer = None

        # 진행 중인 ExecuteMotion 취소 알림용
        self._active_motion_cancel_evt: Optional[threading.Event] = None

    @property
    def is_active(self) -> bool:
        return self._active

    # ---- 헬퍼: 그리퍼/포즈/상태 메시지 생성 ----------------------------------
    def _is_gripper_fresh(self) -> bool:
        with self._io_lock:
            if self._gripper_ts <= 0.0:
                return False
            return (time.monotonic() - self._gripper_ts) <= GRIPPER_FRESH_SEC

    def _get_gripper_snapshot(self) -> tuple[float, bool]:
        with self._io_lock:
            rad = float(self._gripper_rad)
            fresh = self._gripper_ts > 0.0 and (time.monotonic() - self._gripper_ts) <= GRIPPER_FRESH_SEC
            return rad, fresh

    def _current_pose_with_valid(self) -> tuple[list[float], bool]:
        if self.gateway is not None:
            backend = self.gateway.backend
            pose = getattr(backend, 'pose', None)
            if pose is not None and len(pose) == 6:
                vec = [float(v) for v in pose]
                if any(abs(v) > 1e-6 for v in vec):
                    if getattr(backend, 'system_kind', '') == 'mock':
                        return vec, True
                    ts = float(getattr(backend, 'pose_ts', 0.0) or 0.0)
                    busy = bool(getattr(backend, 'is_throttled', False))
                    if ts > 0.0 and (busy or (time.monotonic() - ts) <= 5.0):
                        return vec, True
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], False

    def _current_pose_vec6(self) -> list[float]:
        vec, _ = self._current_pose_with_valid()
        return vec

    def _current_joints_vec6(self) -> list[float]:
        if self.gateway is not None:
            q = self.gateway.backend.current_joints()
            if q is not None and len(q) == 6:
                return [float(v) for v in q]
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    def _build_status_msg(self) -> ArbiterStatus:
        msg = ArbiterStatus()
        msg.stamp = self.get_clock().now().to_msg()
        gw = self.gateway
        if gw is None:
            msg.packml_state = 'ABORTED'
            msg.dsr_state = -1
            msg.speed_pct = -1
            msg.lease_ttl_remaining = -1.0
            msg.estop_latched = True
            msg.estop_reason = 'Gateway not configured'
            return msg

        st = gw.status()
        lease = st.get('lease') or {}
        msg.packml_state = str(st.get('packml_state') or 'IDLE')
        msg.dsr_state = -1 if st.get('dsr_state') is None else int(st['dsr_state'])
        msg.system_mode = str(getattr(gw.backend, 'system_kind', 'unknown') or 'unknown')
        msg.driver_unresponsive = bool(st.get('driver_unresponsive', False))
        msg.estop_latched = bool(st.get('estop_latched', False))
        msg.estop_reason = str(st.get('estop_reason') or '')
        msg.busy = bool(st.get('busy', False))
        msg.op_mode = str(st.get('op_mode') or 'manual')
        msg.auto_owner = str(st.get('auto_owner') or '')
        msg.safe_home_ok = bool(st.get('safe_home_ok', False))
        msg.db_synced = bool(st.get('db_synced', True))
        msg.scene_synced = bool(st.get('scene_synced', True))
        ib = st.get('interrupted_block')
        msg.interrupted_block_json = json.dumps(ib, ensure_ascii=False) if ib is not None else ''
        msg.abort_epoch = int(st.get('abort_epoch', 0))
        msg.force_active = bool(st.get('force_active', False))
        msg.comp_active = bool(st.get('comp_active', False))
        msg.speed_pct = -1 if st.get('speed_pct') is None else int(st['speed_pct'])

        msg.lease_locked = bool(lease.get('locked', False))
        msg.lease_owner = str(lease.get('owner') or '')
        msg.lease_role = str(lease.get('lease_role') or '')
        msg.lease_auth_role = str(lease.get('role') or '')
        msg.lease_seq = int(lease.get('seq', 0))
        msg.lease_dev_enabled = bool(lease.get('dev_enabled', True))
        ttl_rem = lease.get('ttl_remaining')
        msg.lease_ttl_remaining = -1.0 if ttl_rem is None else float(ttl_rem)

        msg.joint_deg = self._current_joints_vec6()
        pose_vec, pose_valid = self._current_pose_with_valid()
        msg.tcp_pose_mm_deg = pose_vec
        msg.tcp_pose_valid = bool(pose_valid)
        msg.force_xyz_n = [0.0, 0.0, 0.0]
        msg.force_mag_n = 0.0
        msg.ext_torque_nm = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        g_rad, g_fresh = self._get_gripper_snapshot()
        msg.gripper_rad = float(g_rad)
        msg.gripper_fresh = bool(g_fresh)
        ac = st.get('active_cmd')
        msg.active_cmd_json = json.dumps(ac, ensure_ascii=False) if ac is not None else ''
        rc = st.get('recent_cmds') or []
        msg.recent_cmds_json = json.dumps(rc, ensure_ascii=False) if rc else '[]'
        return msg

    def publish_status_now(self) -> None:
        pub = self._status_pub
        if pub is None:
            return
        try:
            if getattr(pub, 'is_activated', False):
                pub.publish(self._build_status_msg())
        except Exception:
            pass

    # ---- Dual-Executor DSR IO 설정 (mock=False 전용) -------------------------
    def _start_dsr_io(self) -> RobotGateway:
        from dsr_msgs2.msg import RobotDisconnection, RobotError
        from dsr_msgs2.srv import GetCurrentPosx, GetRobotState, GetRobotSystem
        from sensor_msgs.msg import JointState

        from .backends.doosan_backend import DoosanBackend

        self._error_logger = (
            ErrorLogWriter(self._error_log_path, namespace=self._ns) if self._debug else None
        )
        io_node = rclpy.create_node(
            'm0609_arbiter_dsr_io', namespace=self._ns, context=self.context
        )
        safety_grp = MutuallyExclusiveCallbackGroup()
        io_grp = ReentrantCallbackGroup()

        def _on_joints(msg: JointState):
            now = time.monotonic()
            with self._io_lock:
                for n, p in zip(msg.name, msg.position):
                    if not math.isfinite(p):
                        continue
                    if n == 'rg2_finger_joint':
                        self._gripper_rad = float(p)
                        self._gripper_ts = now
                    elif n in ARM_JOINTS:
                        self._latest_q[n] = math.degrees(float(p))

        def _read_q():
            with self._io_lock:
                if not all(n in self._latest_q for n in ARM_JOINTS):
                    return None
                return [self._latest_q[n] for n in ARM_JOINTS]

        backend = DoosanBackend(
            io_node,
            controller=self._controller,
            safety_cb_group=safety_grp,
            io_cb_group=io_grp,
            joint_reader=_read_q,
        )
        gw = RobotGateway(backend)

        def _on_error(m):
            lvl, grp, code = int(m.level), int(m.group), int(m.code)
            msgs = (m.msg1, m.msg2, m.msg3)
            backend.notify_error(lvl, grp, code, ', '.join(x for x in msgs if x))
            gw.on_safety_alarm(lvl, grp, code, msgs)
            if self._error_logger is not None:
                st = gw.status()
                self._error_logger.write(
                    level=lvl,
                    group=grp,
                    code=code,
                    msg1=m.msg1,
                    msg2=m.msg2,
                    msg3=m.msg3,
                    packml_state=st.get('packml_state'),
                    dsr_state=st.get('dsr_state'),
                    q_deg=_read_q(),
                )
            self.publish_status_now()

        def _on_disc(_m):
            gw.on_disconnected()
            self.publish_status_now()

        io_node.create_subscription(JointState, 'joint_states', _on_joints, 10, callback_group=io_grp)
        io_node.create_subscription(RobotError, 'error', _on_error, 10, callback_group=safety_grp)
        io_node.create_subscription(
            RobotDisconnection, 'robot_disconnection', _on_disc, 10, callback_group=safety_grp
        )

        state_cli = io_node.create_client(
            GetRobotState, f'{self._controller}/system/get_robot_state', callback_group=safety_grp
        )
        sys_cli = io_node.create_client(
            GetRobotSystem, f'{self._controller}/system/get_robot_system', callback_group=io_grp
        )
        posx_cli = io_node.create_client(
            GetCurrentPosx, f'{self._controller}/aux_control/get_current_posx', callback_group=io_grp
        )
        pending = {'fut': None, 'sent': 0.0, 'last_ok': 0.0}
        sys_pending = {'fut': None, 'last_try': 0.0}
        posx_pending = {'fut': None, 'sent': 0.0}

        def _maybe_query_system(now: float) -> None:
            if backend.system_kind != 'unknown':
                return
            if sys_pending['fut'] is not None or (now - sys_pending['last_try']) < 5.0:
                return
            if not sys_cli.service_is_ready():
                return
            sys_pending['last_try'] = now
            fut = sys_cli.call_async(GetRobotSystem.Request())
            sys_pending['fut'] = fut

            def _sys_done(f):
                if sys_pending['fut'] is not f:
                    return
                sys_pending['fut'] = None
                try:
                    res = f.result()
                    if res is not None:
                        kind = {0: 'real', 1: 'virtual'}.get(int(getattr(res, 'robot_system', -1)))
                        if kind:
                            backend.notify_system_kind(kind)
                            self.publish_status_now()
                except Exception:
                    pass

            fut.add_done_callback(_sys_done)

        def _poll_posx():
            now = time.monotonic()
            # 모션(busy) 중에는 완전 일시정지해 dsr_controller2 단일 큐 경합 방지
            if backend.is_throttled or bool(gw.status().get('busy', False)):
                return
            if posx_pending['fut'] is not None:
                if (now - posx_pending['sent']) < 4.0:
                    return
                try:
                    posx_cli.remove_pending_request(posx_pending['fut'])
                except Exception:
                    pass
                posx_pending['fut'] = None
            if not posx_cli.service_is_ready():
                return
            req = GetCurrentPosx.Request()
            req.ref = 0
            fut = posx_cli.call_async(req)
            posx_pending['fut'] = fut
            posx_pending['sent'] = now

            def _posx_done(f):
                if posx_pending['fut'] is not f:
                    return
                posx_pending['fut'] = None
                try:
                    res = f.result()
                    if res is not None and getattr(res, 'task_pos_info', None):
                        data = res.task_pos_info[0].data
                        if len(data) >= 6:
                            had_pose = backend.pose_ts > 0.0
                            backend.notify_pose_base(data[:6])
                            if not had_pose and backend.pose_ts > 0.0:
                                self.publish_status_now()
                except Exception:
                    pass

            fut.add_done_callback(_posx_done)

        def _poll_state():
            now = time.monotonic()
            _maybe_query_system(now)
            if pending['fut'] is not None:
                if state_cli.service_is_ready() and (now - pending['sent']) < 5.0:
                    return
                try:
                    state_cli.remove_pending_request(pending['fut'])
                except Exception:
                    pass
                pending['fut'] = None
                backend.notify_dsr_state(None)
                gw.on_driver_unresponsive()
                self.publish_status_now()
            if not state_cli.service_is_ready():
                if pending['last_ok'] > 0.0 and (now - pending['last_ok']) > 5.0:
                    was_unresp = bool(gw.packml.driver_unresponsive)
                    backend.notify_dsr_state(None)
                    gw.on_driver_unresponsive()
                    if not was_unresp:
                        self.publish_status_now()
                return
            fut = state_cli.call_async(GetRobotState.Request())
            pending['fut'] = fut
            pending['sent'] = now

            def _done(f):
                if pending['fut'] is not f:
                    return
                pending['fut'] = None
                try:
                    res = f.result()
                    if res is not None and res.success:
                        st = int(res.robot_state)
                        was_unresp = bool(gw.packml.driver_unresponsive)
                        prev_st = gw.packml.dsr_state
                        pending['last_ok'] = time.monotonic()
                        backend.notify_dsr_state(st)
                        aborted = gw.on_robot_state_sample(st)
                        if aborted or was_unresp or prev_st != st:
                            self.publish_status_now()
                except Exception:
                    pass

            fut.add_done_callback(_done)

        io_node.create_timer(0.5, _poll_state, callback_group=safety_grp)
        io_node.create_timer(0.67, _poll_posx, callback_group=io_grp)

        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(io_node)

        def _spin_io():
            try:
                executor.spin()
            except (ExternalShutdownException, Exception):
                pass

        th = threading.Thread(target=_spin_io, name='arbiter_dsr_io', daemon=True)
        th.start()

        self._dsr_io_node = io_node
        self._dsr_io_executor = executor
        self._dsr_io_thread = th
        return gw

    def _stop_dsr_io(self) -> None:
        executor = self._dsr_io_executor
        io_node = self._dsr_io_node
        th = self._dsr_io_thread
        self._dsr_io_executor = None
        self._dsr_io_node = None
        self._dsr_io_thread = None
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass
        if io_node is not None:
            try:
                io_node.destroy_node()
            except Exception:
                pass
        if th is not None and th.is_alive():
            th.join(timeout=2.0)

    # ---- Lifecycle 콜백 ------------------------------------------------------
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        if self._injected_gateway is not None:
            self.gateway = self._injected_gateway
        elif self._injected_backend is not None:
            self.gateway = RobotGateway(self._injected_backend)
        elif self._mock:
            # physics_mock:=true → 상황인지 물리 힘 주입(목업/SIL), 기본 → 명령 레벨 결함 주입 목업.
            backend = PhysicsMockBackend() if self._physics_mock else FaultInjectableMockBackend()
            self.gateway = RobotGateway(backend)
            self.gateway.on_robot_state_sample(self.gateway.backend.get_robot_state())
        else:
            self.gateway = self._start_dsr_io()

        self._safety_cb_group = ReentrantCallbackGroup()
        self._ctrl_cb_group = ReentrantCallbackGroup()

        self._status_pub = self.create_lifecycle_publisher(
            ArbiterStatus, '/cell/arbiter/status', STATUS_QOS
        )

        self._estop_srv = self.create_service(
            Estop,
            '/cell/arbiter/estop',
            self._handle_estop,
            callback_group=self._safety_cb_group,
        )
        self._lease_srv = self.create_service(
            ManageLease,
            '/cell/arbiter/lease',
            self._handle_lease,
            callback_group=self._ctrl_cb_group,
        )
        self._transition_srv = self.create_service(
            Transition,
            '/cell/arbiter/transition',
            self._handle_transition,
            callback_group=self._ctrl_cb_group,
        )
        self._system_cmd_srv = self.create_service(
            SystemCommand,
            '/cell/arbiter/system_cmd',
            self._handle_system_cmd,
            callback_group=self._ctrl_cb_group,
        )
        self._sync_status_srv = self.create_service(
            SyncStatus,
            '/cell/arbiter/sync_status',
            self._handle_sync_status,
            callback_group=self._ctrl_cb_group,
        )
        self._force_srv = self.create_service(
            SetForceControl,
            '/cell/arbiter/set_force_control',
            self._handle_force_control,
            callback_group=self._ctrl_cb_group,
        )
        self._gripper_srv = self.create_service(
            SetGripper,
            '/cell/arbiter/set_gripper',
            self._handle_gripper,
            callback_group=self._ctrl_cb_group,
        )
        self._jog_sub = self.create_subscription(
            JogCommand,
            '/cell/arbiter/jog_cmd',
            self._handle_jog_cmd,
            JOG_QOS,
            callback_group=self._ctrl_cb_group,
        )
        self._motion_server = ActionServer(
            self,
            ExecuteMotion,
            '/cell/arbiter/execute_motion',
            execute_callback=self._execute_motion,
            goal_callback=self._motion_goal_callback,
            cancel_callback=self._motion_cancel_callback,
            callback_group=self._ctrl_cb_group,
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self._watchdog_timer = self.create_timer(
            0.05, self._on_watchdog_tick, callback_group=self._ctrl_cb_group
        )
        self._status_timer = self.create_timer(
            0.1, self.publish_status_now, callback_group=self._ctrl_cb_group
        )
        self.publish_status_now()
        return TransitionCallbackReturn.SUCCESS

    def _stop_timers(self) -> None:
        if self._watchdog_timer is not None:
            try:
                self._watchdog_timer.cancel()
                self.destroy_timer(self._watchdog_timer)
            except Exception:
                pass
            self._watchdog_timer = None
        if self._status_timer is not None:
            try:
                self._status_timer.cancel()
                self.destroy_timer(self._status_timer)
            except Exception:
                pass
            self._status_timer = None

    def _safe_halt_for_lifecycle(self, reason: str) -> None:
        self._active = False
        evt = self._active_motion_cancel_evt
        if evt is not None:
            evt.set()
        self._stop_timers()
        gw = self.gateway
        if gw is not None:
            try:
                gw.estop(owner='lifecycle', reason=reason)
            except Exception:
                pass
            try:
                gw.release_force_if_active(best_effort=True, timeout=0.8)
            except Exception:
                pass
            try:
                gw.leases.revoke_all()
            except Exception:
                pass
            self.publish_status_now()

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._safe_halt_for_lifecycle('node_deactivating')
        return super().on_deactivate(state)

    def _destroy_interfaces(self) -> None:
        self._stop_timers()
        if self._motion_server is not None:
            try:
                self._motion_server.destroy()
            except Exception:
                pass
            self._motion_server = None
        for attr in (
            '_estop_srv',
            '_lease_srv',
            '_transition_srv',
            '_system_cmd_srv',
            '_sync_status_srv',
            '_force_srv',
            '_gripper_srv',
        ):
            srv = getattr(self, attr, None)
            if srv is not None:
                try:
                    self.destroy_service(srv)
                except Exception:
                    pass
                setattr(self, attr, None)
        if self._jog_sub is not None:
            try:
                self.destroy_subscription(self._jog_sub)
            except Exception:
                pass
            self._jog_sub = None
        if self._status_pub is not None:
            try:
                self.destroy_lifecycle_publisher(self._status_pub)
            except Exception:
                pass
            self._status_pub = None

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._destroy_interfaces()
        self._stop_dsr_io()
        if self._injected_gateway is None:
            self.gateway = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._safe_halt_for_lifecycle('node_shutting_down')
        self._destroy_interfaces()
        self._stop_dsr_io()
        return TransitionCallbackReturn.SUCCESS

    # ---- 타이머 콜백 ---------------------------------------------------------
    def _on_watchdog_tick(self) -> None:
        if not self._active or self.gateway is None:
            return
        try:
            actions = self.gateway.tick_watchdog()
            if actions.get('lease_expired') or actions.get('jog_timeout'):
                self.publish_status_now()
        except Exception:
            pass

    # ---- 안전 서비스: /cell/arbiter/estop (Lease 검증 없음, 최우선) -----------
    def _handle_estop(self, req: Estop.Request, resp: Estop.Response) -> Estop.Response:
        gw = self.gateway
        if gw is None:
            resp.ok = False
            resp.message = 'Arbiter gateway is not initialized'
            return resp
        owner = req.owner_id or 'hmi'
        reason = req.reason or None
        if req.action == Estop.Request.ACTION_SERVO_OFF:
            res = gw.servo_off(owner=owner, reason=reason)
        else:
            res = gw.estop(owner=owner, reason=reason)
        self.publish_status_now()
        resp.ok = bool(res.ok)
        resp.message = str(res.message)
        return resp

    # ---- Lease 관리: /cell/arbiter/lease (6개 연산) --------------------------
    def _fill_lease_resp(self, resp: ManageLease.Response, rec, ok: bool, code: int, msg: str) -> ManageLease.Response:
        gw = self.gateway
        st = gw.leases.status_dict() if gw is not None else {}
        resp.ok = bool(ok)
        resp.http_equiv_code = int(code)
        resp.seq = int(st.get('seq', 0))
        resp.locked = bool(st.get('locked', False))
        resp.dev_enabled = bool(st.get('dev_enabled', True))
        ttl_rem = st.get('ttl_remaining')
        resp.ttl_remaining = -1.0 if ttl_rem is None else float(ttl_rem)
        resp.message = str(msg or '')
        if rec is not None:
            resp.token = str(rec.token or '')
            resp.owner_id = str(rec.owner_id or '')
            resp.role = str(rec.role or '')
            resp.auth_role = str(rec.auth_role or '')
            resp.ttl_sec = float(rec.ttl_sec)
            resp.record_json = json.dumps(_rec_dict(rec), ensure_ascii=False)
        else:
            resp.token = ''
            resp.owner_id = str(st.get('owner') or '')
            resp.role = str(st.get('lease_role') or '')
            resp.auth_role = str(st.get('role') or '')
            resp.ttl_sec = 0.0
            resp.record_json = ''
        return resp

    def _handle_lease(self, req: ManageLease.Request, resp: ManageLease.Response) -> ManageLease.Response:
        if not self._active or self.gateway is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'Arbiter node is not active'
            return resp

        gw = self.gateway
        op = int(req.op)
        if req.ttl_sec < 0.0:
            ttl = 0.0  # 명시적 무제한 요청 (HMI_MANUAL 전용; LeaseManager가 역할 검증)
        elif req.ttl_sec > 0.0:
            ttl = float(req.ttl_sec)
        else:
            ttl = None

        if op == ManageLease.Request.OP_ACQUIRE:
            code, ok, rec, msg = gw.leases.acquire(
                owner_id=req.owner_id or 'operator',
                role=req.role or 'HMI_MANUAL',
                auth_role=req.auth_role or 'operator',
                ttl_sec=ttl,
                preempt=bool(req.preempt),
            )
            self._fill_lease_resp(resp, rec, ok, code, msg)
            self.publish_status_now()
            return resp

        if op == ManageLease.Request.OP_RENEW:
            ok = gw.leases.renew(req.token, ttl_sec=ttl)
            rec = gw.leases.current if ok else None
            self._fill_lease_resp(resp, rec, ok, 200 if ok else 423, 'OK' if ok else '유효한 제어권 토큰이 아닙니다')
            if ok:
                self.publish_status_now()
            return resp

        if op == ManageLease.Request.OP_RELEASE:
            cur_before = gw.leases.current
            was_auto = (
                cur_before is not None
                and cur_before.token == req.token
                and cur_before.role == 'AUTO'
            )
            ok, msg, _seq = gw.leases.release(req.token)
            if ok and was_auto:
                with gw._state_lock:
                    # v3 B6-1 (레거시 gateway.py 계약 일치): EXECUTE만 IDLE로 전이하고 HELD는 보존.
                    # HELD를 IDLE로 리셋하면 preflight safe_home 면제(packml=='HELD' 조건)가
                    # 무력화되어 ROS 2 네이티브 경로에서 PAUSED 주문 재개가 차단된다.
                    if gw.packml.state == PackMLState.EXECUTE:
                        gw.packml.state = PackMLState.IDLE
                gw.release_force_if_active()
            self._fill_lease_resp(resp, None, ok, 200 if ok else 409, msg)
            self.publish_status_now()
            return resp

        if op == ManageLease.Request.OP_VALIDATE:
            allowed_lr = tuple(req.allowed_lease_roles) if len(req.allowed_lease_roles) > 0 else None
            allowed_ar = tuple(req.allowed_auth_roles) if len(req.allowed_auth_roles) > 0 else None
            ok, rec, reason = gw.leases.validate(
                req.token,
                allowed_lease_roles=allowed_lr,
                allowed_auth_roles=allowed_ar,
                touch=bool(req.touch),
            )
            self._fill_lease_resp(resp, rec, ok, 200 if ok else 423, reason)
            return resp

        if op == ManageLease.Request.OP_UPGRADE:
            ok, rec, msg = gw.leases.upgrade_role(
                req.token,
                req.new_role or 'AUTO',
                owner_id=req.owner_id or None,
                ttl_sec=ttl,
            )
            self._fill_lease_resp(resp, rec, ok, 200 if ok else 409, msg)
            self.publish_status_now()
            return resp

        if op == ManageLease.Request.OP_SET_DEV_MODE:
            gw.leases.dev_enabled = bool(req.dev_enabled)
            self._fill_lease_resp(resp, gw.leases.current, True, 200, 'OK')
            self.publish_status_now()
            return resp

        resp.ok = False
        resp.http_equiv_code = 400
        resp.message = f'지원하지 않는 ManageLease 연산: {op}'
        return resp

    # ---- PackML 전이: /cell/arbiter/transition -------------------------------
    def _handle_transition(self, req: Transition.Request, resp: Transition.Response) -> Transition.Response:
        if not self._active or self.gateway is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.packml_state = self.gateway.packml_state if self.gateway else 'ABORTED'
            resp.data_json = '{}'
            resp.message = 'Arbiter node is not active'
            return resp

        gw = self.gateway
        cmd = str(req.command or '').strip().upper()
        if req.lease_token and cmd not in ('SOFT_STOP', 'SERVO_OFF'):
            ok_l, _rec, reason_l = gw.leases.validate(req.lease_token, touch=True)
            if not ok_l:
                resp.ok = False
                resp.http_equiv_code = 423
                resp.packml_state = gw.packml_state
                resp.data_json = json.dumps({'locked': True}, ensure_ascii=False)
                resp.message = reason_l
                return resp

        res = gw.transition(
            owner=req.owner_id or 'hmi',
            command=req.command,
            reason=req.reason or None,
            moving=bool(req.moving),
        )
        self.publish_status_now()
        resp.ok = bool(res.ok)
        resp.http_equiv_code = _http_code_from_result(res)
        resp.packml_state = gw.packml_state
        resp.data_json = json.dumps(res.data, ensure_ascii=False)
        resp.message = str(res.message)
        return resp

    # ---- 시스템 명령: /cell/arbiter/system_cmd -------------------------------
    def _handle_system_cmd(self, req: SystemCommand.Request, resp: SystemCommand.Response) -> SystemCommand.Response:
        gw = self.gateway
        cmd = int(req.cmd)

        if cmd == SystemCommand.Request.CMD_GET_AUDIT:
            if gw is None:
                resp.ok = False
                resp.http_equiv_code = 503
                resp.message = 'Arbiter gateway is not initialized'
                resp.payload_json = '[]'
                return resp
            limit = int(req.int_arg) if req.int_arg > 0 else 30
            resp.ok = True
            resp.http_equiv_code = 200
            resp.message = 'OK'
            resp.payload_json = json.dumps(gw.audit_log(limit=limit), ensure_ascii=False)
            return resp

        if not self._active or gw is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'Arbiter node is not active'
            resp.payload_json = '{}'
            return resp

        if req.lease_token:
            ok_l, _rec, reason_l = gw.leases.validate(req.lease_token, touch=True)
            if not ok_l:
                resp.ok = False
                resp.http_equiv_code = 423
                resp.message = reason_l
                resp.payload_json = json.dumps({'locked': True}, ensure_ascii=False)
                return resp

        owner = req.owner_id or 'hmi'
        if cmd == SystemCommand.Request.CMD_CLEAR_ESTOP:
            res = gw.clear_estop(owner=owner)
        elif cmd == SystemCommand.Request.CMD_RESET_SAFETY:
            robot_state = int(req.int_arg) if req.int_arg >= 0 else None
            res = gw.reset_safety(owner=owner, robot_state=robot_state)
        elif cmd == SystemCommand.Request.CMD_RESET_DEMO_ESTOP:
            res = gw.reset_demo_estop(owner=owner)
        elif cmd == SystemCommand.Request.CMD_SET_ROBOT_MODE:
            res = gw.set_robot_mode(owner=owner, mode=req.mode_str or 'auto', moving=bool(req.moving))
        elif cmd == SystemCommand.Request.CMD_SET_SPEED:
            res = gw.set_speed(owner=owner, percent=int(req.int_arg))
        elif cmd == SystemCommand.Request.CMD_RELEASE_FORCE:
            released = gw.release_force_if_active()
            res = CommandResult(True, 'force released' if released else 'noop', {'released': released})
        else:
            resp.ok = False
            resp.http_equiv_code = 400
            resp.message = f'지원하지 않는 SystemCommand: {cmd}'
            resp.payload_json = '{}'
            return resp

        self.publish_status_now()
        resp.ok = bool(res.ok)
        resp.http_equiv_code = _http_code_from_result(res)
        resp.message = str(res.message)
        resp.payload_json = json.dumps(res.data, ensure_ascii=False)
        return resp

    # ---- 내부 동기화 상태 보고: /cell/arbiter/sync_status --------------------
    def _handle_sync_status(self, req: SyncStatus.Request, resp: SyncStatus.Response) -> SyncStatus.Response:
        if not self._active or self.gateway is None:
            resp.ok = False
            resp.message = 'Arbiter node is not active'
            return resp

        ib = None
        raw_ib = str(req.interrupted_block_json or '').strip()
        if raw_ib and raw_ib.lower() != 'null':
            try:
                ib = json.loads(raw_ib)
            except ValueError as e:
                resp.ok = False
                resp.message = f'잘못된 interrupted_block_json: {e}'
                return resp

        self.gateway.packml.update_sync_status(
            db_synced=bool(req.db_synced),
            scene_synced=bool(req.scene_synced),
            interrupted_block=ib,
        )
        self.publish_status_now()
        resp.ok = True
        resp.message = 'OK'
        return resp

    # ---- 힘·순응제어: /cell/arbiter/set_force_control ------------------------
    def _handle_force_control(
        self, req: SetForceControl.Request, resp: SetForceControl.Response
    ) -> SetForceControl.Response:
        if not self._active or self.gateway is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'Arbiter node is not active'
            return resp

        gw = self.gateway
        if req.lease_token:
            ok_l, _rec, reason_l = gw.leases.validate(req.lease_token, touch=True)
            if not ok_l:
                resp.ok = False
                resp.http_equiv_code = 423
                resp.message = reason_l
                return resp

        enable = bool(req.enable)
        f_dir = [int(x) for x in req.f_dir]
        f_target = [float(x) for x in req.f_target]
        stiffness = [float(x) for x in req.stiffness]

        use_ft = f_target if (enable and any(f_dir)) else None
        use_fd = f_dir if (enable and any(f_dir)) else None
        use_stx = stiffness if (enable and any(v != 0.0 for v in stiffness)) else None
        ucid = int(req.user_coord_id) if req.user_coord_id > 0 else None

        res = gw.force_control(
            owner=req.owner_id or 'fsm',
            enable=enable,
            f_target=use_ft,
            f_dir=use_fd,
            stiffness=use_stx,
            coord_ref=req.coord_ref or 'base',
            user_coord_id=ucid,
            mod=int(req.mod),
            caller=req.caller or 'auto',
        )
        self.publish_status_now()
        resp.ok = bool(res.ok)
        resp.http_equiv_code = _http_code_from_result(res)
        resp.message = str(res.message)
        return resp

    # ---- 그리퍼 제어: /cell/arbiter/set_gripper ------------------------------
    def _handle_gripper(self, req: SetGripper.Request, resp: SetGripper.Response) -> SetGripper.Response:
        g_rad, g_fresh = self._get_gripper_snapshot()
        resp.finger_rad = float(g_rad)
        resp.gripper_fresh = bool(g_fresh)

        if not self._active or self.gateway is None:
            resp.ok = False
            resp.http_equiv_code = 503
            resp.message = 'Arbiter node is not active'
            return resp

        gw = self.gateway
        if req.lease_token:
            ok_l, _rec, reason_l = gw.leases.validate(req.lease_token, touch=True)
            if not ok_l:
                resp.ok = False
                resp.http_equiv_code = 423
                resp.message = reason_l
                return resp

        act_code = int(req.action)
        if act_code == SetGripper.Request.ACTION_OPEN:
            action = 'open'
        elif act_code == SetGripper.Request.ACTION_CLOSE:
            action = 'close'
        elif act_code == SetGripper.Request.ACTION_WIDTH:
            action = 'open' if float(req.width_mm) > 30.0 else 'close'
        else:
            resp.ok = False
            resp.http_equiv_code = 400
            resp.message = f'지원하지 않는 그리퍼 액션: {act_code}'
            return resp

        res = gw.gripper(
            owner=req.owner_id or 'hmi',
            action=action,
            caller=req.caller or 'manual',
        )
        self.publish_status_now()
        g_rad, g_fresh = self._get_gripper_snapshot()
        resp.ok = bool(res.ok)
        resp.http_equiv_code = _http_code_from_result(res)
        resp.finger_rad = float(g_rad)
        resp.gripper_fresh = bool(g_fresh)
        resp.message = str(res.message)
        return resp

    # ---- 연속 조그 구독: /cell/arbiter/jog_cmd (BEST_EFFORT + VOLATILE) -------
    def _handle_jog_cmd(self, msg: JogCommand) -> None:
        if not self._active or self.gateway is None:
            return
        gw = self.gateway
        if msg.lease_token and msg.deadman_pressed:
            ok_l, _rec, _reason = gw.leases.validate(msg.lease_token, touch=True)
            if not ok_l:
                return
        gw.jog_hold(
            owner=msg.owner_id or 'hmi',
            axis=int(msg.axis),
            ref=int(msg.coord_ref),
            speed_pct=float(msg.speed_pct),
            deadman_pressed=bool(msg.deadman_pressed),
            seq=int(msg.seq),
            session_key=msg.session_key or msg.owner_id or 'hmi',
        )

    # ---- 모션 액션 서버: /cell/arbiter/execute_motion -------------------------
    def _motion_goal_callback(self, goal_request: ExecuteMotion.Goal) -> GoalResponse:
        if not self._active or self.gateway is None:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _motion_cancel_callback(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _dispatch_motion_goal(self, req: ExecuteMotion.Goal) -> CommandResult:
        gw = self.gateway
        mtype = int(req.motion_type)
        owner = req.owner_id or 'fsm'
        caller = req.caller or 'auto'

        if mtype == ExecuteMotion.Goal.TYPE_MOVE_LINE:
            ucid = int(req.user_coord_id) if req.user_coord_id > 0 else None
            return gw.move_line(
                owner=owner,
                pos=[float(v) for v in req.target_pose],
                vel=float(req.vel) if req.vel > 0.0 else 60.0,
                acc=float(req.acc) if req.acc > 0.0 else 80.0,
                coord_ref=req.coord_ref or 'base',
                mode=req.mode or 'abs',
                user_coord_id=ucid,
                caller=caller,
            )

        if mtype == ExecuteMotion.Goal.TYPE_MOVE_JOINT:
            return gw.move_joint(
                owner=owner,
                pos_deg=[float(v) for v in req.target_pose],
                vel=float(req.vel) if req.vel > 0.0 else 30.0,
                acc=float(req.acc) if req.acc > 0.0 else 40.0,
                mode=req.mode or 'abs',
                caller=caller,
            )

        if mtype == ExecuteMotion.Goal.TYPE_MOVE_JOINT_PATH:
            flat = [float(v) for v in req.waypoints_flat]
            if len(flat) == 0 or len(flat) % 6 != 0:
                return CommandResult(False, f'waypoints_flat 길이는 6의 배수여야 합니다 ({len(flat)})')
            wps = [flat[i:i + 6] for i in range(0, len(flat), 6)]
            return gw.move_joint_path(
                owner=owner,
                waypoints_deg=wps,
                vel=float(req.vel) if req.vel > 0.0 else 30.0,
                acc=float(req.acc) if req.acc > 0.0 else 40.0,
                caller=caller,
                check_start=bool(req.check_start),
            )

        if mtype == ExecuteMotion.Goal.TYPE_MOVE_HOME:
            return gw.move_home(
                owner=owner,
                current_z=float(req.current_z) if req.has_current_z else None,
                safe_z=float(req.safe_z) if req.safe_z > 0.0 else 120.0,
                vel_j=float(req.vel) if req.vel > 0.0 else 25.0,
            )

        if mtype == ExecuteMotion.Goal.TYPE_RETRACT_Z:
            dz = float(req.target_pose[2]) if req.target_pose[2] != 0.0 else float(req.target_pose[0])
            return gw.retract_z(
                owner=owner,
                dz=dz,
                vel=float(req.vel) if req.vel > 0.0 else 30.0,
            )

        if mtype == ExecuteMotion.Goal.TYPE_STEP_JOG:
            tp = [float(v) for v in req.target_pose]
            return gw.step_jog(
                owner=owner,
                dx=tp[0],
                dy=tp[1],
                dz=tp[2],
                drx=tp[3],
                dry=tp[4],
                drz=tp[5],
                vel=float(req.vel) if req.vel > 0.0 else 30.0,
                coord_ref=req.coord_ref or 'base',
            )

        if mtype == ExecuteMotion.Goal.TYPE_FORCE_DOWN:
            stx = [float(v) for v in req.stiffness]
            return gw.force_down(
                owner=owner,
                push_n=float(req.force_push_n) if req.force_push_n > 0.0 else 15.0,
                threshold_n=float(req.force_threshold_n) if req.force_threshold_n > 0.0 else 10.0,
                hold_sec=float(req.hold_sec) if req.hold_sec > 0.0 else 0.0,
                timeout_sec=float(req.timeout_sec) if req.timeout_sec > 0.0 else 10.0,
                min_travel_mm=float(req.min_travel_mm) if req.min_travel_mm > 0.0 else 0.0,
                stiffness=stx if any(v > 0.0 for v in stx) else None,
                caller=caller,
            )

        if mtype == ExecuteMotion.Goal.TYPE_WIGGLE_PLACE:
            amp = [float(v) for v in req.periodic_amp]
            per = [float(v) for v in req.periodic_period]
            stx = [float(v) for v in req.stiffness]
            return gw.wiggle_place(
                owner=owner,
                target_z_max_mm=float(req.target_z_max_mm),
                push_n=float(req.force_push_n) if req.force_push_n > 0.0 else 20.0,
                amp=amp if any(abs(v) > 1e-9 for v in amp) else None,
                period=per if all(v > 0.0 for v in per) else None,
                timeout_sec=float(req.timeout_sec) if req.timeout_sec > 0.0 else 5.0,
                periodic_ref=req.periodic_ref or 'tool',
                stiffness=stx if any(v > 0.0 for v in stx) else None,
                caller=caller,
            )

        if mtype == ExecuteMotion.Goal.TYPE_SLIDE_TO:
            stx = [float(v) for v in req.stiffness]
            return gw.slide_to(
                owner=owner,
                target_pose_base=[float(v) for v in req.target_pose],
                vel=float(req.vel) if req.vel > 0.0 else 5.0,
                force_limit_n=float(req.force_threshold_n) if req.force_threshold_n > 0.0 else 5.0,
                push_n=float(req.force_push_n) if req.force_push_n > 0.0 else 5.0,
                timeout_sec=float(req.timeout_sec) if req.timeout_sec > 0.0 else 8.0,
                stiffness=stx if any(v > 0.0 for v in stx) else None,
                caller=caller,
            )

        return CommandResult(False, f'지원하지 않는 motion_type: {mtype}')

    def _cancel_backend_without_latch(self) -> None:
        gw = self.gateway
        if gw is None:
            return
        with gw._state_lock:
            gw._abort_epoch += 1
        try:
            gw.backend.estop()
        except Exception:
            pass

    def _execute_motion(self, goal_handle) -> ExecuteMotion.Result:
        res_msg = ExecuteMotion.Result()
        gw = self.gateway
        if not self._active or gw is None:
            goal_handle.abort()
            res_msg.ok = False
            res_msg.http_equiv_code = 503
            res_msg.error_code = 'NOT_ACTIVE'
            res_msg.message = 'Arbiter node is not active'
            res_msg.final_pose = self._current_pose_vec6()
            return res_msg

        req = goal_handle.request
        if req.lease_token:
            ok_l, _rec, reason_l = gw.leases.validate(req.lease_token, touch=True)
            if not ok_l:
                goal_handle.abort()
                res_msg.ok = False
                res_msg.http_equiv_code = 423
                res_msg.error_code = 'LOCKED_423'
                res_msg.message = reason_l
                res_msg.final_pose = self._current_pose_vec6()
                return res_msg

        start_epoch = gw.abort_epoch
        t0 = time.monotonic()
        done_evt = threading.Event()
        lifecycle_cancel_evt = threading.Event()
        self._active_motion_cancel_evt = lifecycle_cancel_evt
        box: dict[str, Optional[CommandResult]] = {'res': None}

        def _worker():
            try:
                box['res'] = self._dispatch_motion_goal(req)
            except Exception as exc:
                box['res'] = CommandResult(False, f'모션 실행 예외: {exc}')
            finally:
                done_evt.set()

        worker = threading.Thread(target=_worker, name='arbiter_motion_worker', daemon=True)
        worker.start()

        canceled_by_client = False
        aborted_by_safety = False

        try:
            while not done_evt.is_set():
                elapsed = time.monotonic() - t0

                if goal_handle.is_cancel_requested:
                    canceled_by_client = True
                    self._cancel_backend_without_latch()
                    worker.join(timeout=2.0)
                    break

                if gw.abort_epoch != start_epoch or gw.estop_latched or lifecycle_cancel_evt.is_set() or not self._active:
                    aborted_by_safety = True
                    worker.join(timeout=2.0)
                    break

                fb = ExecuteMotion.Feedback()
                fb.elapsed_sec = float(elapsed)
                fb.current_pose = self._current_pose_vec6()
                fb.progress_ratio = min(0.95, float(elapsed) / 5.0)
                try:
                    goal_handle.publish_feedback(fb)
                except Exception:
                    pass

                done_evt.wait(0.05)

            if not canceled_by_client and not aborted_by_safety:
                if goal_handle.is_cancel_requested:
                    canceled_by_client = True
                elif gw.abort_epoch != start_epoch or gw.estop_latched or not self._active:
                    aborted_by_safety = True
        finally:
            if self._active_motion_cancel_evt is lifecycle_cancel_evt:
                self._active_motion_cancel_evt = None

        final_pose = self._current_pose_vec6()
        self.publish_status_now()

        if canceled_by_client:
            goal_handle.canceled()
            res_msg.ok = False
            res_msg.http_equiv_code = 499
            res_msg.error_code = 'CANCELED'
            res_msg.message = 'Motion canceled by client'
            res_msg.final_pose = final_pose
            return res_msg

        if aborted_by_safety:
            goal_handle.abort()
            res_msg.ok = False
            res_msg.http_equiv_code = 423
            res_msg.error_code = 'ABORTED'
            res_msg.message = str(gw.estop_reason or 'Motion aborted by E-STOP/safety')
            res_msg.final_pose = final_pose
            return res_msg

        cmd_res = box['res'] or CommandResult(False, 'Motion returned no result')
        if cmd_res.ok:
            goal_handle.succeed()
            res_msg.ok = True
            res_msg.http_equiv_code = 200
            res_msg.error_code = ''
            res_msg.message = str(cmd_res.message)
            pose_out = cmd_res.data.get('final_pose') or cmd_res.data.get('pose') or cmd_res.data.get('joints') or final_pose
            res_msg.final_pose = [float(v) for v in pose_out] if len(pose_out) == 6 else final_pose
            res_msg.condition_met = bool(cmd_res.data.get('condition_met', True))
            res_msg.contact_z_mm = float(cmd_res.data.get('contact_z_mm', res_msg.final_pose[2]))
            res_msg.travel_mm = float(cmd_res.data.get('travel_mm', 0.0))
            return res_msg

        http_code = _http_code_from_result(cmd_res)
        err_code = str(cmd_res.data.get('error_code') or ('LOCKED_423' if http_code == 423 else ('CONFLICT_409' if http_code == 409 else 'MOTION_FAILED')))
        goal_handle.abort()
        res_msg.ok = False
        res_msg.http_equiv_code = http_code
        res_msg.error_code = err_code
        res_msg.message = str(cmd_res.message)
        pose_out = cmd_res.data.get('final_pose') or final_pose
        res_msg.final_pose = [float(v) for v in pose_out] if len(pose_out) == 6 else final_pose
        res_msg.condition_met = bool(cmd_res.data.get('condition_met', False))
        res_msg.contact_z_mm = float(cmd_res.data.get('contact_z_mm', res_msg.final_pose[2]))
        res_msg.travel_mm = float(cmd_res.data.get('travel_mm', 0.0))
        return res_msg


def main(argv=None):
    ap = argparse.ArgumentParser(description='m0609_arbiter_node ROS 2 Native Lifecycle Arbiter')
    ap.add_argument('--mock', action='store_true', help='FaultInjectableMockBackend로 실행')
    ap.add_argument('--physics-mock', action='store_true', help='--mock과 함께: PhysicsMockBackend(상황인지 물리 힘 주입)로 실행')
    ap.add_argument('--ns', default='dsr01', help='로봇 네임스페이스 (기본 dsr01)')
    ap.add_argument('--controller', default='dsr_controller2', help='컨트롤러 이름 (기본 dsr_controller2)')
    ap.add_argument('--debug', action='store_true', help='디버그 모드: /<ns>/error JSONL 로그 기록')
    ap.add_argument('--error-log-path', default=DEFAULT_ERROR_LOG_PATH, help='에러 로그 저장 경로')
    ap.add_argument(
        '--auto-activate',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='시작 시 configure -> activate 자동 전이 (기본 True, --no-auto-activate로 비활성)',
    )
    args, ros_args = ap.parse_known_args(argv)

    ctx = rclpy.context.Context()
    rclpy.init(args=ros_args, context=ctx)
    node = ArbiterLifecycleNode(
        'm0609_arbiter_node',
        mock=args.mock,
        physics_mock=args.physics_mock,
        ns=args.ns,
        controller=args.controller,
        debug=args.debug,
        error_log_path=args.error_log_path,
        context=ctx,
    )
    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    executor.add_node(node)

    if args.auto_activate:
        node.trigger_configure()
        node.trigger_activate()

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    spin_th = threading.Thread(target=executor.spin, name='arbiter_node_spin', daemon=True)
    spin_th.start()

    mode_tag = 'Mock' if args.mock else f'ROS2 (/{args.ns.strip("/")}/{args.controller})'
    print(f'm0609_arbiter_node 실행 중 [{mode_tag}] auto_activate={args.auto_activate} (끄기: Ctrl+C)', flush=True)
    try:
        while not stop.is_set() and rclpy.ok(context=ctx):
            stop.wait(0.2)
    finally:
        try:
            node.trigger_shutdown()
        except Exception:
            pass
        try:
            executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok(context=ctx):
            rclpy.shutdown(context=ctx)
        spin_th.join(timeout=2.0)


if __name__ == '__main__':
    main()
