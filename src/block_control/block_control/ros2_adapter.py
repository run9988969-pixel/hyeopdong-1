"""ROS 2 Native GatewayAdapter drop-in replacement for GatewaySkills & BlockFSM.

- Subclasses GatewayAdapter so GatewaySkills works with zero modifications.
- Subscribes to /cell/arbiter/status (RELIABLE + TRANSIENT_LOCAL) and maintains a
  thread-safe cached status dict compatible with BlockFSM & GatewaySkills.
- Fires on_status_callback on every status update and on_abort_callback immediately
  when packml_state == 'ABORTED' or estop_latched is True.
- Manages AUTO lease lifecycle (OP_ACQUIRE, background heartbeat OP_RENEW at ttl_sec / 3,
  OP_RELEASE) via /cell/arbiter/lease.
- Calls /cell/arbiter/transition, /cell/arbiter/sync_status, /cell/arbiter/set_force_control,
  /cell/arbiter/set_gripper, and /cell/arbiter/execute_motion (ActionClient with cancel).
- CRITICAL: All synchronous waits use threading.Event (NEVER rclpy.spin_until_future_complete).
"""
from __future__ import annotations

import json
import threading
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.callback_groups import CallbackGroup, MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from hyeopdong_interfaces.action import ExecuteMotion
from hyeopdong_interfaces.msg import ArbiterStatus
from hyeopdong_interfaces.srv import (
    ManageLease,
    SetForceControl,
    SetGripper,
    SyncStatus,
    Transition,
)
from robot_gateway.backend import CommandResult

from .gateway_skills import GatewayAdapter


class Ros2GatewayAdapter(GatewayAdapter):
    """Drop-in ROS 2 native GatewayAdapter communicating with m0609_arbiter_node."""

    def __init__(
        self,
        node: Node,
        *,
        owner: str = 'block_fsm',
        caller: str = 'auto',
        lease_ttl_sec: float = 15.0,
        service_timeout_sec: float = 5.0,
        motion_timeout_sec: float = 120.0,
        on_status_callback: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_abort_callback: Optional[Callable[[Dict[str, Any]], None]] = None,
        callback_group: Optional[CallbackGroup] = None,
    ):
        super().__init__(gateway=self, owner=owner, caller=caller)
        self._node = node
        self._cb_group = callback_group if callback_group is not None else ReentrantCallbackGroup()
        self._lease_ttl_sec = max(1.0, float(lease_ttl_sec))
        self._service_timeout_sec = max(0.5, float(service_timeout_sec))
        self._motion_timeout_sec = max(1.0, float(motion_timeout_sec))
        self._on_status_callback = on_status_callback
        self._on_abort_callback = on_abort_callback

        self._status_lock = threading.RLock()
        self._status_cache: Dict[str, Any] = {}
        self._status_received_ev = threading.Event()

        self._lease_lock = threading.RLock()
        self._lease_token: str = ''
        self._lease_owner: str = self.owner
        self._hb_stop_ev = threading.Event()
        self._hb_thread: Optional[threading.Thread] = None

        self._motion_lock = threading.RLock()
        self._active_goal_handle: Any = None
        self._motion_in_flight: bool = False
        self._cancel_requested: bool = False
        self._goal_handle_ready_ev = threading.Event()

        # /cell/arbiter/status 구독은 전용 MutuallyExclusiveCallbackGroup으로 분리해
        # 10 Hz 상태 푸시가 MultiThreadedExecutor 스레드 풀을 점유(고갈)하지 않도록 차단한다.
        self._status_cb_group = MutuallyExclusiveCallbackGroup()
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_sub = self._node.create_subscription(
            ArbiterStatus,
            '/cell/arbiter/status',
            self._on_arbiter_status,
            status_qos,
            callback_group=self._status_cb_group,
        )

        self._lease_cli = self._node.create_client(
            ManageLease, '/cell/arbiter/lease', callback_group=self._cb_group
        )
        self._transition_cli = self._node.create_client(
            Transition, '/cell/arbiter/transition', callback_group=self._cb_group
        )
        self._sync_cli = self._node.create_client(
            SyncStatus, '/cell/arbiter/sync_status', callback_group=self._cb_group
        )
        self._force_cli = self._node.create_client(
            SetForceControl, '/cell/arbiter/set_force_control', callback_group=self._cb_group
        )
        self._gripper_cli = self._node.create_client(
            SetGripper, '/cell/arbiter/set_gripper', callback_group=self._cb_group
        )
        self._motion_cli = ActionClient(
            self._node,
            ExecuteMotion,
            '/cell/arbiter/execute_motion',
            callback_group=self._cb_group,
        )

    # ---- Status subscription ------------------------------------------------
    def _on_arbiter_status(self, msg: ArbiterStatus) -> None:
        q_list = [float(v) for v in msg.joint_deg]
        posx_list = [float(v) for v in msg.tcp_pose_mm_deg]
        non_zero_pose = len(posx_list) >= 6 and any(abs(v) > 1e-6 for v in posx_list[:6])
        posx_valid = bool(getattr(msg, 'tcp_pose_valid', False)) and non_zero_pose
        force_list = [float(v) for v in msg.force_xyz_n]
        ext_torque_list = [float(v) for v in msg.ext_torque_nm]

        dsr_code = int(msg.dsr_state)
        st: Dict[str, Any] = {
            'packml_state': str(msg.packml_state),
            'dsr_state': dsr_code,
            'system': str(msg.system_mode),
            'system_mode': str(msg.system_mode),
            'driver_unresponsive': bool(msg.driver_unresponsive),
            'driver_connected': (dsr_code >= 0) and (not bool(msg.driver_unresponsive)),
            'estop_latched': bool(msg.estop_latched),
            'estop_reason': str(msg.estop_reason),
            'busy': bool(msg.busy),
            'op_mode': str(msg.op_mode),
            'auto_owner': str(msg.auto_owner),
            'safe_home_ok': bool(msg.safe_home_ok),
            'db_synced': bool(msg.db_synced),
            'scene_synced': bool(msg.scene_synced),
            'interrupted_block_json': str(msg.interrupted_block_json),
            'abort_epoch': int(msg.abort_epoch),
            'force_active': bool(msg.force_active),
            'comp_active': bool(msg.comp_active),
            'speed_pct': int(msg.speed_pct),
            'lease_locked': bool(msg.lease_locked),
            'lease_owner': str(msg.lease_owner),
            'lease_role': str(msg.lease_role),
            'lease_auth_role': str(msg.lease_auth_role),
            'lease_seq': int(msg.lease_seq),
            'lease_dev_enabled': bool(msg.lease_dev_enabled),
            'lease_ttl_remaining': float(msg.lease_ttl_remaining),
            'q': q_list,
            'posx': list(posx_list[:6]) if posx_valid else None,
            'posx_fresh': posx_valid,
            'gripper_rad': float(msg.gripper_rad),
            'gripper_fresh': bool(msg.gripper_fresh),
            'force': force_list,
            'force_mag': float(msg.force_mag_n),
            'ext_torque': ext_torque_list,
        }

        with self._status_lock:
            self._status_cache = st
            if posx_valid:
                self._last_pose_base = list(posx_list[:6])
            self._status_received_ev.set()

        if self._on_status_callback is not None:
            try:
                self._on_status_callback(dict(st))
            except Exception as exc:
                self._node.get_logger().error(f'on_status_callback error: {exc}')

        if self._on_abort_callback is not None and (
            msg.packml_state == 'ABORTED' or bool(msg.estop_latched)
        ):
            try:
                self._on_abort_callback(dict(st))
            except Exception as exc:
                self._node.get_logger().error(f'on_abort_callback error: {exc}')

    def wait_for_status(self, timeout_sec: float = 5.0) -> bool:
        return self._status_received_ev.wait(timeout=timeout_sec)

    def status(self) -> Dict[str, Any]:
        with self._status_lock:
            return dict(self._status_cache)

    def get_state(self) -> Dict[str, Any]:
        return self.status()

    # ---- Threading.Event service call helper --------------------------------
    def _call_service(
        self,
        client: Any,
        request: Any,
        timeout_sec: Optional[float] = None,
    ) -> Tuple[Any, str]:
        timeout = self._service_timeout_sec if timeout_sec is None else float(timeout_sec)
        wait_srv = min(timeout, 2.0)
        if not client.wait_for_service(timeout_sec=wait_srv):
            return None, f'service {client.srv_name} unavailable'

        done_ev = threading.Event()
        holder: Dict[str, Any] = {'res': None, 'err': None}
        fut = client.call_async(request)

        def _on_done(f: Any) -> None:
            try:
                holder['res'] = f.result()
            except Exception as exc:
                holder['err'] = exc
            finally:
                done_ev.set()

        fut.add_done_callback(_on_done)
        if not done_ev.wait(timeout=timeout):
            fut.cancel()
            return None, f'service {client.srv_name} timed out after {timeout:.1f}s'
        if holder['err'] is not None:
            return None, f'service {client.srv_name} error: {holder["err"]}'
        return holder['res'], ''

    # ---- Lease management & heartbeat ---------------------------------------
    @property
    def lease_token(self) -> str:
        with self._lease_lock:
            return self._lease_token

    def _start_heartbeat_locked(self, owner: str, token: str, ttl_sec: float) -> None:
        self._stop_heartbeat_locked()
        interval = max(0.1, float(ttl_sec) / 3.0)
        stop_ev = threading.Event()
        self._hb_stop_ev = stop_ev

        def _loop() -> None:
            while not stop_ev.wait(timeout=interval):
                with self._lease_lock:
                    cur_token = self._lease_token
                    cur_owner = self._lease_owner
                if not cur_token or cur_token != token:
                    break
                req = ManageLease.Request()
                req.op = ManageLease.Request.OP_RENEW
                req.owner_id = cur_owner
                req.role = 'AUTO'
                # v3 결함수정(결함 8): auth_role 규약은 'operator'|'admin'|'system'(lease.py:25).
                # ros2_proxy.py acquire_auto_lease와 일치시켜 'system'으로 통일(기존 'AUTO'는 비규약).
                req.auth_role = 'system'
                req.token = cur_token
                req.ttl_sec = float(ttl_sec)
                req.touch = True
                resp, err = self._call_service(self._lease_cli, req, timeout_sec=min(interval, 2.0))
                if err or resp is None or not resp.ok:
                    self._node.get_logger().warning(
                        f'AUTO lease renew failed: {err or getattr(resp, "message", "")}'
                    )

        th = threading.Thread(target=_loop, name=f'ros2_lease_hb_{owner}', daemon=True)
        self._hb_thread = th
        th.start()

    def _stop_heartbeat_locked(self) -> None:
        self._hb_stop_ev.set()
        th = self._hb_thread
        self._hb_thread = None
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.0)

    def acquire_auto_lease(
        self,
        owner: Optional[str] = None,
        ttl_sec: Optional[float] = None,
    ) -> CommandResult:
        who = owner or self.owner
        ttl = float(ttl_sec) if ttl_sec is not None else self._lease_ttl_sec

        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_ACQUIRE
        req.owner_id = who
        req.role = 'AUTO'
        # v3 결함수정(결함 8): auth_role 규약 통일 — 'system'(ros2_proxy.py와 일치).
        req.auth_role = 'system'
        req.ttl_sec = ttl
        req.touch = True

        resp, err = self._call_service(self._lease_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'acquire_auto_lease failed')

        if resp.ok:
            actual_ttl = float(resp.ttl_sec) if resp.ttl_sec > 0.0 else ttl
            with self._lease_lock:
                self._lease_token = str(resp.token)
                self._lease_owner = who
                self._lease_ttl_sec = actual_ttl
                self._start_heartbeat_locked(who, self._lease_token, actual_ttl)

        return CommandResult(
            ok=bool(resp.ok),
            message=str(resp.message),
            data={
                'token': str(resp.token),
                'owner_id': str(resp.owner_id),
                'role': str(resp.role),
                'seq': int(resp.seq),
                'ttl_sec': float(resp.ttl_sec),
                'http_equiv_code': int(resp.http_equiv_code),
            },
        )

    def release_auto_lease(self, owner: Optional[str] = None) -> CommandResult:
        with self._lease_lock:
            who = owner or self._lease_owner or self.owner
            token = self._lease_token
            self._stop_heartbeat_locked()
            self._lease_token = ''

        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_RELEASE
        req.owner_id = who
        req.role = 'AUTO'
        req.token = token

        resp, err = self._call_service(self._lease_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'release_auto_lease failed')
        return CommandResult(
            ok=bool(resp.ok),
            message=str(resp.message),
            data={'http_equiv_code': int(resp.http_equiv_code)},
        )

    def check_auto_ok(self, owner: Optional[str] = None) -> Tuple[bool, str]:
        st = self.status()
        if st.get('estop_latched') or st.get('packml_state') == 'ABORTED':
            return False, '비상정지(ABORTED) 상태입니다'
        if st.get('packml_state') == 'HELD':
            return False, '일시정지(HELD) 상태입니다'
        return True, 'OK'

    # ---- Arbiter services ---------------------------------------------------
    def transition(
        self,
        command: str,
        reason: Optional[str] = None,
        owner: Optional[str] = None,
        moving: bool = False,
    ) -> CommandResult:
        req = Transition.Request()
        req.owner_id = owner or self.owner
        req.lease_token = self.lease_token
        req.command = str(command)
        req.reason = str(reason or '')
        req.moving = bool(moving)

        resp, err = self._call_service(self._transition_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'transition failed')
        return CommandResult(
            ok=bool(resp.ok),
            message=str(resp.message),
            data={
                'packml_state': str(resp.packml_state),
                'http_equiv_code': int(resp.http_equiv_code),
                'data_json': str(resp.data_json),
            },
        )

    def report_sync_status(
        self,
        db_synced: bool,
        scene_synced: bool,
        interrupted_block: Optional[Any] = None,
    ) -> CommandResult:
        req = SyncStatus.Request()
        req.db_synced = bool(db_synced)
        req.scene_synced = bool(scene_synced)
        if interrupted_block is None:
            req.interrupted_block_json = ''
        elif isinstance(interrupted_block, str):
            req.interrupted_block_json = interrupted_block
        else:
            req.interrupted_block_json = json.dumps(interrupted_block, ensure_ascii=False)

        resp, err = self._call_service(self._sync_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'sync_status failed')
        return CommandResult(ok=bool(resp.ok), message=str(resp.message))

    def force_control(
        self,
        enable: bool = True,
        f_target: Optional[Sequence[float]] = None,
        f_dir: Optional[Sequence[int]] = None,
        stiffness: Optional[Sequence[float]] = None,
        coord_ref: str = 'base',
        user_coord_id: Optional[int] = None,
        mod: int = 0,
    ) -> CommandResult:
        req = SetForceControl.Request()
        req.enable = bool(enable)
        req.lease_token = self.lease_token
        req.owner_id = self.owner
        req.caller = self.caller
        req.f_target = [float(v) for v in (f_target if f_target is not None else [0.0] * 6)[:6]]
        req.f_dir = [int(v) for v in (f_dir if f_dir is not None else [0] * 6)[:6]]
        req.stiffness = [float(v) for v in (stiffness if stiffness is not None else [0.0] * 6)[:6]]
        req.coord_ref = str(coord_ref)
        req.user_coord_id = int(user_coord_id) if user_coord_id is not None else 0
        req.mod = int(mod)

        resp, err = self._call_service(self._force_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'set_force_control failed')
        return CommandResult(
            ok=bool(resp.ok),
            message=str(resp.message),
            data={'http_equiv_code': int(resp.http_equiv_code)},
        )

    def gripper(
        self,
        action: str = 'open',
        width_mm: float = 0.0,
        force_n: float = 0.0,
    ) -> CommandResult:
        act_str = str(action).strip().lower()
        if act_str == 'open':
            act_code = SetGripper.Request.ACTION_OPEN
        elif act_str == 'close':
            act_code = SetGripper.Request.ACTION_CLOSE
        elif act_str == 'width':
            act_code = SetGripper.Request.ACTION_WIDTH
        else:
            return CommandResult(False, f'unknown gripper action: {action!r}')

        req = SetGripper.Request()
        req.action = act_code
        req.lease_token = self.lease_token
        req.owner_id = self.owner
        req.caller = self.caller
        req.width_mm = float(width_mm)
        req.force_n = float(force_n)

        resp, err = self._call_service(self._gripper_cli, req)
        if err or resp is None:
            return CommandResult(False, err or 'set_gripper failed')
        return CommandResult(
            ok=bool(resp.ok),
            message=str(resp.message),
            data={
                'finger_rad': float(resp.finger_rad),
                'gripper_fresh': bool(resp.gripper_fresh),
                'http_equiv_code': int(resp.http_equiv_code),
            },
        )

    # ---- Motion ActionClient & cancel ---------------------------------------
    def _execute_motion(
        self,
        goal: ExecuteMotion.Goal,
        timeout_sec: Optional[float] = None,
    ) -> CommandResult:
        timeout = self._motion_timeout_sec if timeout_sec is None else float(timeout_sec)
        if not self._motion_cli.wait_for_server(timeout_sec=min(self._service_timeout_sec, 2.0)):
            return CommandResult(False, 'ExecuteMotion action server unavailable')

        with self._motion_lock:
            self._motion_in_flight = True
            self._cancel_requested = False
            self._goal_handle_ready_ev.clear()

        try:
            goal_ev = threading.Event()
            goal_holder: Dict[str, Any] = {'handle': None, 'err': None}
            send_fut = self._motion_cli.send_goal_async(goal)

            def _on_goal_response(f: Any) -> None:
                try:
                    goal_holder['handle'] = f.result()
                except Exception as exc:
                    goal_holder['err'] = exc
                finally:
                    goal_ev.set()

            send_fut.add_done_callback(_on_goal_response)
            if not goal_ev.wait(timeout=self._service_timeout_sec):
                send_fut.cancel()
                return CommandResult(False, 'ExecuteMotion send_goal timed out')
            if goal_holder['err'] is not None:
                return CommandResult(False, f'ExecuteMotion send_goal error: {goal_holder["err"]}')

            goal_handle = goal_holder['handle']
            if goal_handle is None or not goal_handle.accepted:
                return CommandResult(False, 'ExecuteMotion goal rejected')

            with self._motion_lock:
                self._active_goal_handle = goal_handle
                self._goal_handle_ready_ev.set()
                pre_cancel = self._cancel_requested

            if pre_cancel:
                goal_handle.cancel_goal_async()

            res_ev = threading.Event()
            res_holder: Dict[str, Any] = {'wrapped': None, 'err': None}
            res_fut = goal_handle.get_result_async()

            def _on_result(f: Any) -> None:
                try:
                    res_holder['wrapped'] = f.result()
                except Exception as exc:
                    res_holder['err'] = exc
                finally:
                    res_ev.set()

            res_fut.add_done_callback(_on_result)
            if not res_ev.wait(timeout=timeout):
                self.cancel_active_motion(timeout_sec=1.0)
                return CommandResult(False, f'ExecuteMotion timed out after {timeout:.1f}s')
            if res_holder['err'] is not None:
                return CommandResult(False, f'ExecuteMotion result error: {res_holder["err"]}')

            wrapped = res_holder['wrapped']
            if wrapped is None:
                return CommandResult(False, 'ExecuteMotion empty result')

            result = wrapped.result
            status = wrapped.status
            final_pose = [float(v) for v in result.final_pose]
            data = {
                'http_equiv_code': int(result.http_equiv_code),
                'error_code': str(result.error_code),
                'final_pose': final_pose,
                'pose': final_pose,
                'condition_met': bool(result.condition_met),
                'contact_z_mm': float(result.contact_z_mm),
                'travel_mm': float(result.travel_mm),
                'action_status': int(status),
            }
            if status == GoalStatus.STATUS_CANCELED:
                return CommandResult(False, str(result.message) or 'Motion cancelled', data=data)
            if not result.ok or status != GoalStatus.STATUS_SUCCEEDED:
                return CommandResult(False, str(result.message) or 'Motion failed', data=data)
            if len(final_pose) >= 6 and any(abs(v) > 1e-6 for v in final_pose[:6]):
                with self._status_lock:
                    self._last_pose_base = list(final_pose[:6])
            return CommandResult(True, str(result.message) or 'OK', data=data)
        finally:
            with self._motion_lock:
                self._active_goal_handle = None
                self._motion_in_flight = False
                self._cancel_requested = False
                self._goal_handle_ready_ev.set()

    def cancel_active_motion(self, timeout_sec: float = 2.0) -> bool:
        with self._motion_lock:
            goal_handle = self._active_goal_handle
            in_flight = self._motion_in_flight
            if goal_handle is None and in_flight:
                self._cancel_requested = True

        if goal_handle is None and in_flight:
            self._goal_handle_ready_ev.wait(timeout=min(timeout_sec, 1.0))
            with self._motion_lock:
                goal_handle = self._active_goal_handle

        if goal_handle is None:
            return False

        cancel_ev = threading.Event()
        cancel_holder: Dict[str, Any] = {'res': None, 'err': None}
        cancel_fut = goal_handle.cancel_goal_async()

        def _on_cancel(f: Any) -> None:
            try:
                cancel_holder['res'] = f.result()
            except Exception as exc:
                cancel_holder['err'] = exc
            finally:
                cancel_ev.set()

        cancel_fut.add_done_callback(_on_cancel)
        if not cancel_ev.wait(timeout=timeout_sec):
            return False
        return cancel_holder['err'] is None

    def move_line(
        self,
        pos: Sequence[float],
        vel: float = 60.0,
        acc: float = 80.0,
        coord_ref: str = 'base',
        mode: str = 'abs',
        user_coord_id: Optional[int] = None,
    ) -> CommandResult:
        vec = [float(v) for v in pos[:6]]
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_LINE
        goal.lease_token = self.lease_token
        goal.owner_id = self.owner
        goal.caller = self.caller
        goal.target_pose = vec
        goal.vel = float(vel)
        goal.acc = float(acc)
        goal.coord_ref = str(coord_ref)
        goal.user_coord_id = int(user_coord_id) if user_coord_id is not None else 0
        goal.mode = str(mode)

        res = self._execute_motion(goal)
        if res.ok and coord_ref == 'base' and mode == 'abs':
            with self._status_lock:
                self._last_pose_base = list(vec)
        return res

    def move_joint(
        self,
        pos_deg: Sequence[float],
        vel: float = 30.0,
        acc: float = 40.0,
        mode: str = 'abs',
    ) -> CommandResult:
        vec = [float(v) for v in pos_deg[:6]]
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_JOINT
        goal.lease_token = self.lease_token
        goal.owner_id = self.owner
        goal.caller = self.caller
        goal.target_pose = vec
        goal.vel = float(vel)
        goal.acc = float(acc)
        goal.mode = str(mode)
        return self._execute_motion(goal)

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_FORCE_DOWN
        goal.lease_token = self.lease_token
        goal.owner_id = self.owner
        goal.caller = self.caller
        goal.force_push_n = float(push_n)
        goal.force_threshold_n = float(threshold_n)
        goal.hold_sec = float(hold_sec)
        goal.timeout_sec = float(timeout_sec)
        goal.min_travel_mm = float(min_travel_mm)
        if stiffness is not None and len(stiffness) == 6:
            goal.stiffness = [float(v) for v in stiffness]
        return self._execute_motion(goal, timeout_sec=max(self._motion_timeout_sec, float(timeout_sec) + 15.0))

    def wiggle_place(
        self,
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp: Optional[Sequence[float]] = None,
        period: Optional[Sequence[float]] = None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_WIGGLE_PLACE
        goal.lease_token = self.lease_token
        goal.owner_id = self.owner
        goal.caller = self.caller
        goal.target_z_max_mm = float(target_z_max_mm)
        goal.force_push_n = float(push_n)
        goal.timeout_sec = float(timeout_sec)
        goal.periodic_ref = str(periodic_ref or 'tool')
        if amp is not None and len(amp) == 6:
            goal.periodic_amp = [float(v) for v in amp]
        if period is not None and len(period) == 6:
            goal.periodic_period = [float(v) for v in period]
        if stiffness is not None and len(stiffness) == 6:
            goal.stiffness = [float(v) for v in stiffness]
        return self._execute_motion(goal, timeout_sec=max(self._motion_timeout_sec, float(timeout_sec) + 15.0))

    def slide_to(
        self,
        target_pose_base: Sequence[float],
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        vec = [float(v) for v in target_pose_base[:6]]
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_SLIDE_TO
        goal.lease_token = self.lease_token
        goal.owner_id = self.owner
        goal.caller = self.caller
        goal.target_pose = vec
        goal.vel = float(vel)
        goal.force_threshold_n = float(force_limit_n)
        goal.force_push_n = float(push_n)
        goal.timeout_sec = float(timeout_sec)
        if stiffness is not None and len(stiffness) == 6:
            goal.stiffness = [float(v) for v in stiffness]
        return self._execute_motion(goal, timeout_sec=max(self._motion_timeout_sec, float(timeout_sec) + 15.0))

    def shutdown(self) -> None:
        with self._lease_lock:
            self._stop_heartbeat_locked()
        self.cancel_active_motion(timeout_sec=1.0)
