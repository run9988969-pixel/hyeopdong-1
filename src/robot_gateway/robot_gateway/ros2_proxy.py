"""ROS 2 Native Arbiter 프록시 클라이언트 (Ros2LeaseProxy · Ros2GatewayProxy).

arbiter_proxy.py의 RemoteLeaseProxy / RemoteGatewayProxy와 100% 동일한 메서드·프로퍼티
시그니처를 제공하면서 HTTP 대신 ROS 2 토픽·서비스·액션(/cell/arbiter/*)을 사용한다.

- /cell/arbiter/status (RELIABLE + TRANSIENT_LOCAL) 구독으로 status(), estop_latched,
  packml_state, op_mode, auto_owner, speed_pct, leases.status_dict() 등을 0-ms 인메모리 캐시로 반환.
- 모든 서비스/액션 호출은 call_async / send_goal_async + threading.Event만 사용
  (rclpy.spin_until_future_complete 절대 금지).
- jog_hold()는 /cell/arbiter/jog_cmd (BEST_EFFORT + VOLATILE) 토픽으로 발행.
"""
import json
import threading
from typing import Optional

from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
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

from .arbiter_proxy import _to_record
from .backend import CommandResult
from .lease import LeaseRecord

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


def _decode_status_msg(msg: ArbiterStatus) -> dict:
    ib = None
    if msg.interrupted_block_json:
        try:
            ib = json.loads(msg.interrupted_block_json)
        except ValueError:
            ib = None
    active_cmd = None
    if getattr(msg, 'active_cmd_json', ''):
        try:
            active_cmd = json.loads(msg.active_cmd_json)
        except ValueError:
            active_cmd = None
    recent_cmds = []
    if getattr(msg, 'recent_cmds_json', ''):
        try:
            parsed_rc = json.loads(msg.recent_cmds_json)
            if isinstance(parsed_rc, list):
                recent_cmds = parsed_rc
        except ValueError:
            recent_cmds = []
    ttl_rem = None if float(msg.lease_ttl_remaining) < 0.0 else round(float(msg.lease_ttl_remaining), 2)
    return {
        'speed_pct': None if int(msg.speed_pct) < 0 else int(msg.speed_pct),
        'estop_latched': bool(msg.estop_latched),
        'estop_reason': msg.estop_reason or None,
        'op_mode': str(msg.op_mode or 'manual'),
        'auto_owner': msg.auto_owner or None,
        'busy': bool(msg.busy),
        'packml_state': str(msg.packml_state or 'IDLE'),
        'dsr_state': None if int(msg.dsr_state) < 0 else int(msg.dsr_state),
        'system_mode': str(msg.system_mode or ''),
        'driver_unresponsive': bool(msg.driver_unresponsive),
        'safe_home_ok': bool(msg.safe_home_ok),
        'db_synced': bool(msg.db_synced),
        'scene_synced': bool(msg.scene_synced),
        'interrupted_block': ib,
        'abort_epoch': int(msg.abort_epoch),
        'force_active': bool(msg.force_active),
        'comp_active': bool(msg.comp_active),
        'active_cmd': active_cmd,
        'recent_cmds': recent_cmds,
        'joint_deg': [float(v) for v in msg.joint_deg],
        'tcp_pose_mm_deg': [float(v) for v in msg.tcp_pose_mm_deg],
        'tcp_pose_valid': bool(getattr(msg, 'tcp_pose_valid', False)),
        'gripper_rad': float(msg.gripper_rad),
        'gripper_fresh': bool(msg.gripper_fresh),
        'lease': {
            'locked': bool(msg.lease_locked),
            'owner': msg.lease_owner or None,
            'role': msg.lease_auth_role or None,
            'lease_role': msg.lease_role or None,
            'seq': int(msg.lease_seq),
            'dev_enabled': bool(msg.lease_dev_enabled),
            'ttl_remaining': ttl_rem,
        },
    }


def _record_from_lease_resp(resp: ManageLease.Response) -> Optional[LeaseRecord]:
    if resp.record_json:
        try:
            return _to_record(json.loads(resp.record_json))
        except ValueError:
            pass
    if resp.token or resp.owner_id:
        return LeaseRecord(
            owner_id=str(resp.owner_id or ''),
            role=str(resp.role or 'HMI_MANUAL'),
            auth_role=str(resp.auth_role or 'operator'),
            token=str(resp.token or ''),
            seq=int(resp.seq),
            acquired_at=0.0,
            expires_at=None,
            ttl_sec=float(resp.ttl_sec or 30.0),
        )
    return None


class Ros2LeaseProxy:
    """RemoteLeaseProxy와 동일한 인터페이스의 ROS 2 Lease 프록시."""

    def __init__(self, gateway_proxy: 'Ros2GatewayProxy'):
        self._gw = gateway_proxy
        self._lock = threading.Lock()
        self._last_record: Optional[LeaseRecord] = None
        self._last_token: Optional[str] = None
        self._dev_enabled_override: Optional[bool] = None

    def _lease_cache(self) -> dict:
        st = self._gw._cached_status_dict()
        if st is not None and isinstance(st.get('lease'), dict):
            return dict(st['lease'])
        return {
            'locked': False,
            'owner': None,
            'role': None,
            'lease_role': None,
            'seq': 0,
            'dev_enabled': True if self._dev_enabled_override is None else self._dev_enabled_override,
            'ttl_remaining': None,
        }

    @property
    def seq(self) -> int:
        return int(self._lease_cache().get('seq', 0))

    @property
    def current(self) -> Optional[LeaseRecord]:
        lc = self._lease_cache()
        if not lc.get('locked'):
            return None
        with self._lock:
            if self._last_record is not None and self._last_record.seq == int(lc.get('seq', 0)):
                return self._last_record
        return LeaseRecord(
            owner_id=str(lc.get('owner') or ''),
            role=str(lc.get('lease_role') or 'HMI_MANUAL'),
            auth_role=str(lc.get('role') or 'operator'),
            token='',
            seq=int(lc.get('seq', 0)),
            acquired_at=0.0,
            expires_at=None,
            ttl_sec=30.0,
        )

    @property
    def dev_enabled(self) -> bool:
        return bool(self._lease_cache().get('dev_enabled', True))

    @dev_enabled.setter
    def dev_enabled(self, val: bool) -> None:
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_SET_DEV_MODE
        req.dev_enabled = bool(val)
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        if resp is not None and resp.ok:
            with self._lock:
                self._dev_enabled_override = bool(resp.dev_enabled)

    def status_dict(self) -> dict:
        return self._lease_cache()

    def acquire(
        self,
        owner_id: str,
        role: str = 'HMI_MANUAL',
        auth_role: str = 'operator',
        ttl_sec=None,
        preempt: bool = False,
    ):
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_ACQUIRE
        req.owner_id = str(owner_id or 'operator')
        req.role = str(role or 'HMI_MANUAL')
        req.auth_role = str(auth_role or 'operator')
        if ttl_sec is None:
            req.ttl_sec = 0.0
        elif float(ttl_sec) <= 0.0 and req.role.upper() == 'HMI_MANUAL':
            req.ttl_sec = -1.0
        else:
            req.ttl_sec = float(ttl_sec)
        req.preempt = bool(preempt)
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        if resp is None:
            return 503, False, None, 'Arbiter Lease 서비스 연결 오류'
        rec = _record_from_lease_resp(resp) if resp.ok else None
        if resp.ok and rec is not None:
            with self._lock:
                self._last_record = rec
                self._last_token = rec.token
        return int(resp.http_equiv_code), bool(resp.ok), rec, str(resp.message or '')

    def validate(
        self,
        token,
        *,
        allowed_lease_roles=None,
        allowed_auth_roles=None,
        touch: bool = True,
    ):
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_VALIDATE
        req.token = str(token or '')
        req.touch = bool(touch)
        if allowed_lease_roles is not None:
            req.allowed_lease_roles = [str(r) for r in allowed_lease_roles]
        if allowed_auth_roles is not None:
            req.allowed_auth_roles = [str(r) for r in allowed_auth_roles]
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        if resp is None:
            return False, None, 'Arbiter 통신 실패'
        rec = _record_from_lease_resp(resp) if resp.record_json else None
        if resp.ok and rec is not None:
            with self._lock:
                self._last_record = rec
        return bool(resp.ok), rec, str(resp.message or '')

    def renew(self, token, ttl_sec=None) -> bool:
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_RENEW
        req.token = str(token or '')
        if ttl_sec is None:
            req.ttl_sec = 0.0
        elif float(ttl_sec) <= 0.0:
            req.ttl_sec = -1.0
        else:
            req.ttl_sec = float(ttl_sec)
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        return resp is not None and bool(resp.ok)

    def release(self, token):
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_RELEASE
        req.token = str(token or '')
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        if resp is None:
            return False, 'Arbiter 통신 실패', 0
        if resp.ok:
            with self._lock:
                self._last_record = None
                self._last_token = None
        return bool(resp.ok), str(resp.message or ''), int(resp.seq)

    def upgrade_role(self, token, new_role: str, owner_id=None, ttl_sec=None):
        req = ManageLease.Request()
        req.op = ManageLease.Request.OP_UPGRADE
        req.token = str(token or '')
        req.new_role = str(new_role or 'AUTO')
        req.owner_id = str(owner_id or '')
        req.ttl_sec = float(ttl_sec) if ttl_sec is not None else 0.0
        resp = self._gw._call_service(self._gw._lease_cli, req, timeout=self._gw.ctrl_timeout)
        if resp is None:
            return False, None, 'Arbiter 통신 실패'
        rec = _record_from_lease_resp(resp) if resp.ok else None
        if resp.ok and rec is not None:
            with self._lock:
                self._last_record = rec
                self._last_token = rec.token
        return bool(resp.ok), rec, str(resp.message or '')


class Ros2GatewayProxy:
    """RemoteGatewayProxy / RobotGateway와 동일한 메서드를 제공하는 ROS 2 Native 프록시."""

    def __init__(
        self,
        node,
        callback_group=None,
        *,
        motion_timeout: float = 70.0,
        ctrl_timeout: float = 5.0,
    ):
        self._node = node
        self._cb_group = callback_group if callback_group is not None else ReentrantCallbackGroup()
        self.motion_timeout = float(motion_timeout)
        self.ctrl_timeout = float(ctrl_timeout)

        self._status_lock = threading.Lock()
        self._status_evt = threading.Event()
        self._cached_status: Optional[dict] = None
        self._last_status_msg: Optional[ArbiterStatus] = None

        self._status_sub = node.create_subscription(
            ArbiterStatus,
            '/cell/arbiter/status',
            self._on_status_msg,
            STATUS_QOS,
            callback_group=self._cb_group,
        )
        self._jog_pub = node.create_publisher(
            JogCommand,
            '/cell/arbiter/jog_cmd',
            JOG_QOS,
            callback_group=self._cb_group,
        )

        self._estop_cli = node.create_client(
            Estop, '/cell/arbiter/estop', callback_group=self._cb_group
        )
        self._lease_cli = node.create_client(
            ManageLease, '/cell/arbiter/lease', callback_group=self._cb_group
        )
        self._transition_cli = node.create_client(
            Transition, '/cell/arbiter/transition', callback_group=self._cb_group
        )
        self._system_cmd_cli = node.create_client(
            SystemCommand, '/cell/arbiter/system_cmd', callback_group=self._cb_group
        )
        self._sync_status_cli = node.create_client(
            SyncStatus, '/cell/arbiter/sync_status', callback_group=self._cb_group
        )
        self._force_cli = node.create_client(
            SetForceControl, '/cell/arbiter/set_force_control', callback_group=self._cb_group
        )
        self._gripper_cli = node.create_client(
            SetGripper, '/cell/arbiter/set_gripper', callback_group=self._cb_group
        )
        self._motion_cli = ActionClient(
            node,
            ExecuteMotion,
            '/cell/arbiter/execute_motion',
            callback_group=self._cb_group,
        )

        self.leases = Ros2LeaseProxy(self)

    def _on_status_msg(self, msg: ArbiterStatus) -> None:
        decoded = _decode_status_msg(msg)
        with self._status_lock:
            self._last_status_msg = msg
            self._cached_status = decoded
        self._status_evt.set()

    def _cached_status_dict(self) -> Optional[dict]:
        with self._status_lock:
            if self._cached_status is None:
                return None
            return dict(self._cached_status)

    def wait_for_status(self, timeout: float = 5.0) -> bool:
        return self._status_evt.wait(timeout=timeout)

    def _call_service(self, client, req, timeout: Optional[float] = None):
        t_out = float(timeout if timeout is not None else self.ctrl_timeout)
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=min(t_out, 2.0)):
                return None
        evt = threading.Event()
        fut = client.call_async(req)
        fut.add_done_callback(lambda _f: evt.set())
        if not evt.wait(timeout=t_out):
            try:
                client.remove_pending_request(fut)
            except Exception:
                pass
            return None
        try:
            return fut.result()
        except Exception:
            return None

    def _send_motion_goal(
        self,
        goal: ExecuteMotion.Goal,
        timeout: Optional[float] = None,
        feedback_cb=None,
    ) -> CommandResult:
        t_out = float(timeout if timeout is not None else self.motion_timeout)
        if not self._motion_cli.server_is_ready():
            if not self._motion_cli.wait_for_server(timeout_sec=min(t_out, 2.0)):
                return CommandResult(False, 'Arbiter ExecuteMotion 액션 서버 연결 불가', data={'http_code': 503})

        send_evt = threading.Event()
        send_fut = self._motion_cli.send_goal_async(goal, feedback_callback=feedback_cb)
        send_fut.add_done_callback(lambda _f: send_evt.set())
        if not send_evt.wait(timeout=min(t_out, 5.0)):
            return CommandResult(False, 'ExecuteMotion goal 전송 타임아웃', data={'http_code': 504})

        goal_handle = send_fut.result()
        if goal_handle is None or not goal_handle.accepted:
            return CommandResult(False, 'ExecuteMotion goal 거부됨', data={'http_code': 503})

        res_evt = threading.Event()
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(lambda _f: res_evt.set())
        if not res_evt.wait(timeout=t_out):
            return CommandResult(False, 'ExecuteMotion 완료 타임아웃', data={'http_code': 504})

        wrapped = res_fut.result()
        if wrapped is None or wrapped.result is None:
            return CommandResult(False, 'ExecuteMotion 결과 없음', data={'http_code': 500})

        r = wrapped.result
        code = int(r.http_equiv_code)
        return CommandResult(
            bool(r.ok),
            str(r.message or ''),
            data={
                'http_code': code,
                'error_code': str(r.error_code or ''),
                'pose': [float(v) for v in r.final_pose],
                'final_pose': [float(v) for v in r.final_pose],
                'condition_met': bool(r.condition_met),
                'contact_z_mm': float(r.contact_z_mm),
                'travel_mm': float(r.travel_mm),
                'locked': code == 423,
                'conflict': code == 409,
            },
        )

    # ---- 0-ms 인메모리 상태 조회 ---------------------------------------------
    def status(self) -> dict:
        cached = self._cached_status_dict()
        if cached is not None:
            return cached
        return {
            'speed_pct': None,
            'estop_latched': True,
            'estop_reason': 'Arbiter 연결 불가',
            'op_mode': 'manual',
            'auto_owner': None,
            'busy': False,
            'packml_state': 'ABORTED',
            'safe_home_ok': False,
        }

    def audit_log(self, limit=30) -> list:
        req = SystemCommand.Request()
        req.cmd = SystemCommand.Request.CMD_GET_AUDIT
        req.int_arg = int(limit)
        resp = self._call_service(self._system_cmd_cli, req, timeout=self.ctrl_timeout)
        if resp is None or not resp.ok:
            return []
        try:
            data = json.loads(resp.payload_json or '[]')
            return list(data) if isinstance(data, list) else []
        except ValueError:
            return []

    @property
    def speed_pct(self):
        return self.status().get('speed_pct')

    @property
    def estop_latched(self) -> bool:
        return bool(self.status().get('estop_latched'))

    @property
    def packml_state(self) -> str:
        return str(self.status().get('packml_state', 'IDLE'))

    @property
    def op_mode(self) -> str:
        return str(self.status().get('op_mode', 'manual'))

    @property
    def auto_owner(self):
        return self.status().get('auto_owner')

    def tick_watchdog(self):
        return {}

    def sync_status(self, db_synced=True, scene_synced=True, interrupted_block=None) -> CommandResult:
        req = SyncStatus.Request()
        req.db_synced = bool(db_synced)
        req.scene_synced = bool(scene_synced)
        req.interrupted_block_json = (
            json.dumps(interrupted_block, ensure_ascii=False) if interrupted_block is not None else ''
        )
        resp = self._call_service(self._sync_status_cli, req, timeout=self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter sync_status 연결 오류')
        return CommandResult(bool(resp.ok), str(resp.message or ''))

    # ---- 시스템/안전 서비스 호출 ---------------------------------------------
    def _sys_cmd(
        self,
        cmd_id: int,
        *,
        owner: str = 'hmi',
        mode_str: str = '',
        int_arg: int = -1,
        moving: bool = False,
        timeout: Optional[float] = None,
    ) -> CommandResult:
        req = SystemCommand.Request()
        req.cmd = int(cmd_id)
        req.owner_id = str(owner or 'hmi')
        req.mode_str = str(mode_str or '')
        req.int_arg = int(int_arg)
        req.moving = bool(moving)
        resp = self._call_service(self._system_cmd_cli, req, timeout=timeout or self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter system_cmd 연결 오류', data={'http_code': 503})
        try:
            data = json.loads(resp.payload_json) if resp.payload_json else {}
        except ValueError:
            data = {}
        if not isinstance(data, dict):
            data = {'payload': data}
        data.setdefault('http_code', int(resp.http_equiv_code))
        return CommandResult(bool(resp.ok), str(resp.message or ''), data)

    def release_force_if_active(self):
        res = self._sys_cmd(SystemCommand.Request.CMD_RELEASE_FORCE)
        return bool(res.data.get('released'))

    def estop(self, owner='hmi', reason=None) -> CommandResult:
        req = Estop.Request()
        req.action = Estop.Request.ACTION_QSTOP
        req.owner_id = str(owner or 'hmi')
        req.reason = str(reason or '')
        resp = self._call_service(self._estop_cli, req, timeout=self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter E-STOP 연결 오류', data={'http_code': 503})
        return CommandResult(bool(resp.ok), str(resp.message or ''), {'estop_latched': True})

    def servo_off(self, owner='hmi', reason=None) -> CommandResult:
        req = Estop.Request()
        req.action = Estop.Request.ACTION_SERVO_OFF
        req.owner_id = str(owner or 'hmi')
        req.reason = str(reason or '')
        resp = self._call_service(self._estop_cli, req, timeout=self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter SERVO_OFF 연결 오류', data={'http_code': 503})
        return CommandResult(bool(resp.ok), str(resp.message or ''), {'estop_latched': True})

    def clear_estop(self, owner='hmi') -> CommandResult:
        return self._sys_cmd(SystemCommand.Request.CMD_CLEAR_ESTOP, owner=owner)

    def reset_demo_estop(self, owner='hmi') -> CommandResult:
        return self._sys_cmd(SystemCommand.Request.CMD_RESET_DEMO_ESTOP, owner=owner)

    def reset_safety(self, owner='hmi', robot_state=None) -> CommandResult:
        return self._sys_cmd(
            SystemCommand.Request.CMD_RESET_SAFETY,
            owner=owner,
            int_arg=-1 if robot_state is None else int(robot_state),
            timeout=self.motion_timeout,
        )

    def transition(self, owner='hmi', command='', reason=None, moving=False) -> CommandResult:
        req = Transition.Request()
        req.owner_id = str(owner or 'hmi')
        req.command = str(command or '')
        req.reason = str(reason or '')
        req.moving = bool(moving)
        resp = self._call_service(self._transition_cli, req, timeout=15.0)
        if resp is None:
            return CommandResult(False, 'Arbiter transition 연결 오류', data={'http_code': 503})
        try:
            data = json.loads(resp.data_json) if resp.data_json else {}
        except ValueError:
            data = {}
        data.setdefault('http_code', int(resp.http_equiv_code))
        data.setdefault('packml_state', str(resp.packml_state or ''))
        return CommandResult(bool(resp.ok), str(resp.message or ''), data)

    def set_robot_mode(self, owner='hmi', mode='auto', moving=False) -> CommandResult:
        return self._sys_cmd(
            SystemCommand.Request.CMD_SET_ROBOT_MODE,
            owner=owner,
            mode_str=str(mode or 'auto'),
            moving=bool(moving),
        )

    def set_speed(self, owner='hmi', percent=100) -> CommandResult:
        return self._sys_cmd(
            SystemCommand.Request.CMD_SET_SPEED,
            owner=owner,
            int_arg=int(round(float(percent))),
        )

    def gripper(self, owner='hmi', action='open', caller='manual') -> CommandResult:
        req = SetGripper.Request()
        act = str(action or 'open').strip().lower()
        if act == 'open':
            req.action = SetGripper.Request.ACTION_OPEN
        elif act == 'close':
            req.action = SetGripper.Request.ACTION_CLOSE
        else:
            req.action = 0
        req.owner_id = str(owner or 'hmi')
        req.caller = str(caller or 'manual')
        resp = self._call_service(self._gripper_cli, req, timeout=self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter gripper 연결 오류', data={'http_code': 503})
        return CommandResult(
            bool(resp.ok),
            str(resp.message or ''),
            data={
                'http_code': int(resp.http_equiv_code),
                'finger_rad': float(resp.finger_rad),
                'gripper_fresh': bool(resp.gripper_fresh),
            },
        )

    def acquire_auto_lease(self, owner='fsm', token=None, ttl_sec=None) -> CommandResult:
        st = self._cached_status_dict()
        if st is not None:
            if st.get('estop_latched'):
                return CommandResult(
                    False,
                    '비상정지(E-STOP) 잠금 상태입니다 — 해제 후 자동 공정을 시작할 수 있습니다',
                    data={'locked': True},
                )
            if st.get('busy'):
                return CommandResult(False, '다른 동작 실행 중에는 자동 공정을 시작할 수 없습니다')

        if token is not None:
            ok_u, _rec, msg_u = self.leases.upgrade_role(token, 'AUTO', owner_id=owner, ttl_sec=ttl_sec)
            if not ok_u:
                return CommandResult(False, msg_u)
        else:
            code, ok_a, _rec, msg_a = self.leases.acquire(
                owner_id=owner, role='AUTO', auth_role='system', ttl_sec=ttl_sec
            )
            if not ok_a:
                return CommandResult(False, msg_a, data={'http_code': code, 'conflict': code == 409})

        if self.packml_state == 'IDLE':
            self.transition(owner=owner, command='START_AUTO')
        return CommandResult(True, f'자동 공정 권한 획득 ({owner})')

    def release_auto_lease(self, owner='fsm', token=None, keep_manual=False) -> CommandResult:
        # v3 B6-1 (레거시 gateway.py 계약 일치): EXECUTE만 STOP_AUTO로 IDLE 전이, HELD는 보존.
        # STOP_AUTO는 HELD에서도 IDLE로 전이하므로 HELD에서 호출하면 safe_home 면제가
        # 무력화되어 재개가 차단된다 — HELD 일시정지 후 lease 반납 시 HELD를 유지해야 한다.
        if self.packml_state == 'EXECUTE':
            self.transition(owner=owner, command='STOP_AUTO')
        tok = token or self.leases._last_token
        if keep_manual and tok:
            self.leases.upgrade_role(tok, 'HMI_MANUAL')
        elif tok:
            self.leases.release(tok)
        self.release_force_if_active()
        return CommandResult(True, f'자동 공정 권한 반납 ({owner})')

    # ---- 연속 조그: /cell/arbiter/jog_cmd 발행 -------------------------------
    def jog_hold(
        self,
        owner='hmi',
        *,
        axis=6,
        ref=0,
        speed_pct=20.0,
        deadman_pressed=False,
        seq=0,
        session_key=None,
    ) -> CommandResult:
        msg = JogCommand()
        msg.stamp = self._node.get_clock().now().to_msg()
        msg.owner_id = str(owner or 'hmi')
        msg.session_key = str(session_key or owner or 'hmi')
        msg.axis = int(axis)
        msg.coord_ref = int(ref)
        msg.speed_pct = float(speed_pct)
        msg.deadman_pressed = bool(deadman_pressed)
        msg.seq = int(seq)
        self._jog_pub.publish(msg)
        return CommandResult(
            True,
            'jog_cmd published',
            data={
                'axis': int(axis),
                'ref': int(ref),
                'speed_pct': float(speed_pct),
                'deadman_pressed': bool(deadman_pressed),
                'seq': int(seq),
            },
        )

    # ---- 모션 액션: /cell/arbiter/execute_motion -----------------------------
    def step_jog(
        self,
        owner='hmi',
        dx=0.0,
        dy=0.0,
        dz=0.0,
        drz=0.0,
        vel=30.0,
        coord_ref='base',
        drx=0.0,
        dry=0.0,
    ) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_STEP_JOG
        goal.owner_id = str(owner or 'hmi')
        goal.caller = 'manual'
        goal.target_pose = [float(dx), float(dy), float(dz), float(drx), float(dry), float(drz)]
        goal.vel = float(vel)
        goal.coord_ref = str(coord_ref or 'base')
        return self._send_motion_goal(goal)

    def retract_z(self, owner='hmi', dz=50.0, vel=30.0) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_RETRACT_Z
        goal.owner_id = str(owner or 'hmi')
        goal.caller = 'manual'
        goal.target_pose = [0.0, 0.0, float(dz), 0.0, 0.0, 0.0]
        goal.vel = float(vel)
        return self._send_motion_goal(goal)

    def move_home(self, owner='hmi', current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_HOME
        goal.owner_id = str(owner or 'hmi')
        goal.caller = 'manual'
        goal.safe_z = float(safe_z)
        goal.has_current_z = current_z is not None
        goal.current_z = float(current_z) if current_z is not None else 0.0
        goal.vel = float(vel_j)
        return self._send_motion_goal(goal)

    def move_line(
        self,
        owner='fsm',
        pos=None,
        vel=60.0,
        acc=80.0,
        coord_ref='base',
        mode='abs',
        user_coord_id=None,
        caller='auto',
    ) -> CommandResult:
        if pos is None or len(pos) != 6:
            return CommandResult(False, 'pos은(는) 정확히 6개 값이어야 합니다')
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_LINE
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
        goal.target_pose = [float(v) for v in pos]
        goal.vel = float(vel)
        goal.acc = float(acc)
        goal.coord_ref = str(coord_ref or 'base')
        goal.mode = str(mode or 'abs')
        goal.user_coord_id = int(user_coord_id) if user_coord_id is not None else 0
        return self._send_motion_goal(goal)

    def move_joint(
        self,
        owner='fsm',
        pos_deg=None,
        vel=30.0,
        acc=40.0,
        mode='abs',
        caller='auto',
    ) -> CommandResult:
        if pos_deg is None or len(pos_deg) != 6:
            return CommandResult(False, 'pos_deg은(는) 정확히 6개 값이어야 합니다')
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_JOINT
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
        goal.target_pose = [float(v) for v in pos_deg]
        goal.vel = float(vel)
        goal.acc = float(acc)
        goal.mode = str(mode or 'abs')
        return self._send_motion_goal(goal)

    def move_joint_path(
        self,
        owner='fsm',
        waypoints_deg=None,
        vel=30.0,
        acc=40.0,
        caller='auto',
        check_start=True,
    ) -> CommandResult:
        if not waypoints_deg:
            return CommandResult(False, 'waypoints_deg가 비어 있습니다')
        flat = []
        for pt in waypoints_deg:
            if len(pt) != 6:
                return CommandResult(False, '각 웨이포인트는 6개 관절각이어야 합니다')
            flat.extend(float(v) for v in pt)
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_JOINT_PATH
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
        goal.waypoints_flat = flat
        goal.vel = float(vel)
        goal.acc = float(acc)
        goal.check_start = bool(check_start)
        return self._send_motion_goal(goal)

    def follow_joint_path(
        self,
        owner='planner',
        path_deg=(),
        vel=20.0,
        acc=40.0,
        caller='auto',
        check_start=True,
    ) -> CommandResult:
        if len(path_deg) < 2:
            return CommandResult(False, 'follow_joint_path는 최소 2개 웨이포인트가 필요합니다')
        return self.move_joint_path(
            owner=owner,
            waypoints_deg=path_deg,
            vel=vel,
            acc=acc,
            caller=caller,
            check_start=check_start,
        )

    def force_control(
        self,
        owner='fsm',
        enable=True,
        f_target=None,
        f_dir=None,
        stiffness=None,
        coord_ref='base',
        user_coord_id=None,
        mod=0,
        caller='auto',
    ) -> CommandResult:
        req = SetForceControl.Request()
        req.enable = bool(enable)
        req.owner_id = str(owner or 'fsm')
        req.caller = str(caller or 'auto')
        req.f_target = [float(v) for v in f_target] if f_target is not None else [0.0] * 6
        req.f_dir = [1 if int(v) else 0 for v in f_dir] if f_dir is not None else [0] * 6
        req.stiffness = [float(v) for v in stiffness] if stiffness is not None else [0.0] * 6
        req.coord_ref = str(coord_ref or 'base')
        req.user_coord_id = int(user_coord_id) if user_coord_id is not None else 0
        req.mod = int(mod)
        resp = self._call_service(self._force_cli, req, timeout=self.ctrl_timeout)
        if resp is None:
            return CommandResult(False, 'Arbiter set_force_control 연결 오류', data={'http_code': 503})
        return CommandResult(
            bool(resp.ok),
            str(resp.message or ''),
            data={'http_code': int(resp.http_equiv_code)},
        )

    def force_down(
        self,
        owner='fsm',
        push_n=15.0,
        threshold_n=10.0,
        hold_sec=0.0,
        timeout_sec=10.0,
        min_travel_mm=0.0,
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_FORCE_DOWN
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
        goal.force_push_n = float(push_n)
        goal.force_threshold_n = float(threshold_n)
        goal.hold_sec = float(hold_sec)
        goal.timeout_sec = float(timeout_sec)
        goal.min_travel_mm = float(min_travel_mm)
        if stiffness is not None and len(stiffness) == 6:
            goal.stiffness = [float(v) for v in stiffness]
        return self._send_motion_goal(goal, timeout=max(self.motion_timeout, float(timeout_sec) + 15.0))

    def wiggle_place(
        self,
        owner='fsm',
        target_z_max_mm=0.0,
        push_n=20.0,
        amp=None,
        period=None,
        timeout_sec=5.0,
        periodic_ref='tool',
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_WIGGLE_PLACE
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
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
        return self._send_motion_goal(goal, timeout=max(self.motion_timeout, float(timeout_sec) + 15.0))

    def slide_to(
        self,
        owner='fsm',
        target_pose_base=None,
        vel=5.0,
        force_limit_n=5.0,
        push_n=5.0,
        timeout_sec=8.0,
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        if target_pose_base is None or len(target_pose_base) != 6:
            return CommandResult(False, 'target_pose_base는 정확히 6개 값이어야 합니다')
        goal = ExecuteMotion.Goal()
        goal.motion_type = ExecuteMotion.Goal.TYPE_SLIDE_TO
        goal.owner_id = str(owner or 'fsm')
        goal.caller = str(caller or 'auto')
        goal.target_pose = [float(v) for v in target_pose_base]
        goal.vel = float(vel)
        goal.force_threshold_n = float(force_limit_n)
        goal.force_push_n = float(push_n)
        goal.timeout_sec = float(timeout_sec)
        if stiffness is not None and len(stiffness) == 6:
            goal.stiffness = [float(v) for v in stiffness]
        return self._send_motion_goal(goal, timeout=max(self.motion_timeout, float(timeout_sec) + 15.0))
