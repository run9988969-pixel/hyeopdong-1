"""독립 m0609_arbiter 데몬(127.0.0.1:8608)용 HTTP 무중단 프록시 클라이언트.

m0609_monitor --arbiter-url http://127.0.0.1:8608 실행 시 CommandClient가
로컬 RobotGateway 대신 RemoteGatewayProxy를 사용해 웹 HMI 재시작에도 안전 상태를 보존한다.
"""
import json
from typing import Optional, Tuple
import urllib.error
import urllib.request

from .backend import CommandResult
from .lease import LeaseRecord


def _to_record(d) -> Optional[LeaseRecord]:
    if not isinstance(d, dict):
        return None
    return LeaseRecord(
        owner_id=str(d.get('owner_id') or ''),
        role=str(d.get('role') or 'HMI_MANUAL'),
        auth_role=str(d.get('auth_role') or 'operator'),
        token=str(d.get('token') or ''),
        seq=int(d.get('seq') or 0),
        acquired_at=float(d.get('acquired_at') or 0.0),
        expires_at=d.get('expires_at'),
        ttl_sec=float(d.get('ttl_sec') or 30.0),
    )


class ArbiterClient:
    """127.0.0.1:8608 내부 Arbiter HTTP 호출기."""

    def __init__(self, base_url: str = 'http://127.0.0.1:8608', motion_timeout: float = 70.0,
                 ctrl_timeout: float = 5.0, jog_timeout: float = 1.0):
        self.base_url = str(base_url).rstrip('/')
        self.motion_timeout = float(motion_timeout)
        self.ctrl_timeout = float(ctrl_timeout)
        self.jog_timeout = float(jog_timeout)

    def request(self, method: str, path: str, body=None, timeout: Optional[float] = None) -> Tuple[int, dict]:
        url = self.base_url + path
        data = None
        hdrs = {}
        if body is not None:
            data = json.dumps(body, ensure_ascii=False).encode('utf-8')
            hdrs['Content-Type'] = 'application/json'
        req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.ctrl_timeout) as resp:
                raw = resp.read().decode('utf-8')
                return resp.status, (json.loads(raw) if raw else {})
        except urllib.error.HTTPError as e:
            raw = e.read().decode('utf-8', errors='replace')
            try:
                return e.code, (json.loads(raw) if raw else {})
            except ValueError:
                return e.code, {'ok': False, 'error': raw or str(e)}
        except Exception as e:
            return 503, {'ok': False, 'error': f'Arbiter 연결 오류: {e}'}


class RemoteLeaseProxy:
    """LeaseManager 호환 원격 프록시 (ControlGate와 단일 토큰 공유)."""

    def __init__(self, client: ArbiterClient):
        self._cli = client

    def _status(self) -> dict:
        code, data = self._cli.request('GET', '/lease/status')
        if code == 200:
            return data
        return {'locked': False, 'owner': None, 'role': None, 'lease_role': None, 'seq': 0, 'dev_enabled': True}

    @property
    def seq(self) -> int:
        return int(self._status().get('seq', 0))

    @property
    def current(self) -> Optional[LeaseRecord]:
        return _to_record(self._status().get('record'))

    @property
    def dev_enabled(self) -> bool:
        return bool(self._status().get('dev_enabled', True))

    @dev_enabled.setter
    def dev_enabled(self, val: bool) -> None:
        self._cli.request('POST', '/lease/dev_mode', {'enabled': bool(val)})

    def status_dict(self) -> dict:
        st = self._status()
        st.pop('record', None)
        return st

    def acquire(self, owner_id: str, role: str = 'HMI_MANUAL', auth_role: str = 'operator',
                ttl_sec=None, preempt: bool = False):
        code, data = self._cli.request('POST', '/lease/acquire', {
            'owner_id': owner_id, 'role': role, 'auth_role': auth_role,
            'ttl_sec': ttl_sec, 'preempt': bool(preempt),
        })
        return code, bool(data.get('ok')), _to_record(data.get('record')), str(data.get('message') or data.get('error') or '')

    def validate(self, token, *, allowed_lease_roles=None, allowed_auth_roles=None, touch: bool = True):
        code, data = self._cli.request('POST', '/lease/validate', {
            'token': token,
            'allowed_lease_roles': list(allowed_lease_roles) if allowed_lease_roles is not None else None,
            'allowed_auth_roles': list(allowed_auth_roles) if allowed_auth_roles is not None else None,
            'touch': bool(touch),
        })
        if code != 200:
            return False, None, str(data.get('error') or 'Arbiter 통신 실패')
        return bool(data.get('ok')), _to_record(data.get('record')), str(data.get('reason') or '')

    def renew(self, token, ttl_sec=None) -> bool:
        code, data = self._cli.request('POST', '/lease/renew', {'token': token, 'ttl_sec': ttl_sec})
        return code == 200 and bool(data.get('ok'))

    def release(self, token):
        code, data = self._cli.request('POST', '/lease/release', {'token': token})
        return (code == 200 and bool(data.get('ok'))), str(data.get('message') or ''), int(data.get('seq') or 0)

    def upgrade_role(self, token, new_role: str, owner_id=None, ttl_sec=None):
        code, data = self._cli.request('POST', '/lease/upgrade', {
            'token': token, 'new_role': new_role, 'owner_id': owner_id, 'ttl_sec': ttl_sec,
        })
        return (code == 200 and bool(data.get('ok'))), _to_record(data.get('record')), str(data.get('message') or '')


class RemoteGatewayProxy:
    """RobotGateway와 동일한 메서드를 제공하는 원격 Arbiter 프록시."""

    def __init__(self, base_url: str = 'http://127.0.0.1:8608'):
        self._cli = ArbiterClient(base_url=base_url)
        self.leases = RemoteLeaseProxy(self._cli)

    def _cmd(self, action: str, body: dict, *, motion: bool = False, timeout: Optional[float] = None) -> CommandResult:
        t_out = timeout if timeout is not None else (self._cli.motion_timeout if motion else self._cli.ctrl_timeout)
        code, data = self._cli.request('POST', f'/command/{action}', body, timeout=t_out)
        if code != 200:
            return CommandResult(False, str(data.get('error') or f'Arbiter 오류 ({code})'))
        return CommandResult(bool(data.get('ok')), str(data.get('message') or ''), dict(data.get('data') or {}))

    def status(self) -> dict:
        code, data = self._cli.request('GET', '/status')
        if code == 200:
            return data
        return {
            'speed_pct': None, 'estop_latched': True, 'estop_reason': 'Arbiter 연결 불가',
            'op_mode': 'manual', 'auto_owner': None, 'busy': False,
            'packml_state': 'ABORTED', 'safe_home_ok': False,
        }

    def audit_log(self, limit=30) -> list:
        code, data = self._cli.request('GET', f'/audit?limit={int(limit)}')
        return list(data.get('entries') or []) if code == 200 else []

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
        # 독립 Arbiter 내부 20 Hz 워치독 스레드가 직접 실행
        return {}

    def release_force_if_active(self):
        res = self._cmd('release_force_if_active', {})
        return bool(res.data.get('released'))

    def estop(self, owner='hmi', reason=None) -> CommandResult:
        return self._cmd('estop', {'owner': owner, 'reason': reason})

    def servo_off(self, owner='hmi', reason=None) -> CommandResult:
        return self._cmd('servo_off', {'owner': owner, 'reason': reason})

    def clear_estop(self, owner='hmi') -> CommandResult:
        return self._cmd('clear_estop', {'owner': owner})

    def reset_demo_estop(self, owner='hmi') -> CommandResult:
        return self._cmd('reset_demo_estop', {'owner': owner})

    def reset_safety(self, owner='hmi', robot_state=None) -> CommandResult:
        return self._cmd('reset_safety', {'owner': owner, 'robot_state': robot_state}, motion=True)

    def transition(self, owner='hmi', command='', reason=None, moving=False) -> CommandResult:
        code, data = self._cli.request(
            'POST', '/transition',
            {'owner': owner, 'command': command, 'reason': reason, 'moving': bool(moving)},
            timeout=15.0,
        )
        if code != 200:
            return CommandResult(False, str(data.get('error') or f'Arbiter 오류 ({code})'))
        return CommandResult(bool(data.get('ok')), str(data.get('message') or ''), dict(data.get('data') or {}))

    def step_jog(self, owner='hmi', dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base',
                 drx=0.0, dry=0.0) -> CommandResult:
        return self._cmd('step_jog', {
            'owner': owner, 'dx': dx, 'dy': dy, 'dz': dz,
            'drx': drx, 'dry': dry, 'drz': drz, 'vel': vel, 'coord_ref': coord_ref,
        }, motion=True)

    def jog_hold(self, owner='hmi', *, axis=6, ref=0, speed_pct=20.0, deadman_pressed=False, seq=0, session_key=None) -> CommandResult:
        return self._cmd('jog_hold', {
            'owner': owner, 'axis': axis, 'ref': ref, 'speed_pct': speed_pct,
            'deadman_pressed': bool(deadman_pressed), 'seq': seq, 'session_key': session_key,
        }, timeout=self._cli.jog_timeout)

    def retract_z(self, owner='hmi', dz=50.0, vel=30.0) -> CommandResult:
        return self._cmd('retract_z', {'owner': owner, 'dz': dz, 'vel': vel}, motion=True)

    def move_home(self, owner='hmi', current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        return self._cmd('move_home', {'owner': owner, 'current_z': current_z, 'safe_z': safe_z, 'vel_j': vel_j}, motion=True)

    def set_robot_mode(self, owner='hmi', mode='auto', moving=False) -> CommandResult:
        return self._cmd('set_robot_mode', {'owner': owner, 'mode': mode, 'moving': bool(moving)})

    def set_speed(self, owner='hmi', percent=100) -> CommandResult:
        return self._cmd('set_speed', {'owner': owner, 'percent': percent})

    def gripper(self, owner='hmi', action='open', caller='manual') -> CommandResult:
        return self._cmd('gripper', {'owner': owner, 'action': action, 'caller': caller})

    def acquire_auto_lease(self, owner='fsm', token=None, ttl_sec=None) -> CommandResult:
        return self._cmd('acquire_auto_lease', {'owner': owner, 'token': token, 'ttl_sec': ttl_sec})

    def release_auto_lease(self, owner='fsm', token=None, keep_manual=False) -> CommandResult:
        return self._cmd('release_auto_lease', {'owner': owner, 'token': token, 'keep_manual': bool(keep_manual)})

    def move_line(self, owner='fsm', pos=None, vel=60.0, acc=80.0, coord_ref='base',
                  mode='abs', user_coord_id=None, caller='auto') -> CommandResult:
        return self._cmd('move_line', {
            'owner': owner, 'pos': pos, 'vel': vel, 'acc': acc,
            'coord_ref': coord_ref, 'mode': mode, 'user_coord_id': user_coord_id, 'caller': caller,
        }, motion=True)

    def move_joint(self, owner='fsm', pos_deg=None, vel=30.0, acc=40.0, mode='abs', caller='auto') -> CommandResult:
        return self._cmd('move_joint', {
            'owner': owner, 'pos_deg': pos_deg, 'vel': vel, 'acc': acc, 'mode': mode, 'caller': caller,
        }, motion=True)

    def move_joint_path(self, owner='fsm', waypoints_deg=None, vel=30.0, acc=40.0,
                        caller='auto', check_start=True) -> CommandResult:
        return self._cmd('move_joint_path', {
            'owner': owner, 'waypoints_deg': waypoints_deg, 'vel': vel, 'acc': acc,
            'caller': caller, 'check_start': bool(check_start),
        }, motion=True)

    def follow_joint_path(self, owner='planner', path_deg=(), vel=20.0, acc=40.0,
                          caller='auto', check_start=True) -> CommandResult:
        return self._cmd('follow_joint_path', {
            'owner': owner, 'path_deg': path_deg, 'vel': vel, 'acc': acc,
            'caller': caller, 'check_start': bool(check_start),
        }, motion=True)

    def force_control(self, owner='fsm', enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0, caller='auto') -> CommandResult:
        return self._cmd('force_control', {
            'owner': owner, 'enable': bool(enable), 'f_target': f_target, 'f_dir': f_dir,
            'stiffness': stiffness, 'coord_ref': coord_ref, 'user_coord_id': user_coord_id,
            'mod': mod, 'caller': caller,
        })
