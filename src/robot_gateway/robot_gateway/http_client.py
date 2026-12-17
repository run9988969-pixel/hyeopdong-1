"""팀원 노트북 · 단위테스트 · 자동 공정용 경량 HTTP RobotGateway v2 클라이언트 (Python 표준 라이브러리 전용).

v2 특징:
  - 단일 제어권 토큰(/api/lease/acquire, /api/lease/renew, /api/lease/release) + 백그라운드 Heartbeat 스레드
  - dev_session(task_name, ttl_sec=15.0) & auto_session(task_name, ttl_sec=10.0) 컨텍스트 매니저
  - follow_joint_path() 팀원 호환 별칭 & transition() PackML 전이 메서드
  - 타임아웃 계층 정합화: 드라이버(60s) < 내부 Arbiter 프록시(70s) < GatewayClient(75s)
"""
from contextlib import contextmanager
import json
import threading
import urllib.error
import urllib.parse
import urllib.request

from .backend import CommandResult


class GatewayError(RuntimeError):
    """RobotGateway 원격 요청 실패 예외."""

    def __init__(self, status_code, message, data=None):
        super().__init__(message)
        self.status_code = int(status_code)
        self.message = str(message)
        self.data = data or {}


class GatewayLockedError(GatewayError):
    """HTTP 423: E-STOP 잠금 또는 AUTO/MANUAL 모드 충돌로 명령이 거부된 예외."""


class GatewayClient:
    """메인 PC 웹 HMI 서버(:8609)의 /api/gateway/* · /api/lease/* · /api/transition 클라이언트."""

    def __init__(self, base_url='http://127.0.0.1:8609', pin='', operator='dev_client',
                 role='operator', timeout=75.0):
        self.base_url = str(base_url).rstrip('/')
        self.pin = str(pin or '')
        self.operator = str(operator or 'dev_client')
        self.role = str(role or 'operator')
        self.timeout = float(timeout)
        self.token = None
        self._lease_owner = None

    def _headers(self, extra=None):
        h = {'X-Monitor': '1'}
        if self.token:
            h['X-Control-Token'] = self.token
        if extra:
            h.update(extra)
        return h

    def _request(self, method, path, body=None, timeout=None):
        url = self.base_url + path
        data = None
        hdrs = self._headers()
        if body is not None:
            data = json.dumps(body, ensure_ascii=False).encode('utf-8')
            hdrs['Content-Type'] = 'application/json'
        req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as resp:
                raw = resp.read().decode('utf-8')
                return resp.status, (json.loads(raw) if raw else {})
        except urllib.error.HTTPError as e:
            raw = e.read().decode('utf-8', errors='replace')
            try:
                parsed = json.loads(raw) if raw else {}
            except ValueError:
                parsed = {'error': raw or str(e)}
            return e.code, parsed

    def _post_cmd(self, path, body=None, raise_on_lock=True, timeout=None) -> CommandResult:
        code, res = self._request('POST', path, body=body if body is not None else {}, timeout=timeout)
        ok = (200 <= code < 300) and bool(res.get('ok', True))
        msg = res.get('message') or res.get('error') or ('OK' if ok else f'HTTP {code}')
        data = res.get('data') if isinstance(res.get('data'), dict) else {}
        if code == 423 and raise_on_lock:
            raise GatewayLockedError(code, msg, data=data)
        return CommandResult(ok, msg, data)

    # ---- 조회 API ----------------------------------------------------------
    def get_state(self) -> dict:
        code, res = self._request('GET', '/api/state', timeout=5.0)
        if code != 200:
            raise GatewayError(code, res.get('error') or f'/api/state 실패 ({code})')
        return res

    def get_station(self, filename=None) -> dict:
        q = f'?file={urllib.parse.quote(str(filename))}' if filename else ''
        code, res = self._request('GET', f'/api/station{q}', timeout=5.0)
        if code != 200:
            raise GatewayError(code, res.get('error') or f'/api/station 실패 ({code})')
        return res

    # ---- 단일 Lease · Heartbeat 세션 API (v2) ------------------------------
    def acquire_lease(self, lease_role='DEV', client_id=None, ttl_sec=None, preempt=False) -> str:
        who = str(client_id or self.operator)
        body = {
            'pin': self.pin,
            'client_id': who,
            'auth_role': self.role,
            'lease_role': str(lease_role).upper(),
            'preempt': bool(preempt),
        }
        if ttl_sec is not None:
            body['ttl_sec'] = float(ttl_sec)
        code, res = self._request('POST', '/api/lease/acquire', body=body, timeout=5.0)
        if code != 200 or not res.get('ok') or not res.get('token'):
            raise GatewayError(code, res.get('message') or res.get('error') or 'Lease 획득 실패')
        self.token = res['token']
        self._lease_owner = who
        return self.token

    def renew_lease(self, ttl_sec=None) -> bool:
        if not self.token:
            return False
        body = {'ttl_sec': float(ttl_sec)} if ttl_sec is not None else {}
        code, res = self._request('POST', '/api/lease/renew', body=body, timeout=5.0)
        return code == 200 and bool(res.get('ok', False))

    def release_lease(self) -> bool:
        if not self.token:
            return True
        code, _ = self._request('POST', '/api/lease/release', body={}, timeout=5.0)
        self.token = None
        self._lease_owner = None
        return code == 200

    # ---- 하위 호환 제어권 · AUTO Lease 메서드 ------------------------------
    def acquire_control(self, force=False) -> str:
        code, res = self._request('POST', '/api/control/acquire', body={
            'pin': self.pin, 'operator': self.operator, 'role': self.role, 'force': bool(force),
        }, timeout=5.0)
        if code != 200 or not res.get('ok') or not res.get('token'):
            raise GatewayError(code, res.get('message') or res.get('error') or '제어권 획득 실패')
        self.token = res['token']
        return self.token

    def release_control(self) -> bool:
        if not self.token:
            return True
        code, _ = self._request('POST', '/api/control/release', timeout=5.0)
        self.token = None
        return code == 200

    def acquire_auto_lease(self, owner=None, ttl_sec=None) -> CommandResult:
        who = str(owner or self.operator)
        body = {'owner': who}
        if ttl_sec is not None:
            body['ttl_sec'] = float(ttl_sec)
        res = self._post_cmd('/api/auto/acquire', body, timeout=5.0)
        if res.ok:
            self._lease_owner = who
        return res

    def release_auto_lease(self, owner=None) -> CommandResult:
        who = str(owner or self._lease_owner or self.operator)
        res = self._post_cmd('/api/auto/release', {'owner': who}, raise_on_lock=False, timeout=5.0)
        if res.ok:
            self._lease_owner = None
        return res

    def _start_heartbeat(self, ttl_sec: float):
        stop_evt = threading.Event()
        interval = max(0.05, float(ttl_sec) / 3.0)

        def _beat():
            while not stop_evt.wait(interval):
                try:
                    self.renew_lease(ttl_sec=ttl_sec)
                except Exception:
                    pass

        t = threading.Thread(target=_beat, daemon=True)
        t.start()
        return stop_evt, t

    @contextmanager
    def dev_session(self, task_name=None, ttl_sec=15.0, preempt=False):
        """DEV Lease 획득 + 백그라운드 Heartbeat(ttl/3) + 종료 시 자동 반납."""
        who = str(task_name or self.operator)
        self.acquire_lease(lease_role='DEV', client_id=who, ttl_sec=ttl_sec, preempt=preempt)
        stop_evt, th = self._start_heartbeat(ttl_sec)
        try:
            yield self
        finally:
            stop_evt.set()
            th.join(timeout=1.0)
            self.release_lease()

    @contextmanager
    def auto_session(self, task_name=None, force=False, ttl_sec=10.0):
        """제어권 + AUTO Lease 획득 + 백그라운드 Heartbeat(ttl/3) + 종료 시 자동 반납."""
        acquired_ctrl = False
        if not self.token:
            self.acquire_control(force=force)
            acquired_ctrl = True
        lease_owner = str(task_name or self.operator)
        res = self.acquire_auto_lease(owner=lease_owner, ttl_sec=ttl_sec)
        if not res.ok:
            if acquired_ctrl:
                self.release_control()
            raise GatewayError(400, res.message, res.data)
        stop_evt, th = self._start_heartbeat(ttl_sec)
        try:
            yield self
        finally:
            stop_evt.set()
            th.join(timeout=1.0)
            try:
                self.release_auto_lease(owner=lease_owner)
            finally:
                if acquired_ctrl:
                    self.release_control()

    # ---- PackML 전이 및 범용 실행 프리미티브 -------------------------------
    def _owner_arg(self):
        return self._lease_owner or self.operator

    def transition(self, command: str, reason=None) -> CommandResult:
        body = {'command': str(command)}
        if reason is not None:
            body['reason'] = str(reason)
        return self._post_cmd('/api/transition', body, raise_on_lock=False, timeout=10.0)

    def move_line(self, pos, vel=60.0, acc=80.0, coord_ref='base', mode='abs', user_coord_id=None) -> CommandResult:
        return self._post_cmd('/api/gateway/move_line', {
            'owner': self._owner_arg(),
            'pos': list(pos), 'vel': float(vel), 'acc': float(acc),
            'coord_ref': coord_ref, 'mode': mode, 'user_coord_id': user_coord_id,
        })

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        return self._post_cmd('/api/gateway/move_joint', {
            'owner': self._owner_arg(),
            'pos_deg': list(pos_deg), 'vel': float(vel), 'acc': float(acc), 'mode': mode,
        })

    def move_joint_path(self, waypoints_deg, vel=30.0, acc=40.0) -> CommandResult:
        return self._post_cmd('/api/gateway/move_joint_path', {
            'owner': self._owner_arg(),
            'waypoints_deg': [list(wp) for wp in waypoints_deg],
            'vel': float(vel), 'acc': float(acc),
        })

    def follow_joint_path(self, path_deg, vel=20.0, acc=40.0) -> CommandResult:
        """팀원 MoveIt 경로 실행 호환 별칭 (2~100점, 출발 자세 <= 2° 검증)."""
        return self._post_cmd('/api/gateway/follow_joint_path', {
            'owner': self._owner_arg(),
            'path_deg': [list(wp) for wp in path_deg],
            'vel': float(vel), 'acc': float(acc),
        })

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0) -> CommandResult:
        return self._post_cmd('/api/gateway/force', {
            'owner': self._owner_arg(),
            'enable': bool(enable),
            'f_target': None if f_target is None else list(f_target),
            'f_dir': None if f_dir is None else list(f_dir),
            'stiffness': None if stiffness is None else list(stiffness),
            'coord_ref': coord_ref, 'user_coord_id': user_coord_id, 'mod': int(mod),
        })

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        return self._post_cmd(
            '/api/gateway/force_down',
            {
                'owner': self._owner_arg(),
                'push_n': float(push_n),
                'threshold_n': float(threshold_n),
                'hold_sec': float(hold_sec),
                'timeout_sec': float(timeout_sec),
                'min_travel_mm': float(min_travel_mm),
                'stiffness': None if stiffness is None else list(stiffness),
            },
            timeout=max(self.timeout, float(timeout_sec) + 15.0),
        )

    def wiggle_place(
        self,
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp=None,
        period=None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness=None,
    ) -> CommandResult:
        return self._post_cmd(
            '/api/gateway/wiggle_place',
            {
                'owner': self._owner_arg(),
                'target_z_max_mm': float(target_z_max_mm),
                'push_n': float(push_n),
                'amp': None if amp is None else list(amp),
                'period': None if period is None else list(period),
                'timeout_sec': float(timeout_sec),
                'periodic_ref': str(periodic_ref or 'tool'),
                'stiffness': None if stiffness is None else list(stiffness),
            },
            timeout=max(self.timeout, float(timeout_sec) + 15.0),
        )

    def slide_to(
        self,
        target_pose_base,
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness=None,
    ) -> CommandResult:
        return self._post_cmd(
            '/api/gateway/slide_to',
            {
                'owner': self._owner_arg(),
                'target_pose_base': [float(v) for v in target_pose_base[:6]],
                'vel': float(vel),
                'force_limit_n': float(force_limit_n),
                'push_n': float(push_n),
                'timeout_sec': float(timeout_sec),
                'stiffness': None if stiffness is None else list(stiffness),
            },
            timeout=max(self.timeout, float(timeout_sec) + 15.0),
        )

    def gripper(self, action='open') -> CommandResult:
        return self._post_cmd('/api/gateway/gripper', {'owner': self._owner_arg(), 'action': action})

    def estop(self) -> CommandResult:
        return self._post_cmd('/api/estop', {}, raise_on_lock=False, timeout=5.0)

    def clear_estop(self) -> CommandResult:
        return self._post_cmd('/api/estop/clear', {}, raise_on_lock=False, timeout=5.0)

    def reset_safety(self) -> CommandResult:
        return self._post_cmd('/api/manual/reset_safety', {}, raise_on_lock=False, timeout=10.0)
