"""팀원 노트북 · 단위테스트용 경량 HTTP RobotGateway 클라이언트 (Python 표준 라이브러리 전용).

개발·단위테스트 단계에서는 이 클라이언트로 메인 PC 웹 서버(:8609)의
station.yaml 조회 · 상태 조회 · AUTO 권한 · 기본 모션/궤적/힘제어/그리퍼 API를 호출하고,
최종 통합 단계에서는 동일한 메서드 이름의 로컬 RobotGateway로 그대로 교체할 수 있다.
"""
from contextlib import contextmanager
import json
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
    """메인 PC 웹 HMI 서버의 /api/gateway/* 및 /api/station · /api/state 클라이언트."""

    def __init__(self, base_url='http://127.0.0.1:8609', pin='', operator='dev_client',
                 role='operator', timeout=35.0):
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

    def _post_cmd(self, path, body=None, raise_on_lock=True) -> CommandResult:
        code, res = self._request('POST', path, body=body if body is not None else {})
        ok = (200 <= code < 300) and bool(res.get('ok', True))
        msg = res.get('message') or res.get('error') or ('OK' if ok else f'HTTP {code}')
        data = res.get('data') if isinstance(res.get('data'), dict) else {}
        if code == 423 and raise_on_lock:
            raise GatewayLockedError(code, msg, data=data)
        return CommandResult(ok, msg, data)

    # ---- 조회 API (제어권 불필요) ------------------------------------------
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

    # ---- 제어권 · AUTO Lease 세션 -----------------------------------------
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

    def acquire_auto_lease(self, owner=None) -> CommandResult:
        who = str(owner or self.operator)
        res = self._post_cmd('/api/auto/acquire', {'owner': who})
        if res.ok:
            self._lease_owner = who
        return res

    def release_auto_lease(self, owner=None) -> CommandResult:
        who = str(owner or self._lease_owner or self.operator)
        res = self._post_cmd('/api/auto/release', {'owner': who}, raise_on_lock=False)
        if res.ok:
            self._lease_owner = None
        return res

    @contextmanager
    def auto_session(self, task_name=None, force=False):
        """제어권 + AUTO Lease를 획득하고 블록 종료/예외 시 안전하게 반납한다."""
        acquired_ctrl = False
        if not self.token:
            self.acquire_control(force=force)
            acquired_ctrl = True
        lease_owner = str(task_name or self.operator)
        res = self.acquire_auto_lease(owner=lease_owner)
        if not res.ok:
            if acquired_ctrl:
                self.release_control()
            raise GatewayError(400, res.message, res.data)
        try:
            yield self
        finally:
            try:
                self.release_auto_lease(owner=lease_owner)
            finally:
                if acquired_ctrl:
                    self.release_control()

    # ---- 범용 실행 프리미티브 (로컬 RobotGateway와 동일 인터페이스) --------
    def _owner_arg(self):
        return self._lease_owner or self.operator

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

    def gripper(self, action='open') -> CommandResult:
        return self._post_cmd('/api/gateway/gripper', {'owner': self._owner_arg(), 'action': action})

    def estop(self) -> CommandResult:
        return self._post_cmd('/api/estop', {}, raise_on_lock=False)

    def clear_estop(self) -> CommandResult:
        return self._post_cmd('/api/estop/clear', {}, raise_on_lock=False)

    def reset_safety(self) -> CommandResult:
        return self._post_cmd('/api/manual/reset_safety', {}, raise_on_lock=False)
