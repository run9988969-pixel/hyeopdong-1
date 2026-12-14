"""웹 HMI 우선순위 제어권(Priority Control Gate) 및 PIN 인증 모듈.

우선순위:
  1순위: E-STOP (제어권 무관, 메인 PC 로컬 또는 제어권자 최우선 실행)
  2순위: 관리자(admin) — 작업자가 반납 없이 자리 비웠을 때만 비상 제어권 회수 가능
  3순위: 작업자(operator, 1명) — 동일 3순위끼리는 강제 인수 불가(409), 반납 또는 무조작 타임아웃 후 인계
  4순위: 관전자(viewer) — 인증 없이 실시간 보기 전용

상태 변경마다 단조 증가 번호(seq)를 올려 브라우저가 지연된 과거 SSE 패킷을 무시할 수 있게 한다.
"""
import secrets
import threading
import time

ROLES = ('operator', 'admin')


class ControlGate:
    def __init__(self, enabled=False, pin=None, admin_pin=None, allow_local_auto=True,
                 idle_timeout_sec=300.0):
        self.enabled = bool(enabled)
        self.allow_local_auto = bool(allow_local_auto)
        self.idle_timeout_sec = float(idle_timeout_sec)
        if self.enabled:
            self.pin = str(pin) if pin is not None and str(pin) != '' else f'{secrets.randbelow(10000):04d}'
            self.admin_pin = (str(admin_pin) if admin_pin is not None and str(admin_pin) != ''
                              else f'9{self.pin}' if len(self.pin) <= 4 else f'{self.pin}9')
        else:
            self.pin = None
            self.admin_pin = None
        self._lock = threading.Lock()
        self._token = None
        self._owner = None
        self._role = None
        self._seq = 0
        self._last_active = 0.0

    def _expire_if_idle_locked(self):
        if self._owner is not None and self.idle_timeout_sec > 0:
            if time.monotonic() - self._last_active > self.idle_timeout_sec:
                self._token = None
                self._owner = None
                self._role = None
                self._seq += 1

    @property
    def owner(self):
        with self._lock:
            self._expire_if_idle_locked()
            return self._owner

    @property
    def role(self):
        with self._lock:
            self._expire_if_idle_locked()
            return self._role

    @property
    def seq(self):
        with self._lock:
            return self._seq

    def hints(self):
        """테스트 단계에서 웹 모달에 직관적으로 보여줄 역할/PIN 안내."""
        if not self.enabled:
            return {}
        return {
            'operator_hint': f'작업자 PIN: {self.pin} (단일 제어권, 타 작업자 강제 인수 불가)',
            'admin_hint': f'관리자 PIN: {self.admin_pin} (비상 시 타 작업자 제어권 회수 가능)',
            'local_hint': '메인 PC(localhost)에서는 빈 PIN으로도 바로 획득 가능' if self.allow_local_auto else '',
        }

    def status(self):
        with self._lock:
            self._expire_if_idle_locked()
            return {
                'enabled': self.enabled,
                'locked': self._owner is not None,
                'owner': self._owner,
                'role': self._role,
                'seq': self._seq,
            }

    def acquire(self, pin='', operator='operator', role='operator', is_local=False, force=False):
        """제어권을 요청한다. → (status_code, ok, token_or_None, message, seq)"""
        if not self.enabled:
            return 403, False, None, '제어 기능이 비활성 상태입니다 (--enable-control 필요)', self.seq

        req_role = str(role or 'operator').strip().lower()
        if req_role not in ROLES:
            req_role = 'operator'

        pin_str = '' if pin is None else str(pin).strip()
        local_bypass = is_local and self.allow_local_auto and pin_str == ''

        if not local_bypass:
            expected_pin = self.admin_pin if req_role == 'admin' else self.pin
            if not expected_pin or not secrets.compare_digest(pin_str, expected_pin):
                label = '관리자' if req_role == 'admin' else '작업자'
                return 403, False, None, f'{label} PIN이 일치하지 않습니다', self.seq

        op = (str(operator).strip() or ('admin' if req_role == 'admin' else 'operator'))[:32]
        with self._lock:
            self._expire_if_idle_locked()
            if self._owner is not None:
                # 3순위(작업자)끼리는 강제 인수 불가! 오직 2순위(관리자)의 명시적 비상 회수만 허용
                if req_role != 'admin' or not force:
                    msg = f'현재 {self._owner}({self._role})이(가) 제어 중입니다'
                    if req_role != 'admin':
                        msg += ' — 반납 후 획득하거나 관리자 비상 회수를 사용하세요'
                    return 409, False, None, msg, self._seq

            self._token = secrets.token_hex(16)
            self._owner = op
            self._role = req_role
            self._seq += 1
            self._last_active = time.monotonic()
            tag = '관리자' if req_role == 'admin' else '작업자'
            action_txt = '비상 회수 후 제어권 획득' if force else '제어권 획득'
            return 200, True, self._token, f'{action_txt} ({op} / {tag})', self._seq

    def release(self, token):
        with self._lock:
            self._expire_if_idle_locked()
            if self._token and token and secrets.compare_digest(str(token), self._token):
                prev = self._owner
                self._token = None
                self._owner = None
                self._role = None
                self._seq += 1
                return True, f'제어권 반납 ({prev})', self._seq
            return False, '반납할 제어권이 없거나 토큰이 일치하지 않습니다', self._seq

    def touch(self, token):
        """브라우저 접속 유지(Heartbeat) 시 만료 타이머를 연장한다. → bool"""
        if not self.enabled or not token:
            return False
        with self._lock:
            self._expire_if_idle_locked()
            if self._token and secrets.compare_digest(str(token), self._token):
                self._last_active = time.monotonic()
                return True
        return False

    def verify(self, token, is_local=False, allow_local_estop=False):
        """쓰기 API 요청의 권한을 검증한다. → (ok, reason)"""
        if not self.enabled:
            return False, '제어 기능이 비활성 상태입니다'
        if allow_local_estop and is_local:
            return True, '로컬 E-STOP 허용'
        with self._lock:
            self._expire_if_idle_locked()
            if self._token and token and secrets.compare_digest(str(token), self._token):
                self._last_active = time.monotonic()
                return True, 'OK'
        return False, '제어권을 먼저 획득하세요'
