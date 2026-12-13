"""웹 HMI 제어권(Single Operator Lock) 및 PIN 인증 게이트.

- 기본(enabled=False): 모든 쓰기 요청 차단 (읽기 전용).
- 활성(enabled=True): PIN 확인 후 단일 작업자(owner)에게만 세션 토큰 발급.
- 다른 작업자가 제어 중이면 409 충돌로 거절(명시적 force 인수 시에만 전환).
- 메인 PC(localhost)의 E-STOP은 안전을 위해 잠금 해제 전에도 허용 가능.
"""
import secrets
import threading


class ControlGate:
    def __init__(self, enabled=False, pin=None, allow_local_auto=True):
        self.enabled = bool(enabled)
        self.allow_local_auto = bool(allow_local_auto)
        if self.enabled:
            self.pin = str(pin) if pin is not None and str(pin) != '' else f'{secrets.randbelow(10000):04d}'
        else:
            self.pin = None
        self._lock = threading.Lock()
        self._token = None
        self._owner = None

    @property
    def owner(self):
        with self._lock:
            return self._owner

    def status(self):
        with self._lock:
            return {
                'enabled': self.enabled,
                'locked': self._owner is not None,
                'owner': self._owner,
            }

    def acquire(self, pin='', operator='operator', is_local=False, force=False):
        """제어권을 요청한다. → (status_code, ok, token_or_None, message)"""
        if not self.enabled:
            return 403, False, None, '제어 기능이 비활성 상태입니다 (--enable-control로 실행 필요)'

        pin_str = '' if pin is None else str(pin).strip()
        local_bypass = is_local and self.allow_local_auto and pin_str == ''
        if not local_bypass:
            if not self.pin or not secrets.compare_digest(pin_str, self.pin):
                return 403, False, None, 'PIN이 일치하지 않습니다'

        op = (str(operator).strip() or 'operator')[:32]
        with self._lock:
            if self._owner is not None and self._owner != op and not force:
                return 409, False, None, f'다른 작업자({self._owner})가 제어 중입니다'
            self._token = secrets.token_hex(16)
            self._owner = op
            return 200, True, self._token, f'제어권 획득 ({op})'

    def release(self, token):
        with self._lock:
            if self._token and token and secrets.compare_digest(str(token), self._token):
                prev = self._owner
                self._token = None
                self._owner = None
                return True, f'제어권 반납 ({prev})'
            return False, '반납할 제어권이 없거나 토큰이 일치하지 않습니다'

    def verify(self, token, is_local=False, allow_local_estop=False):
        """쓰기 API 요청의 권한을 검증한다. → (ok, reason)"""
        if not self.enabled:
            return False, '제어 기능이 비활성 상태입니다'
        if allow_local_estop and is_local:
            return True, '로컬 E-STOP 허용'
        with self._lock:
            if self._token and token and secrets.compare_digest(str(token), self._token):
                return True, 'OK'
        return False, '제어 잠금을 먼저 해제하세요'
