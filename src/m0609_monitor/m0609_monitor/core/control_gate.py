"""웹 HMI 우선순위 제어권(ControlGate) · PIN/RBAC 인증 · 단일 LeaseManager 통합 모듈.

단일 토큰 원칙:
  ControlGate는 PIN 및 역할 인증(Authentication/RBAC)만 수행하고,
  통과 시 공유 LeaseManager가 단일 X-Control-Token을 발급·검증한다.
"""
import secrets
from typing import Optional, Tuple

from robot_gateway.lease import LeaseManager, LeaseRecord

ROLES = ('operator', 'admin')


class ControlGate:
    def __init__(self, enabled=False, pin=None, admin_pin=None, dev_pin=None,
                 allow_local_auto=True, idle_timeout_sec=300.0, lease_manager=None):
        self.enabled = bool(enabled)
        self.allow_local_auto = bool(allow_local_auto)
        self.idle_timeout_sec = float(idle_timeout_sec)
        if self.enabled:
            self.pin = str(pin) if pin is not None and str(pin) != '' else f'{secrets.randbelow(10000):04d}'
            self.admin_pin = (str(admin_pin) if admin_pin is not None and str(admin_pin) != ''
                              else f'9{self.pin}' if len(self.pin) <= 4 else f'{self.pin}9')
            self.dev_pin = str(dev_pin) if dev_pin is not None and str(dev_pin) != '' else None
        else:
            self.pin = None
            self.admin_pin = None
            self.dev_pin = None
        self.leases = lease_manager if lease_manager is not None else LeaseManager()

    def bind_lease_manager(self, leases) -> None:
        """RobotGateway(또는 RemoteGatewayProxy)의 단일 LeaseManager와 바인딩한다."""
        self.leases = leases

    @property
    def owner(self):
        rec = self.leases.current
        return rec.owner_id if rec else None

    @property
    def role(self):
        rec = self.leases.current
        return rec.auth_role if rec else None

    @property
    def seq(self):
        return self.leases.seq

    def hints(self):
        """테스트 단계에서 웹 모달에 직관적으로 보여줄 역할/PIN 안내."""
        if not self.enabled:
            return {}
        return {
            'operator_hint': f'작업자 PIN: {self.pin} (단일 제어권, 타 작업자 강제 인수 불가)',
            'admin_hint': f'관리자 PIN: {self.admin_pin} (비상 시 타 작업자 제어권 회수 · 설정 저장 가능)',
            'local_hint': '메인 PC(localhost)에서는 빈 PIN으로도 바로 획득 가능' if self.allow_local_auto else '',
        }

    def status(self):
        st = self.leases.status_dict()
        return {
            'enabled': self.enabled,
            'locked': st['locked'],
            'owner': st['owner'],
            'role': st['role'],
            'lease_role': st.get('lease_role'),
            'seq': st['seq'],
            'dev_enabled': st.get('dev_enabled', True),
            'ttl_remaining': st.get('ttl_remaining'),
        }

    def _check_pin(self, pin_str: str, req_role: str, lease_role: str, is_local: bool) -> Tuple[bool, str]:
        local_bypass = is_local and self.allow_local_auto and pin_str == ''
        if local_bypass:
            return True, 'OK'
        if req_role == 'admin':
            expected = self.admin_pin
            label = '관리자'
        elif lease_role == 'DEV' and self.dev_pin:
            expected = self.dev_pin
            label = 'DEV'
        else:
            expected = self.pin
            label = '작업자'
        if not expected or not secrets.compare_digest(pin_str, expected):
            return False, f'{label} PIN이 일치하지 않습니다'
        return True, 'OK'

    def acquire(self, pin='', operator='operator', role='operator', is_local=False, force=False):
        """기존 웹 HMI 호환 제어권 획득(/api/control/acquire). -> (status_code, ok, token, msg, seq)"""
        if not self.enabled:
            return 403, False, None, '제어 기능이 비활성 상태입니다 (--enable-control 필요)', self.seq

        req_role = str(role or 'operator').strip().lower()
        if req_role not in ROLES:
            req_role = 'operator'
        pin_str = '' if pin is None else str(pin).strip()
        ok_pin, msg_pin = self._check_pin(pin_str, req_role, 'HMI_MANUAL', is_local)
        if not ok_pin:
            return 403, False, None, msg_pin, self.seq

        op = (str(operator).strip() or ('admin' if req_role == 'admin' else 'operator'))[:32]
        code, ok, rec, msg = self.leases.acquire(
            owner_id=op,
            role='HMI_MANUAL',
            auth_role=req_role,
            ttl_sec=self.idle_timeout_sec,
            preempt=bool(force),
        )
        return code, ok, (rec.token if rec else None), msg, self.seq

    def acquire_lease(
        self,
        *,
        pin='',
        client_id='operator',
        auth_role='operator',
        lease_role='HMI_MANUAL',
        ttl_sec=None,
        preempt=False,
        is_local=False,
    ):
        """v2 단일 제어권 획득(/api/lease/acquire). -> (status_code, ok, LeaseRecord|None, msg, seq)"""
        if not self.enabled:
            return 403, False, None, '제어 기능이 비활성 상태입니다 (--enable-control 필요)', self.seq

        req_auth = str(auth_role or 'operator').strip().lower()
        if req_auth not in ROLES:
            req_auth = 'operator'
        req_lease = str(lease_role or 'HMI_MANUAL').strip().upper()
        if preempt and req_auth != 'admin':
            return 403, False, None, '강제 선점(preempt=true)은 관리자(admin) 전용입니다', self.seq

        pin_str = '' if pin is None else str(pin).strip()
        ok_pin, msg_pin = self._check_pin(pin_str, req_auth, req_lease, is_local)
        if not ok_pin:
            return 403, False, None, msg_pin, self.seq

        op = (str(client_id).strip() or req_auth)[:32]
        eff_ttl = ttl_sec
        if eff_ttl is None and req_lease == 'HMI_MANUAL' and self.idle_timeout_sec > 0.0:
            eff_ttl = self.idle_timeout_sec
        code, ok, rec, msg = self.leases.acquire(
            owner_id=op,
            role=req_lease,
            auth_role=req_auth,
            ttl_sec=eff_ttl,
            preempt=bool(preempt),
        )
        return code, ok, rec, msg, self.seq

    def release(self, token):
        return self.leases.release(token)

    def touch(self, token, ttl_sec=None):
        """브라우저 Heartbeat 또는 /api/lease/renew 시 만료 타이머를 연장한다."""
        if not self.enabled or not token:
            return False
        eff_ttl = ttl_sec
        if eff_ttl is None and self.idle_timeout_sec > 0.0:
            cur = self.leases.current
            if cur is not None and cur.role == 'HMI_MANUAL':
                eff_ttl = self.idle_timeout_sec
        return self.leases.renew(token, ttl_sec=eff_ttl)

    def verify_role(
        self,
        token,
        *,
        allowed_roles=('operator', 'admin', 'system'),
        is_local=False,
        allow_local_estop=False,
        touch=True,
    ) -> Tuple[bool, int, str, Optional[LeaseRecord]]:
        """토큰과 역할 권한을 검증한다. -> (ok, http_code, reason, LeaseRecord|None)"""
        if not self.enabled:
            return False, 403, '제어 기능이 비활성 상태입니다', None
        if allow_local_estop and is_local:
            return True, 200, '로컬 E-STOP 허용', self.leases.current
        ok, rec, reason = self.leases.validate(
            token,
            allowed_auth_roles=tuple(allowed_roles) if allowed_roles is not None else None,
            touch=touch,
        )
        return ok, (200 if ok else 403), reason, rec

    def verify(self, token, is_local=False, allow_local_estop=False):
        """기존 쓰기 API 호환 검증. -> (ok, reason)"""
        ok, _, reason, _ = self.verify_role(
            token, is_local=is_local, allow_local_estop=allow_local_estop, touch=True,
        )
        return ok, reason
