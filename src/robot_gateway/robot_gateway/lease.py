"""단일 제어권 토큰(Single Authority Token) · TTL · 선점 관리 모듈 (순수 Python)."""
from dataclasses import dataclass
import secrets
import threading
import time
from typing import Optional, Tuple

LEASE_ROLES = ('AUTO', 'DEV', 'HMI_MANUAL')
DEFAULT_TTL = {
    'AUTO': 10.0,
    'DEV': 20.0,
    'HMI_MANUAL': 30.0,
}
TTL_BOUNDS = {
    'AUTO': (0.05, 60.0),
    'DEV': (0.05, 120.0),
    'HMI_MANUAL': (0.05, 3600.0),
}


@dataclass
class LeaseRecord:
    owner_id: str
    role: str              # 'AUTO' | 'DEV' | 'HMI_MANUAL'
    auth_role: str         # 'operator' | 'admin' | 'system'
    token: str
    seq: int
    acquired_at: float
    expires_at: Optional[float]   # None이면 만료 없음(ttl_sec == 0)
    ttl_sec: float = 30.0


class LeaseManager:
    """웹 작업자(HMI_MANUAL), 자동 공정(AUTO), 개발자(DEV)의 단일 제어권을 중재한다."""

    def __init__(self, dev_enabled: bool = True):
        self._lock = threading.RLock()
        self._current: Optional[LeaseRecord] = None
        self._seq: int = 0
        self.dev_enabled: bool = bool(dev_enabled)

    @property
    def seq(self) -> int:
        with self._lock:
            return self._seq

    @property
    def current(self) -> Optional[LeaseRecord]:
        with self._lock:
            self._expire_locked(time.monotonic())
            return self._current

    def _clamp_ttl(self, role: str, ttl_sec: Optional[float]) -> float:
        if ttl_sec is None:
            return DEFAULT_TTL[role]
        val = float(ttl_sec)
        if val <= 0.0 and role == 'HMI_MANUAL':
            return 0.0
        lo, hi = TTL_BOUNDS[role]
        return max(lo, min(hi, val))

    def _expire_locked(self, now: float) -> Optional[LeaseRecord]:
        rec = self._current
        if rec is not None and rec.expires_at is not None and now >= rec.expires_at:
            self._current = None
            self._seq += 1
            return rec
        return None

    def pop_expired(self, now: Optional[float] = None) -> Optional[LeaseRecord]:
        """만료된 Lease가 있으면 회수하고 해당 레코드를 반환한다."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            return self._expire_locked(t)

    def acquire(
        self,
        owner_id: str,
        role: str = 'HMI_MANUAL',
        auth_role: str = 'operator',
        ttl_sec: Optional[float] = None,
        preempt: bool = False,
        now: Optional[float] = None,
    ) -> Tuple[int, bool, Optional[LeaseRecord], str]:
        """단일 제어권 토큰을 발급한다. -> (http_code, ok, LeaseRecord|None, message)"""
        lease_role = str(role or 'HMI_MANUAL').strip().upper()
        if lease_role not in LEASE_ROLES:
            return 400, False, None, f'지원하지 않는 Lease 역할: {role}'
        a_role = str(auth_role or 'operator').strip().lower()
        t = time.monotonic() if now is None else float(now)

        with self._lock:
            self._expire_locked(t)
            if lease_role == 'DEV' and not self.dev_enabled and a_role != 'admin':
                return 403, False, None, 'DEV 모드가 비활성화되어 있습니다 (관리자 허용 필요)'

            if self._current is not None:
                can_preempt = bool(preempt) and a_role in ('admin', 'system')
                if not can_preempt:
                    cur = self._current
                    msg = f'현재 {cur.owner_id}({cur.auth_role}/{cur.role})이(가) 제어 중입니다'
                    if a_role != 'admin':
                        msg += ' — 반납 후 획득하거나 관리자 비상 회수를 사용하세요'
                    return 409, False, None, msg

            ttl = self._clamp_ttl(lease_role, ttl_sec)
            self._seq += 1
            rec = LeaseRecord(
                owner_id=str(owner_id or a_role)[:32],
                role=lease_role,
                auth_role=a_role,
                token=secrets.token_hex(16),
                seq=self._seq,
                acquired_at=t,
                expires_at=(t + ttl) if ttl > 0.0 else None,
                ttl_sec=ttl,
            )
            self._current = rec
            tag = '관리자' if a_role == 'admin' else ('시스템' if a_role == 'system' else '작업자')
            act = '비상 회수 후 제어권 획득' if preempt else '제어권 획득'
            return 200, True, rec, f'{act} ({rec.owner_id} / {tag} · {lease_role})'

    def upgrade_role(
        self,
        token: Optional[str],
        new_role: str,
        owner_id: Optional[str] = None,
        ttl_sec: Optional[float] = None,
        now: Optional[float] = None,
    ) -> Tuple[bool, Optional[LeaseRecord], str]:
        """기존 유효 토큰을 유지한 채 Lease 역할(HMI_MANUAL <-> AUTO)을 전환한다."""
        lease_role = str(new_role or '').strip().upper()
        if lease_role not in LEASE_ROLES:
            return False, None, f'지원하지 않는 Lease 역할: {new_role}'
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._expire_locked(t)
            rec = self._current
            if rec is None or not token or not secrets.compare_digest(str(token), rec.token):
                return False, None, '유효한 제어권 토큰이 아닙니다'
            if lease_role == 'DEV' and not self.dev_enabled and rec.auth_role != 'admin':
                return False, None, 'DEV 모드가 비활성화되어 있습니다'
            rec.role = lease_role
            if owner_id:
                rec.owner_id = str(owner_id)[:32]
            if ttl_sec is not None:
                ttl = self._clamp_ttl(lease_role, ttl_sec)
                rec.ttl_sec = ttl
                rec.expires_at = (t + ttl) if ttl > 0.0 else None
            elif rec.expires_at is not None:
                rec.expires_at = t + rec.ttl_sec
            self._seq += 1
            rec.seq = self._seq
            return True, rec, f'제어권 역할 전환 ({rec.owner_id} · {lease_role})'

    def renew(self, token: Optional[str], ttl_sec: Optional[float] = None, now: Optional[float] = None) -> bool:
        """토큰 보유자의 만료 시각을 연장한다."""
        if not token:
            return False
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._expire_locked(t)
            rec = self._current
            if rec is None or not secrets.compare_digest(str(token), rec.token):
                return False
            ttl = self._clamp_ttl(rec.role, ttl_sec) if ttl_sec is not None else rec.ttl_sec
            rec.ttl_sec = ttl
            rec.expires_at = (t + ttl) if ttl > 0.0 else None
            return True

    def release(self, token: Optional[str], now: Optional[float] = None) -> Tuple[bool, str, int]:
        """토큰을 명시적으로 반납한다. -> (ok, message, seq)"""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._expire_locked(t)
            rec = self._current
            if rec is not None and token and secrets.compare_digest(str(token), rec.token):
                prev = rec.owner_id
                self._current = None
                self._seq += 1
                return True, f'제어권 반납 ({prev})', self._seq
            return False, '반납할 제어권이 없거나 토큰이 일치하지 않습니다', self._seq

    def release_by_owner(self, owner_id: str, role: Optional[str] = None) -> bool:
        with self._lock:
            self._expire_locked(time.monotonic())
            rec = self._current
            if rec is None:
                return False
            if rec.owner_id != owner_id:
                return False
            if role is not None and rec.role != role.upper():
                return False
            self._current = None
            self._seq += 1
            return True

    def validate(
        self,
        token: Optional[str],
        *,
        allowed_lease_roles=None,
        allowed_auth_roles=None,
        touch: bool = True,
        now: Optional[float] = None,
    ) -> Tuple[bool, Optional[LeaseRecord], str]:
        """토큰 유효성 및 허용 역할을 검증한다."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._expire_locked(t)
            rec = self._current
            if rec is None or not token or not secrets.compare_digest(str(token), rec.token):
                return False, None, '제어권을 먼저 획득하세요'
            if allowed_lease_roles is not None and rec.role not in allowed_lease_roles:
                return False, rec, f'허용되지 않은 Lease 역할입니다 ({rec.role})'
            if allowed_auth_roles is not None and rec.auth_role not in allowed_auth_roles:
                return False, rec, f'권한이 부족합니다 (필요: {", ".join(allowed_auth_roles)})'
            if touch and rec.expires_at is not None and rec.ttl_sec > 0.0:
                rec.expires_at = t + rec.ttl_sec
            return True, rec, 'OK'

    def revoke_all(self) -> Optional[LeaseRecord]:
        """모든 Lease를 즉시 강제 회수한다."""
        with self._lock:
            prev = self._current
            if prev is not None:
                self._current = None
                self._seq += 1
            return prev

    def revoke_execution_leases(self) -> Optional[LeaseRecord]:
        """비상정지/장애 시 실행 계열 Lease(AUTO, DEV)만 즉시 회수한다 (HMI_MANUAL 세션은 복구 조작을 위해 유지)."""
        with self._lock:
            prev = self._current
            if prev is not None and prev.role in ('AUTO', 'DEV'):
                self._current = None
                self._seq += 1
                return prev
            return None

    def status_dict(self, now: Optional[float] = None) -> dict:
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._expire_locked(t)
            rec = self._current
            ttl_rem = None
            if rec is not None and rec.expires_at is not None:
                ttl_rem = round(max(0.0, rec.expires_at - t), 2)
            return {
                'locked': rec is not None,
                'owner': rec.owner_id if rec else None,
                'role': rec.auth_role if rec else None,
                'lease_role': rec.role if rec else None,
                'seq': self._seq,
                'dev_enabled': self.dev_enabled,
                'ttl_remaining': ttl_rem,
            }
