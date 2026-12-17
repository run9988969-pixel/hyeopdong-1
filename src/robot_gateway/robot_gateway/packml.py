"""PackML 기반 로봇 안전·공정 상태 머신 및 두산 DsrState 분류 (순수 Python)."""
from enum import Enum, IntEnum
from typing import Optional, Tuple


class DsrState(IntEnum):
    INITIALIZING = 0
    STANDBY = 1
    MOVING = 2
    SAFE_OFF = 3
    TEACHING = 4
    SAFE_STOP = 5
    EMERGENCY_STOP = 6
    HOMING = 7
    RECOVERY = 8
    SAFE_STOP2 = 9
    SAFE_OFF2 = 10
    NOT_READY = 15


# 감지 즉시 ABORTING -> ABORTED 강제 전이를 유발하는 상태
ABORT_TRIGGER_STATES = frozenset({
    DsrState.SAFE_OFF,
    DsrState.SAFE_STOP,
    DsrState.EMERGENCY_STOP,
    DsrState.SAFE_STOP2,
    DsrState.SAFE_OFF2,
})

# 일반 모션(AUTO/DEV/홈/스텝조그)을 사전 차단하는 상태 (RECOVERY는 수동 탈출 조그만 허용)
MOTION_BLOCK_STATES = ABORT_TRIGGER_STATES | frozenset({
    DsrState.RECOVERY,
    DsrState.NOT_READY,
})


class PackMLState(str, Enum):
    IDLE = 'IDLE'
    EXECUTE = 'EXECUTE'
    HELD = 'HELD'
    ABORTING = 'ABORTING'
    ABORTED = 'ABORTED'
    CLEARING = 'CLEARING'
    MANUAL_RECOVERY = 'MANUAL_RECOVERY'


HOME_JOINTS_DEG = (0.0, 0.0, 90.0, 0.0, 90.0, 0.0)
SAFE_HOME_TOL_DEG = 2.0

_UNSET = object()


def compute_safe_home_ok(joints_deg, moving: bool = False, tol_deg: float = SAFE_HOME_TOL_DEG) -> bool:
    """현재 관절각이 HOME_JOINTS_DEG 허용 오차(기본 2.0°) 이내이고 정지 상태인지 계산한다."""
    if moving or joints_deg is None:
        return False
    try:
        vals = [float(q) for q in joints_deg]
    except (TypeError, ValueError):
        return False
    if len(vals) != 6:
        return False
    return all(abs(q - h) <= float(tol_deg) for q, h in zip(vals, HOME_JOINTS_DEG))


class PackMLMachine:
    """ISA-88/PackML 경량 상태 머신.

    안전 가드(safe_home_ok, db_synced, scene_synced)는 외부 클라이언트 입력을 신뢰하지 않고
    서버 내부 상태 및 로컬 sync_status 보고로만 갱신된다.
    """

    def __init__(self):
        self.state: PackMLState = PackMLState.IDLE
        self.dsr_state: Optional[int] = None
        self.driver_unresponsive: bool = False
        self.abort_reason: Optional[str] = None
        self.db_synced: bool = True
        self.scene_synced: bool = True
        self.safe_home_ok: bool = True
        self.interrupted_block: Optional[dict] = None

    def trigger_abort(self, reason: str, process_active: bool = False) -> bool:
        """최우선 ABORTING -> ABORTED 강제 전이.

        비공정 E-STOP 불변식: 활성 공정 실행 중(EXECUTE)이거나 interrupted_block이 있을 때만
        db_synced/scene_synced/safe_home_ok를 False로 전환한다.
        """
        was_aborted = self.state in (PackMLState.ABORTING, PackMLState.ABORTED)
        was_executing = (self.state == PackMLState.EXECUTE)
        self.state = PackMLState.ABORTING
        self.abort_reason = str(reason or '비상정지')
        if process_active or was_executing or self.interrupted_block is not None:
            self.db_synced = False
            self.scene_synced = False
            self.safe_home_ok = False
        self.state = PackMLState.ABORTED
        return not was_aborted

    def mark_driver_unresponsive(self) -> None:
        """드라이버 폴링 타임아웃 또는 치명 알람 직후 낡은 dsr_state 캐시를 무효화한다."""
        self.driver_unresponsive = True
        if self.dsr_state not in ABORT_TRIGGER_STATES:
            self.dsr_state = None

    def on_dsr_state(self, code: Optional[int], process_active: bool = False) -> bool:
        """최신 DsrState 샘플을 반영한다. 신규 ABORT를 유발했으면 True."""
        self.dsr_state = None if code is None else int(code)
        if self.dsr_state is not None:
            self.driver_unresponsive = False
        if (
            self.dsr_state in ABORT_TRIGGER_STATES
            and self.state not in (PackMLState.ABORTING, PackMLState.ABORTED, PackMLState.CLEARING)
        ):
            return self.trigger_abort(
                f'드라이버 안전정지 감지 (DsrState={self.dsr_state})',
                process_active=process_active,
            )
        return False

    def update_sync_status(self, *, db_synced=_UNSET, scene_synced=_UNSET, interrupted_block=_UNSET):
        """내부 로컬 공정/플래너(POST /internal/sync_status) 전용 동기화 상태 갱신."""
        if db_synced is not _UNSET and db_synced is not None:
            self.db_synced = bool(db_synced)
        if scene_synced is not _UNSET and scene_synced is not None:
            self.scene_synced = bool(scene_synced)
        if interrupted_block is not _UNSET:
            self.interrupted_block = interrupted_block

    def _dsr_is(self, *allowed: int) -> bool:
        return self.dsr_state is None or self.dsr_state in allowed

    def can_transition(self, command: str, *, has_auto_lease: bool = False, moving: bool = False) -> Tuple[bool, int, str]:
        """명령별 전이 가능 여부를 검증한다. -> (ok, http_code, reason)"""
        cmd = str(command or '').strip().upper()
        if cmd in ('SOFT_STOP', 'SERVO_OFF'):
            return True, 200, 'OK'

        if cmd == 'CLEAR_FAULT':
            if self.state != PackMLState.ABORTED:
                return False, 409, f'CLEAR_FAULT는 ABORTED 상태에서만 허용됩니다 (현재: {self.state.value})'
            if self.dsr_state == DsrState.EMERGENCY_STOP:
                return False, 409, '물리 E-STOP 버튼(EMERGENCY_STOP=6)을 먼저 해제하세요'
            return True, 200, 'OK'

        if cmd == 'ENTER_MANUAL':
            if self.state not in (PackMLState.IDLE, PackMLState.HELD):
                return False, 409, f'ENTER_MANUAL은 IDLE/HELD 상태에서만 허용됩니다 (현재: {self.state.value})'
            if moving:
                return False, 409, '로봇이 움직이는 중에는 수동 복구 모드로 전환할 수 없습니다'
            if not self._dsr_is(DsrState.STANDBY, DsrState.TEACHING, DsrState.RECOVERY):
                return False, 409, f'현재 드라이버 상태(DsrState={self.dsr_state})에서는 수동 복구로 진입할 수 없습니다'
            return True, 200, 'OK'

        if cmd == 'EXIT_RECOVERY':
            if self.state != PackMLState.MANUAL_RECOVERY:
                return False, 409, f'EXIT_RECOVERY는 MANUAL_RECOVERY 상태에서만 허용됩니다 (현재: {self.state.value})'
            if not self._dsr_is(DsrState.STANDBY, DsrState.RECOVERY):
                return False, 409, f'현재 드라이버 상태(DsrState={self.dsr_state})에서는 복구 종료가 불가합니다'
            # DsrState=RECOVERY(8)에서는 안전 홈 이동 자체가 제어기에서 차단되므로,
            # 먼저 하드웨어 RECOVERY(8) -> STANDBY(1) 탈출을 허용해 순환 교착을 방지한다.
            if self.dsr_state == DsrState.RECOVERY:
                return True, 200, 'OK'
            needs_sync = (self.interrupted_block is not None) or (not self.db_synced) or (not self.scene_synced)
            if needs_sync:
                missing = []
                if not self.safe_home_ok:
                    missing.append('safe_home_ok')
                if not self.db_synced:
                    missing.append('db_synced')
                if not self.scene_synced:
                    missing.append('scene_synced')
                if missing:
                    return False, 409, f'공정 중단 복구 조건 미충족: {", ".join(missing)}'
            return True, 200, 'OK'

        if cmd == 'START_AUTO':
            if self.state != PackMLState.IDLE:
                return False, 409, f'START_AUTO는 IDLE 상태에서만 허용됩니다 (현재: {self.state.value})'
            if not self._dsr_is(DsrState.STANDBY):
                return False, 409, f'드라이버가 STANDBY(1) 상태가 아닙니다 (현재: {self.dsr_state})'
            if not has_auto_lease:
                return False, 423, '유효한 AUTO Lease가 필요합니다'
            missing = []
            if not self.safe_home_ok:
                missing.append('safe_home_ok')
            if not self.db_synced:
                missing.append('db_synced')
            if not self.scene_synced:
                missing.append('scene_synced')
            if missing:
                return False, 409, f'자동 공정 시작 안전 조건 미충족: {", ".join(missing)}'
            return True, 200, 'OK'

        if cmd == 'HOLD':
            if self.state != PackMLState.EXECUTE:
                return False, 409, f'HOLD는 EXECUTE 상태에서만 허용됩니다 (현재: {self.state.value})'
            return True, 200, 'OK'

        if cmd == 'RESUME':
            if self.state != PackMLState.HELD:
                return False, 409, f'RESUME은 HELD 상태에서만 허용됩니다 (현재: {self.state.value})'
            if not self._dsr_is(DsrState.STANDBY):
                return False, 409, f'드라이버가 STANDBY(1) 상태가 아닙니다 (현재: {self.dsr_state})'
            if not has_auto_lease:
                return False, 423, '유효한 AUTO Lease가 필요합니다'
            return True, 200, 'OK'

        if cmd in ('FINISH', 'STOP_AUTO'):
            if self.state not in (PackMLState.EXECUTE, PackMLState.HELD):
                return False, 409, f'{cmd}는 EXECUTE/HELD 상태에서만 허용됩니다 (현재: {self.state.value})'
            if moving:
                return False, 409, '로봇이 정지한 뒤 자동 공정을 종료할 수 있습니다'
            return True, 200, 'OK'

        return False, 400, f'지원하지 않는 PackML 전이 명령: {command}'

    def begin_clearing(self) -> Tuple[bool, int, str]:
        ok, code, msg = self.can_transition('CLEAR_FAULT')
        if not ok:
            return False, code, msg
        self.state = PackMLState.CLEARING
        return True, 200, 'CLEARING 진입'

    def complete_clearing(self, ok: bool, reason: str = '') -> PackMLState:
        if ok:
            self.state = PackMLState.MANUAL_RECOVERY
            self.abort_reason = None
        else:
            self.state = PackMLState.ABORTED
            if reason:
                self.abort_reason = reason
        return self.state

    def clear_soft_latch(self) -> Tuple[bool, int, str]:
        """단순 SW E-STOP 래치 해제 (드라이버가 정상 상태일 때 ABORTED -> IDLE).

        드라이버가 RECOVERY(8)이면 IDLE이 아니라 MANUAL_RECOVERY로 전이한다.
        RECOVERY(8)는 탈출 조그 전용 상태이므로 IDLE로 보내면 EXIT_RECOVERY가
        MANUAL_RECOVERY 전용 검증에 막혀 복구 교착이 발생하기 때문.
        """
        if self.state not in (PackMLState.ABORTING, PackMLState.ABORTED):
            return True, 200, '이미 비상정지 잠금이 해제되어 있습니다'
        if self.dsr_state in ABORT_TRIGGER_STATES:
            return (
                False,
                409,
                f'하드웨어 안전정지(DsrState={self.dsr_state}) 상태입니다 — [안전정지·서보 리셋]을 실행하세요',
            )
        if self.driver_unresponsive:
            return (
                False,
                409,
                '드라이버 응답이 없거나 안전 알람 상태가 아직 확인되지 않았습니다 — 메인 PC 브링업·TP 알람을 확인하고 [안전정지·서보 리셋]을 실행하세요',
            )
        if self.dsr_state == int(DsrState.RECOVERY):
            self.state = PackMLState.MANUAL_RECOVERY
            self.abort_reason = None
            return True, 200, '비상정지(E-STOP) 잠금 해제 완료 — 드라이버 복구 모드(RECOVERY) 유지, 탈출 조그 후 [복구 종료] 필요'
        self.state = PackMLState.IDLE
        self.abort_reason = None
        return True, 200, '비상정지(E-STOP) 잠금 해제 완료'

    def transition(self, command: str, *, reason: Optional[str] = None,
                   has_auto_lease: bool = False, moving: bool = False) -> Tuple[bool, int, str]:
        """검증 후 상태를 전이한다. (CLEAR_FAULT는 begin_clearing/complete_clearing 사용 권장)"""
        cmd = str(command or '').strip().upper()
        ok, code, msg = self.can_transition(cmd, has_auto_lease=has_auto_lease, moving=moving)
        if not ok:
            return False, code, msg

        if cmd in ('SOFT_STOP', 'SERVO_OFF'):
            self.trigger_abort(reason or cmd)
            return True, 200, f'{cmd} 전이 완료 (ABORTED)'
        if cmd == 'CLEAR_FAULT':
            self.state = PackMLState.CLEARING
            return True, 200, 'CLEARING 진입'
        if cmd == 'ENTER_MANUAL':
            self.state = PackMLState.MANUAL_RECOVERY
            return True, 200, '수동 복구(MANUAL_RECOVERY) 진입'
        if cmd == 'EXIT_RECOVERY':
            self.state = PackMLState.IDLE
            return True, 200, '복구 완료 (IDLE)'
        if cmd == 'START_AUTO':
            self.state = PackMLState.EXECUTE
            return True, 200, '자동 공정 실행(EXECUTE) 시작'
        if cmd == 'HOLD':
            self.state = PackMLState.HELD
            return True, 200, f'자동 공정 일시정지(HELD){": " + reason if reason else ""}'
        if cmd == 'RESUME':
            self.state = PackMLState.EXECUTE
            return True, 200, '자동 공정 재개(EXECUTE)'
        if cmd in ('FINISH', 'STOP_AUTO'):
            self.state = PackMLState.IDLE
            return True, 200, '자동 공정 종료(IDLE)'
        return False, 400, f'지원하지 않는 전이: {command}'

    def is_motion_allowed(self, caller: str, action: str = '') -> Tuple[bool, str]:
        """현재 PackML 및 DsrState에서 요청된 모션이 허용되는지 검사한다."""
        if self.state in (PackMLState.ABORTING, PackMLState.ABORTED):
            return False, '비상정지(E-STOP) 잠금 상태입니다 — 원인 확인 후 [비상정지 해제]를 눌러주세요'
        if self.state == PackMLState.CLEARING:
            return False, '안전 복구(CLEARING) 진행 중에는 이동할 수 없습니다'
        if self.dsr_state in ABORT_TRIGGER_STATES:
            return False, f'제어기 안전정지(DsrState={self.dsr_state}) 상태입니다 — [안전정지·서보 리셋]이 필요합니다'
        if self.dsr_state == DsrState.NOT_READY:
            return False, '제어기가 준비되지 않았습니다 (NOT_READY)'
        if self.dsr_state == DsrState.RECOVERY:
            if caller == 'manual' and action in ('step_jog', 'jog_hold', 'retract_z'):
                return True, 'OK'
            return False, 'RECOVERY(8) 상태에서는 수동 탈출 조그·후퇴만 허용됩니다'
        if caller == 'auto' and self.state == PackMLState.HELD:
            return False, '자동 공정이 일시정지(HELD) 상태입니다 — RESUME 후 실행하세요'
        return True, 'OK'
