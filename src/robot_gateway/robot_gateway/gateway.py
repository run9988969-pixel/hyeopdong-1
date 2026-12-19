"""범용 RobotGateway 코어: PackML · 단일 Lease · abort_epoch · 힘제어 누수 방지 · 안전 한계 · 감사 로그."""
from collections import deque
import threading
import time
from typing import Optional

from .backend import AuditEntry, CommandResult, RobotBackend
from .lease import LeaseManager
from .packml import (ABORT_TRIGGER_STATES, MOTION_BLOCK_STATES, DsrState,
                     PackMLMachine, PackMLState, compute_safe_home_ok)
from .path_safety import (PATH_MAX_ACC_DEG_S2, PATH_MAX_POINTS,
                          PATH_MAX_VEL_DEG_S, check_joint_path, sanitize_joint_path)
from .watchdog import JogWatchdog

MAX_LINEAR_STEP_MM = 100.0
MAX_ROT_STEP_DEG = 45.0
MIN_VEL_MM_S = 5.0
MAX_VEL_MM_S = 100.0
MAX_RETRACT_MM = 150.0
MAX_PRIM_LIN_VEL = 250.0
MAX_PRIM_LIN_ACC = 500.0
MAX_PRIM_JNT_VEL = 120.0
MAX_PRIM_JNT_ACC = 200.0
MAX_WAYPOINTS = PATH_MAX_POINTS
ROBOT_MODES = ('manual', 'auto')
COORD_REFS = ('base', 'tool')
PRIM_COORD_REFS = ('base', 'tool', 'user')
MOVE_MODES = ('abs', 'rel')
MIN_SPEED_PCT, MAX_SPEED_PCT = 1, 100


class RobotGateway:
    """로봇 기종과 무관하게 안전한 단일 쓰기 관문 역할을 수행한다."""

    def __init__(self, backend: RobotBackend, on_event=None, max_audit=100,
                 leases: Optional[LeaseManager] = None, jog_wd=None):
        self.backend = backend
        self._on_event = on_event
        self._motion_lock = threading.Lock()
        self._state_lock = threading.RLock()
        self._audit_lock = threading.Lock()
        self._audit = deque(maxlen=max_audit)
        self._busy_action = None
        self._speed_pct = None      # 마지막으로 성공한 운전 속도 (드라이버에 조회 서비스가 없음)

        # v2 안전 코어 구성요소
        self.packml = PackMLMachine()
        self.leases = leases if leases is not None else LeaseManager()
        self.jog_wd = jog_wd if jog_wd is not None else JogWatchdog(timeout_sec=0.25)
        self._abort_epoch = 0
        self._force_active = False
        self._comp_active = False
        self._force_dirty = False
        self._active_cmd: Optional[dict] = None
        self._recent_cmds = deque(maxlen=10)

        if hasattr(backend, 'attach_gateway'):
            backend.attach_gateway(self)

    # ---- 하위 호환 프로퍼티 ------------------------------------------------
    @property
    def speed_pct(self):
        return self._speed_pct

    @property
    def estop_latched(self) -> bool:
        with self._state_lock:
            return self.packml.state in (PackMLState.ABORTING, PackMLState.ABORTED)

    @property
    def estop_reason(self):
        with self._state_lock:
            return self.packml.abort_reason

    @property
    def packml_state(self) -> str:
        with self._state_lock:
            return self.packml.state.value

    @property
    def abort_epoch(self) -> int:
        with self._state_lock:
            return self._abort_epoch

    @property
    def force_active(self) -> bool:
        with self._state_lock:
            return self._force_active

    @property
    def comp_active(self) -> bool:
        with self._state_lock:
            return self._comp_active

    @property
    def op_mode(self) -> str:
        with self._state_lock:
            rec = self.leases.current
            # v3 B6-1 (HELD 보호): HELD는 'auto'로 주장하지 않는다 — EXECUTE만 auto.
            # (HELD + AUTO lease 보유 시에는 아래 lease 검사로 'auto' 유지)
            if self.packml.state == PackMLState.EXECUTE:
                return 'auto'
            if rec is not None and rec.role == 'AUTO':
                return 'auto'
            return 'manual'

    @property
    def auto_owner(self):
        with self._state_lock:
            rec = self.leases.current
            if rec is not None and rec.role == 'AUTO':
                return rec.owner_id
            return None

    @property
    def busy(self) -> bool:
        return self._busy_action is not None

    def refresh_safe_home(self, moving: bool = False) -> bool:
        """실시간 관절각과 HOME_JOINTS_DEG 오차(<= 2.0°)로 safe_home_ok를 서버에서 직접 계산한다."""
        q = self.backend.current_joints()
        with self._state_lock:
            if q is not None:
                self.packml.safe_home_ok = compute_safe_home_ok(q, moving=(moving or self.busy))
            return self.packml.safe_home_ok

    def status(self) -> dict:
        safe_home = self.refresh_safe_home()
        with self._state_lock:
            return {
                'speed_pct': self._speed_pct,
                'estop_latched': self.estop_latched,
                'estop_reason': self.packml.abort_reason,
                'op_mode': self.op_mode,
                'auto_owner': self.auto_owner,
                'busy': self._busy_action is not None,
                'packml_state': self.packml.state.value,
                'dsr_state': self.packml.dsr_state,
                'system_mode': str(getattr(self.backend, 'system_kind', 'unknown') or 'unknown'),
                'driver_unresponsive': self.packml.driver_unresponsive,
                'safe_home_ok': safe_home,
                'db_synced': self.packml.db_synced,
                'scene_synced': self.packml.scene_synced,
                'interrupted_block': self.packml.interrupted_block,
                'abort_epoch': self._abort_epoch,
                'force_active': self._force_active,
                'comp_active': self._comp_active,
                'active_cmd': dict(self._active_cmd) if self._active_cmd is not None else None,
                'recent_cmds': list(self._recent_cmds),
                'lease': self.leases.status_dict(),
            }

    def audit_log(self, limit=30):
        with self._audit_lock:
            return [e.to_dict() for e in list(self._audit)[:limit]]

    def _record(self, owner, action, res: CommandResult, level=None):
        entry = AuditEntry(
            clock=time.strftime('%H:%M:%S'),
            owner=str(owner or 'unknown'),
            action=action,
            ok=res.ok,
            message=res.message,
        )
        with self._audit_lock:
            self._audit.appendleft(entry)
        if self._on_event is not None:
            lv = level or ('info' if res.ok else 'warn')
            try:
                self._on_event(lv, f'[GW/{entry.owner}] {entry.message}')
            except Exception:
                pass
        return res

    # ---- 힘·순응제어 잔류(Force Leak) 강제 해제 ----------------------------
    def release_force_if_active(self, *, best_effort: bool = True, timeout: float = 0.8, force_dirty_check: bool = False) -> bool:
        """힘/순응제어가 켜져 있으면 release_force -> release_compliance_ctrl 역순으로 강제 해제한다.

        ABORTING/SAFE_OFF 직후에는 제어기가 release_force를 거부·지연할 수 있으므로
        MoveStop 선행 후 짧은 타임아웃(기본 0.8s) Best-Effort로 격리하고,
        실패 시 _force_dirty를 남겨 CLEARING 성공 직후 방어적으로 재정리한다.
        """
        with self._state_lock:
            need = self._force_active or self._comp_active or (force_dirty_check and self._force_dirty)
            self._force_active = False
            self._comp_active = False
            if force_dirty_check:
                self._force_dirty = False
        if not need:
            return False
        ok = False
        try:
            try:
                res = self.backend.force_control(enable=False, timeout=timeout)
            except TypeError:
                res = self.backend.force_control(enable=False)
            ok = bool(res.ok)
        except Exception:
            ok = False
        if not ok and best_effort:
            with self._state_lock:
                self._force_dirty = True
        return True

    def _reset_jog_wd(self):
        if self.jog_wd is not None:
            self.jog_wd.reset()

    # ---- 드라이버 안전 이벤트 · 20 Hz 워치독 틱 ----------------------------
    def on_robot_state_sample(self, dsr_state: Optional[int]) -> bool:
        """GetRobotState 폴링 결과를 PackML에 반영한다. 안전정지 감지 시 즉시 ABORT."""
        with self._state_lock:
            proc_active = (self.packml.state == PackMLState.EXECUTE) or (self.packml.interrupted_block is not None)
            newly_aborted = self.packml.on_dsr_state(dsr_state, process_active=proc_active)
            if newly_aborted:
                self._abort_epoch += 1
                self.leases.revoke_execution_leases()
        if newly_aborted:
            self._reset_jog_wd()
            try:
                self.backend.estop()
            except Exception:
                pass
            self.release_force_if_active(best_effort=True, timeout=0.8)
            self._record(
                'driver', 'hw_fault',
                CommandResult(False, f'드라이버 안전정지 감지 (DsrState={dsr_state}) → ABORTED',
                              data={'dsr_state': dsr_state, 'estop_latched': True}),
                level='err',
            )
        return newly_aborted

    def on_driver_unresponsive(self) -> None:
        """드라이버 상태 폴링이 타임아웃되었을 때 낡은 dsr_state 캐시를 무효화한다."""
        with self._state_lock:
            self.packml.mark_driver_unresponsive()

    def on_safety_alarm(self, level: int, group: int, code: int, msgs=()) -> bool:
        """/dsr01/error 푸시 수신: 안전 제어기(group=5) 또는 치명(level>=3) 시 즉시 ABORT."""
        if int(group) != 5 and int(level) < 3:
            return False
        detail = ' '.join(str(m) for m in msgs if m).strip()
        reason = f'안전 알람 감지 (group={group}, level={level}, code={code}' + (f', {detail})' if detail else ')')
        with self._state_lock:
            proc_active = (self.packml.state == PackMLState.EXECUTE) or (self.packml.interrupted_block is not None)
            self.packml.mark_driver_unresponsive()
            newly_aborted = self.packml.trigger_abort(reason, process_active=proc_active)
            self._abort_epoch += 1
            self.leases.revoke_execution_leases()
        self._reset_jog_wd()
        try:
            self.backend.estop()
        except Exception:
            pass
        self.release_force_if_active(best_effort=True, timeout=0.8)
        if newly_aborted:
            self._record('driver', 'safety_alarm', CommandResult(False, reason, data={'estop_latched': True}), level='err')
        return newly_aborted

    def on_disconnected(self) -> bool:
        """/dsr01/robot_disconnection 푸시 수신 시 즉시 ABORT."""
        with self._state_lock:
            proc_active = (self.packml.state == PackMLState.EXECUTE) or (self.packml.interrupted_block is not None)
            self.packml.mark_driver_unresponsive()
            newly_aborted = self.packml.trigger_abort('드라이버-제어기 연결 끊김', process_active=proc_active)
            self._abort_epoch += 1
            self.leases.revoke_execution_leases()
        self._reset_jog_wd()
        self.release_force_if_active()
        if newly_aborted:
            self._record('driver', 'disconnected', CommandResult(False, '드라이버-제어기 연결 끊김 → ABORTED'), level='err')
        return newly_aborted

    def tick_watchdog(self, now: Optional[float] = None) -> dict:
        """20 Hz(50 ms) 워치독 틱: Lease 만료 및 연속 조그 타임아웃을 감시한다."""
        t = time.monotonic() if now is None else float(now)
        actions = {'lease_expired': None, 'jog_timeout': False}

        expired = self.leases.pop_expired(t)
        if expired is not None:
            actions['lease_expired'] = expired.owner_id
            if expired.role in ('AUTO', 'DEV'):
                with self._state_lock:
                    self._abort_epoch += 1
                    if expired.role == 'AUTO' and self.packml.state == PackMLState.EXECUTE:
                        self.packml.transition('HOLD', reason=f'{expired.role} Lease 만료')
                try:
                    self.backend.estop()
                except Exception:
                    pass
                self.release_force_if_active(best_effort=True, timeout=0.8)
                self._record(
                    expired.owner_id, 'lease_expired',
                    CommandResult(False, f'{expired.role} Lease 만료 → 정지 및 힘제어 해제'),
                    level='warn',
                )

        if self.jog_wd is not None and self.jog_wd.check_timeout(t):
            actions['jog_timeout'] = True
            try:
                self.backend.jog_stop()
            except Exception:
                pass
            self._record('watchdog', 'jog_watchdog_stop', CommandResult(False, '조그 하트비트 250ms 초과 → 즉시 정지'), level='warn')

        return actions

    # ---- 최우선 명령 (모션 락 무시) ---------------------------------------
    def estop(self, owner='hmi', reason=None) -> CommandResult:
        with self._state_lock:
            proc_active = (self.packml.state == PackMLState.EXECUTE) or (self.packml.interrupted_block is not None)
            self._abort_epoch += 1
            self.packml.trigger_abort(reason or f'{owner} 비상정지', process_active=proc_active)
            self.leases.revoke_execution_leases()
        self._reset_jog_wd()
        res = self.backend.estop()
        self.release_force_if_active(best_effort=True, timeout=0.8)
        msg = res.message + (' (서버 잠금 활성)' if res.ok else ' — 서버 잠금은 활성화됨')
        return self._record(owner, 'estop', CommandResult(res.ok, msg, {**res.data, 'estop_latched': True}), level='err')

    def servo_off(self, owner='hmi', reason=None) -> CommandResult:
        """2단계 하드 차단(SS1): 모션 락을 우회해 급정지 후 서보 전원을 차단한다."""
        with self._state_lock:
            proc_active = (self.packml.state == PackMLState.EXECUTE) or (self.packml.interrupted_block is not None)
            self._abort_epoch += 1
            self.packml.trigger_abort(reason or f'{owner} 서보 차단(SS1)', process_active=proc_active)
            self.leases.revoke_execution_leases()
        self._reset_jog_wd()
        res = self.backend.servo_off()
        self.release_force_if_active(best_effort=True, timeout=0.8)
        return self._record(
            owner, 'servo_off',
            CommandResult(res.ok, res.message, {**res.data, 'estop_latched': True}),
            level='err',
        )

    def clear_estop(self, owner='hmi') -> CommandResult:
        """원인 확인 후 명시적으로 서버 E-STOP 래치를 해제한다 (드라이버 정상 상태 한정)."""
        with self._state_lock:
            ok, code, msg = self.packml.clear_soft_latch()
        data = {'conflict': True, 'locked': True} if code == 409 else {}
        return self._record(owner, 'clear_estop', CommandResult(ok, msg, data))

    def reset_demo_estop(self, owner='hmi') -> CommandResult:
        res = self.backend.reset_demo_estop()
        if res.ok:
            with self._state_lock:
                self.packml.state = PackMLState.IDLE
                self.packml.abort_reason = None
        return self._record(owner, 'demo_resume', res)

    # ---- PackML 명시적 상태 전이 (POST /api/transition) --------------------
    def transition(self, owner='hmi', command='', reason=None, moving: bool = False) -> CommandResult:
        """PackML 상태 전이를 실행한다. 안전 가드는 클라이언트 입력을 받지 않고 서버 상태만 신뢰한다."""
        cmd = str(command or '').strip().upper()
        if cmd == 'SOFT_STOP':
            return self.estop(owner=owner, reason=reason or f'{owner} SOFT_STOP')
        if cmd == 'SERVO_OFF':
            return self.servo_off(owner=owner, reason=reason or f'{owner} SERVO_OFF')

        if cmd == 'CLEAR_FAULT':
            with self._state_lock:
                ok, code, msg = self.packml.begin_clearing()
                cur_dsr = self.packml.dsr_state
            if not ok:
                return self._record(owner, 'transition:CLEAR_FAULT', CommandResult(False, msg, data={'http_code': code, 'conflict': code == 409}))
            res = self._run_serialized(
                owner, 'clear_fault',
                lambda: self.backend.reset_safety(robot_state=cur_dsr),
                allow_when_estopped=True, allow_when_auto=True,
            )
            with self._state_lock:
                if res.ok:
                    new_dsr = res.data.get('dsr_state')
                    if new_dsr is None:
                        new_dsr = self.backend.get_robot_state()
                    if new_dsr is not None:
                        self.packml.dsr_state = int(new_dsr)
                    self.packml.complete_clearing(True)
                    # 복구 진행용 HMI_MANUAL Lease 보존 (v3 S3):
                    # 호출자가 이미 유효한 HMI_MANUAL lease를 보유 중이면 새 토큰으로 덮어쓰지 않고 유지.
                    cur_lease = self.leases.current
                    if cur_lease is None or cur_lease.role != 'HMI_MANUAL':
                        self.leases.acquire(owner_id=owner, role='HMI_MANUAL', auth_role='system', preempt=True)
                else:
                    self.packml.complete_clearing(False, res.message)
            if res.ok:
                self.release_force_if_active(best_effort=True, timeout=1.0, force_dirty_check=True)
            return CommandResult(res.ok, res.message, {**res.data, 'packml_state': self.packml_state})

        if cmd == 'EXIT_RECOVERY':
            self.refresh_safe_home(moving=moving)
            with self._state_lock:
                ok, code, msg = self.packml.can_transition('EXIT_RECOVERY', moving=moving)
                need_exit_dsr = (self.packml.dsr_state == int(DsrState.RECOVERY))
            if not ok:
                return self._record(owner, 'transition:EXIT_RECOVERY', CommandResult(False, msg, data={'http_code': code, 'conflict': code == 409}))
            if need_exit_dsr:
                res_exit = self._run_serialized(
                    owner, 'exit_recovery_dsr',
                    lambda: self.backend.reset_safety(robot_state=int(DsrState.RECOVERY)),
                    allow_when_estopped=True, allow_when_auto=True,
                )
                if not res_exit.ok:
                    return CommandResult(False, res_exit.message, {**res_exit.data, 'http_code': 409, 'conflict': True})
                with self._state_lock:
                    new_dsr = res_exit.data.get('dsr_state', self.backend.get_robot_state())
                    if new_dsr is not None:
                        self.packml.dsr_state = int(new_dsr)
            with self._state_lock:
                ok2, code2, msg2 = self.packml.transition('EXIT_RECOVERY', moving=moving)
                # v3 S3: 복구 종료 시 HMI_MANUAL Lease를 강제 반납하지 않는다 —
                # 작업자가 바로 홈 복귀·조그를 이어갈 수 있게 유지.
                if (not ok2) and need_exit_dsr:
                    # 하드웨어 RECOVERY(8) -> STANDBY(1) 탈출은 성공했으나 공정 복구 조건(홈/DB)이 남은 경우:
                    # 순환 교착 없이 안전 홈 복귀가 가능하도록 STANDBY + MANUAL_RECOVERY로 안내한다.
                    ok2 = True
                    code2 = 200
                    msg2 = f'제어기 RECOVERY 종료 완료(STANDBY) — {msg2}'
            return self._record(owner, 'transition:EXIT_RECOVERY', CommandResult(ok2, msg2, data={'http_code': code2, 'packml_state': self.packml_state}))

        if cmd == 'HOLD':
            with self._state_lock:
                ok, code, msg = self.packml.transition('HOLD', reason=reason)
                if ok:
                    self._abort_epoch += 1
            if not ok:
                return self._record(owner, 'transition:HOLD', CommandResult(False, msg, data={'http_code': code, 'conflict': code == 409}))
            try:
                self.backend.estop()
            except Exception:
                pass
            self.release_force_if_active(best_effort=True, timeout=1.0)
            return self._record(owner, 'transition:HOLD', CommandResult(True, msg, data={'packml_state': self.packml_state}))

        if cmd in ('START_AUTO', 'RESUME'):
            self.refresh_safe_home(moving=moving)
            with self._state_lock:
                rec = self.leases.current
                has_auto = rec is not None and rec.role == 'AUTO'
                ok, code, msg = self.packml.transition(cmd, reason=reason, has_auto_lease=has_auto, moving=moving)
            return self._record(
                owner, f'transition:{cmd}',
                CommandResult(ok, msg, data={'http_code': code, 'conflict': code == 409, 'locked': code == 423, 'packml_state': self.packml_state}),
            )

        if cmd in ('ENTER_MANUAL', 'FINISH', 'STOP_AUTO'):
            with self._state_lock:
                ok, code, msg = self.packml.transition(cmd, reason=reason, moving=moving or self.busy)
                if ok and cmd in ('FINISH', 'STOP_AUTO'):
                    if self.leases.current is not None and self.leases.current.role == 'AUTO':
                        self.leases.release_by_owner(self.leases.current.owner_id, role='AUTO')
            if ok and cmd in ('FINISH', 'STOP_AUTO'):
                self.release_force_if_active()
            return self._record(
                owner, f'transition:{cmd}',
                CommandResult(ok, msg, data={'http_code': code, 'conflict': code == 409, 'packml_state': self.packml_state}),
            )

        return self._record(owner, f'transition:{cmd}', CommandResult(False, f'지원하지 않는 전이 명령: {command}', data={'http_code': 400}))

    # ---- AUTO / MANUAL 운영 모드 중재 (기존 하위 호환 + LeaseManager 통합) --
    def acquire_auto_lease(self, owner='fsm', token=None, ttl_sec=None) -> CommandResult:
        with self._state_lock:
            if self.estop_latched:
                return self._record(owner, 'auto_lease', CommandResult(
                    False, '비상정지(E-STOP) 잠금 상태입니다 — 해제 후 자동 공정을 시작할 수 있습니다',
                    data={'locked': True}))
            if self.packml.dsr_state in MOTION_BLOCK_STATES:
                return self._record(owner, 'auto_lease', CommandResult(
                    False, f'안전정지(DsrState={self.packml.dsr_state}) 상태에서는 자동 공정을 시작할 수 없습니다',
                    data={'locked': True}))
            if self._motion_lock.locked():
                return self._record(owner, 'auto_lease', CommandResult(
                    False, f'수동 동작({self._busy_action}) 실행 중에는 자동 공정을 시작할 수 없습니다'))

            cur = self.leases.current
            if token is not None and cur is not None and cur.token == token:
                ok_u, rec_u, msg_u = self.leases.upgrade_role(token, 'AUTO', owner_id=owner, ttl_sec=ttl_sec)
                if not ok_u:
                    return self._record(owner, 'auto_lease', CommandResult(False, msg_u))
            elif cur is not None:
                if cur.role == 'AUTO' and cur.owner_id == owner:
                    self.leases.renew(cur.token, ttl_sec=ttl_sec)
                else:
                    return self._record(owner, 'auto_lease', CommandResult(
                        False, f'다른 자동 공정({cur.owner_id})이 실행 중입니다'))
            else:
                _, ok_a, _, msg_a = self.leases.acquire(
                    owner_id=owner, role='AUTO', auth_role='system', ttl_sec=ttl_sec,
                )
                if not ok_a:
                    return self._record(owner, 'auto_lease', CommandResult(False, msg_a))

            # 안전 조건이 충족되면 PackML도 IDLE -> EXECUTE로 동기 전이
            self.refresh_safe_home()
            if self.packml.state == PackMLState.IDLE and self.packml.can_transition('START_AUTO', has_auto_lease=True)[0]:
                self.packml.transition('START_AUTO', has_auto_lease=True)

        return self._record(owner, 'auto_lease', CommandResult(True, f'자동 공정 권한 획득 ({owner})'))

    def release_auto_lease(self, owner='fsm', token=None, keep_manual: bool = False) -> CommandResult:
        with self._state_lock:
            cur = self.leases.current
            if cur is not None and cur.role == 'AUTO' and cur.owner_id not in (None, owner):
                return self._record(owner, 'auto_release', CommandResult(
                    False, f'권한 소유자({cur.owner_id})가 아닙니다'))
            # v3 B6-1 (이중 해제 경로 일치): AUTO lease 해제 시 EXECUTE만 IDLE로 전이하고
            # HELD는 유지한다 (routes_arbiter /api/lease/release와 동일 계약).
            if self.packml.state == PackMLState.EXECUTE:
                self.packml.state = PackMLState.IDLE
            if keep_manual and token is not None and cur is not None and cur.token == token:
                self.leases.upgrade_role(token, 'HMI_MANUAL')
            elif cur is not None and cur.role == 'AUTO':
                self.leases.release_by_owner(cur.owner_id, role='AUTO')
        self.release_force_if_active()
        return self._record(owner, 'auto_release', CommandResult(True, f'자동 공정 권한 반납 ({owner})'))

    def check_auto_ok(self, owner=None):
        """자동 공정 단계 실행 전 권한·비상정지 여부를 확인한다. → (ok, reason)"""
        with self._state_lock:
            if self.estop_latched:
                return False, f'비상정지(E-STOP) 잠금 상태 ({self.packml.abort_reason or "해제 필요"})'
            if self.packml.dsr_state in MOTION_BLOCK_STATES:
                return False, f'제어기 안전정지 상태 (DsrState={self.packml.dsr_state})'
            if self.packml.state == PackMLState.HELD:
                return False, '자동 공정이 일시정지(HELD) 상태입니다'
            cur = self.leases.current
            if cur is None or cur.role not in ('AUTO', 'DEV'):
                return False, '자동 공정(AUTO) 모드가 아닙니다'
            if owner is not None and cur.owner_id != owner:
                return False, f'자동 공정 권한 소유자 불일치 (현재: {cur.owner_id})'
            return True, 'OK'

    def set_speed(self, owner='hmi', percent=100) -> CommandResult:
        """동작 중에도 감속할 수 있어야 하므로 모션 락을 기다리지 않는다."""
        try:
            pct = int(round(float(percent)))
        except (TypeError, ValueError):
            return self._record(owner, 'set_speed', CommandResult(False, f'잘못된 속도 값: {percent}'))
        if not MIN_SPEED_PCT <= pct <= MAX_SPEED_PCT:
            return self._record(owner, 'set_speed', CommandResult(
                False, f'운전 속도는 {MIN_SPEED_PCT}~{MAX_SPEED_PCT}% 범위여야 합니다'))
        res = self.backend.set_speed(pct)
        if res.ok:
            self._speed_pct = pct
        return self._record(owner, 'set_speed', res)

    # ---- 직렬 실행 명령 (한 번에 1개만, abort_epoch 취소 검사) -------------
    def _run_serialized(self, owner, action, fn, *, allow_when_estopped=False,
                        allow_when_auto=False, caller='manual', cmd_meta: Optional[dict] = None) -> CommandResult:
        with self._state_lock:
            my_epoch = self._abort_epoch
            if not allow_when_estopped:
                ok_m, reason_m = self.packml.is_motion_allowed(caller, action=action)
                if not ok_m:
                    return self._record(owner, action, CommandResult(False, reason_m, data={'locked': True}))
            if caller == 'auto':
                cur = self.leases.current
                if cur is None or cur.role != 'AUTO':
                    return self._record(owner, action, CommandResult(
                        False, '자동 공정(AUTO) 권한을 먼저 획득해야 합니다', data={'locked': True}))
                if cur.owner_id not in (None, owner):
                    return self._record(owner, action, CommandResult(
                        False, f'다른 자동 공정({cur.owner_id})이 권한을 점유 중입니다', data={'locked': True}))
            elif caller == 'dev':
                cur = self.leases.current
                if cur is not None and cur.role == 'AUTO':
                    return self._record(owner, action, CommandResult(
                        False, f'자동 공정({cur.owner_id}) 실행 중에는 DEV 명령을 사용할 수 없습니다', data={'locked': True}))
            elif not allow_when_auto and self.op_mode == 'auto':
                return self._record(owner, action, CommandResult(
                    False,
                    f'자동 공정({self.auto_owner}) 실행 중에는 수동 제어를 사용할 수 없습니다',
                    data={'locked': True},
                ))

        if not self._motion_lock.acquire(blocking=False):
            return self._record(owner, action, CommandResult(
                False, f'다른 동작({self._busy_action}) 실행 중입니다'))
        self._busy_action = action
        started_wall = time.strftime('%H:%M:%S')
        started_mono = time.monotonic()
        meta = dict(cmd_meta) if isinstance(cmd_meta, dict) else {}
        with self._state_lock:
            self._active_cmd = {
                'cmd': str(action),
                'owner': str(owner or 'unknown'),
                'started_at': started_wall,
                **meta,
            }
        is_cancelled = lambda: self._abort_epoch != my_epoch
        if hasattr(self.backend, 'set_cancel_checker'):
            self.backend.set_cancel_checker(is_cancelled)
        try:
            if not allow_when_estopped and is_cancelled():
                res = CommandResult(False, f'{action} 시작 전 중단됨 (비상정지/취소)', data={'locked': True})
            else:
                res = fn()
        except Exception as e:
            self.release_force_if_active()
            res = CommandResult(False, f'{action} 실행 오류: {e}')
        finally:
            if hasattr(self.backend, 'set_cancel_checker'):
                self.backend.set_cancel_checker(None)
            dur_s = round(time.monotonic() - started_mono, 2)
            with self._state_lock:
                finished = dict(self._active_cmd or {'cmd': str(action), 'owner': str(owner or 'unknown')})
                finished['ok'] = bool(res.ok) if 'res' in locals() else False
                finished['message'] = str(res.message) if 'res' in locals() else ''
                finished['ended_at'] = time.strftime('%H:%M:%S')
                finished['duration_s'] = dur_s
                self._recent_cmds.appendleft(finished)
                self._active_cmd = None
            self._busy_action = None
            self._motion_lock.release()
        return self._record(owner, action, res)

    def reset_safety(self, owner='hmi', robot_state=None) -> CommandResult:
        with self._state_lock:
            st = self.packml.dsr_state if robot_state is None else robot_state
        res = self._run_serialized(
            owner, 'reset_safety',
            lambda: self.backend.reset_safety(robot_state=st),
            allow_when_estopped=True,
            allow_when_auto=True,
        )
        if res.ok:
            with self._state_lock:
                new_dsr = res.data.get('dsr_state')
                if new_dsr is None:
                    new_dsr = self.backend.get_robot_state()
                if new_dsr is not None:
                    self.packml.dsr_state = int(new_dsr)
                if self.packml.dsr_state == int(DsrState.RECOVERY):
                    self.packml.state = PackMLState.MANUAL_RECOVERY
                else:
                    self.packml.state = PackMLState.IDLE
                self.packml.abort_reason = None
            self.release_force_if_active(best_effort=True, timeout=1.0, force_dirty_check=True)
        return res

    def step_jog(self, owner='hmi', dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base',
                 drx=0.0, dry=0.0) -> CommandResult:
        dx, dy, dz = float(dx), float(dy), float(dz)
        drx, dry, drz = float(drx), float(dry), float(drz)
        ref = str(coord_ref or 'base').strip().lower()
        if ref not in COORD_REFS:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'지원하지 않는 기준 좌표계: {coord_ref} (base 또는 tool)'))
        if abs(dx) > MAX_LINEAR_STEP_MM or abs(dy) > MAX_LINEAR_STEP_MM or abs(dz) > MAX_LINEAR_STEP_MM:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 직선 스텝은 최대 ±{MAX_LINEAR_STEP_MM:.0f} mm까지 허용됩니다'))
        if abs(drx) > MAX_ROT_STEP_DEG or abs(dry) > MAX_ROT_STEP_DEG or abs(drz) > MAX_ROT_STEP_DEG:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 회전 스텝은 최대 ±{MAX_ROT_STEP_DEG:.0f}°까지 허용됩니다'))
        if dx == 0 and dy == 0 and dz == 0 and drx == 0 and dry == 0 and drz == 0:
            return self._record(owner, 'step_jog', CommandResult(False, '이동량이 0입니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))

        def _do_jog():
            if drx != 0.0 or dry != 0.0:
                return self.backend.step_jog(dx, dy, dz, drz, vel, coord_ref=ref, drx=drx, dry=dry)
            if ref == 'base':
                try:
                    return self.backend.step_jog(dx, dy, dz, drz, vel, coord_ref=ref)
                except TypeError:
                    return self.backend.step_jog(dx, dy, dz, drz, vel)
            return self.backend.step_jog(dx, dy, dz, drz, vel, coord_ref=ref)

        return self._run_serialized(owner, 'step_jog', _do_jog)

    def jog_hold(
        self,
        owner='hmi',
        *,
        axis: int = 6,
        ref: int = 0,
        speed_pct: float = 20.0,
        deadman_pressed: bool = False,
        seq: int = 0,
        session_key: Optional[str] = None,
        now: Optional[float] = None,
    ) -> CommandResult:
        """Hold-to-Run 연속 조그 (250ms Watchdog · 상태형 중복 제거 · seq 역전 방어)."""
        try:
            ax = int(axis)
            rf = int(ref)
            sp = float(speed_pct)
            sq = int(seq)
        except (TypeError, ValueError):
            return self._record(owner, 'jog_hold', CommandResult(False, '잘못된 조그 파라미터입니다'))
        if ax not in range(0, 12):
            return self._record(owner, 'jog_hold', CommandResult(False, f'axis는 0~11 범위여야 합니다 ({ax})'))
        if rf not in (0, 1):
            return self._record(owner, 'jog_hold', CommandResult(False, f'ref는 0(BASE) 또는 1(TOOL)이어야 합니다 ({rf})'))

        if deadman_pressed:
            with self._state_lock:
                ok_m, reason_m = self.packml.is_motion_allowed('manual', action='jog_hold')
                if not ok_m:
                    return self._record(owner, 'jog_hold', CommandResult(False, reason_m, data={'locked': True}))
                if self.op_mode == 'auto':
                    return self._record(
                        owner, 'jog_hold',
                        CommandResult(False, f'자동 공정({self.auto_owner}) 실행 중에는 수동 조그를 사용할 수 없습니다',
                                      data={'locked': True}),
                    )

        action, clamped = self.jog_wd.on_packet(
            now, seq=sq, axis=ax, ref=rf, speed_pct=sp,
            deadman=bool(deadman_pressed), session_key=session_key or str(owner),
        )
        if action == 'drop_stale':
            return CommandResult(True, '지연 조그 패킷 무시', data={'action': 'drop_stale'})
        if action == 'keepalive':
            return CommandResult(True, 'jog keepalive', data={'action': 'keepalive', 'speed_pct': clamped})
        if action == 'noop':
            return CommandResult(True, 'jog idle', data={'action': 'noop'})
        ref_label = 'BASE' if rf == 0 else 'TOOL'
        axis_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']
        ax_label = axis_names[ax] if 0 <= ax < len(axis_names) else str(ax)
        if action == 'stop':
            res = self.backend.jog_stop()
            msg = f"{res.message} [{ax_label}/{ref_label}]".strip()
            return self._record(owner, 'jog_hold:stop', CommandResult(res.ok, msg, {**res.data, 'action': 'stop', 'axis': ax, 'ref': rf}))
        # start_or_change
        res = self.backend.jog(ax, rf, clamped)
        msg = f"{res.message} [{ax_label}/{ref_label} {clamped:+.0f}%]".strip()
        return self._record(owner, 'jog_hold:start', CommandResult(res.ok, msg, {**res.data, 'action': 'start_or_change', 'axis': ax, 'ref': rf, 'speed_pct': clamped}))

    def retract_z(self, owner='hmi', dz=50.0, vel=30.0) -> CommandResult:
        dz = float(dz)
        if dz <= 0 or dz > MAX_RETRACT_MM:
            return self._record(owner, 'retract_z', CommandResult(
                False, f'수직 후퇴 거리는 1~{MAX_RETRACT_MM:.0f} mm 범위여야 합니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))
        return self._run_serialized(owner, 'retract_z', lambda: self.backend.retract_z(dz, vel))

    def move_home(self, owner='hmi', current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        vel_j = max(5.0, min(60.0, float(vel_j)))
        res = self._run_serialized(
            owner, 'move_home',
            lambda: self.backend.move_home(current_z=current_z, safe_z=float(safe_z), vel_j=vel_j),
        )
        if res.ok:
            self.refresh_safe_home()
        return res

    def set_robot_mode(self, owner='hmi', mode='auto', moving=False) -> CommandResult:
        """움직이는 중이거나 다른 명령 실행 중에는 모드를 바꾸지 않는다."""
        m = str(mode).strip().lower()
        if m not in ROBOT_MODES:
            return self._record(owner, 'robot_mode', CommandResult(False, f'지원하지 않는 모드: {mode}'))
        if moving:
            return self._record(owner, f'robot_mode:{m}', CommandResult(
                False, '로봇이 움직이는 중에는 모드를 바꿀 수 없습니다'))
        return self._run_serialized(owner, f'robot_mode:{m}', lambda: self.backend.set_robot_mode(m))

    def gripper(self, owner='hmi', action='open', caller='manual') -> CommandResult:
        act = str(action).strip().lower()
        if act not in ('open', 'close'):
            return self._record(owner, 'gripper', CommandResult(False, f'지원하지 않는 그리퍼 명령: {action}'))
        # 끼임·과압 정지(SAFE_STOP/E-STOP) 시 장력 해소를 위해 수동 그리퍼 열기(DO)만 예외 허용 (닫기·자동은 차단)
        allow_estop = (act == 'open' and caller == 'manual')
        return self._run_serialized(
            owner,
            f'gripper:{act}',
            lambda: self.backend.gripper(act),
            allow_when_estopped=allow_estop,
            caller=caller,
        )

    # ---- 범용 실행 프리미티브 (단위테스트 · 스킬 · MoveIt 궤적 공통) -------
    @staticmethod
    def _vec6(values, name):
        try:
            vec = [float(v) for v in values]
        except (TypeError, ValueError):
            raise ValueError(f'{name}은(는) 6개 숫자 배열이어야 합니다')
        if len(vec) != 6:
            raise ValueError(f'{name}은(는) 정확히 6개 값이어야 합니다 ({len(vec)}개 입력)')
        return vec

    def move_line(self, owner='fsm', pos=None, vel=60.0, acc=80.0, coord_ref='base',
                  mode='abs', user_coord_id=None, caller='auto') -> CommandResult:
        try:
            vec = self._vec6(pos, 'pos')
        except ValueError as e:
            return self._record(owner, 'move_line', CommandResult(False, str(e)))
        ref = str(coord_ref or 'base').strip().lower()
        if ref not in PRIM_COORD_REFS:
            return self._record(owner, 'move_line', CommandResult(False, f'지원하지 않는 좌표계: {coord_ref}'))
        mv_mode = str(mode or 'abs').strip().lower()
        if mv_mode not in MOVE_MODES:
            return self._record(owner, 'move_line', CommandResult(False, f'지원하지 않는 이동 모드: {mode}'))
        ucid = None
        if ref == 'user':
            try:
                ucid = int(user_coord_id)
            except (TypeError, ValueError):
                return self._record(owner, 'move_line', CommandResult(False, 'user 좌표계는 user_coord_id(101~200)가 필요합니다'))
            if not 101 <= ucid <= 200:
                return self._record(owner, 'move_line', CommandResult(False, 'user_coord_id는 101~200 범위여야 합니다'))
        v = max(MIN_VEL_MM_S, min(MAX_PRIM_LIN_VEL, float(vel)))
        a = max(10.0, min(MAX_PRIM_LIN_ACC, float(acc)))
        return self._run_serialized(
            owner, 'move_line',
            lambda: self.backend.move_line(vec, vel=v, acc=a, coord_ref=ref, mode=mv_mode, user_coord_id=ucid),
            caller=caller,
            cmd_meta={'target': [round(x, 2) for x in vec], 'vel': round(v, 1), 'ref': ref, 'mode': mv_mode},
        )

    def move_joint(self, owner='fsm', pos_deg=None, vel=30.0, acc=40.0, mode='abs', caller='auto') -> CommandResult:
        try:
            vec = self._vec6(pos_deg, 'pos_deg')
        except ValueError as e:
            return self._record(owner, 'move_joint', CommandResult(False, str(e)))
        mv_mode = str(mode or 'abs').strip().lower()
        if mv_mode not in MOVE_MODES:
            return self._record(owner, 'move_joint', CommandResult(False, f'지원하지 않는 이동 모드: {mode}'))
        v = max(5.0, min(MAX_PRIM_JNT_VEL, float(vel)))
        a = max(10.0, min(MAX_PRIM_JNT_ACC, float(acc)))
        return self._run_serialized(
            owner, 'move_joint',
            lambda: self.backend.move_joint(vec, vel=v, acc=a, mode=mv_mode),
            caller=caller,
            cmd_meta={'target': [round(x, 2) for x in vec], 'vel': round(v, 1), 'mode': mv_mode},
        )

    def move_joint_path(self, owner='fsm', waypoints_deg=None, vel=30.0, acc=40.0,
                        caller='auto', check_start: bool = True, min_points: int = 1) -> CommandResult:
        err = check_joint_path(
            waypoints_deg,
            min_points=min_points,
            current_joints_deg=self.backend.current_joints() if check_start else None,
            check_start=check_start,
        )
        if err:
            return self._record(owner, 'move_joint_path', CommandResult(False, f'관절 경로 거부: {err}'))
        pts = sanitize_joint_path(waypoints_deg)
        v = max(1.0, min(PATH_MAX_VEL_DEG_S, float(vel)))
        a = max(1.0, min(PATH_MAX_ACC_DEG_S2, float(acc)))
        return self._run_serialized(
            owner, 'move_joint_path',
            lambda: self.backend.move_joint_path(pts, vel=v, acc=a),
            caller=caller,
        )

    def follow_joint_path(self, owner='planner', path_deg=(), vel=20.0, acc=40.0,
                          caller='auto', check_start: bool = True) -> CommandResult:
        """MoveIt 등 경로 계획기 호환 별칭 (경유점 2~100개, 출발 자세 <= 2.0° 검증)."""
        return self.move_joint_path(
            owner=owner,
            waypoints_deg=path_deg,
            vel=vel,
            acc=acc,
            caller=caller,
            check_start=check_start,
            min_points=2,
        )

    def force_control(self, owner='fsm', enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0, caller='auto') -> CommandResult:
        on = bool(enable)
        ref = str(coord_ref or 'base').strip().lower()
        if ref not in PRIM_COORD_REFS:
            return self._record(owner, 'force_control', CommandResult(False, f'지원하지 않는 좌표계: {coord_ref}'))
        ucid = None
        if ref == 'user':
            try:
                ucid = int(user_coord_id)
            except (TypeError, ValueError):
                return self._record(owner, 'force_control', CommandResult(False, 'user_coord_id(101~200)가 필요합니다'))
            if not 101 <= ucid <= 200:
                return self._record(owner, 'force_control', CommandResult(False, 'user_coord_id는 101~200 범위여야 합니다'))
        ft = fd = stx = None
        try:
            if on:
                if stiffness is not None:
                    stx = self._vec6(stiffness, 'stiffness')
                if f_target is not None:
                    ft = self._vec6(f_target, 'f_target')
                if f_dir is not None:
                    fd = [1 if int(x) else 0 for x in self._vec6(f_dir, 'f_dir')]
        except ValueError as e:
            return self._record(owner, 'force_control', CommandResult(False, str(e)))

        # 순수 순응 모드 지원: f_target=None 또는 f_dir=[0,0,0,0,0,0]
        is_pure_compliance = on and (ft is None or fd is None or not any(fd))
        if is_pure_compliance:
            ft, fd = None, None

        def _call():
            res = self.backend.force_control(
                enable=on, f_target=ft, f_dir=fd, stiffness=stx,
                coord_ref=ref, user_coord_id=ucid, mod=1 if int(mod) else 0,
            )
            if res.ok:
                with self._state_lock:
                    if not on:
                        self._force_active = False
                        self._comp_active = False
                    else:
                        self._comp_active = True
                        self._force_active = not is_pure_compliance
            return res

        return self._run_serialized(
            owner, 'force_on' if on else 'force_off',
            _call,
            allow_when_estopped=not on,
            caller=caller,
        )

    def force_down(
        self,
        owner='fsm',
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        p = max(1.0, min(60.0, float(push_n)))
        th = max(0.5, min(60.0, float(threshold_n)))
        h = max(0.0, min(5.0, float(hold_sec)))
        to = max(0.5, min(60.0, float(timeout_sec)))
        mt = max(0.0, min(50.0, float(min_travel_mm)))
        stx = None
        if stiffness is not None:
            try:
                stx = self._vec6(stiffness, 'stiffness')
            except ValueError as e:
                return self._record(owner, 'force_down', CommandResult(False, str(e)))

        def _call():
            try:
                return self.backend.force_down(
                    push_n=p,
                    threshold_n=th,
                    hold_sec=h,
                    timeout_sec=to,
                    min_travel_mm=mt,
                    stiffness=stx,
                )
            finally:
                with self._state_lock:
                    self._force_active = False
                    self._comp_active = False

        return self._run_serialized(
            owner, 'force_down', _call, caller=caller,
            cmd_meta={'push_n': round(p, 1), 'threshold_n': round(th, 1)},
        )

    def wiggle_place(
        self,
        owner='fsm',
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp=None,
        period=None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        p = max(1.0, min(50.0, float(push_n)))
        to = max(0.5, min(30.0, float(timeout_sec)))
        pref = 'base' if str(periodic_ref or 'tool').strip().lower() == 'base' else 'tool'
        amp_v = per_v = stx = None
        try:
            if amp is not None:
                amp_v = self._vec6(amp, 'amp')
            if period is not None:
                per_v = self._vec6(period, 'period')
            if stiffness is not None:
                stx = self._vec6(stiffness, 'stiffness')
        except ValueError as e:
            return self._record(owner, 'wiggle_place', CommandResult(False, str(e)))

        def _call():
            try:
                return self.backend.wiggle_place(
                    target_z_max_mm=float(target_z_max_mm),
                    push_n=p,
                    amp=amp_v,
                    period=per_v,
                    timeout_sec=to,
                    periodic_ref=pref,
                    stiffness=stx,
                )
            finally:
                with self._state_lock:
                    self._force_active = False
                    self._comp_active = False

        return self._run_serialized(
            owner, 'wiggle_place', _call, caller=caller,
            cmd_meta={'target_z': round(float(target_z_max_mm), 2), 'push_n': round(p, 1)},
        )

    def slide_to(
        self,
        owner='fsm',
        target_pose_base=None,
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness=None,
        caller='auto',
    ) -> CommandResult:
        try:
            vec = self._vec6(target_pose_base, 'target_pose_base')
            stx = self._vec6(stiffness, 'stiffness') if stiffness is not None else None
        except ValueError as e:
            return self._record(owner, 'slide_to', CommandResult(False, str(e)))
        v = max(1.0, min(50.0, float(vel)))
        fl = max(0.5, min(30.0, float(force_limit_n)))
        p = max(0.5, min(40.0, float(push_n)))
        to = max(0.5, min(30.0, float(timeout_sec)))

        def _call():
            try:
                return self.backend.slide_to(
                    target_pose_base=vec,
                    vel=v,
                    force_limit_n=fl,
                    push_n=p,
                    timeout_sec=to,
                    stiffness=stx,
                )
            finally:
                with self._state_lock:
                    self._force_active = False
                    self._comp_active = False

        return self._run_serialized(
            owner, 'slide_to', _call, caller=caller,
            cmd_meta={'target': [round(x, 2) for x in vec], 'vel': round(v, 1), 'push_n': round(p, 1)},
        )
