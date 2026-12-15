"""범용 RobotGateway 코어: 모션 직렬화 · E-STOP 최우선 · 안전 한계 검사 · 감사 로그."""
from collections import deque
import threading
import time

from .backend import AuditEntry, CommandResult, RobotBackend

MAX_LINEAR_STEP_MM = 50.0
MAX_ROT_STEP_DEG = 30.0
MIN_VEL_MM_S = 5.0
MAX_VEL_MM_S = 100.0
MAX_RETRACT_MM = 150.0
MAX_PRIM_LIN_VEL = 250.0
MAX_PRIM_LIN_ACC = 500.0
MAX_PRIM_JNT_VEL = 120.0
MAX_PRIM_JNT_ACC = 200.0
MAX_WAYPOINTS = 100
ROBOT_MODES = ('manual', 'auto')
COORD_REFS = ('base', 'tool')
PRIM_COORD_REFS = ('base', 'tool', 'user')
MOVE_MODES = ('abs', 'rel')
MIN_SPEED_PCT, MAX_SPEED_PCT = 1, 100


class RobotGateway:
    """로봇 기종과 무관하게 안전한 단일 쓰기 관문 역할을 수행한다."""

    def __init__(self, backend: RobotBackend, on_event=None, max_audit=100):
        self.backend = backend
        self._on_event = on_event
        self._motion_lock = threading.Lock()
        self._reset_lock = threading.Lock()     # 안전 리셋끼리만 겹치지 않게 (이동 잠금과 별개)
        self._state_lock = threading.Lock()
        self._audit_lock = threading.Lock()
        self._audit = deque(maxlen=max_audit)
        self._busy_action = None
        self._speed_pct = None      # 마지막으로 성공한 운전 속도 (드라이버에 조회 서비스가 없음)
        self._estop_latched = False
        self._estop_reason = None
        self._op_mode = 'manual'    # 'manual' | 'auto'
        self._auto_owner = None

    @property
    def speed_pct(self):
        return self._speed_pct

    @property
    def estop_latched(self):
        with self._state_lock:
            return self._estop_latched

    @property
    def estop_reason(self):
        with self._state_lock:
            return self._estop_reason

    @property
    def op_mode(self):
        with self._state_lock:
            return self._op_mode

    @property
    def auto_owner(self):
        with self._state_lock:
            return self._auto_owner

    def status(self):
        with self._state_lock:
            return {
                'speed_pct': self._speed_pct,
                'estop_latched': self._estop_latched,
                'estop_reason': self._estop_reason,
                'op_mode': self._op_mode,
                'auto_owner': self._auto_owner,
                'busy': self._busy_action is not None,
            }

    @property
    def busy(self):
        return self._busy_action is not None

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

    # ---- 최우선 명령 (모션 락 무시) ---------------------------------------
    def estop(self, owner='hmi', reason=None) -> CommandResult:
        with self._state_lock:
            self._estop_latched = True
            self._estop_reason = reason or f'{owner} 비상정지'
            self._op_mode = 'manual'
            self._auto_owner = None
        res = self.backend.estop()
        msg = res.message + (' (서버 잠금 활성)' if res.ok else ' — 서버 잠금은 활성화됨')
        return self._record(owner, 'estop', CommandResult(res.ok, msg, {**res.data, 'estop_latched': True}), level='err')

    def servo_off(self, owner='hmi', reason=None) -> CommandResult:
        """2단계 하드 차단(SS1): 모션 락을 우회해 급정지 후 서보 전원을 차단한다."""
        with self._state_lock:
            self._estop_latched = True
            self._estop_reason = reason or f'{owner} 서보 차단(SS1)'
            self._op_mode = 'manual'
            self._auto_owner = None
        res = self.backend.servo_off()
        return self._record(
            owner, 'servo_off',
            CommandResult(res.ok, res.message, {**res.data, 'estop_latched': True}),
            level='err',
        )

    def clear_estop(self, owner='hmi') -> CommandResult:
        """원인 확인 후 명시적으로 서버 E-STOP 래치를 해제한다."""
        with self._state_lock:
            was_latched = self._estop_latched
            self._estop_latched = False
            self._estop_reason = None
        if not was_latched:
            return self._record(owner, 'clear_estop', CommandResult(True, '이미 비상정지 잠금이 해제되어 있습니다'))
        return self._record(owner, 'clear_estop', CommandResult(True, '비상정지(E-STOP) 잠금 해제 완료'))

    def reset_demo_estop(self, owner='hmi') -> CommandResult:
        res = self.backend.reset_demo_estop()
        if res.ok:
            with self._state_lock:
                self._estop_latched = False
                self._estop_reason = None
        return self._record(owner, 'demo_resume', res)

    # ---- AUTO / MANUAL 운영 모드 중재 (향후 AssemblySkills 연동용) --------
    def acquire_auto_lease(self, owner='fsm') -> CommandResult:
        with self._state_lock:
            if self._estop_latched:
                return self._record(owner, 'auto_lease', CommandResult(
                    False, '비상정지(E-STOP) 잠금 상태입니다 — 해제 후 자동 공정을 시작할 수 있습니다',
                    data={'locked': True}))
            if self._op_mode == 'auto' and self._auto_owner != owner:
                return self._record(owner, 'auto_lease', CommandResult(
                    False, f'다른 자동 공정({self._auto_owner})이 실행 중입니다'))
            if self._motion_lock.locked():
                return self._record(owner, 'auto_lease', CommandResult(
                    False, f'수동 동작({self._busy_action}) 실행 중에는 자동 공정을 시작할 수 없습니다'))
            self._op_mode = 'auto'
            self._auto_owner = owner
        return self._record(owner, 'auto_lease', CommandResult(True, f'자동 공정 권한 획득 ({owner})'))

    def release_auto_lease(self, owner='fsm') -> CommandResult:
        with self._state_lock:
            if self._op_mode == 'auto' and self._auto_owner not in (None, owner):
                return self._record(owner, 'auto_release', CommandResult(
                    False, f'권한 소유자({self._auto_owner})가 아닙니다'))
            self._op_mode = 'manual'
            self._auto_owner = None
        return self._record(owner, 'auto_release', CommandResult(True, f'자동 공정 권한 반납 ({owner})'))

    def check_auto_ok(self, owner=None):
        """자동 공정 단계 실행 전 권한·비상정지 여부를 확인한다. → (ok, reason)"""
        with self._state_lock:
            if self._estop_latched:
                return False, f'비상정지(E-STOP) 잠금 상태 ({self._estop_reason or "해제 필요"})'
            if self._op_mode != 'auto':
                return False, '자동 공정(AUTO) 모드가 아닙니다'
            if owner is not None and self._auto_owner != owner:
                return False, f'자동 공정 권한 소유자 불일치 (현재: {self._auto_owner})'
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

    # ---- 직렬 실행 명령 (한 번에 1개만) -----------------------------------
    def _run_serialized(self, owner, action, fn, *, allow_when_estopped=False,
                        allow_when_auto=False, caller='manual') -> CommandResult:
        with self._state_lock:
            if not allow_when_estopped and self._estop_latched:
                return self._record(owner, action, CommandResult(
                    False,
                    '비상정지(E-STOP) 잠금 상태입니다 — 원인 확인 후 [비상정지 해제]를 눌러주세요',
                    data={'locked': True},
                ))
            if caller == 'auto':
                if self._op_mode != 'auto':
                    return self._record(owner, action, CommandResult(
                        False, '자동 공정(AUTO) 권한을 먼저 획득해야 합니다', data={'locked': True}))
                if self._auto_owner not in (None, owner):
                    return self._record(owner, action, CommandResult(
                        False, f'다른 자동 공정({self._auto_owner})이 권한을 점유 중입니다', data={'locked': True}))
            elif not allow_when_auto and self._op_mode == 'auto':
                return self._record(owner, action, CommandResult(
                    False,
                    f'자동 공정({self._auto_owner}) 실행 중에는 수동 제어를 사용할 수 없습니다',
                    data={'locked': True},
                ))
        if not self._motion_lock.acquire(blocking=False):
            return self._record(owner, action, CommandResult(
                False, f'다른 동작({self._busy_action}) 실행 중입니다'))
        self._busy_action = action
        try:
            res = fn()
        except Exception as e:
            res = CommandResult(False, f'{action} 실행 오류: {e}')
        finally:
            self._busy_action = None
            self._motion_lock.release()
        return self._record(owner, action, res)

    def reset_safety(self, owner='hmi', robot_state=None) -> CommandResult:
        """안전정지·서보 리셋. E-STOP 처럼 이동 잠금(_motion_lock)을 기다리지 않는다.
        안전정지가 걸리면 진행 중이던 이동 서비스 호출이 시간 초과까지 잠금을 쥐고 있어,
        이동 명령 뒤에 줄을 세우면 리셋 버튼이 '다른 동작 실행 중'으로 거부되기 때문."""
        if not self._reset_lock.acquire(blocking=False):
            return self._record(owner, 'reset_safety', CommandResult(False, '안전 리셋이 이미 진행 중입니다'))
        try:
            res = self.backend.reset_safety(robot_state=robot_state)
        except Exception as e:
            res = CommandResult(False, f'reset_safety 실행 오류: {e}')
        finally:
            self._reset_lock.release()
        res = self._record(owner, 'reset_safety', res)
        if res.ok:
            with self._state_lock:
                self._estop_latched = False
                self._estop_reason = None
        return res

    def step_jog(self, owner='hmi', dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base') -> CommandResult:
        dx, dy, dz, drz = float(dx), float(dy), float(dz), float(drz)
        ref = str(coord_ref or 'base').strip().lower()
        if ref not in COORD_REFS:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'지원하지 않는 기준 좌표계: {coord_ref} (base 또는 tool)'))
        if abs(dx) > MAX_LINEAR_STEP_MM or abs(dy) > MAX_LINEAR_STEP_MM or abs(dz) > MAX_LINEAR_STEP_MM:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 직선 스텝은 최대 ±{MAX_LINEAR_STEP_MM:.0f} mm까지 허용됩니다'))
        if abs(drz) > MAX_ROT_STEP_DEG:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 회전 스텝은 최대 ±{MAX_ROT_STEP_DEG:.0f}°까지 허용됩니다'))
        if dx == 0 and dy == 0 and dz == 0 and drz == 0:
            return self._record(owner, 'step_jog', CommandResult(False, '이동량이 0입니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))
        def _do_jog():
            if ref == 'base':
                try:
                    return self.backend.step_jog(dx, dy, dz, drz, vel, coord_ref=ref)
                except TypeError:
                    return self.backend.step_jog(dx, dy, dz, drz, vel)
            return self.backend.step_jog(dx, dy, dz, drz, vel, coord_ref=ref)

        return self._run_serialized(owner, 'step_jog', _do_jog)

    def retract_z(self, owner='hmi', dz=50.0, vel=30.0) -> CommandResult:
        dz = float(dz)
        if dz <= 0 or dz > MAX_RETRACT_MM:
            return self._record(owner, 'retract_z', CommandResult(
                False, f'수직 후퇴 거리는 1~{MAX_RETRACT_MM:.0f} mm 범위여야 합니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))
        return self._run_serialized(owner, 'retract_z', lambda: self.backend.retract_z(dz, vel))

    def move_home(self, owner='hmi', current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        vel_j = max(5.0, min(60.0, float(vel_j)))
        return self._run_serialized(
            owner, 'move_home',
            lambda: self.backend.move_home(current_z=current_z, safe_z=float(safe_z), vel_j=vel_j),
        )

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
        return self._run_serialized(owner, f'gripper:{act}', lambda: self.backend.gripper(act), caller=caller)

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
        )

    def move_joint_path(self, owner='fsm', waypoints_deg=None, vel=30.0, acc=40.0, caller='auto') -> CommandResult:
        if not isinstance(waypoints_deg, (list, tuple)) or not waypoints_deg:
            return self._record(owner, 'move_joint_path', CommandResult(False, 'waypoints_deg는 1개 이상의 6축 관절 배열이어야 합니다'))
        if len(waypoints_deg) > MAX_WAYPOINTS:
            return self._record(owner, 'move_joint_path', CommandResult(
                False, f'웨이포인트는 최대 {MAX_WAYPOINTS}개까지 지원합니다 ({len(waypoints_deg)}개)'))
        try:
            pts = [self._vec6(wp, f'waypoints_deg[{i}]') for i, wp in enumerate(waypoints_deg)]
        except ValueError as e:
            return self._record(owner, 'move_joint_path', CommandResult(False, str(e)))
        v = max(5.0, min(MAX_PRIM_JNT_VEL, float(vel)))
        a = max(10.0, min(MAX_PRIM_JNT_ACC, float(acc)))
        return self._run_serialized(
            owner, 'move_joint_path',
            lambda: self.backend.move_joint_path(pts, vel=v, acc=a),
            caller=caller,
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
        return self._run_serialized(
            owner, 'force_on' if on else 'force_off',
            lambda: self.backend.force_control(
                enable=on, f_target=ft, f_dir=fd, stiffness=stx,
                coord_ref=ref, user_coord_id=ucid, mod=1 if int(mod) else 0),
            allow_when_estopped=not on,
            caller=caller,
        )
