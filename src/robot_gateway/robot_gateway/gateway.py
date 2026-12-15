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
ROBOT_MODES = ('manual', 'auto')
COORD_REFS = ('base', 'tool')
MIN_SPEED_PCT, MAX_SPEED_PCT = 1, 100
# 관절 경로 (MoveIt 계획 결과 실행) 안전 한계
PATH_MAX_POINTS = 100                 # dsr_msgs2 MoveSplineJoint 최대 경유점
PATH_MAX_STEP_DEG = 20.0              # 이웃 경유점 사이 관절 변화 한계 (계획이 촘촘해야 스플라인이 벗어나지 않음)
PATH_START_TOL_DEG = 2.0              # 첫 경유점이 현재 관절각과 이만큼 안이어야 함
PATH_MAX_VEL_DEG_S, PATH_MAX_ACC_DEG_S2 = 60.0, 120.0
# M0609 관절 범위 (deg): J3 만 ±150, 나머지 ±360
JOINT_LIMITS_DEG = [(-360, 360), (-360, 360), (-150, 150), (-360, 360), (-360, 360), (-360, 360)]


class RobotGateway:
    """로봇 기종과 무관하게 안전한 단일 쓰기 관문 역할을 수행한다."""

    def __init__(self, backend: RobotBackend, on_event=None, max_audit=100):
        self.backend = backend
        self._on_event = on_event
        self._motion_lock = threading.Lock()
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
    def _run_serialized(self, owner, action, fn, *, allow_when_estopped=False, allow_when_auto=False) -> CommandResult:
        with self._state_lock:
            if not allow_when_estopped and self._estop_latched:
                return self._record(owner, action, CommandResult(
                    False,
                    '비상정지(E-STOP) 잠금 상태입니다 — 원인 확인 후 [비상정지 해제]를 눌러주세요',
                    data={'locked': True},
                ))
            if not allow_when_auto and self._op_mode == 'auto':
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
        res = self._run_serialized(
            owner, 'reset_safety',
            lambda: self.backend.reset_safety(robot_state=robot_state),
            allow_when_estopped=True,
            allow_when_auto=True,
        )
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

    def follow_joint_path(self, owner='planner', path_deg=(), vel=20.0, acc=40.0) -> CommandResult:
        """MoveIt 등 경로 계획기가 만든 관절 경로를 실행한다 (자동 공정 동작).
        AUTO 권한(acquire_auto_lease) 을 가진 owner 만 실행할 수 있고, E-STOP 잠금 중에는 거부한다.
        경유점 개수·관절 범위·이웃 간 변화·출발점(현재 관절각) 을 먼저 검사하고, 하나라도 어긋나면 움직이지 않는다."""
        ok, reason = self.check_auto_ok(owner)
        if not ok:
            return self._record(owner, 'joint_path', CommandResult(
                False, f'관절 경로 거부: {reason}', data={'locked': True}))
        err = check_joint_path(path_deg)
        if err:
            return self._record(owner, 'joint_path', CommandResult(False, f'관절 경로 거부: {err}'))
        path = [[float(v) for v in q] for q in path_deg]
        vel = max(1.0, min(PATH_MAX_VEL_DEG_S, float(vel)))
        acc = max(1.0, min(PATH_MAX_ACC_DEG_S2, float(acc)))

        def run():
            ok2, reason2 = self.check_auto_ok(owner)      # 락을 기다리는 사이 E-STOP 이 눌렸을 수 있음
            if not ok2:
                return CommandResult(False, f'관절 경로 거부: {reason2}', data={'locked': True})
            cur = self.backend.current_joints()
            if cur is None:
                return CommandResult(False, '관절 경로 거부: 현재 관절각을 읽을 수 없어 출발점을 확인할 수 없습니다')
            d = max(abs(a - b) for a, b in zip(path[0], cur))
            if d > PATH_START_TOL_DEG:
                return CommandResult(False, f'관절 경로 거부: 출발점이 현재 자세와 {d:.1f}° 다릅니다 (허용 {PATH_START_TOL_DEG}°) → 다시 계획하세요')
            return self.backend.move_joint_path(path, vel=vel, acc=acc)
        return self._run_serialized(owner, 'joint_path', run, allow_when_auto=True)

    def set_robot_mode(self, owner='hmi', mode='auto', moving=False) -> CommandResult:
        """움직이는 중이거나 다른 명령 실행 중에는 모드를 바꾸지 않는다."""
        m = str(mode).strip().lower()
        if m not in ROBOT_MODES:
            return self._record(owner, 'robot_mode', CommandResult(False, f'지원하지 않는 모드: {mode}'))
        if moving:
            return self._record(owner, f'robot_mode:{m}', CommandResult(
                False, '로봇이 움직이는 중에는 모드를 바꿀 수 없습니다'))
        return self._run_serialized(owner, f'robot_mode:{m}', lambda: self.backend.set_robot_mode(m))

    def gripper(self, owner='hmi', action='open') -> CommandResult:
        act = str(action).strip().lower()
        if act not in ('open', 'close'):
            return self._record(owner, 'gripper', CommandResult(False, f'지원하지 않는 그리퍼 명령: {action}'))
        # AUTO 권한 소유자는 자동 공정 중에도 그리퍼를 쓸 수 있다 (다른 owner·HMI 는 여전히 차단)
        with self._state_lock:
            is_auto_owner = self._op_mode == 'auto' and self._auto_owner == owner
        return self._run_serialized(owner, f'gripper:{act}', lambda: self.backend.gripper(act),
                                    allow_when_auto=is_auto_owner)

    def move_line(self, owner='fsm', pose=(), vel=50.0, acc=100.0) -> CommandResult:
        """자동 공정용 절대 직선 이동 (베이스 좌표 posx [mm, deg]). AUTO 권한 소유자만, E-STOP 잠금 중 거부."""
        import math
        ok, reason = self.check_auto_ok(owner)
        if not ok:
            return self._record(owner, 'move_line', CommandResult(False, f'직선 이동 거부: {reason}', data={'locked': True}))
        try:
            p = [float(v) for v in pose]
        except (TypeError, ValueError):
            p = []
        if len(p) != 6 or not all(math.isfinite(v) for v in p):
            return self._record(owner, 'move_line', CommandResult(False, '직선 이동 거부: 좌표는 숫자 6개(X,Y,Z,A,B,C)여야 합니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))
        acc = max(10.0, min(2 * MAX_VEL_MM_S, float(acc)))

        def run():
            ok2, reason2 = self.check_auto_ok(owner)
            if not ok2:
                return CommandResult(False, f'직선 이동 거부: {reason2}', data={'locked': True})
            return self.backend.move_line(p, vel=vel, acc=acc)
        return self._run_serialized(owner, 'move_line', run, allow_when_auto=True)


def check_joint_path(path_deg):
    """관절 경로 형식·범위 검사. 문제가 있으면 이유 문자열, 없으면 None."""
    import math
    try:
        path = [[float(v) for v in q] for q in path_deg]
    except (TypeError, ValueError):
        return '숫자가 아닌 값이 있습니다'
    if not 2 <= len(path) <= PATH_MAX_POINTS:
        return f'경유점은 2~{PATH_MAX_POINTS}개여야 합니다 (받은 {len(path)}개)'
    for i, q in enumerate(path):
        if len(q) != 6 or not all(math.isfinite(v) for v in q):
            return f'{i + 1}번 경유점이 관절 6개 숫자가 아닙니다'
        for j, (v, (lo, hi)) in enumerate(zip(q, JOINT_LIMITS_DEG)):
            if not lo <= v <= hi:
                return f'{i + 1}번 경유점 J{j + 1}={v:.1f}° 가 범위({lo}~{hi}°) 밖입니다'
    for i, (a, b) in enumerate(zip(path, path[1:])):
        d = max(abs(x - y) for x, y in zip(a, b))
        if d > PATH_MAX_STEP_DEG:
            return f'{i + 1}→{i + 2}번 경유점 사이 관절 변화 {d:.1f}° 가 한계({PATH_MAX_STEP_DEG}°)를 넘습니다'
    return None
