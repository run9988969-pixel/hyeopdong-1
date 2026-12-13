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


class RobotGateway:
    """로봇 기종과 무관하게 안전한 단일 쓰기 관문 역할을 수행한다."""

    def __init__(self, backend: RobotBackend, on_event=None, max_audit=100):
        self.backend = backend
        self._on_event = on_event
        self._motion_lock = threading.Lock()
        self._audit_lock = threading.Lock()
        self._audit = deque(maxlen=max_audit)
        self._busy_action = None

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
    def estop(self, owner='hmi') -> CommandResult:
        res = self.backend.estop()
        return self._record(owner, 'estop', res, level='err')

    def reset_demo_estop(self, owner='hmi') -> CommandResult:
        res = self.backend.reset_demo_estop()
        return self._record(owner, 'demo_resume', res)

    # ---- 직렬 실행 명령 (한 번에 1개만) -----------------------------------
    def _run_serialized(self, owner, action, fn) -> CommandResult:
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
        return self._run_serialized(owner, 'reset_safety', lambda: self.backend.reset_safety(robot_state=robot_state))

    def step_jog(self, owner='hmi', dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0) -> CommandResult:
        dx, dy, dz, drz = float(dx), float(dy), float(dz), float(drz)
        if abs(dx) > MAX_LINEAR_STEP_MM or abs(dy) > MAX_LINEAR_STEP_MM or abs(dz) > MAX_LINEAR_STEP_MM:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 직선 스텝은 최대 ±{MAX_LINEAR_STEP_MM:.0f} mm까지 허용됩니다'))
        if abs(drz) > MAX_ROT_STEP_DEG:
            return self._record(owner, 'step_jog', CommandResult(
                False, f'1회 회전 스텝은 최대 ±{MAX_ROT_STEP_DEG:.0f}°까지 허용됩니다'))
        if dx == 0 and dy == 0 and dz == 0 and drz == 0:
            return self._record(owner, 'step_jog', CommandResult(False, '이동량이 0입니다'))
        vel = max(MIN_VEL_MM_S, min(MAX_VEL_MM_S, float(vel)))
        return self._run_serialized(owner, 'step_jog', lambda: self.backend.step_jog(dx, dy, dz, drz, vel))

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

    def gripper(self, owner='hmi', action='open') -> CommandResult:
        act = str(action).strip().lower()
        if act not in ('open', 'close'):
            return self._record(owner, 'gripper', CommandResult(False, f'지원하지 않는 그리퍼 명령: {action}'))
        return self._run_serialized(owner, f'gripper:{act}', lambda: self.backend.gripper(act))
