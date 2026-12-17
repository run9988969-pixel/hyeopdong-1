"""기종 무관 로봇 쓰기 백엔드 추상 인터페이스."""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import time
from typing import Callable, Optional


@dataclass
class CommandResult:
    ok: bool
    message: str
    data: dict = field(default_factory=dict)


@dataclass
class AuditEntry:
    clock: str
    owner: str
    action: str
    ok: bool
    message: str
    unix: float = field(default_factory=time.time)

    def to_dict(self):
        return {
            'clock': self.clock,
            'owner': self.owner,
            'action': self.action,
            'ok': self.ok,
            'message': self.message,
        }


class RobotBackend(ABC):
    """어떤 로봇 드라이버(두산, MoveIt, UR, Mock 등)든 구현하는 최소 쓰기 계약."""

    name = 'generic'

    def set_cancel_checker(self, fn: Optional[Callable[[], bool]]) -> None:
        """현재 실행 중인 직렬 모션의 abort_epoch 취소 검사기를 바인딩한다."""
        self._cancel_fn = fn

    def is_cancelled(self) -> bool:
        fn = getattr(self, '_cancel_fn', None)
        if fn is None:
            return False
        try:
            return bool(fn())
        except Exception:
            return False

    def get_robot_state(self) -> Optional[int]:
        """최신 드라이버 상태 코드(DsrState 정수)를 반환한다. 미지원 시 None."""
        return None

    def current_joints(self) -> Optional[list]:
        """현재 6축 관절각(deg)을 반환한다. 미지원 시 None."""
        return None

    @property
    def system_kind(self) -> str:
        """실행 대상 시스템 종류: 'real' | 'virtual' | 'mock' | 'unknown'."""
        return 'unknown'

    @property
    def pose_ts(self) -> float:
        """마지막 유효 Base TCP 좌표 갱신 monotonic 시각(초). 미수신 시 0.0."""
        return 0.0

    @property
    def is_throttled(self) -> bool:
        """모션/조그/복구 중 비필수 폴링 감속 여부."""
        return False

    @abstractmethod
    def estop(self) -> CommandResult:
        """1단계 최우선 급정지(DR_QSTOP) 및 힘/순응제어 해제."""

    def servo_off(self) -> CommandResult:
        """2단계 하드 차단(SS1): 급정지 후 서보 전원 차단(STATE_SAFE_OFF)."""
        return CommandResult(False, f'{self.name} 백엔드는 서보 차단을 지원하지 않습니다')

    @abstractmethod
    def reset_safety(self, robot_state=None) -> CommandResult:
        """안전정지(SAFE_STOP / SAFE_OFF / SAFE_STOP2 / SAFE_OFF2 / RECOVERY) 리셋 요청."""

    @abstractmethod
    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base', drx=0.0, dry=0.0) -> CommandResult:
        """지정 좌표계('base'=월드 | 'tool'=TCP) 기준 상대 스텝 이동 (mm, deg)."""

    def jog(self, axis: int, ref: int, speed_pct: float) -> CommandResult:
        """Hold-to-Run 연속 조그 시작/변경 (axis: 0..5 관절 / 6..11 직교, speed_pct: -100..+100)."""
        return CommandResult(False, f'{self.name} 백엔드는 연속 조그(jog)를 지원하지 않습니다')

    def jog_stop(self) -> CommandResult:
        """Hold-to-Run 연속 조그 즉시 정지."""
        return CommandResult(False, f'{self.name} 백엔드는 연속 조그 정지를 지원하지 않습니다')

    @abstractmethod
    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        """현재 위치에서 Base +Z 방향 수직 안전 후퇴 (mm)."""

    @abstractmethod
    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        """필요 시 수직 안전 후퇴 후 홈 자세로 관절 이동."""

    @abstractmethod
    def gripper(self, action: str) -> CommandResult:
        """그리퍼 제어: action in ('open', 'close')."""

    def set_robot_mode(self, mode: str) -> CommandResult:
        """로봇 운전 모드 전환: mode in ('manual', 'auto'). 수동 모드에서 직접교시가 가능하다."""
        return CommandResult(False, f'{self.name} 백엔드는 모드 전환을 지원하지 않습니다')

    def set_speed(self, percent: int) -> CommandResult:
        """전체 운전 속도 비율(1~100 %) 변경. 동작 중에도 적용된다."""
        return CommandResult(False, f'{self.name} 백엔드는 속도 변경을 지원하지 않습니다')

    def move_line(self, pos, vel=60.0, acc=80.0, coord_ref='base', mode='abs', user_coord_id=None) -> CommandResult:
        """범용 직선 이동(6축 [X,Y,Z,A,B,C], mm/deg). coord_ref: base|tool|user, mode: abs|rel."""
        return CommandResult(False, f'{self.name} 백엔드는 move_line을 지원하지 않습니다')

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        """범용 관절 이동(6축 [J1..J6], deg). mode: abs|rel."""
        return CommandResult(False, f'{self.name} 백엔드는 move_joint를 지원하지 않습니다')

    def move_joint_path(self, waypoints_deg, vel=30.0, acc=40.0) -> CommandResult:
        """관절 웨이포인트 배열 실행(MoveIt·RRT·커스텀 궤적 공통 실행용)."""
        return CommandResult(False, f'{self.name} 백엔드는 move_joint_path를 지원하지 않습니다')

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0) -> CommandResult:
        """순응·힘제어 시작(enable=True) 및 해제(enable=False)."""
        return CommandResult(False, f'{self.name} 백엔드는 force_control을 지원하지 않습니다')

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        """Z 하향 순응+힘 가압 후 목표 힘 도달 시 정지하고 실측 접촉 Base Z를 반환한다."""
        return CommandResult(False, f'{self.name} 백엔드는 force_down을 지원하지 않습니다')

    def wiggle_place(
        self,
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp=None,
        period=None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness=None,
    ) -> CommandResult:
        """하향 가압 + 비동기 주기 진동(amove_periodic) 중 목표 Base Z 이하 도달 시 정지한다."""
        return CommandResult(False, f'{self.name} 백엔드는 wiggle_place를 지원하지 않습니다')

    def slide_to(
        self,
        target_pose_base,
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness=None,
    ) -> CommandResult:
        """하향 가압 유지 + 저속 직선 이동 중 측면 외력 변화(ΔFxy) 감지 시 정지한다."""
        return CommandResult(False, f'{self.name} 백엔드는 slide_to를 지원하지 않습니다')

    def reset_demo_estop(self) -> CommandResult:
        """데모 백엔드 전용 정지 해제 (실기 백엔드에서는 미지원)."""
        return CommandResult(False, '실기 백엔드에서는 지원하지 않습니다')
