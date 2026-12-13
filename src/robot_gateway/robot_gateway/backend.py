"""기종 무관 로봇 쓰기 백엔드 추상 인터페이스."""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import time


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

    @abstractmethod
    def estop(self) -> CommandResult:
        """최우선 급정지 및 힘/순응제어 해제."""

    @abstractmethod
    def reset_safety(self, robot_state=None) -> CommandResult:
        """안전정지(SAFE_STOP / SAFE_OFF) 리셋 요청."""

    @abstractmethod
    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0) -> CommandResult:
        """베이스 좌표계 기준 상대 스텝 이동 (mm, deg)."""

    @abstractmethod
    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        """현재 위치에서 Base +Z 방향 수직 안전 후퇴 (mm)."""

    @abstractmethod
    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        """필요 시 수직 안전 후퇴 후 홈 자세로 관절 이동."""

    @abstractmethod
    def gripper(self, action: str) -> CommandResult:
        """그리퍼 제어: action in ('open', 'close')."""

    def reset_demo_estop(self) -> CommandResult:
        """데모 백엔드 전용 정지 해제 (실기 백엔드에서는 미지원)."""
        return CommandResult(False, '실기 백엔드에서는 지원하지 않습니다')
