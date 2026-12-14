"""AssemblySkills 인터페이스와 구현 (임시, docs/unit_test_guide.md 기준).

FSM(runner.py) 은 블록마다 pick → transport → place → press_and_verify 를 부른다.
  - MockSkills   : 로봇 없이 PC 에서 FSM·예외 흐름 검증 (실패를 일부러 넣을 수 있음)
  - DoosanSkills : 실로봇. transport 는 MoveIt 으로 놓인 블록을 피하는 경로 → robot_gateway.follow_joint_path.
                   pick / place / press_and_verify 는 팀원 BrickPlacement 연결 전이라 '미구현' 으로 안전하게 멈춘다.

모든 실로봇 쓰기 명령은 robot_gateway 를 거친다 (architecture.md 5층 원칙).
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

# SkillResult.kind: FSM 이 다음 상태를 정하는 데 씀
OK = 'ok'
REFILL = 'refill'            # 레인이 비었음 → PAUSED_REFILL (작업자 보충 후 같은 블록부터)
VERIFY_FAIL = 'verify_fail'  # 끼움 확인 실패 → PAUSED_VERIFY (작업자 확인 후 같은 블록부터)
ABORT = 'abort'              # 계속할 수 없음 (계획 실패, 미구현, E-STOP 등) → ABORTED


@dataclass
class SkillResult:
    ok: bool
    message: str
    kind: str = OK
    data: dict = field(default_factory=dict)

    @classmethod
    def success(cls, message, **data):
        return cls(True, message, OK, data)

    @classmethod
    def fail(cls, kind, message, **data):
        return cls(False, message, kind, data)


class AssemblySkills(ABC):
    """팀원이 구현·튜닝하는 단위 동작 (unit_test_guide 2절) + 운반(transport)."""

    name = 'skills'

    def begin(self, gateway, owner):
        """공정 시작 시 한 번 (게이트웨이·AUTO 권한 소유자 전달)."""
        self.gw, self.owner = gateway, owner

    def end(self):
        """공정 끝 (정상·중단 모두)."""

    @abstractmethod
    def pick(self, task) -> SkillResult:
        """레인에서 task 블록을 집어 들어 올린다."""

    @abstractmethod
    def transport(self, task, placed) -> SkillResult:
        """집은 블록을 놓을 자리 위(접근점)까지 옮긴다. placed: 이미 놓인 블록 task 목록 (피할 대상)."""

    @abstractmethod
    def place(self, task) -> SkillResult:
        """접근점에서 내려가 흔들며 끼우고 놓는다."""

    @abstractmethod
    def press_and_verify(self, task) -> SkillResult:
        """닫은 손가락으로 press 칸을 눌러 끼우고 높이를 확인한다."""


class MockSkills(AssemblySkills):
    """로봇 없이 동작. fail={'pick': {3: 'refill'}, 'press_and_verify': {5: 'verify_fail'}} 처럼
    (단계 → {순서: 실패 종류}) 로 실패를 한 번씩 넣을 수 있다 (재개 시험용)."""

    name = 'mock'

    def __init__(self, fail=None):
        self.fail = {k: dict(v) for k, v in (fail or {}).items()}
        self.calls = []
        self.holding = None

    def _step(self, step, task, msg):
        self.calls.append((step, task['order']))
        kind = self.fail.get(step, {}).pop(task['order'], None)     # 한 번만 실패
        if kind:
            return SkillResult.fail(kind, f'{step} 실패 (Mock, 순서 {task["order"]}, {kind})')
        return SkillResult.success(msg)

    def pick(self, task):
        r = self._step('pick', task, f"레인 {task.get('lane')} 에서 집기 (Mock)")
        if r.ok:
            self.holding = {'type': task['type'], 'color': task['color']}
        return r

    def transport(self, task, placed):
        return self._step('transport', task, f'놓을 자리 위로 운반 (Mock, 피할 블록 {len(placed)}개)')

    def place(self, task):
        r = self._step('place', task, '흔들며 놓기 (Mock)')
        if r.ok:
            self.holding = None
        return r

    def press_and_verify(self, task):
        return self._step('press_and_verify', task, f"눌러 끼우기 {len(task.get('press', []))}칸 (Mock)")


class DoosanSkills(AssemblySkills):
    """실로봇. transport 만 구현 (MoveIt 회피 경로 → robot_gateway). 나머지는 팀원 코드 연결 예정."""

    name = 'doosan'

    def __init__(self, cfg_path, margin=None, vel=15.0, held=True):
        self.cfg_path, self.margin, self.vel, self.held = cfg_path, margin, vel, held
        self.planner = None

    def _planner(self):
        if self.planner is None:
            from avoid_path import MARGIN_MM, AvoidPlannerProcess      # block_world_game/robot
            self.planner = AvoidPlannerProcess(self.cfg_path, margin=self.margin or MARGIN_MM)
        return self.planner

    def end(self):
        if self.planner is not None:
            self.planner.close()
            self.planner = None

    def _todo(self, step):
        return SkillResult.fail(ABORT, f'{step} 미구현: 팀원 BrickPlacement 를 DoosanSkills 에 연결해야 함')

    def pick(self, task):
        return self._todo('pick')

    def place(self, task):
        return self._todo('place')

    def press_and_verify(self, task):
        return self._todo('press_and_verify')

    def transport(self, task, placed):
        q0 = self.gw.backend.current_joints()
        if q0 is None:
            return SkillResult.fail(ABORT, '현재 관절각을 읽을 수 없음')
        ans = self._planner().plan(q0, task, placed, held=self.held)
        if not ans.get('ok'):
            return SkillResult.fail(ABORT, f"운반 계획 실패: {ans.get('error')}")
        info = ans['info']
        res = self.gw.follow_joint_path(owner=self.owner, path_deg=ans['path_deg'], vel=self.vel, acc=self.vel * 2)
        if not res.ok:
            return SkillResult.fail(ABORT, res.message, plan=info)
        return SkillResult.success(f"운반 완료 ({info['how']}, 경유점 {info['points']}, TCP {info['tcp_path_mm']:.0f} mm)",
                                   plan=info)


class SimSkills(MockSkills):
    """로봇 없이, 운반만 실제 MoveIt 계획 (Mock 게이트웨이로 실행). 집기·놓기·누르기는 Mock."""

    name = 'sim'

    def __init__(self, cfg_path, fail=None, margin=None, pick_pose_deg=None):
        super().__init__(fail)
        self.real = DoosanSkills(cfg_path, margin=margin)
        self.pick_pose_deg = pick_pose_deg      # Mock 집기 뒤 가짜 로봇을 둘 자세 (레인 위로 돌아간 것처럼)

    def pick(self, task):
        r = super().pick(task)
        if r.ok and self.pick_pose_deg is not None and hasattr(self.gw.backend, 'joints'):
            self.gw.backend.joints = list(self.pick_pose_deg)
        return r

    def begin(self, gateway, owner):
        super().begin(gateway, owner)
        self.real.begin(gateway, owner)

    def end(self):
        self.real.end()

    def transport(self, task, placed):
        self.calls.append(('transport', task['order']))
        return self.real.transport(task, placed)   # Mock 백엔드는 경로 끝 자세로 '이동'한 상태가 됨
