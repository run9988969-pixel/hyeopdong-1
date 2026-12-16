"""AssemblySkills 인터페이스와 구현 (임시, docs/unit_test_guide.md 기준).

FSM(runner.py) 은 블록마다 pick → transport → place → press_and_verify 를 부른다.
  - MockSkills   : 로봇 없이 PC 에서 FSM·예외 흐름 검증 (실패를 일부러 넣을 수 있음)
  - DoosanSkills : 실로봇. block_world_game/robot/block_motions.py (build_run 과 같은 동작) 로
                   집기(판 안 출입점 경유) · 운반(안전 높이) · 흔들어 놓기 · 눌러 끼우고 확인.
                   robot=DryRobot 이면 로봇 없이 동작 목록·경로 검사만.

모든 실로봇 쓰기 명령은 robot_gateway 를 거친다 (architecture.md 5층 원칙).
"""
import os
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

    def regrasp(self, task) -> SkillResult:
        """방향 전환 지그(재파지 스테이션)를 이용해 파지 축을 전환한다. 기본 No-op."""
        if not (isinstance(task, dict) and task.get('needs_regrasp')):
            return SkillResult.success('재파지 불필요')
        return SkillResult.success('재파지 완료 (기본 No-op)')

    @abstractmethod
    def transport(self, task, placed) -> SkillResult:
        """집은 블록을 놓을 자리 위(접근점)까지 옮긴다. placed: 이미 놓인 블록 task 목록 (피할 대상)."""

    @abstractmethod
    def place(self, task) -> SkillResult:
        """접근점에서 내려가 흔들며 끼우고 놓는다."""

    @abstractmethod
    def press_and_verify(self, task) -> SkillResult:
        """닫은 손가락으로 press 칸을 눌러 끼우고 높이를 확인한다."""

    def discard(self, task, placed=()) -> SkillResult:
        """끼움 실패 복구: 덜 끼워진 블록을 다시 잡아 버리는 자리에 놓는다 (같은 블록 재시도 전).
        기본은 미지원 → FSM 이 지금처럼 PAUSED_VERIFY 로 멈춘다."""
        return SkillResult.fail(ABORT, f'{self.name}: 버리기 미지원')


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

    def regrasp(self, task):
        if not (isinstance(task, dict) and task.get('needs_regrasp')):
            return SkillResult.success('재파지 불필요 (Mock)')
        return self._step('regrasp', task, '방향 전환 재파지 (Mock)')

    def transport(self, task, placed):
        return self._step('transport', task, f'놓을 자리 위로 운반 (Mock, 피할 블록 {len(placed)}개)')

    def place(self, task):
        r = self._step('place', task, '흔들며 놓기 (Mock)')
        if r.ok:
            self.holding = None
        return r

    def press_and_verify(self, task):
        return self._step('press_and_verify', task, f"눌러 끼우기 {len(task.get('press', []))}칸 (Mock)")

    def discard(self, task, placed=()):
        r = self._step('discard', task, '덜 끼워진 블록 다시 잡아 버리기 (Mock)')
        if r.ok:
            self.holding = None
        return r


class DoosanSkills(AssemblySkills):
    """실로봇. 동작은 block_world_game/robot/block_motions.py (build_run 과 같은 코드)를 그대로 쓴다.

      pick             : 판 안 출입점 → 레인 (수평 진입) → 누르기·잡기 → 50 mm 들고 출입점 → 안전 높이
                         (첫 블록 전에 판 높이 측정)
      transport        : 안전 높이로 놓을 자리 위 (기본). moveit=True 면 MoveIt 회피 경로 (보류 중)
      place            : 접근 → 흔들며 내려놓기 → 열기
      press_and_verify : 닫은 손가락으로 칸마다 눌러 끼우고 높이 확인 → 안전 높이

    게이트웨이에는 힘 제어가 없어서 동작은 DSR_ROBOT2 를 직접 부르고, 게이트웨이는 AUTO 권한(다른 조작 차단)과
    단계마다 E-STOP 확인(runner)에 쓴다. 레인 빔 → REFILL, 끼움 실패 → VERIFY_FAIL, 그 밖 → ABORT.
    '방향 바꾸기 자리'(plan_build 결과)는 아직 안 씀 — 필요한 블록은 build_run --plan 으로.
    """

    name = 'doosan'

    def __init__(self, cfg, cfg_path, tasks, robot=None, calib=True, moveit=False, margin=None, vel=15.0,
                 board_w=None):
        if robot is None and os.environ.get('ALLOW_LEGACY_DIRECT_DSR') != '1':
            raise RuntimeError(
                'DoosanSkills 직접 DSR_ROBOT2 모드는 레거시 안전 가드로 차단되었습니다. '
                'robot_gateway 경유 GatewaySkills를 사용하거나, 비상 테스트 시 '
                'ALLOW_LEGACY_DIRECT_DSR=1 환경 변수를 설정하세요.'
            )
        self.cfg, self.cfg_path, self.tasks = cfg, cfg_path, sorted(tasks, key=lambda t: t['order'])
        self.robot, self.calib, self.moveit = robot, calib, moveit
        self.margin, self.vel = margin, vel
        self.board_w = board_w
        self.rb = self.m = self.planner = None
        self.holding = None

    # ---------- 공정 시작·끝 ----------
    def begin(self, gateway, owner):
        super().begin(gateway, owner)
        import block_motions as bm
        self.bm = bm
        self.own_robot = self.robot is None
        self.rb = self.robot or bm.DsrRobot(self.cfg)
        off = self.cfg.get('place_offset') or {}
        self.m = bm.Motions(self.rb, self.cfg, step=False, dx=float(off.get('dx', 0.0)), dy=float(off.get('dy', 0.0)))
        if self.board_w:
            self.m.board_w = self.board_w
        self.m.set_design(self.tasks)              # 도면 전체 최고 높이로 안전 높이 한 번
        self.calibrated = not self.calib
        self.g_meas = {}
        first = True
        self._first = first

    def end(self):
        if self.planner is not None:
            self.planner.close()
            self.planner = None
        if self.rb is not None and self.own_robot:
            self.rb.close()
        self.rb = None

    # ---------- 공통 ----------
    def _sync(self, task):
        """task 앞 순서 블록은 판에 있다고 봄 (runner 의 placed 와 같음: --start 앞 + 이번에 끝낸 것)"""
        m = self.m
        m.placed = [t for t in self.tasks if t['order'] < task['order']]
        m.max_top = max([self.cfg['plate_top_z']] + [t['block_top_z'] for t in m.placed])

    def _run(self, step, task, fn, ok_msg):
        bm = self.bm
        try:
            fn()
        except bm.LaneEmpty as e:
            return SkillResult.fail(REFILL, str(e))
        except bm.VerifyFail as e:
            return SkillResult.fail(VERIFY_FAIL, str(e))
        except bm.Abort as e:
            return SkillResult.fail(ABORT, f'{step}: {e}')
        except Exception as e:                      # DSR 호출 오류 등
            return SkillResult.fail(ABORT, f'{step} 오류: {e}')
        return SkillResult.success(ok_msg)

    @staticmethod
    def _C(task):
        return task['place'][5]

    # ---------- 단계 ----------
    def pick(self, task):
        def go():
            self._sync(task)
            if self._first:
                self.m.rise_first()
                self._first = False
            if not self.calibrated:
                self.m.calibrate(task)
                self.calibrated = True
            self.g_meas[task['order']] = self.m.pick_lane(task)
            self.holding = {k: task.get(k) for k in ('order', 'type', 'color')}
        return self._run('pick', task, go, f"레인 {task['lane']} 집기 완료")

    def transport(self, task, placed):
        def go():
            self._sync(task)
            self.m._tgt = self.m.target(task, self._C(task), self.g_meas.get(task['order']))
            if self.moveit:
                self._moveit_transport(task, placed)
            else:
                self.m.transport(task, self._C(task))
        how = 'MoveIt' if self.moveit else '안전 높이'
        return self._run('transport', task, go, f'놓을 자리 위로 운반 완료 ({how})')

    def place(self, task):
        def go():
            self.m.place_down(task, self._C(task))
            self.holding = None
        return self._run('place', task, go, '흔들며 내려놓기 완료')

    def press_and_verify(self, task):
        return self._run('press_and_verify', task, lambda: self.m.press_verify(task, self._C(task)),
                         f"순서 {task['order']} 끼움 확인 완료")

    # ---------- MoveIt 운반 (보류 중, moveit=True 일 때만) ----------
    def _moveit_transport(self, task, placed):
        if self.planner is None:
            from avoid_path import MARGIN_MM, AvoidPlannerProcess      # block_world_game/robot
            self.planner = AvoidPlannerProcess(self.cfg_path, margin=self.margin or MARGIN_MM)
        q0 = self.gw.backend.current_joints()
        if q0 is None:
            raise self.bm.Abort('현재 관절각을 읽을 수 없음')
        X, Y, Z, approach = self.m._tgt
        goal = dict(task, place=[X, Y, Z, 0.0, 180.0, self._C(task)], approach_z=approach)
        ans = self.planner.plan(q0, goal, placed, held=True)
        if not ans.get('ok'):
            raise self.bm.Abort(f"운반 계획 실패: {ans.get('error')}")
        res = self.gw.follow_joint_path(owner=self.owner, path_deg=ans['path_deg'], vel=self.vel, acc=self.vel * 2)
        if not res.ok:
            raise self.bm.Abort(res.message)


class SimSkills(MockSkills):
    """로봇 없이, 운반만 실제 MoveIt 계획 (Mock 게이트웨이로 실행). 집기·놓기·누르기는 Mock."""

    name = 'sim'

    def __init__(
        self,
        cfg_path,
        fail=None,
        margin=None,
        pick_pose_deg=None,
        *,
        cfg=None,
        tasks=None,
        robot=None,
    ):
        super().__init__(fail)
        if cfg is None:
            import json
            from pathlib import Path
            p = Path(cfg_path)
            cfg = json.loads(p.read_text(encoding='utf-8')) if p.is_file() else {}
        self.real = DoosanSkills(
            cfg,
            cfg_path,
            list(tasks or []),
            robot=robot,
            calib=False,
            moveit=True,
            margin=margin,
        )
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
