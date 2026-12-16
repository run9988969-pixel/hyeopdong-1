import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in (REPO / 'src' / 'block_control', REPO / 'src' / 'robot_gateway', REPO / 'block_world_game' / 'tools'):
    sys.path.insert(0, str(p))

from block_control.runner import ABORTED, DONE, PAUSED_REFILL, PAUSED_VERIFY, SkillRunner  # noqa: E402
from block_control.skills import MockSkills, SkillResult  # noqa: E402
from convert_to_robot import convert  # noqa: E402
from robot_gateway import RobotGateway  # noqa: E402
from robot_gateway.backends.mock_backend import MockBackend  # noqa: E402

CFG = json.loads((REPO / 'block_world_game/tools/robot_config.json').read_text(encoding='utf-8'))


def tasks(name='sample-house.json', upto=None):
    data = json.loads((REPO / 'block_world_game/examples' / name).read_text(encoding='utf-8'))
    ts, _, _ = convert(data, CFG)
    return [t for t in ts if upto is None or t['order'] <= upto]


def test_full_run_done_and_lease_released():
    gw = RobotGateway(MockBackend())
    sk = MockSkills()
    seen = []
    r = SkillRunner(gw, sk, tasks(upto=5), on_progress=seen.append)
    assert r.run() == DONE
    assert len(r.completed) == 5
    assert [c[0] for c in sk.calls[:4]] == ['pick', 'transport', 'place', 'press_and_verify']
    assert seen[-1]['fsm_state'] == DONE and seen[-1]['total_blocks'] == 5
    assert gw.op_mode == 'manual' and gw.auto_owner is None        # 권한 반납


def test_refill_pause_then_resume_same_block():
    ts = tasks(upto=5)
    gw = RobotGateway(MockBackend())
    sk = MockSkills(fail={'pick': {3: 'refill'}})
    r = SkillRunner(gw, sk, ts)
    assert r.run() == PAUSED_REFILL
    assert len(r.completed) == 2 and '--start 3' in r.alert
    # 같은 블록부터 재개 → 끝까지
    r2 = SkillRunner(gw, sk, ts)
    assert r2.run(start=3) == DONE
    assert len(r2.completed) == 5


def test_verify_fail_pauses():
    gw = RobotGateway(MockBackend())
    r = SkillRunner(gw, MockSkills(fail={'press_and_verify': {2: 'verify_fail'}}), tasks(upto=3))
    assert r.run() == PAUSED_VERIFY
    assert r.progress()['active_block']['order'] == 2


def test_transport_gets_already_placed_blocks():
    got = {}

    class Spy(MockSkills):
        def transport(self, task, placed):
            got[task['order']] = [p['order'] for p in placed]
            return super().transport(task, placed)
    SkillRunner(RobotGateway(MockBackend()), Spy(), tasks(upto=4)).run(start=2)
    assert got == {2: [1], 3: [1, 2], 4: [1, 2, 3]}


def test_estop_during_run_stops_before_next_step():
    gw = RobotGateway(MockBackend())

    class EstopOnPlace(MockSkills):
        def place(self, task):
            r = super().place(task)
            if task['order'] == 2:
                gw.estop(owner='hmi')          # 웹 HMI ■ E-STOP
            return r
    sk = EstopOnPlace()
    r = SkillRunner(gw, sk, tasks(upto=4))
    assert r.run() == ABORTED and '비상정지' in r.alert
    assert ('press_and_verify', 2) not in sk.calls     # 다음 단계로 가지 않음
    assert gw.estop_latched is True


def test_cannot_start_when_other_owner_has_lease():
    gw = RobotGateway(MockBackend())
    assert gw.acquire_auto_lease(owner='someone').ok
    r = SkillRunner(gw, MockSkills(), tasks(upto=2))
    assert r.run() == ABORTED and '권한' in r.alert


def test_abort_on_skill_error():
    class Broken(MockSkills):
        def transport(self, task, placed):
            return SkillResult.fail('abort', '계획 실패')
    r = SkillRunner(RobotGateway(MockBackend()), Broken(), tasks(upto=2))
    assert r.run() == ABORTED and '계획 실패' in r.alert
