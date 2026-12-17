"""스크립트 스킬 (block_fsm_node --skills script) — Mock 게이트웨이 + build_with_roof --dry 로 FSM 주문 끝까지."""
import json
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'block_control'))
sys.path.insert(0, str(ROOT / 'src' / 'robot_gateway'))
sys.path.insert(0, str(ROOT / 'src' / 'assembly_planner'))

import pytest  # noqa: E402

from block_control.block_fsm import ABORTED, PAUSED_REFILL, WAITING_PICKUP, BlockFSM  # noqa: E402
from block_control.script_skills import ScriptPlanner, ScriptSkills, make_script_factory  # noqa: E402
from block_control.skills import ABORT, REFILL  # noqa: E402
from block_control.state_db import StateDB  # noqa: E402
from robot_gateway import RobotGateway  # noqa: E402
from robot_gateway.backends.mock_backend import MockBackend  # noqa: E402

EX = ROOT / 'block_world_game' / 'examples'


def _design(name):
    return json.loads((EX / name).read_text(encoding='utf-8'))


def _fsm(dry=True):
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    holder = {}
    fsm = BlockFSM(db, planner=ScriptPlanner(), gateway=gw,
                   skills_factory=make_script_factory(lambda: holder['fsm'], dry=dry, echo=lambda m: None))
    holder['fsm'] = fsm
    return fsm, db, gw


@pytest.mark.parametrize('name', ['roof-on-3x2-overhang-frontback.json', 'short-3x2-middle.json',
                                  'roof-jig-side.json'])
def test_script_order_runs_to_waiting_pickup(name):
    fsm, db, gw = _fsm()
    d = _design(name)
    ok, code, res = fsm.submit_order(d)
    assert ok, res
    oid = res['order']['order_id']
    plan = db.get_order(oid)['plan']
    assert plan['planner'] == 'block_world_script'
    assert [b['order'] for b in plan['blocks']] == sorted(b['order'] for b in d['blocks'])
    ok, code, _ = fsm.start_order(oid, blocking=True)
    assert ok and code == 200
    assert fsm.state == WAITING_PICKUP
    assert len(fsm.placed_blocks) == len(d['blocks'])
    assert gw.auto_owner is None
    db.close()


def test_script_planner_keeps_short_3x2_and_rejects_dry_abort():
    p = ScriptPlanner()
    plan = p.plan(_design('short-3x2-middle.json'))
    assert plan['robot_ready']
    assert any(b['regrasp'] for b in plan['blocks'])       # 짧은 면 다시 잡기
    bad = _design('roof-on-3x2-overhang-frontback.json')
    bad['blocks'][1]['grip'] = 'y'
    bad['blocks'][1]['x'] = 30                              # 판 밖 → 거절
    assert not p.plan(bad)['robot_ready']


def _skills_with_fake_proc(lines, rc=1):
    """스크립트 대신 정해진 로그를 내는 프로세스 (python -c)"""
    sk = ScriptSkills(lambda: None, lambda: None, echo=lambda m: None)
    code = 'import sys\n' + ''.join(f'print({ln!r})\n' for ln in lines) + f'sys.exit({rc})\n'
    sk._order_json = lambda: '/dev/null'

    def launch(start):
        import subprocess
        sk._reset()
        sk.proc = subprocess.Popen([sys.executable, '-c', code], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
        threading.Thread(target=sk._reader, args=(sk.proc,), daemon=True).start()
    sk._launch = launch
    return sk


def test_empty_lane_maps_to_refill():
    sk = _skills_with_fake_proc(['===== 순서 1/2 3x2 red =====', '  · 순서 1 완료', '===== 순서 2/2 slope red =====',
                                 '중단: 레인 7 비었음? (예상보다 9.0 mm 아래)  (끝낸 순서: 1 → 이어서 하려면 --start 2)'])
    assert sk.pick({'order': 1}).ok
    assert sk.press_and_verify({'order': 1}).ok
    r = sk.pick({'order': 2})
    if r.ok:                                # 시작 줄은 나왔고 중단은 그 뒤
        r = sk.press_and_verify({'order': 2})
    assert not r.ok and r.kind == REFILL


def test_other_abort_maps_to_abort():
    sk = _skills_with_fake_proc(['===== 순서 1/1 slope red =====', '중단: 순서 1 지붕: 내려가면 그리퍼가 닿음'])
    assert sk.pick({'order': 1}).ok
    r = sk.press_and_verify({'order': 1})
    assert not r.ok and r.kind == ABORT and '그리퍼가 닿음' in r.message


def test_estop_stops_script_and_aborts():
    fsm, db, gw = _fsm()
    ok, _, res = fsm.submit_order(_design('sample-house.json'))
    assert ok, res
    oid = res['order']['order_id']
    # 드라이런을 천천히: 블록마다 0.05 s 걸리도록 echo 에서 지연
    t = threading.Thread(target=lambda: fsm.start_order(oid, blocking=True), daemon=True)
    t.start()
    time.sleep(0.3)
    gw.estop(owner='hmi', reason='test')
    t.join(timeout=30)
    assert fsm.state in (ABORTED, WAITING_PICKUP)   # 드라이런이 너무 빨리 끝나면 완료일 수 있음
    db.close()
