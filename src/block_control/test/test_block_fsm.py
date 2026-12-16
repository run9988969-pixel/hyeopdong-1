"""BlockFSM 11-상태 전이 · Lease 불변식 · FsmHTTPServer · skill_test_cli 통합 테스트."""
import json
import sys
import urllib.error
import urllib.request
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
for p in (REPO / 'src' / 'block_control', REPO / 'src' / 'robot_gateway'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from block_control.block_fsm import (  # noqa: E402
    ABORTED,
    DONE,
    IDLE,
    PAUSED_REFILL,
    PAUSED_VERIFY,
    WAITING_PICKUP,
    BlockFSM,
)
from block_control.fsm_server import FsmHTTPServer  # noqa: E402
from block_control.gateway_skills import GatewayAdapter, GatewaySkills  # noqa: E402
from block_control.skill_test_cli import main as skill_test_main  # noqa: E402
from block_control.skills import ABORT, DoosanSkills, MockSkills, REFILL, VERIFY_FAIL, SkillResult  # noqa: E402
from block_control.state_db import StateDB  # noqa: E402
from block_control.station_loader import StationLoader  # noqa: E402
from robot_gateway import RobotGateway  # noqa: E402
from robot_gateway.backends.mock_backend import MockBackend  # noqa: E402


class _StubPlanner:
    def __init__(self, robot_ready=True):
        self.robot_ready = robot_ready

    def plan(self, map_design):
        blocks = map_design.get('blocks') or [
            {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0},
            {'order': 2, 'id': 'b2', 'type': '2x2', 'color': 'blue', 'x': 8, 'y': 20, 'w': 2, 'd': 2, 'layer': 0},
        ]
        return {
            'version': 1,
            'robot_ready': self.robot_ready,
            'ungrippable': [] if self.robot_ready else ['b1'],
            'violations': [] if self.robot_ready else ['test_violation'],
            'board': {'cols': 24, 'rows': 24},
            'blocks': blocks,
        }


def _http_json(url, method='GET', body=None):
    data = None if body is None else json.dumps(body).encode('utf-8')
    hdrs = {'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode('utf-8'))


def test_legacy_doosan_skills_guard(monkeypatch):
    monkeypatch.delenv('ALLOW_LEGACY_DIRECT_DSR', raising=False)
    with pytest.raises(RuntimeError, match='GatewaySkills'):
        DoosanSkills({}, 'cfg.json', [], robot=None)

    # DryRobot(robot is not None)은 허용
    class _DryRobot:
        pass
    sk = DoosanSkills({}, 'cfg.json', [], robot=_DryRobot())
    assert sk.robot is not None

    # ALLOW_LEGACY_DIRECT_DSR=1 명시 시 허용
    monkeypatch.setenv('ALLOW_LEGACY_DIRECT_DSR', '1')
    sk2 = DoosanSkills({}, 'cfg.json', [], robot=None)
    assert sk2.robot is None


def test_submit_order_limits_and_no_autostart():
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw)

    # > 256 KB 거부
    huge = {'blocks': [], 'pad': 'x' * (260 * 1024)}
    ok, code, _ = fsm.submit_order(huge)
    assert not ok and code == 413

    # robot_ready=False 거부
    fsm_bad = BlockFSM(StateDB(':memory:'), planner=_StubPlanner(robot_ready=False), gateway=gw)
    ok, code, res = fsm_bad.submit_order({'blocks': []})
    assert not ok and code == 422 and res['violations']

    # 큐 20건 채우면 21번째는 429
    for _ in range(20):
        ok, code, res = fsm.submit_order({'blocks': []})
        assert ok and code == 201 and res['order']['status'] == 'QUEUED'
    assert fsm.state == IDLE  # 절대 자동 시작하지 않음

    ok, code, _ = fsm.submit_order({'blocks': []})
    assert not ok and code == 429
    db.close()


def test_start_auto_failure_immediately_releases_lease():
    db = StateDB(':memory:')
    backend = MockBackend()
    backend.joints = [45.0, 0.0, 90.0, 0.0, 90.0, 0.0]  # safe_home_ok == False!
    gw = RobotGateway(backend)
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw)

    ok, _, res = fsm.submit_order({'blocks': []})
    assert ok
    oid = res['order']['order_id']

    ok_s, code_s, err_s = fsm.start_order(oid, blocking=True)
    assert not ok_s and code_s == 409
    assert fsm.state == IDLE
    # 핵심 불변식: START_AUTO 실패 즉시 AUTO Lease 반납됨
    assert gw.auto_owner is None
    assert gw.op_mode == 'manual'
    db.close()


def test_full_run_waiting_pickup_and_confirm_pickup():
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    fsm = BlockFSM(
        db,
        planner=_StubPlanner(),
        gateway=gw,
        skills_factory=lambda _st, _sp: GatewaySkills(_st, state_provider=_sp),
    )
    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']

    ok, code, _ = fsm.start_order(oid, blocking=True)
    assert ok and code == 200
    assert DONE in fsm.state_history
    assert fsm.state == WAITING_PICKUP
    assert len(fsm.placed_blocks) == 2
    assert gw.auto_owner is None  # 완료 후 AUTO Lease 반납됨

    # WAITING_PICKUP 동안 새 주문 시작 409 거부
    oid2 = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    ok2, code2, _ = fsm.start_order(oid2, blocking=True)
    assert not ok2 and code2 == 409

    # confirm_pickup()으로만 IDLE 복귀 + placed_blocks 초기화
    ok_c, code_c, _ = fsm.confirm_pickup(oid)
    assert ok_c and code_c == 200
    assert fsm.state == IDLE
    assert fsm.placed_blocks == []
    assert db.get_order(oid)['status'] == 'DONE'
    db.close()


def test_paused_refill_and_verify_release_lease_and_resume():
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    sk = MockSkills(fail={'pick': {1: REFILL}, 'press_and_verify': {2: VERIFY_FAIL}})
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk,
                   discard_retries=0)   # 버리기 없이 바로 PAUSED_VERIFY 경로 확인

    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)
    assert fsm.state == PAUSED_REFILL
    assert gw.auto_owner is None  # REFILL 일시정지 시 AUTO Lease 임시 반납!
    assert db.get_order(oid)['status'] == 'PAUSED'

    # REFILL_DONE → Lease 재획득 후 재개 → 2번 블록 VERIFY_FAIL로 멈춤
    ok, code, _ = fsm.brick_decision(oid, 1, 'REFILL_DONE', blocking=True)
    assert ok and code == 200
    assert fsm.state == PAUSED_VERIFY
    assert gw.auto_owner is None  # VERIFY_FAIL 일시정지 시 AUTO Lease 임시 반납!

    # VERIFY_RETRY → pick/place 건너뛰고 press_and_verify만 재실행 → WAITING_PICKUP
    calls_before = len(sk.calls)
    ok2, code2, _ = fsm.brick_decision(oid, 2, 'VERIFY_RETRY', blocking=True)
    assert ok2 and code2 == 200
    assert fsm.state == WAITING_PICKUP
    assert sk.calls[calls_before:] == [('press_and_verify', 2)]
    db.close()


def test_verify_fail_discards_and_retries_same_step_with_new_block():
    """끼움 실패 → 손의 블록을 폐기 자리에 버리고 → 같은 순서를 새 블록으로 다시 (pick 부터)"""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    sk = MockSkills(fail={'press_and_verify': {2: VERIFY_FAIL}})
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk,
                   discard_retries=1)

    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)
    assert fsm.state == WAITING_PICKUP          # 멈추지 않고 끝까지
    i = sk.calls.index(('discard', 2))
    assert sk.calls[i - 1] == ('press_and_verify', 2)
    assert sk.calls[i + 1] == ('pick', 2)        # 버린 뒤 새 블록 집기부터 다시
    assert sk.calls.count(('press_and_verify', 2)) == 2
    db.close()


def test_discard_fail_aborts():
    """버리기 동작 자체가 실패하면 블록 위치를 모르므로 ABORTED (작업자 확인)"""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    sk = MockSkills(fail={'press_and_verify': {2: VERIFY_FAIL}, 'discard': {2: VERIFY_FAIL}})
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk,
                   discard_retries=1)

    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)
    assert fsm.state == ABORTED
    assert gw.auto_owner is None
    db.close()


def test_discard_pose_priority_points_then_station_then_temp():
    """버리는 자리: HMI points 'discard' > discard_station.pose > 임시 자리(판 좌표)"""
    from block_control.station_loader import DISCARD_TEMP_BOARD_MM
    st = StationLoader()
    ref = [300.0, 0.0, 200.0, 0.0, 180.0, 0.0]
    pose, desc = st.get_discard_pose(ref)
    x, y, z = st.board_transform.board_to_base_mm(*DISCARD_TEMP_BOARD_MM)
    assert '임시' in desc and abs(pose[0] - x) < 1e-6 and abs(pose[1] - y) < 1e-6
    st.station['discard_station'] = {'pose': [400.0, 250.0, 90.0, 0.0, 180.0, 0.0]}
    pose, desc = st.get_discard_pose(ref)
    assert pose[:3] == [400.0, 250.0, 90.0]
    st.station['points'] = [{'id': 'discard', 'group': 'custom', 'coord_ref': 'base',
                             'pose': [355.0, 245.0, 85.0, 0.0, 180.0, 0.0]}]
    pose, desc = st.get_discard_pose(ref)
    assert pose[:3] == [355.0, 245.0, 85.0] and 'points' in desc


def test_virtual_mode_skips_empty_grasp_refill_but_real_triggers():
    station = StationLoader()
    task = {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0}

    # virtual 모드: gripper_rad=-0.5 여도 REFILL 오탐 금지
    gw_v = RobotGateway(MockBackend())
    gw_v.acquire_auto_lease(owner='test')
    sk_v = GatewaySkills(
        station,
        state_provider=lambda: {'system': 'virtual', 'gripper_fresh': True, 'gripper_rad': -0.5},
    )
    sk_v.begin(GatewayAdapter(gw_v, owner='test'), 'test')
    assert sk_v.pick(task).ok is True

    # real 모드 + gripper_fresh=True + gripper_rad <= -0.35 → REFILL
    gw_r = RobotGateway(MockBackend())
    gw_r.acquire_auto_lease(owner='test')
    sk_r = GatewaySkills(
        station,
        state_provider=lambda: {'system': 'real', 'gripper_fresh': True, 'gripper_rad': -0.45},
        use_force_skills=False,
    )
    sk_r.begin(GatewayAdapter(gw_r, owner='test'), 'test')
    r = sk_r.pick(task)
    assert r.ok is False and r.kind == REFILL


def test_aborted_watcher_retry_paused_and_resume():
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    sync_log = []

    class _AbortOnSecond(MockSkills):
        def place(self, task):
            r = super().place(task)
            if task['order'] == 2:
                gw.estop(owner='hmi')
                fsm.poll_once()
            return r

    def _sync_cb(d, s, ib):
        sync_log.append((d, s, ib))
        gw.packml.update_sync_status(db_synced=d, scene_synced=s, interrupted_block=ib)

    sk = _AbortOnSecond()
    fsm = BlockFSM(
        db,
        planner=_StubPlanner(),
        gateway=gw,
        skills_factory=lambda _s, _p: sk,
        sync_reporter=_sync_cb,
    )
    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)

    assert fsm.state == ABORTED
    assert db.unresolved_interrupted_count(oid) == 1
    assert db.get_order(oid)['status'] == 'ABORTED'
    assert any(d is False and s is False and ib is not None for d, s, ib in sync_log)

    # 미해결 중단 단계 존재 시 start_order 409 거부 & db_synced=True 절대 보고 안 함
    sync_count_before = len(sync_log)
    ok_bad, code_bad, _ = fsm.start_order(oid, blocking=True)
    assert not ok_bad and code_bad == 409
    assert all(d is False for d, _, _ in sync_log[sync_count_before:])

    # RETRY 결정 → sync_reporter(True, True, None) + FSM IDLE + order PAUSED
    ok_d, code_d, _ = fsm.brick_decision(oid, 2, 'RETRY', gripper_open_verified=True)
    assert ok_d and code_d == 200
    assert fsm.state == IDLE
    assert db.get_order(oid)['status'] == 'PAUSED'
    assert sync_log[-1] == (True, True, None)

    # E-STOP 해제 후 재개 → WAITING_PICKUP
    gw.clear_estop(owner='hmi')
    fsm._skills_factory = lambda _s, _p: MockSkills()
    ok_r, code_r, _ = fsm.start_order(oid, blocking=True)
    assert ok_r and code_r == 200
    assert fsm.state == WAITING_PICKUP
    db.close()


def test_fsm_http_server_ephemeral_port():
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: MockSkills())
    srv = FsmHTTPServer(fsm, host='127.0.0.1', port=0).start()
    try:
        code, h = _http_json(f'{srv.url}/health')
        assert code == 200 and h['ok'] is True and h['fsm_state'] == IDLE

        # 256 KB 초과 요청 413
        code_big, _ = _http_json(f'{srv.url}/api/orders', method='POST', body={'pad': 'a' * (260 * 1024)})
        assert code_big == 413

        # 주문 제출 & 조회
        code_o, o_res = _http_json(f'{srv.url}/api/orders', method='POST', body={'blocks': []})
        assert code_o == 201
        oid = o_res['order']['order_id']

        code_list, l_res = _http_json(f'{srv.url}/api/orders')
        assert code_list == 200 and len(l_res['orders']) == 1

        code_get, g_res = _http_json(f'{srv.url}/api/orders/{oid}')
        assert code_get == 200 and g_res['order']['order_id'] == oid

        # 시작 → 완료 대기 → 수거 확인
        code_s, _ = _http_json(f'{srv.url}/api/start', method='POST', body={'order_id': oid})
        assert code_s == 200
        fsm.wait_worker(timeout=5.0)

        code_st, st = _http_json(f'{srv.url}/api/status')
        assert code_st == 200 and st['fsm_state'] == WAITING_PICKUP

        code_cp, cp = _http_json(f'{srv.url}/api/confirm_pickup', method='POST', body={'order_id': oid})
        assert code_cp == 200 and cp['fsm_state'] == IDLE
    finally:
        srv.stop()
        db.close()


def test_skill_test_cli_mock():
    rc = skill_test_main(['--mock', '--step', 'pick,regrasp,transport,place,verify'])
    assert rc == 0
    assert skill_test_main(['--mock', '--step', 'discard']) == 0        # 버리기 단독 (다시 잡아 버림)
    rc_dry = skill_test_main(['--mock', '--dry-run', '--step', 'pick,transport,place'])
    assert rc_dry == 0


def test_gateway_skills_regrasp_key_posx_and_press_z_verify():
    from block_control.gateway_skills import GatewayAdapter, GatewaySkills
    from block_control.skills import VERIFY_FAIL

    gw = RobotGateway(MockBackend())
    gw.acquire_auto_lease(owner='test_sk')
    gw.transition(owner='test_sk', command='START_AUTO')

    # 1) GatewayAdapter가 /api/state의 'posx' 키를 읽는지 확인
    adapter = GatewayAdapter(
        gw, owner='test_sk', caller='auto',
        state_provider=lambda: {'posx': [410.0, 20.0, 150.0, 140.0, 180.0, 170.0], 'posx_fresh': True, 'system': 'real'},
    )
    assert adapter.get_current_pose_base()[:3] == [410.0, 20.0, 150.0]

    # 2) 'regrasp': True 키 인식 + multi-cell press + 실기 Z 오차 VERIFY_FAIL 판정
    skills = GatewaySkills(
        state_provider=lambda: {'posx': [410.0, 20.0, 999.0, 140.0, 180.0, 170.0], 'posx_fresh': True, 'system': 'real'},
        hold_sec=0.0,
        use_force_skills=False,
    )
    skills.begin(gw, 'test_sk')
    task = {
        'order': 1, 'id': 1, 'type': '2x2', 'color': 'red',
        'x': 9, 'y': 9, 'layer': 1, 'base_mm': 0.0, 'rotation': 0,
        'grip': 'y', 'regrasp': True, 'press': [[9, 9], [10, 9]],
    }
    assert skills.regrasp(task).ok is True
    res_place = skills.place(task)
    assert res_place.ok is True
    # 실측 Z=999.0 mm (기대값과 큰 차이) -> VERIFY_FAIL
    res_ver = skills.press_and_verify(task)
    assert res_ver.ok is False and res_ver.kind == VERIFY_FAIL
    assert '끼움 Z 오차 초과' in res_ver.message

    # Mock/virtual에서는 posx Z 오차 검증 건너뛰고 multi-cell 2칸 완료
    skills_mock = GatewaySkills(state_provider=lambda: {'system': 'virtual'}, hold_sec=0.0)
    skills_mock.begin(gw, 'test_sk')
    res_ok = skills_mock.press_and_verify(task)
    assert res_ok.ok is True and res_ok.data['press_count'] == 2


def _drop_skills(state, drop_check):
    station = StationLoader()
    if drop_check is not None:
        station.station.setdefault('gripper', {})['drop_check'] = drop_check
    gw = RobotGateway(MockBackend())
    gw.acquire_auto_lease(owner='test')
    sk = GatewaySkills(station, state_provider=lambda: dict(state), use_force_skills=False)
    sk.begin(GatewayAdapter(gw, owner='test'), 'test')
    return sk


def test_grip_drop_detected_during_transport_only_when_enabled():
    """그랩 이탈(v2): 잡은 직후보다 손가락이 더 닫히면 운반 중 ABORT. 기본(꺼짐)·가상 모드에선 무시."""
    task = {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0}

    for drop_check, system, expect_drop in (
        (None, 'real', False),    # 기본값 = 꺼짐
        (True, 'virtual', False),  # 가상 모드는 판단 안 함
        (True, 'real', True),
    ):
        state = {'system': system, 'gripper_fresh': True, 'gripper_rad': -0.10}
        sk = _drop_skills(state, drop_check)
        assert sk.pick(task).ok is True
        if system == 'real' and drop_check:
            assert sk.holding['grip_rad'] == pytest.approx(-0.10)
        state['gripper_rad'] = -0.25        # 빈 집기 기준(-0.35)은 아니지만 0.15 더 닫힘 → 빠짐
        r = sk.transport(task, [])
        if expect_drop:
            assert r.ok is False and r.kind == ABORT and r.data.get('dropped') is True
            assert '운반 경유점 #1' in r.message and sk.holding is None
        else:
            assert r.ok is True, (drop_check, system, r.message)


def test_grip_drop_tolerates_small_change_and_catches_full_close():
    task = {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0}
    state = {'system': 'real', 'gripper_fresh': True, 'gripper_rad': -0.10}
    sk = _drop_skills(state, True)
    assert sk.pick(task).ok is True
    state['gripper_rad'] = -0.15           # 0.05 변화: 여유(0.10) 안 → 정상
    assert sk.transport(task, []).ok is True

    sk2 = _drop_skills(state := {'system': 'real', 'gripper_fresh': True, 'gripper_rad': -0.10}, True)
    assert sk2.pick(task).ok is True
    state['gripper_fresh'] = False         # 값이 오래되면 판단 안 함
    state['gripper_rad'] = -0.60
    assert sk2.transport(task, []).ok is True


def test_grip_drop_right_after_lift_at_lane():
    """레인에서 들어 올리자마자 빠지면 pick 단계에서 ABORT (빈 집기 REFILL 과 구분)."""
    task = {'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red', 'x': 2, 'y': 20, 'w': 2, 'd': 2, 'layer': 0}
    state = {'system': 'real', 'gripper_fresh': True, 'gripper_rad': -0.10}
    sk = _drop_skills(state, True)
    orig = sk._exec_move
    calls = {'n': 0}

    def _move_then_slip(pose, vel=60.0, acc=80.0):
        res = orig(pose, vel=vel, acc=acc)
        if sk.holding is not None:          # 잡은 뒤 첫 이동(들어 올리기)에서 빠짐
            calls['n'] += 1
            state['gripper_rad'] = -0.40
        return res

    sk._exec_move = _move_then_slip
    r = sk.pick(task)
    assert r.ok is False and r.kind == ABORT and r.data.get('dropped') is True
    assert '들어 올린 뒤' in r.message and calls['n'] == 1
