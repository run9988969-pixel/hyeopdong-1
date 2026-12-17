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
from block_control.skills import DoosanSkills, MockSkills, REFILL, VERIFY_FAIL, SkillResult  # noqa: E402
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


def test_start_other_order_from_held_stops_auto_then_starts():
    """v3 B6-3: PackML이 HELD일 때 다른(QUEUED·재개 아님) 주문을 시작하면
    STOP_AUTO → IDLE → START_AUTO로 분기해야 한다 (수정 전: START_AUTO 409로 교착)."""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw)

    # HELD 생성: EXECUTE → HOLD → HELD (AUTO lease는 반납)
    gw.acquire_auto_lease(owner='block_fsm')  # 안전조건 충족 → EXECUTE 동기 전이
    gw.transition(owner='block_fsm', command='HOLD', reason='test')
    gw.release_auto_lease(owner='block_fsm')  # HELD 유지 + lease 반납
    assert gw.packml_state == 'HELD'
    assert fsm.state == IDLE

    # 다른 주문(QUEUED) 제출 후 시작
    ok, code, res = fsm.submit_order({'blocks': []})
    assert ok
    oid_b = res['order']['order_id']
    ok_s, code_s, err = fsm.start_order(oid_b, blocking=True)
    # 수정 전에는 HELD 위 START_AUTO가 409 → 이제 STOP_AUTO→IDLE→START_AUTO로 성공
    assert ok_s, f'start_order 실패: {code_s} {err}'
    assert gw.packml_state != 'HELD'
    assert fsm.state == WAITING_PICKUP  # 주문이 정상 완주
    db.close()


def test_cancel_or_delete_paused_order_stops_auto_when_none_remain():
    """v3 B6-2: PAUSED 주문 취소/삭제 후 남은 일시정지 주문이 없으면 HELD → IDLE,
    잔존하면 HELD 유지 (재개 가능)."""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw)

    def _make_held():
        gw.acquire_auto_lease(owner='block_fsm')
        gw.transition(owner='block_fsm', command='HOLD', reason='test')
        gw.release_auto_lease(owner='block_fsm')
        assert gw.packml_state == 'HELD'

    def _new_paused_order():
        ok, code, res = fsm.submit_order({'blocks': []})
        assert ok
        oid = res['order']['order_id']
        db.set_order_status(oid, 'PAUSED', last_error='operator_pause')
        return oid

    # 1) 일시정지 주문 잔존 → 하나 취소해도 HELD 유지
    _make_held()
    oid1 = _new_paused_order()
    _new_paused_order()
    fsm.cancel_order(oid1)
    assert gw.packml_state == 'HELD'  # 다른 PAUSED 주문 존재 → HELD 유지

    # 2) 마지막 일시정지 주문 취소 → HELD → IDLE
    oid2 = db.list_orders(status='PAUSED', limit=1)[0]['order_id']
    fsm.cancel_order(oid2)
    assert gw.packml_state == 'IDLE'

    # 3) 삭제 경로: PAUSED 주문 삭제 → 남은 것 없음 → HELD → IDLE
    _make_held()
    oid3 = _new_paused_order()
    fsm.delete_order(oid3)
    assert gw.packml_state == 'IDLE'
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
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk)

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


def test_cooperative_pause_during_grip_phase_pauses_at_block_boundary():
    """v3 B7: 파지 구간(PICKING) 중 일시정지 요청 → 즉시 정지 대신 202(cooperative),
    현재 블록 완료 후 일시정지 진입: 스텝 COMPLETED(리셋 아님) + 주문 PAUSED +
    packml HELD + AUTO Lease 반납. 재개하면 다음 블록으로 매끄럽게 진행(수습 불필요)."""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())

    class _PauseOnFirstPick(MockSkills):
        def __init__(self):
            super().__init__()
            self.pause_sent = False

        def pick(self, task):
            if not self.pause_sent:
                self.pause_sent = True
                ok_p, code, payload = fsm.pause_order()
                assert ok_p and code == 202 and payload['cooperative'] is True
            return super().pick(task)

    sk = _PauseOnFirstPick()
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk)
    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)

    # 블록 경계에서 일시정지: 1번 블록은 완주(COMPLETED), 2번 블록은 미착수(PENDING)
    assert fsm.state == IDLE
    assert db.get_order(oid)['status'] == 'PAUSED'
    assert gw.packml_state == 'HELD'
    assert gw.auto_owner is None  # 일시정지 시 AUTO Lease 반납
    steps = db.get_order(oid)['steps']
    assert steps[0]['status'] == 'COMPLETED'
    assert steps[1]['status'] == 'PENDING'

    # 재개 → 2번 블록 완주 → WAITING_PICKUP (복구 작업 없이 다음 블록으로 매끄럽게 진행)
    ok_r, code_r, _ = fsm.start_order(oid, blocking=True)
    assert ok_r and code_r == 200
    assert fsm.state == WAITING_PICKUP
    db.close()


def test_pause_during_verifying_phase_is_immediate():
    """v3 B7: VERIFYING(파지·배치 목록 외) 중 일시정지 요청 → 즉시 일시정지(200, 기존 동작).
    협조 일시정지와 달리 현재 스텝은 PENDING으로 리셋된다."""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())

    class _PauseOnVerify(MockSkills):
        def press_and_verify(self, task):
            ok_p, code, payload = fsm.pause_order()
            assert ok_p and code == 200 and payload.get('cooperative') is not True
            return super().press_and_verify(task)

    sk = _PauseOnVerify()
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk)
    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)

    assert fsm.state == IDLE
    assert db.get_order(oid)['status'] == 'PAUSED'
    assert gw.packml_state == 'HELD'
    steps = db.get_order(oid)['steps']
    assert steps[0]['status'] == 'PENDING'  # 즉시 일시정지: 현재 스텝 리셋(기존 동작 유지)
    db.close()


def test_cooperative_pause_flag_cleared_on_resume_after_verify_fail():
    """v3 B7 stale 플래그 방어: PLACING 중 협조 일시정지 요청 → 1번 블록 VERIFY_FAIL
    (PAUSED_VERIFY 진입, 플래그 잔존) → VERIFY_RETRY 재개가 플래그를 정리 →
    1번 블록 완료 경계에서 재일시정지되지 않고 완주(WAITING_PICKUP)."""
    db = StateDB(':memory:')
    gw = RobotGateway(MockBackend())

    class _PauseOnPlaceThenFail(MockSkills):
        def __init__(self):
            super().__init__(fail={'press_and_verify': {1: VERIFY_FAIL}})
            self.pause_sent = False

        def place(self, task):
            if not self.pause_sent:
                self.pause_sent = True
                ok_p, code, payload = fsm.pause_order()  # PLACING → 협조 202
                assert ok_p and code == 202 and payload['cooperative'] is True
            return super().place(task)

    sk = _PauseOnPlaceThenFail()
    fsm = BlockFSM(db, planner=_StubPlanner(), gateway=gw, skills_factory=lambda _s, _p: sk)
    oid = fsm.submit_order({'blocks': []})[2]['order']['order_id']
    fsm.start_order(oid, blocking=True)

    # 1번 블록 verify 실패 → PAUSED_VERIFY; 협조 플래그는 stale 잔존
    assert fsm.state == PAUSED_VERIFY
    assert fsm._pause_requested.is_set()

    # VERIFY_RETRY 재개 → 플래그 정리 → 1번 블록(verify만) 완료 경계에서 일시정지되지 않고 완주
    ok_d, code_d, _ = fsm.brick_decision(oid, 1, 'VERIFY_RETRY', blocking=True)
    assert ok_d and code_d == 200
    assert fsm.state == WAITING_PICKUP
    db.close()
