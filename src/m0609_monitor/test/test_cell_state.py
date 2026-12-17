"""cell_state 단일 해석기 검증 (v3 §3 Stage 2 parity + 스키마 + preflight).

parity 테스트는 구 분류기(`web_static/panels/status_model.js`)를 node(ES module)로 실행해
동일 입력 스냅샷의 신 분류기(`core/cell_state.py`) 출력과 비교한다 (계획서 §3 Stage 2).
- 불변 티어: 정규화 후 1:1 동등 (회귀 방지).
- 의도적 변경 6건: 신 스펙 출력 검증 (옛 출력과 1:1 비교 아님) + 옛 출력 키가 계획서 표와
  일치하는지.cross-check로 확인.

node가 없는 환경에서는 parity 테스트를 skip한다 (스키마/preflight 테스트는 항상 실행).
"""
import json
import shutil
import subprocess
from pathlib import Path

import pytest

from m0609_monitor.core.cell_state import check_start_preflight, derive_cell_state

_TEST_DIR = Path(__file__).resolve().parent
FIXTURES = _TEST_DIR / 'fixtures' / 'cell_state_parity.json'
RUNNER = _TEST_DIR / 'parity_runner.mjs'
MODEL = _TEST_DIR.parent / 'm0609_monitor' / 'web_static' / 'panels' / 'status_model.js'


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def _run_old_classifier():
    """node로 status_model.js를 실행해 픽스처별 구 분류기 출력을 반환 {id: old}."""
    node = shutil.which('node')
    if node is None:
        pytest.skip('node not available — parity test skipped')
    out = subprocess.run(
        [node, str(RUNNER), str(FIXTURES), str(MODEL)],
        capture_output=True, text=True, timeout=60,
    )
    assert out.returncode == 0, f'parity_runner failed:\n{out.stderr}'
    return {r['id']: r['old'] for r in json.loads(out.stdout)}


def _flat_to_new(flat):
    """평면 픽스처 입력 → 4개 입력 딕셔너리 매핑 후 derive_cell_state 실행."""
    snap_d = {
        'connected': flat['connected'], 'demo': flat['demo'],
        'state': flat['dsrState'], 'moving': flat['moving'],
        'info': {'mode': flat['robotMode']},
    }
    operation = {
        'dsr_state': flat['dsrState'], 'estop_latched': flat['estopLatched'],
        'estop_reason': flat['estopReason'], 'driver_unresponsive': flat['driverUnresponsive'],
        'op_mode': flat['opMode'], 'packml_state': flat['packmlState'],
        'safe_home_ok': flat['safeHomeOk'],
    }
    process = {'connected': False, 'fsm_state': 'OFFLINE', 'active_order_id': '',
               'unresolved_count': 0, 'orders': []}
    control = {'enabled': False, 'locked': False, 'owner': None, 'lease_role': None}
    return derive_cell_state(snap_d, operation, process, control)


def _normalize_old(old):
    """구(평면) → 비교 형태. needControlNote는 제외(계획서 §3 정규화 표)."""
    rec = old.get('recovery')
    return {
        'key': old['key'], 'level': old['level'], 'icon': old['icon'],
        'title': old['title'], 'subtitle': old['subtitle'],
        'banner': old['banner'], 'pill': old['pill'],
        'recovery': None if rec is None else {
            'kind': rec['kind'], 'heading': rec['heading'], 'buttons': rec['buttons'],
            'steps': rec['steps'], 'primary_btn': rec['primaryBtn'],
        },
    }


def _normalize_new(new):
    """신(status 래퍼) → 비교 형태. need_hazard_ack/can_jump_manual/gates/fsm은 제외."""
    st = new['status']
    rec = new.get('recovery')
    return {
        'key': st['key'], 'level': st['level'], 'icon': st['icon'],
        'title': st['title'], 'subtitle': st['subtitle'],
        'banner': st['banner'], 'pill': st['pill'],
        'recovery': None if rec is None else {
            'kind': rec['kind'], 'heading': rec['heading'], 'buttons': rec['buttons'],
            'steps': rec['steps'], 'primary_btn': rec['primary_btn'],
        },
    }


# ---------------------------------------------------------------------------
# parity — 불변 티어 (1:1)
# ---------------------------------------------------------------------------
def test_parity_invariant_tier():
    old_all = _run_old_classifier()
    fixtures = json.loads(FIXTURES.read_text(encoding='utf-8'))
    checked = 0
    for f in fixtures['invariant']:
        old = old_all[f['id']]
        new = _flat_to_new(f['inputs'])
        assert _normalize_old(old) == _normalize_new(new), \
            f"parity mismatch for invariant fixture '{f['id']}'"
        checked += 1
    assert checked == len(fixtures['invariant']) >= 15


# ---------------------------------------------------------------------------
# parity — 의도적 변경 6건 (신 스펙 검증)
# ---------------------------------------------------------------------------
def test_parity_intentional_tier():
    old_all = _run_old_classifier()
    fixtures = json.loads(FIXTURES.read_text(encoding='utf-8'))
    checked = 0
    for f in fixtures['intentional']:
        # cross-check: 옛 분류기가 계획서 표의 '옛' 키를produce하는지 (픽스처가 변경을 실제로 타는지)
        old = old_all[f['id']]
        assert old['key'] == f['old_key'], \
            f"{f['id']}: old classifier key drift — expected {f['old_key']}, got {old['key']}"
        # 신 분류기 출력 검증
        new = _flat_to_new(f['inputs'])
        exp = f['expect']
        assert new['status']['key'] == exp['key'], f"{f['id']}: new key mismatch"
        if 'level' in exp:
            assert new['status']['level'] == exp['level'], f"{f['id']}: new level mismatch"
        rec_exp = exp.get('recovery')
        if rec_exp is not None:
            assert new['recovery'] is not None, f"{f['id']}: expected recovery object"
            for k, v in rec_exp.items():
                assert new['recovery'][k] == v, f"{f['id']}: recovery.{k} mismatch"
        else:
            assert new['recovery'] is None, f"{f['id']}: expected no recovery"
        checked += 1
    assert checked == len(fixtures['intentional']) >= 6


# ---------------------------------------------------------------------------
# 스키마 형태 (v3 §3.2)
# ---------------------------------------------------------------------------
def test_cell_state_schema_shape():
    r = derive_cell_state(
        {'connected': True, 'demo': False, 'state': 1, 'moving': False, 'info': {'mode': 2}},
        {'dsr_state': 1, 'estop_latched': False, 'packml_state': 'IDLE',
         'safe_home_ok': True, 'op_mode': 'manual'},
        {'connected': False, 'fsm_state': 'OFFLINE', 'active_order_id': '',
         'unresolved_count': 0, 'orders': []},
        {'enabled': False, 'locked': False, 'owner': None, 'lease_role': None},
    )
    assert set(r.keys()) == {'status', 'recovery', 'gates', 'fsm'}
    assert set(r['status'].keys()) == {
        'key', 'level', 'icon', 'title', 'subtitle', 'banner', 'pill', 'can_jump_manual'}
    assert set(r['gates'].keys()) == {'estop', 'manual_motion', 'process'}
    assert set(r['gates']['estop'].keys()) == {'allowed'}
    assert set(r['gates']['manual_motion'].keys()) == {
        'allowed', 'allow_arm', 'allow_home', 'allow_grip_open_override',
        'allow_direct_teach', 'allow_pc_mode', 'reason'}
    assert set(r['gates']['process'].keys()) == {
        'can_start_new', 'can_resume_paused', 'can_pause', 'reason'}
    assert set(r['fsm'].keys()) == {
        'connected', 'state', 'is_active', 'badge_class',
        'show_home_warn', 'show_pickup_card', 'intervention'}
    # recovery가 있는 상태(hw_estop)의 스키마
    r2 = derive_cell_state(
        {'connected': True, 'demo': False, 'state': 6, 'moving': False, 'info': {'mode': 2}},
        {'dsr_state': 6, 'estop_latched': False, 'packml_state': 'IDLE', 'safe_home_ok': True},
        {}, {})
    assert r2['recovery'] is not None
    assert set(r2['recovery'].keys()) == {
        'kind', 'heading', 'need_hazard_ack', 'steps', 'buttons', 'primary_btn'}
    assert all(set(s.keys()) == {'state', 'text'} for s in r2['recovery']['steps'])


# ---------------------------------------------------------------------------
# check_start_preflight (S2 — /api/process/start lease 반납 선행 검사)
# ---------------------------------------------------------------------------
def test_check_start_preflight():
    base_cell = {'estop_latched': False, 'dsr_state': 1, 'driver_unresponsive': False,
                 'packml_state': 'IDLE', 'safe_home_ok': True, 'demo': False}
    base_proc = {'connected': True, 'fsm_state': 'IDLE', 'unresolved_count': 0,
                 'orders': [{'order_id': 'o1', 'status': 'QUEUED'}]}
    ok, code, _ = check_start_preflight(base_cell, base_proc, 'o1')
    assert ok and code == ''
    # 공통 필수 게이트 (v3 §3.3 에러 코드)
    ok, code, _ = check_start_preflight(base_cell, {**base_proc, 'connected': False}, 'o1')
    assert not ok and code == 'E_FSM_OFFLINE'
    ok, code, _ = check_start_preflight({**base_cell, 'estop_latched': True}, base_proc, 'o1')
    assert not ok and code == 'E_GW_ESTOP_LATCHED'
    ok, code, _ = check_start_preflight({**base_cell, 'packml_state': 'ABORTED'}, base_proc, 'o1')
    assert not ok and code == 'E_GW_ESTOP_LATCHED'
    ok, code, _ = check_start_preflight({**base_cell, 'driver_unresponsive': True}, base_proc, 'o1')
    assert not ok and code == 'E_DRV_UNRESPONSIVE'
    # dsr_state=None(폴링 전 초기/대기)은 무응답 플래그가 False면 차단하지 않는다 (wip 동일)
    ok, code, _ = check_start_preflight({**base_cell, 'dsr_state': None}, base_proc, 'o1')
    assert ok and code == ''
    ok, code, _ = check_start_preflight(base_cell, {**base_proc, 'unresolved_count': 2}, 'o1')
    assert not ok and code == 'E_FSM_UNRESOLVED_STEPS'
    ok, code, _ = check_start_preflight(base_cell, {**base_proc, 'fsm_state': 'EXECUTE'}, 'o1')
    assert not ok and code == 'E_FSM_INVALID_STATE'
    ok, code, _ = check_start_preflight(base_cell, {**base_proc, 'fsm_state': 'WAITING_PICKUP'}, 'o1')
    assert not ok and code == 'E_FSM_INVALID_STATE'
    # 대상 주문 없음 / 시작 불가 상태
    ok, code, _ = check_start_preflight(base_cell, base_proc, 'missing')
    assert not ok and code == 'E_ORDER_NOT_STARTABLE'
    ok, code, _ = check_start_preflight(
        base_cell, {**base_proc, 'orders': [{'order_id': 'o1', 'status': 'DONE'}]}, 'o1')
    assert not ok and code == 'E_ORDER_NOT_STARTABLE'
    # safe_home: 신규(IDLE/QUEUED)는 강제
    ok, code, _ = check_start_preflight({**base_cell, 'safe_home_ok': False}, base_proc, 'o1')
    assert not ok and code == 'E_GW_SAFE_HOME_REQ'
    # safe_home 면제: HELD + 대상 주문 PAUSED(이어하기)
    ok, code, _ = check_start_preflight(
        {**base_cell, 'safe_home_ok': False, 'packml_state': 'HELD'},
        {**base_proc, 'fsm_state': 'PAUSED', 'orders': [{'order_id': 'o1', 'status': 'PAUSED'}]}, 'o1')
    assert ok and code == ''
    # demo 모드에서는 safe_home 면제
    ok, code, _ = check_start_preflight({**base_cell, 'safe_home_ok': False, 'demo': True}, base_proc, 'o1')
    assert ok and code == ''