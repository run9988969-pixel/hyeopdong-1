"""cell_state 단일 해석기 검증 (v3 §3 Stage 2 parity + 스키마 + preflight).

parity 테스트는 픽스처에 임베드된 **구 분류기 출력 스냅샷**(`old_output`)과
신 분류기(`core/cell_state.py`)의 동일 입력 출력을 비교한다 (계획서 §3 Stage 2).
- 불변 티어: 정규화 후 1:1 동등 (회귀 방지).
- 의도적 변경 6건: 신 스펙 출력 검증 (옛 출력과 1:1 비교 아님) + 옛 출력 키가 계획서 표와
  일치하는지 cross-check로 확인.

`old_output`은 구 분류기(`web_static/panels/status_model.js`의 `deriveStatusModel`)를
원본에서 한 번 돌려 동결한 전체 flat 출력이다. 구 분류기는 Stage 3에서 어댑터로 축소되므로
parity는 더 이상 node를 실행하지 않는다(순수 pytest). 스냅샷 재생성이 필요하면
`parity_runner.mjs`(구 분류기 원본 필요)로 `old_output`을 갱신한다.
"""
import json
from pathlib import Path

import pytest

from m0609_monitor.core.cell_state import check_start_preflight, derive_cell_state

_TEST_DIR = Path(__file__).resolve().parent
FIXTURES = _TEST_DIR / 'fixtures' / 'cell_state_parity.json'


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------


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
    fixtures = json.loads(FIXTURES.read_text(encoding='utf-8'))
    checked = 0
    for f in fixtures['invariant']:
        old = f['old_output']  # 구 분류기 출력 동결 스냅샷 (픽스처 임베드)
        new = _flat_to_new(f['inputs'])
        assert _normalize_old(old) == _normalize_new(new), \
            f"parity mismatch for invariant fixture '{f['id']}'"
        checked += 1
    assert checked == len(fixtures['invariant']) >= 15


# ---------------------------------------------------------------------------
# parity — 의도적 변경 6건 (신 스펙 검증)
# ---------------------------------------------------------------------------
def test_parity_intentional_tier():
    fixtures = json.loads(FIXTURES.read_text(encoding='utf-8'))
    checked = 0
    for f in fixtures['intentional']:
        # cross-check: 옛 분류기 스냅샷 출력이 계획서 표의 '옛' 키와 일치하는지
        # (픽스처 입력이 의도적 변경을 실제로 타는지 검증)
        old = f['old_output']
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
# gates/fsm 실제 불리언 값 (v3 §3.2 — 키 존재만이 아니라 값 검증, 결함 9 보강)
# ---------------------------------------------------------------------------
def _cell(robot_state=1, mode=2, dsr=1, estop=False, packml='IDLE', safe_home=True,
          op_mode='manual', driver_unresp=False, proc_connected=True, fsm_state='IDLE',
          unresolved=0, orders=None, ctrl_enabled=True, locked=False):
    """derive_cell_state 입력 헬퍼 — 테스트 시나리오별 4개 딕셔너리 조립."""
    return derive_cell_state(
        {'connected': True, 'demo': False, 'state': robot_state, 'moving': False,
         'info': {'mode': mode}},
        {'dsr_state': dsr, 'estop_latched': estop, 'packml_state': packml,
         'safe_home_ok': safe_home, 'op_mode': op_mode, 'driver_unresponsive': driver_unresp},
        {'connected': proc_connected, 'fsm_state': fsm_state, 'active_order_id': '',
         'unresolved_count': unresolved, 'orders': orders or []},
        {'enabled': ctrl_enabled, 'locked': locked, 'owner': 'op', 'lease_role': 'HMI_MANUAL'},
    )


def test_cell_state_gates_values():
    # 정상 IDLE — 게이트 개방, 시작 가능, 일시정지 불가(비활성), 재개 불가
    r = _cell()
    assert r['gates']['estop']['allowed'] is True
    assert r['gates']['manual_motion']['allowed'] is True
    assert r['gates']['manual_motion']['allow_arm'] is True
    assert r['gates']['process']['can_start_new'] is True
    assert r['gates']['process']['can_pause'] is False
    assert r['gates']['process']['can_resume_paused'] is False
    assert r['fsm']['is_active'] is False
    assert r['fsm']['connected'] is True

    # FSM 실행 중(PICKING) — 신규 시작 불가, 일시정지 가능, is_active
    r = _cell(fsm_state='PICKING')
    assert r['gates']['process']['can_start_new'] is False
    assert r['gates']['process']['can_pause'] is True
    assert r['fsm']['is_active'] is True

    # HELD + PAUSED 주문 — 재개 가능 (safe_home 면제와 짝)
    r = _cell(packml='HELD', fsm_state='PAUSED',
              orders=[{'order_id': 'o1', 'status': 'PAUSED'}])
    assert r['gates']['process']['can_resume_paused'] is True

    # 제어 비활성 — estop 게이트 닫힘, 수동 이동 차단
    r = _cell(ctrl_enabled=False)
    assert r['gates']['estop']['allowed'] is False
    assert r['gates']['manual_motion']['allowed'] is False

    # safe_home 미충족 — 신규 시작 불가 (자문 게이트)
    r = _cell(safe_home=False)
    assert r['gates']['process']['can_start_new'] is False


def test_cell_state_fsm_badge_values():
    # fsm 배지 클래스 — 상태별 통일 기준 (offline/idle/running/pickup/stop)
    assert _cell(fsm_state='OFFLINE', proc_connected=False)['fsm']['badge_class'] == 'offline'
    assert _cell(fsm_state='IDLE')['fsm']['badge_class'] == 'idle'
    assert _cell(fsm_state='PICKING')['fsm']['badge_class'] == 'running'
    assert _cell(fsm_state='WAITING_PICKUP')['fsm']['badge_class'] == 'pickup'
    assert _cell(fsm_state='ABORTED')['fsm']['badge_class'] == 'stop'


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