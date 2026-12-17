"""Comprehensive tests for assembly_planner."""

from __future__ import annotations

import http.client
import json
import os
import shutil
import sys
import threading
from pathlib import Path

import pytest

# Allow running `pytest src/assembly_planner/test -q` directly from workspace root
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from assembly_planner import (  # noqa: E402
    AssemblyPlan,
    AssemblyPlanner,
    PlannedBlock,
    Violation,
    check_design,
    load_rules,
    plan_design,
)
from assembly_planner.server import create_server  # noqa: E402

REPO_ROOT = PKG_ROOT.parents[1]
GOLDEN_PATH = Path(__file__).resolve().parent / 'golden_cases.json'
SAMPLE_HOUSE_PATH = REPO_ROOT / 'block_world_game' / 'examples' / 'sample-house.json'
RULES_PATH = REPO_ROOT / 'config' / 'assembly_rules.json'

with GOLDEN_PATH.open('r', encoding='utf-8') as _f:
    GOLDEN_CASES = json.load(_f)


@pytest.mark.parametrize('case', GOLDEN_CASES, ids=lambda c: c['name'])
def test_golden_cases(case: dict) -> None:
    """All 32 golden cases match block_world_game/tools/check_rules.mjs expectations."""
    planner = AssemblyPlanner()
    result = planner.place_steps(case['steps'])
    expect = {int(k): v for k, v in case.get('expect', {}).items()}

    for step_res in result['steps']:
        step_num = step_res['step']
        want = expect.get(step_num, 'ok')
        got = ', '.join(step_res['why']) if step_res['why'] else 'ok'
        if want == 'ok':
            assert got == 'ok', f"[{case['name']}] step {step_num} unexpectedly blocked: {got}"
        else:
            assert want in got, (
                f"[{case['name']}] step {step_num} expected {want!r} in {got!r}"
            )

    if 'press' in case:
        last_block = result['plan']['blocks'][-1]
        assert len(last_block['press']) == case['press'], (
            f"[{case['name']}] expected press={case['press']}, got {len(last_block['press'])}"
        )


def test_golden_case_count() -> None:
    assert len(GOLDEN_CASES) == 32


def test_sample_house_42_blocks() -> None:
    """sample-house.json (42 blocks) validates as robot_ready == True."""
    with SAMPLE_HOUSE_PATH.open('r', encoding='utf-8') as f:
        sample = json.load(f)

    plan = plan_design(sample)
    assert len(plan['blocks']) == 42
    assert plan['robot_ready'] is True
    assert plan['violations'] == []
    assert plan['ungrippable'] == []

    # Verify schema fields on every planned block
    for idx, b in enumerate(plan['blocks'], start=1):
        assert b['order'] == idx
        assert b['grip'] in ('x', 'y')
        assert isinstance(b['regrasp'], bool)
        assert isinstance(b['placement_strategy'], str) and b['placement_strategy']
        assert len(b['press']) >= 2


def test_audit_cases_from_check_rules() -> None:
    """Verify full-design audit catches injected/rule-disabled violations."""
    # Floating 2x2 at layer 2
    p = plan_design([{'id': 1, 'type': '2x2', 'color': 'red', 'x': 4, 'y': 4, 'layer': 2, 'base_mm': 19, 'rotation': 0}])
    assert p['robot_ready'] is False
    assert any('높이가 맞지 않아요' in w for v in p['violations'] for w in v['why'])

    # Out-of-bounds 3x2
    p = plan_design([{'id': 1, 'type': '3x2', 'color': 'red', 'x': 22, 'y': 4, 'layer': 1, 'base_mm': 0, 'rotation': 0}])
    assert p['robot_ready'] is False
    assert any('판 밖' in w for v in p['violations'] for w in v['why'])

    # 8-layer column
    col8 = [
        {'id': i + 1, 'type': '2x2', 'color': 'red', 'x': 4, 'y': 4, 'layer': i + 1, 'base_mm': i * 19, 'rotation': 0}
        for i in range(8)
    ]
    p = plan_design(col8)
    assert p['robot_ready'] is False
    assert any('133 mm' in w for v in p['violations'] for w in v['why'])

    # Full 4x4 ungrippable
    full4x4 = [
        {'id': i + 1, 'type': '2x2', 'color': 'red', 'x': x, 'y': y, 'layer': 1, 'base_mm': 0, 'rotation': 0}
        for i, (x, y) in enumerate([(4, 4), (6, 4), (4, 6), (6, 6)])
    ]
    p = plan_design(full4x4)
    assert p['robot_ready'] is False
    assert len(p['ungrippable']) == 4
    assert all((b['id'] in p['ungrippable']) == (b['grip'] is None) for b in p['blocks'])


def test_slope_last_same_layer_ordering() -> None:
    """Within the same layer slot, normal blocks are ordered BEFORE slope blocks."""
    # Give slope a LOWER id (1) than normal 2x2 blocks (2, 3) on layer 1
    design = {
        'version': 1,
        'blocks': [
            {'id': 1, 'type': 'slope', 'color': 'red', 'x': 4, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
            {'id': 2, 'type': '2x2', 'color': 'blue', 'x': 10, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
            {'id': 3, 'type': '3x2', 'color': 'yellow', 'x': 16, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
        ],
    }
    plan = plan_design(design)
    assert plan['robot_ready'] is True
    ordered_ids = [b['id'] for b in plan['blocks']]
    # Normal blocks (2, 3) must be placed before slope (1)
    assert ordered_ids.index(2) < ordered_ids.index(1)
    assert ordered_ids.index(3) < ordered_ids.index(1)
    assert ordered_ids == [2, 3, 1]


def test_slope_regrasp_when_side_grip_blocked() -> None:
    """Slope with rot=0 prefers side_axis='x' (regrasp=False); if X is blocked, uses 'y' with regrasp=True."""
    # Case 1: unblocked slope rot=0 -> side_axis='x', regrasp=False
    free_design = {
        'version': 1,
        'blocks': [
            {'id': 1, 'type': 'slope', 'color': 'red', 'x': 10, 'y': 10, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
        ],
    }
    p_free = plan_design(free_design)
    assert p_free['robot_ready'] is True
    assert p_free['blocks'][0]['grip'] == 'x'
    assert p_free['blocks'][0]['regrasp'] is False

    # Case 2: slope rot=0 on layer 1 flanked on both X sides by already-placed normal 2x2 blocks
    # Normal blocks are placed BEFORE slope in slot 0, so when slope is placed its X-strip is blocked.
    # Only Y-axis remains available -> grip='y', regrasp=True.
    blocked_x_design = {
        'version': 1,
        'blocks': [
            {'id': 1, 'type': '2x2', 'color': 'blue', 'x': 8, 'y': 10, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
            {'id': 2, 'type': '2x2', 'color': 'blue', 'x': 12, 'y': 10, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
            {'id': 3, 'type': 'slope', 'color': 'red', 'x': 10, 'y': 10, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
        ],
    }
    p_blocked = plan_design(blocked_x_design)
    assert p_blocked['robot_ready'] is True
    slope_entry = next(b for b in p_blocked['blocks'] if b['id'] == 3)
    assert slope_entry['grip'] == 'y'
    assert slope_entry['regrasp'] is True

    # Normal blocks always have regrasp=False
    for b in p_blocked['blocks']:
        if b['type'] != 'slope':
            assert b['regrasp'] is False


def test_rules_mtime_auto_reload(tmp_path: Path) -> None:
    """Editing assembly_rules.json (changing mtime) automatically reloads rules."""
    tmp_rules = tmp_path / 'assembly_rules.json'
    shutil.copy2(RULES_PATH, tmp_rules)

    planner = AssemblyPlanner(rules_path=tmp_rules)
    cfg1 = load_rules(tmp_rules)
    assert cfg1['rules']['height_limit']['max_height_mm'] == 133.0

    # A 4-block column (76 mm) is valid under 133 mm limit
    col4 = {
        'blocks': [
            {'id': i + 1, 'type': '2x2', 'color': 'red', 'x': 4, 'y': 4, 'layer': i + 1, 'base_mm': i * 19.0, 'rotation': 0}
            for i in range(4)
        ]
    }
    assert planner.check(col4)['robot_ready'] is True

    # Lower max_height_mm to 57.0 mm (3 layers) and bump mtime explicitly
    cfg1['rules']['height_limit']['max_layers'] = 3
    cfg1['rules']['height_limit']['max_height_mm'] = 57.0
    cfg1['board']['max_layers'] = 3
    cfg1['board']['max_height_mm'] = 57.0
    old_mtime = tmp_rules.stat().st_mtime
    tmp_rules.write_text(json.dumps(cfg1, indent=2), encoding='utf-8')
    os.utime(tmp_rules, (old_mtime + 2.0, old_mtime + 2.0))

    # Reload should happen automatically without recreating planner
    res = planner.check(col4)
    assert res['robot_ready'] is False
    assert any('57 mm' in w for v in res['violations'] for w in v['why'])


def test_http_server_endpoints() -> None:
    """HTTP/1.1 server on ephemeral port 0 handles /health, /api/plan/check, and /api/plan."""
    server = create_server(host='127.0.0.1', port=0)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        # 1. GET /health
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/health')
        resp = conn.getresponse()
        body = json.loads(resp.read().decode('utf-8'))
        assert resp.status == 200
        assert resp.version == 11  # HTTP/1.1
        assert resp.getheader('Content-Length') is not None
        assert body['status'] == 'ok'
        assert body['service'] == 'assembly_planner'
        conn.close()

        # 2. POST /api/plan/check
        payload = json.dumps({
            'version': 1,
            'blocks': [
                {'id': 1, 'type': '2x2', 'color': 'red', 'x': 4, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
                {'id': 2, 'type': '3x2', 'color': 'blue', 'x': 4, 'y': 4, 'layer': 2, 'base_mm': 19.0, 'rotation': 0},
            ],
        }).encode('utf-8')
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/api/plan/check', body=payload, headers={'Content-Type': 'application/json'})
        resp = conn.getresponse()
        check_body = json.loads(resp.read().decode('utf-8'))
        assert resp.status == 200
        assert resp.getheader('Content-Length') is not None
        assert check_body['robot_ready'] is True
        assert check_body['violations'] == []
        conn.close()

        # 3. POST /api/plan
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/api/plan', body=payload, headers={'Content-Type': 'application/json'})
        resp = conn.getresponse()
        plan_body = json.loads(resp.read().decode('utf-8'))
        assert resp.status == 200
        assert resp.getheader('Content-Length') is not None
        assert plan_body['robot_ready'] is True
        assert len(plan_body['blocks']) == 2
        assert plan_body['blocks'][1]['press'] == [[4, 4], [4, 5], [5, 4], [5, 5]]
        conn.close()
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_exports_and_dataclasses() -> None:
    """Verify public API exports."""
    assert callable(check_design)
    assert callable(plan_design)
    assert callable(load_rules)
    v = Violation(id=1, why=['err'])
    assert v.to_dict() == {'id': 1, 'why': ['err']}
    pb = PlannedBlock(
        order=1, id=1, type='2x2', color='red', x=0, y=0, layer=1,
        base_mm=0.0, rotation=0, grip='y', regrasp=False,
        placement_strategy='default_wiggle', press=[[0, 0], [0, 1], [1, 0], [1, 1]],
    )
    ap = AssemblyPlan(
        version=1, robot_ready=True, ungrippable=[], violations=[],
        board={'cols': 24}, blocks=[pb],
    )
    assert ap.to_dict()['blocks'][0]['regrasp'] is False


# ---- 12/17 층 안 순서: 블록 사이 끼워 넣기 최소 + 좌→우 ---------------------------------
def _b(i, t, x, y, layer=1, rot=0, base=None):
    return {'id': i, 'type': t, 'color': 'red', 'x': x, 'y': y, 'layer': layer,
            'base_mm': (layer - 1) * 19.0 if base is None else base, 'rotation': rot}


def _between_count(plan_blocks):
    from assembly_planner.geometry import GridState
    from assembly_planner.rules.layer_order import count_between
    planner = AssemblyPlanner()
    recs = {r.id: r for r in planner._from_blocks(plan_blocks, planner.load_config())}
    return count_between(GridState(), [recs[b['id']] for b in sorted(plan_blocks, key=lambda b: b['order'])])


def test_ring_wall_minimizes_between_insertions() -> None:
    """2x2 8개 고리(가운데 빈 칸): 모서리부터 놓던 예전 순서는 4번 끼웠음 → 고리를 닫는 1번만."""
    ring = [(0, 0), (4, 0), (0, 4), (4, 4), (2, 0), (0, 2), (4, 2), (2, 4)]   # 사람이 모서리 먼저 놓은 순서
    design = {'blocks': [_b(i + 1, '2x2', 10 + x, 10 + y) for i, (x, y) in enumerate(ring)]}
    plan = plan_design(design)
    assert plan['robot_ready'] is True
    assert all(b['grip'] for b in plan['blocks'])
    assert _between_count(plan['blocks']) == 1


def test_row_is_built_left_to_right() -> None:
    """떨어진 블록 한 줄은 x 가 작은 쪽부터 (사람이 놓은 순서와 상관없이)."""
    xs = [12, 4, 20, 8, 16]
    design = {'blocks': [_b(i + 1, '2x2', x, 6) for i, x in enumerate(xs)]}
    plan = plan_design(design)
    assert [b['x'] for b in plan['blocks']] == sorted(xs)


def test_layers_finish_before_next_layer() -> None:
    """한 층을 다 놓은 뒤 위층 (1층 → 2층)."""
    design = {'blocks': [
        _b(1, '2x2', 4, 4), _b(2, '2x2', 4, 4, layer=2), _b(3, '2x2', 8, 4), _b(4, '2x2', 8, 4, layer=2),
    ]}
    plan = plan_design(design)
    layers = [b['layer'] for b in plan['blocks']]
    assert layers == sorted(layers)


def test_greedy_matches_feasibility_on_big_layer() -> None:
    """DP 범위를 넘는 큰 층(탐욕): 모든 블록이 놓는 순간 잡을 수 있음 + 끼움이 예전보다 적음."""
    from assembly_planner.geometry import GridState
    from assembly_planner.rules.grip_and_order import solve_slot
    from assembly_planner.rules.layer_order import count_between, order_layer
    planner = AssemblyPlanner()
    cells = [(x, y) for y in range(0, 12, 2) for x in range(0, 12, 2) if (x in (0, 10) or y in (0, 10))]
    raw = [_b(i + 1, '2x2', 4 + x, 4 + y) for i, (x, y) in enumerate(cells)]   # 6x6 칸 고리 20개
    grid = GridState()
    recs = planner._from_blocks(raw, planner.load_config())
    for r in recs:
        grid.add(r)
    res = order_layer(grid, recs, lambda o: False, dp_max=0)
    assert res is not None
    order, grips = res
    assert len(order) == len(recs) and all(grips[b.id] for b in order)
    old = solve_slot(grid, recs)
    assert old.ok
    # 고리는 닫는 마지막 1개만 끼울 수밖에 없음
    assert count_between(GridState(), order) == 1
    assert count_between(GridState(), order) <= count_between(GridState(), old.order)


def test_layer_order_dp_speed() -> None:
    """DP 최대(14개) 층도 금방 (주문 접수 때 계산)."""
    import time
    from assembly_planner.geometry import GridState
    from assembly_planner.rules.layer_order import DP_MAX, order_layer
    planner = AssemblyPlanner()
    raw = [_b(i + 1, '2x2', 2 + (i % 7) * 3, 2 + (i // 7) * 6) for i in range(DP_MAX)]
    grid = GridState()
    recs = planner._from_blocks(raw, planner.load_config())
    for r in recs:
        grid.add(r)
    t = time.monotonic()
    assert order_layer(grid, recs, lambda o: False) is not None
    assert time.monotonic() - t < 3.0
