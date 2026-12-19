"""StationLoader · ZYZ 정규화 · SafeZTransport(공급 높이 역전 · 2계층 160mm 하우징 충돌) 단위 테스트."""
import math
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in (REPO / 'src' / 'block_control', REPO / 'src' / 'robot_gateway'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from block_control.station_loader import StationLoader, normalize_zyz_pose  # noqa: E402
from block_control.transport import SafeZTransport  # noqa: E402


def test_station_loader_cell_to_board_and_mtime_reload(tmp_path):
    st_file = tmp_path / 'station.yaml'
    st_file.write_text(
        "version: 2\nplace_offset:\n  dx: 1.5\n  dy: -0.5\n",
        encoding='utf-8',
    )
    loader = StationLoader(station_path=st_file)
    # origin_cell=[0, 22], 2x2 center=(1.0, 23.0) -> (0.0, 0.0)
    bx0, by0 = loader.cell_to_board_mm(0, 22, 2, 2)
    assert abs(bx0) < 1e-6 and abs(by0) < 1e-6

    # flip_y=True: y=20 (2 cells above y=22) -> +2 * pitch mm
    pitch = loader.station['board']['pitch_mm']
    bx1, by1 = loader.cell_to_board_mm(2, 20, 2, 2)
    assert math.isclose(bx1, 2 * pitch, abs_tol=1e-6)
    assert math.isclose(by1, 2 * pitch, abs_tol=1e-6)

    assert loader.station['place_offset']['dx'] == 1.5
    assert math.isclose(loader.board_transform.det(), 1.0, abs_tol=1e-6)

    # mtime 변경 감지 자동 리로드
    st_file.write_text(
        "version: 2\nplace_offset:\n  dx: 3.25\n  dy: 0.0\n",
        encoding='utf-8',
    )
    future = time.time() + 5.0
    os.utime(st_file, (future, future))
    assert loader.reload_if_changed() is True
    assert loader.station['place_offset']['dx'] == 3.25


def test_zyz_normalization_prevents_180_wrist_flip():
    # B < 0 (-179.06°) → B ∈ [0, 180] (+179.06°), A/C + 180 wrapped
    p_neg = [687.83, 107.91, 55.64, 178.6, -179.06, 118.74]
    n = normalize_zyz_pose(p_neg)
    assert 0.0 <= n[4] <= 180.0
    assert math.isclose(n[4], 179.06, abs_tol=1e-6)
    assert math.isclose(n[3], -1.4, abs_tol=1e-6)
    assert math.isclose(n[5], -61.26, abs_tol=1e-6)

    # ref_pose 대비 최단 각도 래핑 (175° → -175° 이동 시 +185°로 10°만 회전)
    ref = [0, 0, 100, 175.0, 179.5, 170.0]
    tgt = [10, 0, 100, -175.0, 179.5, -175.0]
    n_tgt = normalize_zyz_pose(tgt, ref_pose=ref)
    assert abs(n_tgt[3] - ref[3]) <= 15.0
    assert abs(n_tgt[5] - ref[5]) <= 20.0


def test_supply_lane_height_inversion_and_ceiling_check():
    loader = StationLoader()
    tr = SafeZTransport(safe_z_margin_mm=40.0, approach_above_mm=30.0, max_safe_z_base_mm=420.0)

    # 공급 레인이 보드보다 훨씬 높은 상황 (cur Z = 220 mm > dst Z = 55 mm)
    cur_pose = [380.0, -263.2, 220.0, 144.0, 177.0, 176.0]
    dst_block = {'id': 'b1', 'type': '2x2', 'x': 4, 'y': 18, 'w': 2, 'd': 2, 'layer': 0}
    dst_pose = loader.block_target_base_pose(dst_block, ref_pose=cur_pose)

    plan = tr.plan(cur_pose, dst_pose, dst_block, [], board_transform=loader.board_transform, station=loader)
    assert plan.ok is True
    assert plan.safe_z_base_mm >= cur_pose[2] + 40.0 - 1e-6
    assert len(plan.waypoints_base) == 3
    lift, transit, approach = plan.waypoints_base
    assert math.isclose(lift[0], cur_pose[0], abs_tol=1e-4)
    assert math.isclose(lift[2], plan.safe_z_base_mm, abs_tol=1e-4)
    assert math.isclose(transit[0], dst_pose[0], abs_tol=1e-4)
    assert math.isclose(transit[2], plan.safe_z_base_mm, abs_tol=1e-4)
    assert math.isclose(approach[2], dst_pose[2] + 30.0, abs_tol=1e-4)

    # 천장 한계(420 mm) 초과 차단
    high_cur = [380.0, -263.2, 395.0, 144.0, 177.0, 176.0]
    plan_hi = tr.plan(high_cur, dst_pose, dst_block, [], board_transform=loader.board_transform, station=loader)
    assert plan_hi.ok is False and '천장' in plan_hi.reason


def test_two_tier_rg2_housing_160mm_and_finger_collision():
    tr = SafeZTransport()
    cur = [300.0, -250.0, 80.0, 0.0, 180.0, 30.0]
    dst = [400.0, 0.0, 50.0, 0.0, 180.0, 30.0]

    # 목표 블록: layer 0 (bx=100, by=100), tcp_board_z = 0 + 19.1 - 13.5 = 5.6 mm
    # housing_bottom_z = 5.6 + 25.0 = 30.6 mm
    dst_block = {
        'id': 'target', 'type': '2x2', 'bx_mm': 100.0, 'by_mm': 100.0,
        'w_mm': 31.9, 'd_mm': 31.9, 'base_mm': 0.0, 'grasp_axis': 'x',
    }

    # Tier 2 충돌: 60 mm 떨어진 위치(±80 mm 하우징 안쪽)에 layer 2(top=38+23.7=61.7 > 30.6) 기둥
    tall_near = {
        'id': 'tall_pillar', 'type': '2x2', 'bx_mm': 160.0, 'by_mm': 100.0,
        'w_mm': 31.9, 'd_mm': 31.9, 'base_mm': 38.0, 'stud_total_mm': 23.7,
    }
    p_col = tr.plan(cur, dst, dst_block, [tall_near])
    assert p_col.ok is False
    assert p_col.collision_id == 'tall_pillar'
    assert 'Tier-2' in p_col.reason

    # 120 mm 떨어진 위치(±80 mm 하우징 바깥: 120 - 15.95 = 104.05 > 80)는 안전
    tall_far = dict(tall_near, id='tall_far', bx_mm=220.0)
    p_ok = tr.plan(cur, dst, dst_block, [tall_far])
    assert p_ok.ok is True

    # Tier 1 손가락 충돌: X축 파지 시 바로 옆(dx=31.9 mm)에 같은 층 블록
    side_adj = {
        'id': 'adj_x', 'type': '2x2', 'bx_mm': 131.9, 'by_mm': 100.0,
        'w_mm': 31.9, 'd_mm': 31.9, 'base_mm': 0.0, 'stud_total_mm': 23.7,
    }
    p_f = tr.plan(cur, dst, dst_block, [side_adj])
    assert p_f.ok is False
    assert p_f.collision_id == 'adj_x'
    assert 'Tier-1' in p_f.reason
