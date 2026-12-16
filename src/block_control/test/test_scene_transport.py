"""AStarSceneTransport 및 ScenePlanner (RG2 3단 도면 치수 · 동적 높이 · 격자 A* 우회 · 이웃 판정) 테스트."""
from block_control.scene_plan import (
    CLEAR_MM,
    SAFE_MIN_U,
    ScenePlanner,
    same_layer_neighbours,
    side_shift_plan,
)
from block_control.station_loader import StationLoader
from block_control.transport import AStarSceneTransport


def _blk(order, cx, cy, layer, typ='2x2', w=2, d=2, grip='y', plate_top_z=-4.33):
    P = 15.95
    top = plate_top_z + layer * 19.0
    return {
        'order': order,
        'id': f'b{order}',
        'type': typ,
        'size_cells': [w, d],
        'place_nom': [cx * P + w * P / 2.0, cy * P + d * P / 2.0],
        'place': [cx * P + w * P / 2.0, cy * P + d * P / 2.0, top - 13.5, 0.0, 180.0, -59.7],
        'base_mm': (layer - 1) * 19.0,
        'block_top_z': top,
        'height_mm': 19.0,
        'grasp_axis': grip,
        'grip': grip,
    }


def test_scene_planner_golden_7_cases():
    sc = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    # 1) 빈 판: 최저 높이
    z, path, _ = sc.route((0.0, 0.0), (300.0, 300.0), held=_blk(0, 0, 0, 1))
    assert z == SAFE_MIN_U and path == [(300.0, 300.0)]

    # 2) 7층 탑이 길 위에 있으면 그 위로
    for k in range(1, 8):
        sc.add_block(_blk(k, 10, 10, k))
    z2, _, _ = sc.route((0.0, 0.0), (350.0, 350.0), held=_blk(0, 0, 0, 1))
    assert z2 is not None and z2 > 7 * 19.0 + CLEAR_MM

    # 3) 길에서 비켜 있으면 낮게
    z3, _, _ = sc.route((0.0, 300.0), (100.0, 340.0), held=_blk(0, 0, 0, 1))
    assert z3 == SAFE_MIN_U

    # 4) 한계 낮추면 격자 A* 우회
    sc_low = ScenePlanner(finger_tip_below_tcp_mm=0.0, z_max_u=150.0)
    for k in range(1, 8):
        sc_low.add_block(_blk(k, 10, 10, k))
    z4, path4, _ = sc_low.route((0.0, 0.0), (350.0, 350.0), held=_blk(0, 0, 0, 1))
    assert z4 is not None and len(path4) >= 2 and z4 <= 150.0

    # 5) 내리기: 잡는 축(±Y) 바로 옆 같은 층 블록 -> 손가락 간섭, X 쪽 이웃은 통과
    t = _blk(9, 4, 4, 1, grip='y')
    sc2 = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    sc2.add_block(_blk(1, 4, 6, 1))  # +Y 이웃
    assert sc2.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')

    sc3 = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    sc3.add_block(_blk(2, 6, 4, 1))  # +X 이웃
    assert not sc3.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')

    # 6) 3층 탑: +Y 쪽은 링크 팔/손가락 간섭, +X 쪽은 통과; 6층이면 몸통 간섭
    sc4 = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    for k in range(1, 4):
        sc4.add_block(_blk(k, 4, 6, k))
    hits4 = sc4.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')
    assert any('링크' in h or '손가락' in h for h in hits4)

    sc5 = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    for k in range(1, 4):
        sc5.add_block(_blk(k, 6, 4, k))
    assert not sc5.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')

    sc6 = ScenePlanner(finger_tip_below_tcp_mm=0.0)
    for k in range(1, 7):
        sc6.add_block(_blk(k, 6, 4, k))
    hits6 = sc6.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')
    assert any('몸통' in h for h in hits6)


def test_neighbours_and_side_shift_plan():
    t = _blk(2, 4, 4, 1)
    p_right = _blk(1, 6, 4, 1)  # +X 이웃
    nb = same_layer_neighbours(t, [p_right])
    assert nb == {'+X'}
    sx, sy, amp, desc = side_shift_plan(t, [p_right])
    assert sx < 0.0 and sy == 0.0
    assert amp is not None and amp[0] == 0.0 and amp[1] > 0.0
    assert '+X' in desc


def test_astar_scene_transport_plan_waypoints():
    station = StationLoader()
    planner = AStarSceneTransport()
    dst_blk = {
        'order': 1, 'id': 'b1', 'type': '2x2', 'color': 'red',
        'x': 4, 'y': 16, 'w': 2, 'd': 2, 'layer': 0, 'grasp_axis': 'y',
    }
    cur_pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
    dst_pose = station.block_target_base_pose(dst_blk, ref_pose=cur_pose)
    plan = planner.plan(cur_pose, dst_pose, dst_blk, [], station=station)
    assert plan.ok is True
    assert len(plan.waypoints_base) >= 3
    assert plan.waypoints_base[0][2] == plan.safe_z_base_mm
