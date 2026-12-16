"""GatewaySkills 실기 힘 알고리즘 이식(force pick · REFILL · slide_to · wiggle_place · hold_press · VERIFY_FAIL) 테스트."""
from block_control.gateway_skills import GatewayAdapter, GatewaySkills
from block_control.skills import ABORT, OK, REFILL, VERIFY_FAIL
from block_control.station_loader import StationLoader
from robot_gateway import RobotGateway
from robot_gateway.backends.mock_backend import FaultInjectableMockBackend


def _make_task(order=1, btype='2x2', color='red', x=4, y=16, layer=0, grip='y', support=None):
    return {
        'order': order,
        'id': f'blk_{order}',
        'type': btype,
        'color': color,
        'x': x,
        'y': y,
        'w': 3 if btype == '3x2' else 2,
        'd': 2,
        'layer': layer,
        'base_mm': layer * 19.0,
        'grasp_axis': grip,
        'needs_regrasp': False,
        'press': [[x, y], [x + 1, y], [x, y + 1], [x + 1, y + 1]],
        'support': support,
    }


def test_force_pick_normal_refill_and_z_tolerance_abort():
    station = StationLoader()
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    adapter = GatewayAdapter(gw, owner='fsm', caller='auto')
    skills = GatewaySkills(station, strict_force_check=True)
    skills.begin(adapter, 'fsm')

    t = _make_task(order=1, btype='2x2', color='red')
    pick_pose = station.get_lane_pick_pose('2x2', 'red')
    assert pick_pose is not None
    exp_contact = pick_pose[2] + skills._grasp_depth_mm('2x2') + skills._stud_height_mm() + skills._finger_tip_below_tcp_mm()

    # 1) 정상 접촉 (+0.8 mm 오차): 실측 top_z 반영 파지 성공
    backend.force_down_z_override = exp_contact + 0.8
    r_ok = skills.pick(t)
    assert r_ok.ok is True and r_ok.kind == OK
    assert abs(r_ok.data['pick_pose'][2] - (pick_pose[2] + 0.8)) < 1e-3

    # 2) 빈 레인 (-12.0 mm): REFILL 반환
    backend.force_down_z_override = exp_contact - 12.0
    r_refill = skills.pick(t)
    assert r_refill.ok is False and r_refill.kind == REFILL

    # 3) 티칭 Z 과오차 (+14.0 mm > ±10 mm): ABORT 반환
    backend.force_down_z_override = exp_contact + 14.0
    r_ab = skills.pick(t)
    assert r_ab.ok is False and r_ab.kind == ABORT


def test_place_standalone_vs_adjacent_slide_and_partial_hold_press():
    station = StationLoader()
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    adapter = GatewayAdapter(gw, owner='fsm', caller='auto')
    skills = GatewaySkills(station, strict_force_check=False)
    skills.begin(adapter, 'fsm')

    # 1) 단독 블록: wiggle_place만 호출 (slide_to 미호출)
    t1 = _make_task(order=1, x=4, y=16, layer=0, grip='y')
    assert skills.transport(t1, []).ok is True
    assert skills.place(t1).ok is True
    call_names = [c[0] for c in backend.force_calls]
    assert 'wiggle_place' in call_names and 'slide_to' not in call_names

    # 2) 같은 층 이웃 블록 인접(+X): slide_to -> wiggle_place 순서 호출
    backend.force_calls.clear()
    backend.slide_hit = True
    t2 = _make_task(order=2, x=6, y=16, layer=0, grip='y')
    assert skills.transport(t2, [t1]).ok is True
    assert skills.place(t2).ok is True
    call_names2 = [c[0] for c in backend.force_calls]
    assert 'slide_to' in call_names2 and 'wiggle_place' in call_names2
    assert call_names2.index('slide_to') < call_names2.index('wiggle_place')

    # 3) 부분 지지(걸침) 블록: hold_press(force_down) 추가 호출
    backend.force_calls.clear()
    t3 = _make_task(order=3, x=4, y=16, layer=1, grip='y', support=[2, 4])
    assert skills.transport(t3, [t1, t2]).ok is True
    assert skills.place(t3).ok is True
    call_names3 = [c[0] for c in backend.force_calls]
    assert 'wiggle_place' in call_names3 and 'force_down' in call_names3


def test_press_and_verify_retry_and_verify_fail():
    station = StationLoader()
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    adapter = GatewayAdapter(gw, owner='fsm', caller='auto')
    skills = GatewaySkills(station, strict_force_check=True)
    skills.begin(adapter, 'fsm')

    t = _make_task(order=1, x=4, y=16, layer=0, grip='y')
    dst_pose = station.block_target_base_pose(t)
    skills.last_target_base = dst_pose
    press_poses = skills._press_target_poses(t, dst_pose)
    exp_z = press_poses[0][2] + skills._finger_tip_below_tcp_mm()

    # 1) 모든 칸 기대 높이 이내 -> OK
    backend.force_down_z_override = exp_z
    r_ok = skills.press_and_verify(t)
    assert r_ok.ok is True and r_ok.kind == OK

    # 2) 계속 덜 끼워짐(+3.5 mm > TOL_UP=1.0 mm) -> 2차 재압입 후 VERIFY_FAIL
    backend.force_down_z_override = exp_z + 3.5
    r_fail = skills.press_and_verify(t)
    assert r_fail.ok is False and r_fail.kind == VERIFY_FAIL
