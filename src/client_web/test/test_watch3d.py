"""관전 화면 3D(로봇·블록) 기능 테스트: 좌표 계산, 대신 기록, 읽기 전용 서비스 연동, HTTP 경로."""

from __future__ import annotations

import gzip
import http.client
import json
import threading
import time
from typing import Any

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus
from hyeopdong_interfaces.srv import GetOrderSteps

from client_web.robot_model import RobotModelProvider
from client_web.scene_geometry import SceneGeometry
from client_web.scene_tracker import SceneTracker
from client_web.web_server import ClientRosBridge, StandaloneBridge, create_server

STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

B1 = {'id': 1, 'type': '2x2', 'color': 'red', 'x': 0, 'y': 22, 'layer': 1, 'base_mm': 0.0, 'rotation': 0}
B2 = {'id': 2, 'type': '3x2', 'color': 'blue', 'x': 4, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 90}
B3 = {'id': 3, 'type': 'slope', 'color': 'yellow', 'x': 0, 'y': 22, 'layer': 2, 'base_mm': 19.0, 'rotation': 180}


def _get(port: int, path: str) -> tuple[int, Any]:
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=10.0)
    try:
        conn.request('GET', path)
        resp = conn.getresponse()
        raw = resp.read()
        ctype = resp.getheader('Content-Type', '')
        return resp.status, (json.loads(raw) if 'json' in ctype else raw)
    finally:
        conn.close()


def _wait(pred, timeout: float = 5.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.05)
    return pred()


# ---- 좌표 계산 --------------------------------------------------------------
def test_geometry_origin_cell_matches_teach_point_and_rotation_swaps_footprint():
    g = SceneGeometry(use_station_loader=False)
    box = g.block_box(B1)
    # origin_cell [0,22] 의 2x2 중심 = 보드 (0,0) = 교시점 P3 (301.78, -179.51) 근처
    assert abs(box['center_mm'][0] - 301.78) < 0.5
    assert abs(box['center_mm'][1] - (-179.51)) < 0.5
    assert box['size_mm'][:2] == [31.9, 31.9]
    # 3x2 를 90° 돌리면 게임 X 방향 2칸, Y 방향 3칸
    assert g.block_box(B2)['size_mm'][:2] == [31.9, 47.85]
    # 2층은 1층보다 위
    assert g.block_box(B3)['center_mm'][2] > box['center_mm'][2]
    assert g.block_box(B3)['slope']['high_dir_game'] == [0.0, -1.0]
    # 판 꼭짓점 4개, 게임 +Y 는 Base -Y 쪽 (flip_y)
    b = g.board()
    assert len(b['corners_mm']) == 4
    assert b['corners_mm'][3][1] < b['corners_mm'][0][1]


def test_public_block_drops_internal_fields():
    g = SceneGeometry(use_station_loader=False)
    box = g.block_box({**B1, 'press': [[0, 0]], 'secret': 'x', 'grip': 'y'})
    assert set(box['block']) <= {'id', 'type', 'color', 'x', 'y', 'layer', 'base_mm', 'rotation', 'grip'}
    assert box['block']['grip'] == 'y'
    assert box['grasp_from_top_mm'] == 13.5
    assert g.block_box({'type': '2x2'}) is None


# ---- 서비스가 없을 때 진행 기록으로 쌓기 -----------------------------------
def test_tracker_fallback_accumulates_completed_blocks():
    t = SceneTracker(SceneGeometry(use_station_loader=False))
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json=json.dumps(B1))
    sc = t.scene()
    assert sc['source'] == 'fallback'
    assert [s['status'] for s in sc['steps']] == ['IN_PROGRESS']
    # 1번 끝나고 2번을 잡음
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json=json.dumps(B2))
    assert [(s['block']['id'], s['status']) for s in t.scene()['steps']] == [('1', 'COMPLETED'), ('2', 'IN_PROGRESS')]
    # 같은 상태가 반복돼도 중복으로 쌓지 않음
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json=json.dumps(B2))
    assert len(t.scene()['steps']) == 2
    # 다음 주문이면 새로 시작
    t.on_fsm_fallback(order_id='o2', completed_blocks=0, holding_block_json='')
    assert t.scene()['steps'] == []


def test_tracker_fallback_script_mode_burst_keyed_by_step():
    """script 모드: 단계가 한순간에 지나가고 나머지 시간은 VERIFYING(블록 정보 없음). 단계 번호로 맞춘다."""
    t = SceneTracker(SceneGeometry(use_station_loader=False))
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json=json.dumps(B1), substep='PICKING', step_order=1)
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json='', substep='VERIFYING', step_order=1)
    assert [(s['block']['id'], s['status']) for s in t.scene()['steps']] == [('1', 'IN_PROGRESS')]
    # 1 완료 → 2 단계 블록이 실린 메시지를 놓쳤으면, 2 단계는 안 보이고 1 은 완료 (다른 블록으로 잘못 그리지 않음)
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json='', substep='VERIFYING', step_order=2)
    assert [(s['block']['id'], s['status']) for s in t.scene()['steps']] == [('1', 'COMPLETED')]
    # 3 단계 블록(B3)이 오면 3 단계로 — 2 단계 자리에 넣지 않음
    t.on_fsm_fallback(order_id='o1', completed_blocks=2, holding_block_json=json.dumps(B3), substep='PICKING', step_order=3)
    assert [(s['step_order'], s['block']['id'], s['status']) for s in t.scene()['steps']] == [
        (1, '1', 'COMPLETED'), (3, '3', 'IN_PROGRESS')]


def test_tracker_fallback_survives_restart(tmp_path):
    """서버를 다시 켜도 그 전에 기록한 블록을 이어서 보여 준다. 다른 주문이면 새로 시작."""
    store = tmp_path / 'watch.json'
    t = SceneTracker(SceneGeometry(use_station_loader=False), store_path=store)
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json=json.dumps(B1), step_order=1)
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json=json.dumps(B2), step_order=2)
    t2 = SceneTracker(SceneGeometry(use_station_loader=False), store_path=store)
    t2.on_fsm_fallback(order_id='o1', completed_blocks=2, holding_block_json='', substep='VERIFYING', step_order=3)
    assert [(s['block']['id'], s['status']) for s in t2.scene()['steps']] == [('1', 'COMPLETED'), ('2', 'COMPLETED')]
    t3 = SceneTracker(SceneGeometry(use_station_loader=False), store_path=store)
    t3.on_fsm_fallback(order_id='o2', completed_blocks=0, holding_block_json='', step_order=1)
    assert t3.scene()['steps'] == []
    # 주문이 없을 때(IDLE) 기록을 지우지 않음
    t4 = SceneTracker(SceneGeometry(use_station_loader=False), store_path=tmp_path / 'w2.json')
    t4.on_fsm_fallback(order_id='o5', completed_blocks=0, holding_block_json=json.dumps(B1), step_order=1)
    t4.on_fsm_fallback(order_id='', completed_blocks=0, holding_block_json='')
    t5 = SceneTracker(SceneGeometry(use_station_loader=False), store_path=tmp_path / 'w2.json')
    t5.on_fsm_fallback(order_id='o5', completed_blocks=1, holding_block_json='', step_order=2)
    assert [s['status'] for s in t5.scene()['steps']] == ['COMPLETED']


def test_tracker_fallback_keeps_block_while_verifying():
    """FSM 은 VERIFYING 에서 holding_block_json 을 비운다: 완료 전까지 그 블록이 사라지면 안 된다."""
    t = SceneTracker(SceneGeometry(use_station_loader=False))
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json=json.dumps(B1), substep='PLACING')
    t.on_fsm_fallback(order_id='o1', completed_blocks=0, holding_block_json='', substep='VERIFYING')
    steps = t.scene()['steps']
    assert [(s['block']['id'], s['status'], s['substep']) for s in steps] == [('1', 'IN_PROGRESS', 'VERIFYING')]
    # 완료되면 COMPLETED 로 한 번만 들어감
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json='', substep='')
    assert [(s['block']['id'], s['status']) for s in t.scene()['steps']] == [('1', 'COMPLETED')]
    # apply=False 는 기록만 하고 화면 목록은 바꾸지 않음
    t.on_fsm_fallback(order_id='o1', completed_blocks=1, holding_block_json=json.dumps(B2), apply=False)
    assert len(t.scene()['steps']) == 1
    t.on_fsm_fallback(order_id='o1', completed_blocks=2, holding_block_json='')
    assert [s['status'] for s in t.scene()['steps']] == ['COMPLETED', 'COMPLETED']


# ---- HTTP 경로 (ROS 없이) ---------------------------------------------------
def test_http_robot_board_and_scene_endpoints_standalone():
    bridge = StandaloneBridge(geometry=SceneGeometry(use_station_loader=False))
    srv = create_server('127.0.0.1', 0, bridge=bridge, robot_model=RobotModelProvider(build_meshes=False, use_static=False))
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        st, robot = _get(port, '/api/watch/robot')
        assert st == 200 and robot['ok'] is True
        assert robot['meshes'] == 0
        names = [j['name'] for j in robot['joints']]
        assert all(f'joint_{i}' in names for i in range(1, 7))
        assert _get(port, '/api/watch/mesh/0')[0] == 404
        st, board = _get(port, '/api/watch/board')
        assert st == 200 and board['cols'] == 24
        st, sc = _get(port, '/api/watch/scene')
        assert st == 200 and sc['steps'] == []
        for path in ('/watch3d.js', '/vendor/three.module.min.js', '/vendor/OrbitControls.js'):
            assert _get(port, path)[0] == 200
        assert _get(port, '/vendor/../web_server.py')[0] == 404
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=3.0)


def test_static_robot_meshes_load_without_monitor_and_serve_gzip():
    """미리 변환한 메쉬 파일만으로 실제 로봇 모양을 보낸다 (m0609_monitor·VTK 불필요)."""
    model = RobotModelProvider(build_meshes=False)
    info = model.model()
    assert info['meshes'] > 0 and info['note'] == 'static'
    assert all(0 <= v['mesh'] < info['meshes'] for v in info['visuals'])
    assert {v['link'] for v in info['visuals']} >= {'base_link', 'link_1', 'link_6', 'rg2_base_link'}
    bridge = StandaloneBridge(geometry=SceneGeometry(use_station_loader=False))
    srv = create_server('127.0.0.1', 0, bridge=bridge, robot_model=model)
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=10.0)
        conn.request('GET', '/api/watch/mesh/0', headers={'Accept-Encoding': 'gzip'})
        resp = conn.getresponse()
        body = resp.read()
        conn.close()
        assert resp.status == 200 and resp.getheader('Content-Encoding') == 'gzip'
        assert gzip.decompress(body) == model.mesh(0)
        st, raw = _get(port, '/api/watch/mesh/0')
        assert st == 200 and raw == model.mesh(0)
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=3.0)


# ---- ROS: FSM 읽기 전용 서비스로 블록 목록 받기 -----------------------------
def test_ros_bridge_fetches_steps_from_get_order_steps_service():
    ctx = Context()
    rclpy.init(args=None, context=ctx)
    calls: list[str] = []

    class MockFsm(Node):
        def __init__(self) -> None:
            super().__init__('mock_fsm_for_watch3d', context=ctx)
            self.srv = self.create_service(GetOrderSteps, '/cell/fsm/get_order_steps', self._on_steps)
            self.fsm_pub = self.create_publisher(FsmStatus, '/cell/fsm/status', STATUS_QOS)
            self.arb_pub = self.create_publisher(ArbiterStatus, '/cell/arbiter/status', STATUS_QOS)
            self.completed = 1

        def _on_steps(self, req, resp):
            calls.append(req.order_id)
            steps = [
                {'step_order': 1, 'block_id': '1', 'status': 'COMPLETED', 'substep': 'IDLE', 'block': B1},
                {'step_order': 2, 'block_id': '2',
                 'status': 'COMPLETED' if self.completed >= 2 else 'IN_PROGRESS', 'substep': 'PLACING', 'block': B2},
                {'step_order': 3, 'block_id': '3', 'status': 'PENDING', 'substep': 'IDLE', 'block': B3},
            ]
            resp.ok = True
            resp.order_id = req.order_id or 'ord-1'
            resp.fsm_state = 'PLACING'
            resp.steps_json = json.dumps(steps)
            resp.message = 'OK'
            return resp

        def publish(self) -> None:
            m = FsmStatus()
            m.fsm_state = 'PLACING'
            m.active_order_id = 'ord-1'
            m.current_step_order = self.completed + 1
            m.completed_blocks = self.completed
            m.total_blocks = 3
            m.substep = 'PLACING'
            self.fsm_pub.publish(m)
            a = ArbiterStatus()
            a.packml_state = 'EXECUTE'
            a.joint_deg = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
            a.gripper_rad = 0.25
            self.arb_pub.publish(a)

    mock = MockFsm()
    bridge = ClientRosBridge(context=ctx, geometry=SceneGeometry(use_station_loader=False))
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(mock)
    ex.add_node(bridge)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    srv = create_server('127.0.0.1', 0, bridge=bridge, robot_model=RobotModelProvider(build_meshes=False, use_static=False))
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        assert _wait(lambda: bridge._steps_client.service_is_ready())
        mock.publish()
        assert _wait(lambda: _get(port, '/api/watch/scene')[1]['source'] == 'service')
        sc = _get(port, '/api/watch/scene')[1]
        assert sc['order_id'] == 'ord-1'
        assert [s['status'] for s in sc['steps']] == ['COMPLETED', 'IN_PROGRESS', 'PENDING']
        assert calls and calls[0] == 'ord-1'
        snap = bridge.get_public_snapshot()
        assert snap['gripper_rad'] == 0.25
        assert snap['scene_seq'] >= 1
        # 블록이 하나 더 끝나면 다시 조회해서 갱신
        mock.completed = 2
        mock.publish()
        assert _wait(lambda: [s['status'] for s in _get(port, '/api/watch/scene')[1]['steps']]
                     == ['COMPLETED', 'COMPLETED', 'PENDING'])
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=3.0)
        ex.shutdown()
        bridge.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown(context=ctx)
        spin.join(timeout=3.0)


def test_ros_bridge_falls_back_when_service_missing():
    ctx = Context()
    rclpy.init(args=None, context=ctx)

    class MockFsmOld(Node):  # 새 서비스가 없는 예전 FSM
        def __init__(self) -> None:
            super().__init__('mock_old_fsm_for_watch3d', context=ctx)
            self.fsm_pub = self.create_publisher(FsmStatus, '/cell/fsm/status', STATUS_QOS)

        def publish(self, completed: int, holding: dict | None) -> None:
            m = FsmStatus()
            m.fsm_state = 'PLACING'
            m.active_order_id = 'ord-9'
            m.completed_blocks = completed
            m.total_blocks = 2
            m.holding_block_json = json.dumps(holding) if holding else ''
            self.fsm_pub.publish(m)

    mock = MockFsmOld()
    bridge = ClientRosBridge(context=ctx, geometry=SceneGeometry(use_station_loader=False))
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(mock)
    ex.add_node(bridge)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        mock.publish(0, B1)
        assert _wait(lambda: bridge.get_scene()[1]['source'] == 'fallback')
        mock.publish(1, B2)
        assert _wait(lambda: [s['status'] for s in bridge.get_scene()[1]['steps']] == ['COMPLETED', 'IN_PROGRESS'])
    finally:
        ex.shutdown()
        bridge.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown(context=ctx)
        spin.join(timeout=3.0)


def test_ros_bridge_falls_back_when_service_never_answers():
    """서비스가 목록에는 보이지만 응답하지 않으면(네트워크 문제) 잠시 뒤 대신 기록으로 보여 준다."""
    ctx = Context()
    rclpy.init(args=None, context=ctx)
    gate = threading.Event()

    class MockFsmStuck(Node):
        def __init__(self) -> None:
            super().__init__('mock_stuck_fsm_for_watch3d', context=ctx)
            self.fsm_pub = self.create_publisher(FsmStatus, '/cell/fsm/status', STATUS_QOS)
            self.srv = self.create_service(GetOrderSteps, '/cell/fsm/get_order_steps', self._never)

        def _never(self, req, resp):
            gate.wait(10.0)   # 응답을 붙잡고 있음
            resp.ok = False
            return resp

        def publish(self, completed: int, holding: dict | None, substep: str) -> None:
            m = FsmStatus()
            m.fsm_state = 'PLACING'
            m.active_order_id = 'ord-7'
            m.completed_blocks = completed
            m.total_blocks = 2
            m.substep = substep
            m.holding_block_json = json.dumps(holding) if holding else ''
            self.fsm_pub.publish(m)

    from rclpy.executors import MultiThreadedExecutor
    mock = MockFsmStuck()
    bridge = ClientRosBridge(context=ctx, geometry=SceneGeometry(use_station_loader=False))
    bridge.STEPS_TIMEOUT_S = 0.5
    ex_mock = SingleThreadedExecutor(context=ctx)
    ex_mock.add_node(mock)
    ex = MultiThreadedExecutor(num_threads=2, context=ctx)
    ex.add_node(bridge)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in (ex_mock, ex)]
    for th in threads:
        th.start()
    try:
        assert _wait(lambda: bridge._steps_client.service_is_ready())
        mock.publish(0, B1, 'PICKING')
        assert _wait(lambda: bridge.get_scene()[1]['source'] == 'fallback', timeout=5.0)
        assert [s['status'] for s in bridge.get_scene()[1]['steps']] == ['IN_PROGRESS']
        mock.publish(0, None, 'VERIFYING')
        assert _wait(lambda: [s.get('substep') for s in bridge.get_scene()[1]['steps']] == ['VERIFYING'])
        mock.publish(1, B2, 'PICKING')
        assert _wait(lambda: [s['status'] for s in bridge.get_scene()[1]['steps']] == ['COMPLETED', 'IN_PROGRESS'])
    finally:
        gate.set()
        ex.shutdown()
        ex_mock.shutdown()
        bridge.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown(context=ctx)
        for th in threads:
            th.join(timeout=3.0)


def test_pick_view_order_prefers_active_then_latest_with_blocks_on_board():
    from client_web.web_server import _pick_view_order
    orders = [
        {'order_id': 'a', 'status': 'DONE', 'updated_at': '2026-12-17T10:00'},
        {'order_id': 'b', 'status': 'ABORTED', 'updated_at': '2026-12-17T11:00'},
        {'order_id': 'c', 'status': 'QUEUED', 'updated_at': '2026-12-17T12:00'},
        {'order_id': 'd', 'status': 'CANCELLED', 'updated_at': '2026-12-17T13:00'},
    ]
    assert _pick_view_order('c', orders) == ('c', 'QUEUED')         # 진행 중이면 그 주문
    assert _pick_view_order('', orders) == ('b', 'ABORTED')         # 없으면 판에 블록이 남은 최근 주문
    orders.append({'order_id': 'e', 'status': 'WAITING_PICKUP', 'updated_at': '2026-12-17T14:00'})
    assert _pick_view_order('', orders) == ('e', 'WAITING_PICKUP')
    assert _pick_view_order('', [{'order_id': 'x', 'status': 'DONE'}]) == ('', '')


def test_ros_bridge_shows_aborted_order_when_idle():
    """주문이 중단돼 진행 중 주문이 없어도, 판 위에 남은 그 주문 블록을 서비스로 받아 보여 준다."""
    ctx = Context()
    rclpy.init(args=None, context=ctx)
    calls: list[str] = []

    class MockFsm(Node):
        def __init__(self) -> None:
            super().__init__('mock_fsm_aborted_for_watch3d', context=ctx)
            self.srv = self.create_service(GetOrderSteps, '/cell/fsm/get_order_steps', self._on_steps)
            self.fsm_pub = self.create_publisher(FsmStatus, '/cell/fsm/status', STATUS_QOS)

        def _on_steps(self, req, resp):
            calls.append(req.order_id)
            if req.order_id != 'ord-ab':
                resp.ok = False
                resp.message = 'no active order'
                return resp
            resp.ok = True
            resp.order_id = 'ord-ab'
            resp.steps_json = json.dumps([
                {'step_order': 1, 'block_id': '1', 'status': 'COMPLETED', 'substep': 'IDLE', 'block': B1},
                {'step_order': 2, 'block_id': '2', 'status': 'UNKNOWN_INTERRUPTED', 'substep': 'VERIFYING', 'block': B2},
            ])
            return resp

        def publish(self) -> None:
            m = FsmStatus()
            m.fsm_state = 'ABORTED'
            m.active_order_id = ''
            m.orders_summary_json = json.dumps([
                {'order_id': 'ord-old', 'status': 'DONE', 'updated_at': '2026-12-17T01:00'},
                {'order_id': 'ord-ab', 'status': 'ABORTED', 'updated_at': '2026-12-17T02:00'},
                {'order_id': 'ord-q', 'status': 'QUEUED', 'updated_at': '2026-12-17T03:00'},
            ])
            self.fsm_pub.publish(m)

    mock = MockFsm()
    bridge = ClientRosBridge(context=ctx, geometry=SceneGeometry(use_station_loader=False))
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(mock)
    ex.add_node(bridge)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        assert _wait(lambda: bridge._steps_client.service_is_ready())
        mock.publish()
        assert _wait(lambda: bridge.get_scene()[1]['source'] == 'service')
        sc = bridge.get_scene()[1]
        assert sc['order_id'] == 'ord-ab' and sc['order_status'] == 'ABORTED'
        assert [s['status'] for s in sc['steps']] == ['COMPLETED', 'UNKNOWN_INTERRUPTED']
        assert 'ord-ab' in calls
    finally:
        ex.shutdown()
        bridge.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown(context=ctx)
        spin.join(timeout=3.0)
