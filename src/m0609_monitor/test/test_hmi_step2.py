import os
import time

import numpy as np
import pytest

from robot_gateway import CommandResult

from m0609_monitor.core import config
from m0609_monitor.core.command_client import CommandClient
from m0609_monitor.core.robot import ARM, Robot
from m0609_monitor.core.state import Store
from m0609_monitor.core.station_config import (default_station, format_pose, load_station,
                                               round_pose, save_station)

HOME = np.radians([0, 0, 90, 0, 90, 0])


@pytest.fixture(scope='module')
def robot():
    return Robot()


@pytest.fixture
def store(robot):
    return Store(robot, {**config.DEFAULTS, 'lost_sec': 0.5, 'stale_sec': 0.5})


def test_snapshot_posx_exact_when_calibrated_and_still(store):
    store.on_joints(ARM, HOME)
    store._t_moved = time.monotonic() - 1.0
    ctrl_pose = [293.56, -247.24, 40.03, 154.43, 179.28, -174.72]
    store.on_posx(ctrl_pose)
    s = store.snapshot()
    assert s.posx_fresh is True
    assert s.tcp_calibrated is True
    assert s.posx == pytest.approx(ctrl_pose, abs=1e-6)


def test_snapshot_posx_fallback_from_fk_in_demo(robot):
    demo_store = Store(robot, config.DEFAULTS, demo=True)
    demo_store.on_joints(ARM, HOME)
    s = demo_store.snapshot()
    assert s.posx is not None and len(s.posx) == 6
    assert s.posx_fresh is False


def test_station_yaml_roundtrip_4point_and_many_lanes(tmp_path):
    p = tmp_path / 'config' / 'station.yaml'
    data = default_station()
    data['board']['calib_method'] = '4point'
    data['board']['points']['p00'] = [293.5604, -247.2401, 40.0309, 154.43, 179.28, -174.72]
    data['board']['points']['p_xy'] = [645.1, 104.2, 40.0, 24.7, -178.5, 54.8]
    data['lanes'] = [
        {
            'id': f'lane_{i}',
            'block_type': '3x2' if i % 2 else '2x2',
            'color': ('red', 'blue', 'yellow')[i % 3],
            'pick_pose': [100.0 + i, -50.0, 40.0, 0.0, 180.0, 30.3],
            'top_z_range': [5.0, 25.0],
        }
        for i in range(1, 19)  # 18개 레인도 스키마 변경 없이 수용
    ]

    saved = save_station(str(p), data, tcp_name='GripperDA_v2')
    assert os.path.exists(saved)

    loaded = load_station(saved)
    assert loaded['meta']['tcp_name'] == 'GripperDA_v2'
    assert loaded['meta']['updated_at'] != ''
    assert loaded['board']['calib_method'] == '4point'
    assert loaded['board']['points']['p00'] == [293.56, -247.24, 40.031, 154.43, 179.28, -174.72]
    assert loaded['board']['points']['p_xy'] == [645.1, 104.2, 40.0, 24.7, -178.5, 54.8]
    assert len(loaded['lanes']) == 18
    assert loaded['lanes'][17]['id'] == 'lane_18'


def test_station_yaml_v2_generalized_points_and_adaptive_frame(tmp_path):
    p = tmp_path / 'config' / 'station_v2.yaml'
    payload = {
        'version': 2,
        'board_frame': {'mode': 'controller_user', 'user_coord_id': 102},
        'points': [
            {'id': 'p00_00', 'group': 'board_ref', 'pose': [247.0, -190.0, 12.5, 140.0, 180.0, 170.0],
             'meta': {'grid_r': 0, 'grid_c': 0}, 'note': '그리드 원점'},
            {'id': 'safe_hover', 'group': 'safe', 'pose': [350.0, 0.0, 260.0, 0.0, 180.0, 0.0],
             'meta': {'clearance_mm': 80}, 'note': '안전 경유점'},
            {'id': 'lane_slope_red', 'group': 'feeder', 'pose': [310.0, 180.0, 45.0, 140.0, 180.0, 170.0],
             'meta': {'block_type': 'slope', 'color': 'red', 'top_z_range': [8.0, 30.0]}, 'note': '지붕 레인'},
        ],
    }
    saved = save_station(str(p), payload, tcp_name='GripperDA_v2')
    loaded = load_station(saved)
    assert loaded['version'] == 2
    assert loaded['board_frame']['mode'] == 'controller_user'
    assert loaded['board_frame']['user_coord_id'] == 102
    ids = [pt['id'] for pt in loaded['points']]
    assert ids == ['p00_00', 'safe_hover', 'lane_slope_red']
    assert loaded['points'][0]['meta'] == {'grid_r': 0, 'grid_c': 0}
    assert loaded['points'][1]['group'] == 'safe'
    assert loaded['lanes'][0]['block_type'] == 'slope'


def test_round_and_format_pose():
    assert format_pose(None) == '미설정'
    assert round_pose([1, 2, 3, 4, 5, 6]) == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    with pytest.raises(ValueError):
        round_pose([1, 2, 3])


def test_command_client_demo_and_mock_backend(store):
    class DummySource:
        def __init__(self, st):
            self.store = st
            self.node = None

    # 1) 데모 모드 E-STOP
    demo_cmd = CommandClient(DummySource(store), config.DEFAULTS)
    assert demo_cmd.is_demo is True
    cb_results = []
    ok, msg = demo_cmd.estop(on_done=lambda o, m: cb_results.append((o, m)))
    assert ok is True
    assert cb_results == [(True, msg)]
    assert any('E-STOP' in e.text for e in store.snapshot().events)

    # 2) 커스텀 백엔드 주입 (3단계 robot_gateway 연동 대비)
    class FakeBackend:
        def __init__(self):
            self.called = 0

        def estop(self):
            self.called += 1
            return CommandResult(True, 'E-STOP 완료 (gateway)')

    backend = FakeBackend()
    gw_cmd = CommandClient(DummySource(store), config.DEFAULTS, backend=backend)
    assert gw_cmd.is_demo is False
    ok, msg = gw_cmd.estop()
    assert ok is True and backend.called == 1 and 'gateway' in msg


def test_teach_panel_capture_and_save(tmp_path, robot):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtWidgets import QApplication

    from m0609_monitor.panels.teach import TeachPanel

    app = QApplication.instance() or QApplication([])
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path)}
    panel = TeachPanel(cfg)

    store = Store(robot, cfg)
    store.on_joints(ARM, HOME)
    store._t_moved = time.monotonic() - 1.0
    pose = [300.0, -240.0, 42.5, 150.0, 179.0, -170.0]
    store.on_posx(pose)
    store.on_info(tcp_name='GripperDA_v2')
    panel.refresh(store.snapshot())

    # 판 기준점 p00 캡처 + 4point 전환 후 p_xy 캡처
    panel._capture_board('p00')
    panel.calib_combo.setCurrentText('4point')
    panel._capture_board('p_xy')

    # 레인 추가 및 파지 좌표 캡처
    panel._add_lane()
    panel.lane_type_combo.setCurrentText('3x2')
    panel.lane_color_combo.setCurrentText('blue')
    panel._capture_lane()

    # 저장 후 파일 검증
    panel._on_save()
    loaded = load_station(str(st_path))
    assert loaded['board']['calib_method'] == '4point'
    assert loaded['board']['points']['p00'] == pytest.approx(pose, abs=1e-3)
    assert loaded['board']['points']['p_xy'] == pytest.approx(pose, abs=1e-3)
    assert len(loaded['lanes']) == 2
    assert loaded['lanes'][1]['block_type'] == '3x2'
    assert loaded['lanes'][1]['color'] == 'blue'
    assert loaded['lanes'][1]['pick_pose'] == pytest.approx(pose, abs=1e-3)
    panel.close()
    app.processEvents()
