import os
import time

import numpy as np
import pytest

from m0609_monitor.core import config
from m0609_monitor.core.recorder import Recorder
from m0609_monitor.core.robot import ARM, FLANGE, Reach, Robot, posx_matrix, zyz_deg
from m0609_monitor.core.state import Store

HOME = np.radians([0, 0, 90, 0, 90, 0])


@pytest.fixture(scope='module')
def robot():
    return Robot()


@pytest.fixture
def store(robot):
    return Store(robot, {**config.DEFAULTS, 'lost_sec': 0.3, 'stale_sec': 0.3})


def test_fk_matches_controller(robot):
    """에뮬레이터가 홈 자세에서 알려 준 플랜지 위치와 비교 (368, 6.25, 425)"""
    p = robot.fk(dict(zip(ARM, HOME)))[FLANGE][:3, 3] * 1000
    assert np.allclose(p, [368, 6.25, 425], atol=2.0)


def test_reach_limits(robot):
    assert robot.r_max == pytest.approx(0.779, abs=0.001)
    assert 0.15 < robot.r_min < 0.25


def test_margin_reaches_limit(robot):
    """계산된 거리만큼 손목을 옮기면 정확히 한계 거리가 되는지"""
    fk = robot.fk(dict(zip(ARM, HOME)))
    r = Reach(robot, fk, fk[FLANGE], -10.0)
    wrist, shoulder = fk['link_5'][:3, 3], fk['link_2'][:3, 3]
    for name, d in Reach.DIRS.items():
        dist = np.linalg.norm(wrist + np.array(d) * r.margins[name][0] - shoulder)
        assert min(abs(dist - robot.r_max), abs(dist - robot.r_min)) < 1e-6, name


def test_floor_limits_down(robot):
    fk = robot.fk(dict(zip(ARM, HOME)))
    m, floor = Reach(robot, fk, fk[FLANGE], 0.3).margins['-Z']
    assert floor and m == pytest.approx(fk[FLANGE][2, 3] - 0.3)


@pytest.mark.parametrize('abc', [(30, 60, -40), (45, 180, 0), (20, 0, 0), (-100, 120, 170)])
def test_zyz_roundtrip(abc):
    R = posx_matrix([0, 0, 0, *abc])[:3, :3]
    assert np.allclose(posx_matrix([0, 0, 0, *zyz_deg(R)])[:3, :3], R, atol=1e-6)


def test_never_ok_when_stale_or_lost(store):
    """오래된 상태나 끊긴 상태를 '정상'으로 표시하면 안 된다"""
    assert store.snapshot().grade == 'lost'
    store.on_joints(ARM, HOME)
    assert store.snapshot().grade == 'unknown'
    store.on_state(2)
    assert store.snapshot().grade == 'ok'
    time.sleep(0.35)
    store.on_joints(ARM, HOME)
    assert store.snapshot().grade == 'unknown'
    time.sleep(0.35)
    assert store.snapshot().grade == 'lost'


def test_stop_stays_visible_when_stale(store):
    store.on_joints(ARM, HOME)
    store.on_state(5)
    time.sleep(0.35)
    store.on_joints(ARM, HOME)
    assert store.snapshot().grade == 'stop'


def test_system_unknown_after_disconnect(store):
    store.on_joints(ARM, HOME)
    store.on_system(1)
    assert store.snapshot().system == 'virtual'
    time.sleep(0.35)
    assert store.snapshot().system is None


def test_republished_arm_ignored(store):
    """joint_state_publisher 재전송만 들어오면 연결된 것이 아니다"""
    store.on_joints(ARM + ['rg2_finger_joint'], [*HOME, 0.1])
    s = store.snapshot()
    assert not s.connected and s.q['rg2_finger_joint'] == pytest.approx(0.1)


def test_tcp_offset_from_controller(store):
    store.on_joints(ARM, HOME)
    store._t_moved = time.monotonic() - 1
    store.on_posx([368, 6.25, 212, 45, 180, 45])
    s = store.snapshot()
    assert s.tcp_calibrated
    assert np.allclose(s.tcp[:3, 3] * 1000, [368, 6.25, 212])
    assert s.abc == (45, 180, 45)


def test_stop_without_force_is_unknown(store):
    store.on_joints(ARM, HOME)
    store.on_state(5)
    assert store.snapshot().last_stop.force is None


def _read(path):
    import csv
    with open(path, encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def test_record_values_and_stale_force(store, tmp_path):
    """기록한 값이 맞고, 오래된 외력은 빈칸으로 남는지"""
    rec = Recorder(str(tmp_path))
    store.on_joints(ARM, HOME)
    store.snapshot()
    store.on_force([3, 4, 0, 0, 0, 0])
    store.on_state(2)
    rec.start(store.snapshot())
    rec.write(store.snapshot())
    store.on_state(5)                       # 기록 중에 안전 정지
    time.sleep(0.35)
    store.on_joints(ARM, HOME)              # 관절 값은 오지만 외력은 멈춘 상황
    rec.write(store.snapshot())
    rec.stop()
    a, *_, b = _read(os.path.join(rec.path, 'data.csv'))
    assert float(a['force_n']) == pytest.approx(5.0) and a['state'] == 'MOVING'
    assert float(a['j3_deg']) == pytest.approx(90) and float(a['tcp_x_mm']) == pytest.approx(368, abs=2)
    assert abs(float(a['unix_s']) - time.time()) < 2
    assert b['force_n'] == b['fx_n'] == '' and float(b['force_age_s']) > 0.3
    assert b['connected'] == '1' and b['tcp_x_mm'] != ''
    ev = _read(os.path.join(rec.path, 'events.csv'))
    assert [e['text'] for e in ev if '안전 정지' in e['text']] == ['안전 정지 (SAFE_STOP)']


def test_record_disconnected_is_blank(store, tmp_path):
    rec = Recorder(str(tmp_path))
    store.on_joints(ARM, HOME)
    time.sleep(0.35)
    rec.start(store.snapshot())
    rec.write(store.snapshot())
    rec.stop()
    r, = _read(os.path.join(rec.path, 'data.csv'))
    assert r['connected'] == '0' and r['j1_deg'] == r['tcp_x_mm'] == ''


def test_record_never_overwrites(store, tmp_path):
    paths = set()
    for _ in range(3):
        rec = Recorder(str(tmp_path))
        rec.start(store.snapshot())
        rec.stop()
        paths.add(rec.path)
    assert len(paths) == 3


def test_record_fails_cleanly(store, tmp_path):
    (tmp_path / 'file').write_text('')
    rec = Recorder(str(tmp_path / 'file'))
    with pytest.raises(OSError):
        rec.start(store.snapshot())
    assert not rec.on


def test_record_joint_torque(store, tmp_path):
    rec = Recorder(str(tmp_path))
    store.on_joints(ARM, HOME)
    store.snapshot()
    store.on_ext_torque([1, -2, 3, 0, 0, 6.5])
    rec.start(store.snapshot())
    rec.write(store.snapshot())
    time.sleep(0.35)
    store.on_joints(ARM, HOME)
    rec.write(store.snapshot())
    rec.stop()
    a, b = _read(os.path.join(rec.path, 'data.csv'))
    assert [float(a[f'ext_j{i}_nm']) for i in range(1, 7)] == [1, -2, 3, 0, 0, 6.5]
    assert b['ext_j1_nm'] == '' and float(b['ext_torque_age_s']) > 0.3


def test_joint_torque_cleared_on_disconnect(store):
    store.on_joints(ARM, HOME)
    store.snapshot()
    store.on_ext_torque([1] * 6)
    time.sleep(0.35)
    s = store.snapshot()
    assert s.ext_torque is None and not s.ext_torque_fresh


def test_web_data_is_valid_json(store):
    """연결 전, 연결 후, 멈춤 상태 모두 브라우저가 읽을 수 있는 JSON인지"""
    import json
    from m0609_monitor.web_server import snapshot_dict
    links = ['link_6']
    d = snapshot_dict(store.snapshot(), links, time.time())
    json.dumps(d, allow_nan=False)
    assert d['grade'] == 'lost' and d['tcp'] is None
    store.on_joints(ARM, HOME)
    store.on_force([3, 4, 0, 0, 0, 0])
    store.on_state(5)
    d = snapshot_dict(store.snapshot(), links, time.time())
    json.dumps(d, allow_nan=False)
    assert d['grade'] == 'stop' and d['force_mag'] == 5
    # 행렬은 열 우선: 위치가 12~14번
    assert np.allclose(np.array(d['tcp'][12:15]) * 1000, [368, 6.25, 425], atol=2)


def test_recorder_memo(tmp_path, store):
    import csv
    from m0609_monitor.core.recorder import clean_memo, slug
    assert clean_memo(' ros2 run\nrokey  simple_move\x00 ') == 'ros2 run rokey simple_move'
    assert slug('ros2 run rokey simple_move') == 'ros2_run_rokey_simple_move'
    assert slug('../../etc') == 'etc'
    assert slug('심플무브 /테스트') == '심플무브_테스트'
    assert slug('   ') == ''
    snap = store.snapshot()
    r = Recorder(str(tmp_path))
    r.start(snap, 'ros2 run rokey simple_move')
    assert os.path.basename(r.path).endswith('_ros2_run_rokey_simple_move')
    assert r.add_memo('두 번째 시도') is True
    assert r.add_memo('   ') is False
    r.stop()
    assert r.add_memo('정지 후') is False
    memo = open(os.path.join(r.path, 'memo.txt'), encoding='utf-8').read()
    assert '시작: ros2 run rokey simple_move' in memo and '메모: 두 번째 시도' in memo
    ev = list(csv.DictReader(open(os.path.join(r.path, 'events.csv'), encoding='utf-8-sig')))
    assert [e['level'] for e in ev] == ['memo', 'node', 'memo']
    r2 = Recorder(str(tmp_path / 'b'))
    r2.start(snap)
    assert len(os.path.basename(r2.path)) == len('20261211_200209')
    r2.stop()
    assert '(메모 없음)' in open(os.path.join(r2.path, 'memo.txt'), encoding='utf-8').read()


def test_node_watcher():
    from m0609_monitor.core import nodes
    w = nodes.NodeWatcher('/dsr01/m0609_monitor', local=False)
    t = w.t0
    base = ['/dsr01/controller_manager', '/dsr01/m0609_monitor', '/_ros2cli_daemon_0_ab', '/launch_ros_123']
    assert w.update(base, t + 1) == (['/dsr01/controller_manager'], [])        # 기다리는 중
    assert w.update(base + ['/dsr01/rokey_move'], t + 3)[1] == []
    cur, texts = w.update(base + ['/dsr01/rokey_move'], t + 7)
    assert texts == ['실행 중: /dsr01/controller_manager, /dsr01/rokey_move']
    assert w.update(base + ['/dsr01/rokey_move', '/pick'], t + 9)[1] == ['켜짐: /pick']
    assert w.update(base + ['/pick'], t + 11)[1] == []                         # 한 번 안 보인 것은 무시
    assert w.update(base + ['/dsr01/rokey_move', '/pick'], t + 13)[1] == []
    w.update(base, t + 15)
    cur, texts = w.update(base, t + 17)
    assert texts == ['꺼짐: /dsr01/rokey_move, /pick'] and cur == ['/dsr01/controller_manager']
    assert nodes.is_system('/dsr01/spawner_x', config.DEFAULTS['system_nodes'])
    assert not nodes.is_system('/dsr01/rokey_move', config.DEFAULTS['system_nodes'])


def test_node_labels():
    from m0609_monitor.core.nodes import dedupe, label
    assert label(['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'run', 'rokey', 'simple_move']) == 'ros2 run rokey simple_move'
    assert label(['/usr/bin/python3', '/home/u/ws/install/rokey/lib/rokey/simple_move']) == 'rokey/simple_move'
    assert label(['python3', '-u', 'pick32.py', '--fast']) == 'pick32.py'
    assert label(['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'topic', 'list']) is None
    assert label(['/usr/bin/python3', '/opt/ros/jazzy/bin/_ros2_daemon']) is None
    assert label(['bash']) is None
    assert dedupe(['ros2 run rokey simple_move', 'rokey/simple_move', 'pick32.py']) == ['ros2 run rokey simple_move', 'pick32.py']


def test_recorder_nodes(tmp_path, store):
    import csv
    store.on_nodes(['/dsr01/controller_manager'], ['실행 중: /dsr01/controller_manager'])
    r = Recorder(str(tmp_path))
    r.start(store.snapshot(), 'test')
    store.on_nodes(['/dsr01/controller_manager', '/pick'], ['켜짐: /pick'])
    r.write(store.snapshot())
    r.write(store.snapshot())
    r.stop()
    ev = list(csv.DictReader(open(os.path.join(r.path, 'events.csv'), encoding='utf-8-sig')))
    assert [(e['level'], e['text']) for e in ev] == [
        ('memo', '시작: test'), ('node', '기록 시작 시 실행 중: /dsr01/controller_manager'), ('node', '켜짐: /pick')]
