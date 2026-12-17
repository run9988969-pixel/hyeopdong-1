"""Phase 4 통합 테스트: 독립 m0609_arbiter(:8608) 루프백 격리 · HMI 재시작 무중단 · /internal/sync_status · env_host_local.sh."""
import json
import os
import subprocess
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from robot_gateway import DsrState, RobotGateway
from robot_gateway.arbiter_server import ArbiterServer, ErrorLogWriter
from robot_gateway.backends.mock_backend import FaultInjectableMockBackend

from m0609_monitor.core import config
from m0609_monitor.core.command_client import CommandClient
from m0609_monitor.core.control_gate import ControlGate
from m0609_monitor.core.robot import ARM, Robot
from m0609_monitor.core.state import Store
from m0609_monitor.web_server import Handler, Hub

HOME_RAD = [0.0, 0.0, 1.5707963, 0.0, 1.5707963, 0.0]


@pytest.fixture(scope='module')
def robot():
    return Robot()


def _http(url, method='GET', body=None, headers=None):
    hdrs = dict(headers or {})
    data = None
    if body is not None:
        data = json.dumps(body).encode('utf-8')
        hdrs.setdefault('Content-Type', 'application/json')
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        raw = e.read().decode('utf-8', errors='replace')
        try:
            return e.code, json.loads(raw)
        except ValueError:
            return e.code, {'raw': raw}


def _start_hmi(tmp_path, robot, arbiter_url):
    cfg = {**config.DEFAULTS, 'station_config': str(tmp_path / 'station.yaml'), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=False)
    store.on_joints(ARM, HOME_RAD)
    store.on_state(1)

    class DummySrc:
        def __init__(self, st):
            self.store = st
            self.node = None

    cmd = CommandClient(DummySrc(store), cfg, arbiter_url=arbiter_url)
    gate = ControlGate(enabled=True, pin='1234', admin_pin='9999', allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    hub.tick(send=True)
    return server, hub, f'http://127.0.0.1:{server.server_address[1]}'


def test_arbiter_rejects_non_loopback_by_default():
    gw = RobotGateway(FaultInjectableMockBackend())
    with pytest.raises(ValueError):
        ArbiterServer(gw, host='0.0.0.0', port=0)


def test_hmi_restart_preserves_arbiter_estop_and_internal_sync_boundary(tmp_path, robot):
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    arb = ArbiterServer(gw, host='127.0.0.1', port=0).start()
    try:
        # 1) HMI #1 시작 → 토큰 획득 → E-STOP 발동 → HMI #1 종료(재시작 시뮬레이션)
        srv1, hub1, hmi1_url = _start_hmi(tmp_path, robot, arb.url)
        try:
            st, acq = _http(
                f'{hmi1_url}/api/lease/acquire', method='POST',
                body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
                headers={'X-Monitor': '1'},
            )
            assert st == 200 and acq['ok'] is True
            tok = acq['token']
            hdr = {'X-Monitor': '1', 'X-Control-Token': tok}

            # 외부 :8609에서는 /internal/sync_status 미노출 (404)
            st_int, _ = _http(
                f'{hmi1_url}/internal/sync_status', method='POST',
                body={'db_synced': True, 'scene_synced': True}, headers=hdr,
            )
            assert st_int == 404

            # E-STOP 발동
            st_e, _ = _http(f'{hmi1_url}/api/estop', method='POST', body={}, headers=hdr)
            assert st_e == 200
        finally:
            hub1.close()
            srv1.shutdown()
            srv1.server_close()

        # 2) HMI #2 재시작 → Arbiter(:8608)의 ABORTED 래치와 기존 토큰이 그대로 유지됨!
        srv2, hub2, hmi2_url = _start_hmi(tmp_path, robot, arb.url)
        try:
            st_s, state = _http(f'{hmi2_url}/api/state', headers={'X-Control-Token': tok})
            assert st_s == 200
            assert state['operation']['estop_latched'] is True
            assert state['packml_state'] == 'ABORTED'

            # 재시작된 HMI에서도 E-STOP 래치로 인해 조그 423 차단!
            st_j, _ = _http(
                f'{hmi2_url}/api/manual/step_jog', method='POST',
                body={'dx': 5.0}, headers={'X-Monitor': '1', 'X-Control-Token': tok},
            )
            assert st_j == 423

            # 루프백 Arbiter(:8608)에서만 /internal/sync_status 허용
            gw.packml.update_sync_status(db_synced=False, scene_synced=False, interrupted_block={'id': 3})
            st_sync, res_sync = _http(
                f'{arb.url}/internal/sync_status', method='POST',
                body={'db_synced': True, 'scene_synced': True, 'interrupted_block': None},
            )
            assert st_sync == 200 and res_sync['ok'] is True
            assert gw.packml.db_synced is True and gw.packml.scene_synced is True
            assert gw.packml.interrupted_block is None
        finally:
            hub2.close()
            srv2.shutdown()
            srv2.server_close()
    finally:
        arb.stop()


def test_env_host_local_script_isolates_dds():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
    script = os.path.join(repo_root, 'settings', 'net', 'env_host_local.sh')
    assert os.path.isfile(script)
    env = dict(os.environ)
    env['ROS_DISCOVERY_SERVER'] = '1.2.3.4:11811'
    env['ROS_SUPER_CLIENT'] = 'TRUE'
    proc = subprocess.run(
        [
            'bash', '-c',
            f'source "{script}" >/dev/null && '
            'test -z "$ROS_DISCOVERY_SERVER" && '
            'test -z "$ROS_SUPER_CLIENT" && '
            'test "$ROS_AUTOMATIC_DISCOVERY_RANGE" = "LOCALHOST"',
        ],
        env=env,
        check=False,
    )
    assert proc.returncode == 0


def test_error_log_writer_persists_jsonl_entries(tmp_path):
    log_path = tmp_path / 'sub' / 'dsr_errors.jsonl'
    writer = ErrorLogWriter(str(log_path), namespace='dsr01')
    # 아직 기록 전에는 파일/폴더 미생성
    assert not log_path.exists()

    ok1 = writer.write(
        level=3, group=4, code=1017,
        msg1='1', msg2='0x7307', msg3='',
        packml_state='ABORTED', dsr_state=None,
        q_deg=[26.456, 21.15, 71.46, 0.12, 87.4, -63.42],
    )
    ok2 = writer.write(
        level=2, group=2, code=3205,
        msg1='singularity',
        packml_state='IDLE', dsr_state=1,
    )
    assert ok1 is True and ok2 is True

    lines = log_path.read_text(encoding='utf-8').splitlines()
    assert len(lines) == 2
    e1 = json.loads(lines[0])
    assert e1['ns'] == 'dsr01' and e1['level'] == 3 and e1['group'] == 4 and e1['code'] == 1017
    assert e1['msg1'] == '1' and e1['msg2'] == '0x7307' and e1['packml_state'] == 'ABORTED'
    assert e1['dsr_state'] is None and 'ts' in e1 and 'unix_s' in e1
    assert e1['q_deg'] == [26.46, 21.15, 71.46, 0.12, 87.4, -63.42]
    e2 = json.loads(lines[1])
    assert e2['code'] == 3205 and e2['dsr_state'] == 1 and e2['q_deg'] is None
