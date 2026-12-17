"""Phase 3 통합 테스트: 3역할 RBAC · /api/transition 신뢰 경계 · 250ms JogWatchdog · HTTP/1.1 · GatewayClient v2."""
import http.client
import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from robot_gateway import DsrState, GatewayClient, GatewayError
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


def _req(url, method='GET', body=None, headers=None):
    hdrs = dict(headers or {})
    data = None
    if body is not None:
        data = json.dumps(body).encode('utf-8')
        hdrs.setdefault('Content-Type', 'application/json')
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, resp.read(), dict(resp.headers)
    except urllib.error.HTTPError as e:
        return e.code, e.read(), dict(e.headers)


def _start_v2_server(tmp_path, robot, *, dev_pin=None):
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=False)
    store.on_joints(ARM, HOME_RAD)
    store.on_state(1)
    store.on_force([3.0, 4.0, 0.0, 0.0, 0.0, 0.0])
    store.on_ext_torque([1.0, 2.0, 0.0, 0.0, 0.0, 0.0])
    store.on_poll_metric(True, 12.0)

    class DummySrc:
        def __init__(self, st):
            self.store = st
            self.node = None

    backend = FaultInjectableMockBackend()
    cmd = CommandClient(DummySrc(store), cfg, backend=backend)
    gate = ControlGate(enabled=True, pin='1234', admin_pin='9999', dev_pin=dev_pin, allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.daemon_threads = True
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    hub.tick(send=True)
    return server, hub, backend, f'http://127.0.0.1:{port}', port


def test_rbac_read_filtering_on_state_and_stream_and_http11(tmp_path, robot):
    server, hub, _backend, base, port = _start_v2_server(tmp_path, robot)
    try:
        # 1) HTTP/1.1 프로토콜 및 Content-Length 확인
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/api/state')
        resp = conn.getresponse()
        raw_v = resp.read()
        assert resp.version == 11
        assert resp.getheader('Content-Length') is not None
        conn.close()

        # 2) viewer(미인증): 내부 HMI 텔레메트리(force/ext_torque/comm/reach/events/rec) 기본 개방,
        #    관리자 전용 민감 필드(audit/programs/node_events)만 비노출
        #    (rec는 공개 텔레메트리 — 아래 단언 is not None 및 operator 테스트 "rec 유지"와 일치)
        d_viewer = json.loads(raw_v)
        assert d_viewer['connected'] is True
        assert d_viewer['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
        assert d_viewer['force_mag'] == pytest.approx(5.0)
        assert d_viewer['comm']['rtt_ms'] == 12.0
        assert not d_viewer.get('audit')
        conn_v = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn_v.request('GET', '/api/stream')
        resp_v = conn_v.getresponse()
        sse_viewer = json.loads(resp_v.fp.readline().decode('utf-8')[6:])
        conn_v.close()
        assert sse_viewer['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
        assert sse_viewer['comm']['rtt_ms'] == 12.0
        assert sse_viewer['audit'] == []
        assert sse_viewer['programs'] == []
        assert sse_viewer['node_events'] == []
        assert sse_viewer['rec'] is not None

        # 3) operator 토큰: 전체 텔레메트리 + rec 유지, 관리자 전용 audit/programs 비노출
        st, raw, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st == 200
        tok_op = json.loads(raw)['token']
        st, raw_op, _ = _req(f'{base}/api/state', headers={'X-Control-Token': tok_op})
        d_op = json.loads(raw_op)
        assert d_op['force_mag'] == pytest.approx(5.0)
        assert d_op['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
        assert d_op['comm']['rtt_ms'] == 12.0
        assert not d_op.get('audit')

        # 4) SSE /api/stream?token=... 도 동일한 RBAC 필터링 적용
        conn2 = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn2.request('GET', f'/api/stream?token={tok_op}')
        resp2 = conn2.getresponse()
        line = resp2.fp.readline().decode('utf-8')
        assert line.startswith('data: ')
        sse_op = json.loads(line[6:])
        assert sse_op['force_mag'] == pytest.approx(5.0)
        assert sse_op['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
        assert sse_op['rec'] is not None
        assert sse_op['audit'] == []
        assert sse_op['programs'] == []
        conn2.close()

        # 5) admin 토큰: 전체 텔레메트리 + 감사 로그(audit) · ROS 노드 상세 노출
        st, raw, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '9999', 'client_id': 'adm', 'auth_role': 'admin', 'lease_role': 'HMI_MANUAL', 'preempt': True},
            headers={'X-Monitor': '1'},
        )
        assert st == 200
        tok_adm = json.loads(raw)['token']
        st, raw_adm, _ = _req(f'{base}/api/state', headers={'X-Control-Token': tok_adm})
        d_adm = json.loads(raw_adm)
        assert d_adm['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
        assert d_adm['comm']['rtt_ms'] == 12.0
        st_aud, _raw_aud, _ = _req(f'{base}/api/audit', headers={'X-Control-Token': tok_adm})
        assert st_aud == 200
        st_aud_op, _, _ = _req(f'{base}/api/audit', headers={'X-Control-Token': tok_op})
        assert st_aud_op == 403
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_transition_ignores_client_safety_flags_and_enforces_server_guards(tmp_path, robot):
    server, hub, backend, base, _ = _start_v2_server(tmp_path, robot)
    try:
        # 공정 중단 상태 강제 설정 (db_synced=False, scene_synced=False, 홈에서 이탈)
        backend.joints = [30.0, 0.0, 90.0, 0.0, 90.0, 0.0]
        hub.cmd.gateway.packml.update_sync_status(db_synced=False, scene_synced=False, interrupted_block={'id': 7})
        backend.inject_dsr_state(DsrState.SAFE_STOP)

        # operator 토큰 획득 후 CLEAR_FAULT → MANUAL_RECOVERY
        st, raw, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st == 200
        tok = json.loads(raw)['token']
        hdr = {'X-Monitor': '1', 'X-Control-Token': tok}
        st, _, _ = _req(f'{base}/api/transition', method='POST', body={'command': 'CLEAR_FAULT'}, headers=hdr)
        assert st == 200
        assert hub.cmd.gateway.packml_state == 'MANUAL_RECOVERY'
        # v3 S3: CLEAR_FAULT는 호출자 HMI_MANUAL lease를 보존 (system 토큰으로 덮어쓰지 않음)
        cur_lease = hub.cmd.gateway.leases.current
        assert cur_lease is not None and cur_lease.role == 'HMI_MANUAL'
        assert cur_lease.owner_id == 'op1' and cur_lease.token == tok

        # 클라이언트가 가짜 safe_home_ok/db_synced/scene_synced=True를 보내도 절대 우회 불가 (409)!
        # (CLEAR_FAULT가 op1의 HMI_MANUAL lease를 보존했으므로 관리자가 preempt로 재획득)
        st, raw2, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '9999', 'client_id': 'adm', 'auth_role': 'admin', 'lease_role': 'HMI_MANUAL', 'preempt': True},
            headers={'X-Monitor': '1'},
        )
        assert st == 200
        hdr_adm = {'X-Monitor': '1', 'X-Control-Token': json.loads(raw2)['token']}
        st, raw_ex, _ = _req(
            f'{base}/api/transition', method='POST',
            body={'command': 'EXIT_RECOVERY', 'safe_home_ok': True, 'db_synced': True, 'scene_synced': True},
            headers=hdr_adm,
        )
        assert st == 409
        assert hub.cmd.gateway.packml_state == 'MANUAL_RECOVERY'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_jog_hold_dedup_seq_defense_and_250ms_watchdog(tmp_path, robot):
    server, hub, backend, base, _ = _start_v2_server(tmp_path, robot)
    try:
        st, raw, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st == 200
        hdr = {'X-Monitor': '1', 'X-Control-Token': json.loads(raw)['token']}

        # 1) seq=1 시작 + seq=2,3 동일 하트비트 → backend.jog()는 딱 1회만 호출!
        for sq in (1, 2, 3):
            st, r, _ = _req(
                f'{base}/api/manual/jog_hold', method='POST',
                body={'axis': 6, 'ref': 0, 'speed_pct': 20.0, 'deadman_pressed': True, 'seq': sq},
                headers=hdr,
            )
            assert st == 200
        assert len(backend.jog_calls) == 1

        # 2) seq=6 정지 후 지연 도착한 seq=5(deadman=True)는 반드시 폐기 → 재기동 차단!
        st, _, _ = _req(
            f'{base}/api/manual/jog_hold', method='POST',
            body={'axis': 6, 'ref': 0, 'speed_pct': 0.0, 'deadman_pressed': False, 'seq': 6},
            headers=hdr,
        )
        assert st == 200 and backend.jog_stop_count == 1
        st, raw_stale, _ = _req(
            f'{base}/api/manual/jog_hold', method='POST',
            body={'axis': 6, 'ref': 0, 'speed_pct': 20.0, 'deadman_pressed': True, 'seq': 5},
            headers=hdr,
        )
        assert st == 200 and json.loads(raw_stale)['data']['action'] == 'drop_stale'
        assert len(backend.jog_calls) == 1  # 재기동 안 됨!

        # 3) seq=7 재시작 후 250ms 무수신 → hub.tick() 워치독이 자동 jog_stop() 호출!
        st, _, _ = _req(
            f'{base}/api/manual/jog_hold', method='POST',
            body={'axis': 6, 'ref': 0, 'speed_pct': 20.0, 'deadman_pressed': True, 'seq': 7},
            headers=hdr,
        )
        assert st == 200 and len(backend.jog_calls) == 2
        time.sleep(0.28)
        hub.tick(send=False)
        assert backend.jog_stop_count == 2
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_gateway_client_v2_dev_session_heartbeat_and_admin_dev_mode(tmp_path, robot):
    server, hub, backend, base, _ = _start_v2_server(tmp_path, robot, dev_pin='7777')
    try:
        # 1) dev_pin으로 dev_session 획득 + 백그라운드 Heartbeat(ttl=0.3s → 0.45s 동안 유지!)
        cli = GatewayClient(base, pin='7777', operator='dev_a')
        with cli.dev_session('unit_pick', ttl_sec=0.3):
            # DEV 토큰은 GET /api/state에서 6축 force 조회 가능
            st_data = cli.get_state()
            assert st_data['force'] == [3.0, 4.0, 0.0, 0.0, 0.0, 0.0]
            time.sleep(0.45)
            hub.tick(send=False)
            assert hub.cmd.gateway.leases.current is not None  # Heartbeat로 만료 방지됨!
            assert cli.follow_joint_path([[0, 0, 90, 0, 90, 0], [5, 0, 90, 0, 90, 0]]).ok is True

        assert cli.token is None
        assert hub.cmd.gateway.leases.current is None

        # 2) operator가 /api/admin/dev_mode 호출 → 403 거부, admin 호출 → 200 차단 후 dev_session 403!
        st, raw_op, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        tok_op = json.loads(raw_op)['token']
        st, _, _ = _req(
            f'{base}/api/admin/dev_mode', method='POST', body={'enabled': False},
            headers={'X-Monitor': '1', 'X-Control-Token': tok_op},
        )
        assert st == 403

        st, raw_adm, _ = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '9999', 'client_id': 'adm', 'auth_role': 'admin', 'lease_role': 'HMI_MANUAL', 'preempt': True},
            headers={'X-Monitor': '1'},
        )
        tok_adm = json.loads(raw_adm)['token']
        st, _, _ = _req(
            f'{base}/api/admin/dev_mode', method='POST', body={'enabled': False},
            headers={'X-Monitor': '1', 'X-Control-Token': tok_adm},
        )
        assert st == 200
        _req(f'{base}/api/lease/release', method='POST', body={}, headers={'X-Monitor': '1', 'X-Control-Token': tok_adm})

        with pytest.raises(GatewayError) as exc:
            with cli.dev_session('blocked_test', ttl_sec=5.0):
                pass
        assert exc.value.status_code == 403
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
