import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from m0609_monitor.core import config
from m0609_monitor.core.cell_state import derive_cell_state
from m0609_monitor.core.command_client import CommandClient
from m0609_monitor.core.control_gate import ControlGate
from m0609_monitor.core.demo_source import DemoSource
from m0609_monitor.core.robot import Robot
from m0609_monitor.core.state import Store
from m0609_monitor.core.station_config import default_station, load_station
from m0609_monitor.web_server import Handler, Hub


@pytest.fixture(scope='module')
def robot():
    return Robot()


def test_demo_source_estop_pauses_and_resumes(robot):
    store = Store(robot, config.DEFAULTS, demo=True)
    src = DemoSource(store, config.DEFAULTS)
    cmd = CommandClient(src, config.DEFAULTS)
    src.start()
    try:
        time.sleep(0.08)
        ok, _ = cmd.estop()
        assert ok is True
        assert src.estopped is True
        time.sleep(0.06)
        s1 = store.snapshot()
        assert s1.state == 6
        q1 = dict(s1.q)
        time.sleep(0.08)
        assert store.snapshot().q == q1  # 정지 상태 유지

        ok, _ = cmd.reset_demo_estop()
        assert ok is True
        assert src.estopped is False
        time.sleep(0.06)
        assert store.snapshot().state != 6
    finally:
        src.stop()


def test_control_gate_priority_seq_and_idle_timeout():
    # 비활성 시 모두 거부
    off = ControlGate(enabled=False)
    code, ok, tok, _, seq = off.acquire(pin='1234', operator='a', is_local=True)
    assert code == 403 and not ok and tok is None and seq == 0

    # 우선순위: 3순위 작업자끼리는 force=True여도 강제 인수 불가, 2순위 관리자만 비상 회수 가능
    gate = ControlGate(enabled=True, pin='2468', admin_pin='9999', allow_local_auto=False)
    assert '2468' in gate.hints()['operator_hint']
    assert '9999' in gate.hints()['admin_hint']

    code, ok, tok, _, _ = gate.acquire(pin='0000', operator='alice', role='operator')
    assert code == 403 and not ok

    code, ok, tok_a, _, seq1 = gate.acquire(pin='2468', operator='alice', role='operator')
    assert code == 200 and ok and tok_a and seq1 == 1
    assert gate.verify(tok_a)[0] is True

    # 다른 작업자 bob은 force=True로 요청해도 409 차단!
    code, ok, tok_b, _, seq_same = gate.acquire(pin='2468', operator='bob', role='operator', force=True)
    assert code == 409 and not ok and tok_b is None and seq_same == 1

    # 관리자는 force=False면 409 안내, force=True면 비상 회수 성공 + seq 증가 + alice 토큰 무효화
    code, ok, _, _, _ = gate.acquire(pin='9999', operator='chief', role='admin', force=False)
    assert code == 409 and not ok
    code, ok, tok_adm, _, seq2 = gate.acquire(pin='9999', operator='chief', role='admin', force=True)
    assert code == 200 and ok and tok_adm and seq2 == 2
    assert gate.verify(tok_a)[0] is False
    assert gate.verify(tok_adm)[0] is True

    # 반납 시 seq 증가
    ok, _, seq3 = gate.release(tok_adm)
    assert ok is True and seq3 == 3 and gate.owner is None

    # Heartbeat(touch) 연장 확인 + 중단 후 Idle timeout 자동 반납 확인
    fast_gate = ControlGate(enabled=True, pin='1111', allow_local_auto=False, idle_timeout_sec=0.06)
    _, ok, tok_t, _, _ = fast_gate.acquire(pin='1111', operator='temp')
    assert ok is True
    time.sleep(0.04)
    assert fast_gate.touch(tok_t) is True   # Heartbeat로 연장됨
    time.sleep(0.04)
    assert fast_gate.owner == 'temp'        # 총 0.08초 지났지만 연장으로 유지!
    time.sleep(0.08)                        # Heartbeat 중단 후 0.06초 경과 → 자동 반납
    assert fast_gate.owner is None
    assert fast_gate.touch(tok_t) is False
    assert fast_gate.verify(tok_t)[0] is False


def _http(url, method='GET', body=None, headers=None):
    hdrs = dict(headers or {})
    data = None
    if body is not None:
        data = json.dumps(body).encode('utf-8')
        hdrs.setdefault('Content-Type', 'application/json')
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=3) as resp:
            return resp.status, resp.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_estop_without_token_allowed_and_audit_local_ip(tmp_path, robot):
    """v3 S1 (ISO 13850): /api/estop은 제어권 토큰 없이도 항상 허용되고,
    감사 로그에 호출자 실체(local:<ip>)를 기록한다 (스푸핑 방지).
    수동 제어 /api/manual/*는 여전히 lease 필요(403) — E-STOP과 lease 분리."""
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    src = DemoSource(store, cfg)
    cmd = CommandClient(src, cfg)
    gate = ControlGate(enabled=True, pin='4321', admin_pin='94321', allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    port = server.server_address[1]
    base = f'http://127.0.0.1:{port}'
    src.start()
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        time.sleep(0.05)
        hub.tick(send=True)
        # E-STOP: X-Monitor만 (토큰 없음) → 200 (lease 무관), 감사 owner=local:<ip>
        st, raw = _http(f'{base}/api/estop', method='POST', headers={'X-Monitor': '1'})
        assert st == 200, raw
        audits = hub.cmd.gateway.audit_log(limit=10)
        estop_entry = next(a for a in audits if a.get('action') == 'estop')
        assert estop_entry['owner'].startswith('local:')
        # 수동 제어: X-Monitor만 (토큰 없음) → 403 (여전히 lease 필요)
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0}, headers={'X-Monitor': '1'})
        assert st == 403
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
        src.stop()


def test_estop_readonly_mode_returns_403(tmp_path, robot):
    """v3 S1 읽기 전용 가드: --enable-control 비활성(!gate.enabled, cmd=None)이면 /api/estop도 403."""
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    gate = ControlGate(enabled=False)  # 읽기 전용 모드
    hub = Hub(cfg, robot, store, cmd=None, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    port = server.server_address[1]
    base = f'http://127.0.0.1:{port}'
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        st, raw = _http(f'{base}/api/estop', method='POST', headers={'X-Monitor': '1'})
        assert st == 403
        assert '비활성' in json.loads(raw)['error']
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_hub_projects_cell_state(tmp_path, robot):
    """v3 §3: Hub.tick(send=True)가 d['cell_state']를 탑재 — 단일 해석기 projection 배선 검증.
    cell_state가 (snap_d, operation, process, control) 4개 입력에서 정확히 재계산되는지 확인."""
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    src = DemoSource(store, cfg)
    cmd = CommandClient(src, cfg)
    gate = ControlGate(enabled=True, pin='4321', admin_pin='94321', allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    src.start()
    try:
        time.sleep(0.05)
        hub.tick(send=True)
        d = json.loads(hub.data)
        assert 'cell_state' in d
        cs = d['cell_state']
        assert set(cs.keys()) == {'status', 'recovery', 'gates', 'fsm'}
        # projection이 동일한 4개 입력에서 재계산과 일치 (배선 정확성)
        assert cs == derive_cell_state(d, d['operation'], d['process'], d['control'])
        # status.key는 유효한 14단계 분류 키
        assert cs['status']['key'] in {
            'disconnected', 'hw_estop', 'limit_stop', 'servo_off', 'safe_stop', 'clearing',
            'alarm_unresponsive', 'dsr_recovery_latched', 'sw_estop', 'driver_waiting',
            'dsr_not_ready', 'dsr_recovery', 'manual_recovery', 'held', 'execute',
            'direct_teach', 'idle_not_home', 'idle_ready'}
    finally:
        hub.close()
        src.stop()


def test_web_hmi_api_auth_station_manual_and_estop(tmp_path, robot):
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    src = DemoSource(store, cfg)
    cmd = CommandClient(src, cfg)
    gate = ControlGate(enabled=True, pin='4321', admin_pin='94321', allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    port = server.server_address[1]
    base = f'http://127.0.0.1:{port}'

    src.start()
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        time.sleep(0.05)
        hub.tick(send=True)

        # 정적 모듈 파일 제공 확인
        for p in ('/panels/control.js', '/panels/manual.js', '/panels/status_model.js', '/panels/confirm.js',
                  '/panels/process.js', '/panels/manual/safety.js', '/panels/manual/jog.js', '/panels/manual/points.js'):
            st, _ = _http(f'{base}{p}')
            assert st == 200

        # /api/me 힌트 포함 확인
        st, raw = _http(f'{base}/api/me')
        assert st == 200
        me = json.loads(raw)
        assert '4321' in me['hints']['operator_hint']

        # 잠금 전: 수동 조그·티칭 저장(admin 전용) 모두 403 거부
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0}, headers={'X-Monitor': '1'})
        assert st == 403
        st, _ = _http(f'{base}/api/station', method='POST', body={'filename': 'custom_board.yaml', 'data': default_station()}, headers={'X-Monitor': '1'})
        assert st == 403

        # 관리자 PIN 획득 → 경로 이탈 차단(400) + 파일 지정 저장(200) + 복귀 후 반납
        st, raw = _http(
            f'{base}/api/control/acquire', method='POST',
            body={'pin': '94321', 'operator': 'chief', 'role': 'admin'}, headers={'X-Monitor': '1'},
        )
        assert st == 200
        adm_h = {'X-Monitor': '1', 'X-Control-Token': json.loads(raw)['token']}
        st, _ = _http(f'{base}/api/station', method='POST', body={'filename': '../evil.yaml', 'data': default_station()}, headers=adm_h)
        assert st == 400
        st, raw = _http(f'{base}/api/station', method='POST', body={'filename': 'custom_board.yaml', 'data': default_station()}, headers=adm_h)
        assert st == 200 and json.loads(raw)['filename'] == 'custom_board.yaml'
        assert (tmp_path / 'custom_board.yaml').exists()
        st, _ = _http(f'{base}/api/station/reload', method='POST', body={'filename': 'station.yaml'}, headers=adm_h)
        assert st == 200
        st, _ = _http(f'{base}/api/control/release', method='POST', headers=adm_h)
        assert st == 200

        # 작업자 PIN → 200 + 토큰 획득 + Heartbeat 200 (station 저장은 operator 403 거부!)
        st, raw = _http(
            f'{base}/api/control/acquire', method='POST',
            body={'pin': '4321', 'operator': 'jsb', 'role': 'operator'}, headers={'X-Monitor': '1'},
        )
        assert st == 200
        acq = json.loads(raw)
        assert acq['seq'] >= 1
        auth_h = {'X-Monitor': '1', 'X-Control-Token': acq['token']}
        st, _ = _http(f'{base}/api/control/heartbeat', method='POST', headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/control/heartbeat', method='POST', headers={'X-Monitor': '1'})
        assert st == 403

        payload = default_station()
        payload['board']['points']['p00'] = [293.56, -247.24, 40.03, 154.43, 179.28, -174.72]
        st, _ = _http(f'{base}/api/station', method='POST', body={'data': payload}, headers=auth_h)
        assert st == 403  # operator는 station.yaml 저장 불가 (admin 전용)

        # 수동 제어 API 전체 확인 (MockBackend 연동, Base + TCP 좌표계)
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0, 'vel': 30.0, 'coord_ref': 'base'}, headers=auth_h)
        assert st == 200
        st, raw = _http(f'{base}/api/manual/step_jog', method='POST', body={'dz': 10.0, 'vel': 25.0, 'coord_ref': 'tool'}, headers=auth_h)
        assert st == 200 and json.loads(raw)['data']['coord_ref'] == 'tool'
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0, 'coord_ref': 'invalid'}, headers=auth_h)
        assert st == 400
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 120.0}, headers=auth_h)
        assert st == 400  # 한계 초과 거부
        st, _ = _http(f'{base}/api/manual/retract_z', method='POST', body={'dz': 50.0}, headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/manual/gripper', method='POST', body={'action': 'close'}, headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/manual/move_home', method='POST', body={'safe_z': 120.0}, headers=auth_h)
        assert st == 200

        # E-STOP → 데모 정지 + 서버 래치 잠금 → 후속 조그 423 거부 → 안전정지 해제 시 래치 함께 복구
        st, _ = _http(f'{base}/api/estop', method='POST', headers=auth_h)
        assert st == 200 and src.estopped is True
        hub.tick(send=True)
        assert json.loads(hub.data)['operation']['estop_latched'] is True
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0}, headers=auth_h)
        assert st == 423  # E-STOP 래치 중 거부!
        st, _ = _http(f'{base}/api/manual/reset_safety', method='POST', body={}, headers=auth_h)
        assert st == 200 and src.estopped is False
        hub.tick(send=True)
        assert json.loads(hub.data)['operation']['estop_latched'] is False

        # 운전 속도: 범위 검사 + 스트림에 적용 값 표시
        st, _ = _http(f'{base}/api/manual/speed', method='POST', body={'percent': 150}, headers=auth_h)
        assert st == 400
        st, _ = _http(f'{base}/api/manual/speed', method='POST', body={'percent': 40}, headers=auth_h)
        assert st == 200
        hub.tick(send=True)
        assert json.loads(hub.data)['operation']['speed_pct'] == 40

        # 모드 전환: 데모 로봇이 움직이는 동안은 거부, E-STOP 후 래치 중엔 423 거부, 명시적 해제 후 직접교시 전환 허용
        src.reset_estop()
        time.sleep(0.15)
        hub.tick(send=True)
        assert hub.last.moving is True
        st, _ = _http(f'{base}/api/manual/robot_mode', method='POST', body={'mode': 'manual'}, headers=auth_h)
        assert st == 400
        _http(f'{base}/api/estop', method='POST', headers=auth_h)
        time.sleep(0.6)
        hub.tick(send=True)
        assert hub.last.moving is False
        st, _ = _http(f'{base}/api/manual/robot_mode', method='POST', body={'mode': 'manual'}, headers=auth_h)
        assert st == 423  # 래치 해제 전에는 모드 전환도 차단
        st, _ = _http(f'{base}/api/estop/clear', method='POST', headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/manual/robot_mode', method='POST', body={'mode': 'manual'}, headers=auth_h)
        assert st == 200
        hub.tick(send=True)
        assert json.loads(hub.data)['info']['mode'] == 0
        st, _ = _http(f'{base}/api/manual/robot_mode', method='POST', body={'mode': 'auto'}, headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/manual/robot_mode', method='POST', body={'mode': 'x'}, headers=auth_h)
        assert st == 400

        # 2단계 서보 차단(SS1) → STATE_SAFE_OFF(3) + 래치 잠금 → 조그 423 → 안전정지·서보 리셋으로 복구
        st, _ = _http(f'{base}/api/manual/servo_off', method='POST', headers=auth_h)
        assert st == 200
        time.sleep(0.05)
        hub.tick(send=True)
        snap_data = json.loads(hub.data)
        assert snap_data['state'] == 3
        assert snap_data['operation']['estop_latched'] is True
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0}, headers=auth_h)
        assert st == 423
        st, _ = _http(f'{base}/api/manual/reset_safety', method='POST', body={}, headers=auth_h)
        assert st == 200
        st, _ = _http(f'{base}/api/manual/step_jog', method='POST', body={'dx': 5.0}, headers=auth_h)
        assert st == 200

        # 감사 로그 조회(admin 전용: 미인증·operator는 403, admin은 200) 및 통신 상태(comm) 확인
        st, _ = _http(f'{base}/api/audit')
        assert st == 403
        st, _ = _http(f'{base}/api/audit', headers=auth_h)
        assert st == 403
        st, raw_adm = _http(
            f'{base}/api/control/acquire', method='POST',
            body={'pin': '94321', 'operator': 'chief', 'role': 'admin', 'force': True}, headers={'X-Monitor': '1'},
        )
        assert st == 200
        adm_h2 = {'X-Monitor': '1', 'X-Control-Token': json.loads(raw_adm)['token']}
        st, _ = _http(f'{base}/api/station', method='POST', body={'data': payload}, headers=adm_h2)
        assert st == 200
        assert load_station(str(st_path))['board']['points']['p00'] == [293.56, -247.24, 40.03, 154.43, 179.28, -174.72]
        st, raw = _http(f'{base}/api/audit', headers=adm_h2)
        assert st == 200
        assert len(json.loads(raw)['entries']) >= 5
        store.on_poll_metric(True, 10.0)
        store.on_poll_metric(True, 20.0)
        store.on_poll_metric(False, None)
        hub.tick(send=True)
        comm = json.loads(hub.data)['comm']
        assert comm['rtt_ms'] == 20.0
        assert comm['rtt_avg_ms'] > 0.0
        assert comm['loss_pct'] > 0.0
        assert len(comm['rtt_history']) >= 2
        assert 'joint_states' in comm['streams']
        assert 'robot_state' in comm['streams']
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
        src.stop()


def test_store_comm_metrics_exact(robot):
    store = Store(robot, config.DEFAULTS, demo=False)
    store.on_poll_metric(True, 10.0)
    store.on_poll_metric(True, 20.0)
    store.on_poll_metric(False, None)
    store.on_poll_metric(False, None)
    s = store.snapshot()
    assert s.comm['rtt_ms'] == 20.0
    assert s.comm['rtt_avg_ms'] == 15.0
    assert s.comm['loss_pct'] == 50.0
    assert s.comm['poll_count'] == 4
    assert s.comm['rtt_history'] == [10.0, 20.0]


def test_http_gateway_client_auto_session_and_estop_abort(tmp_path, robot):
    from robot_gateway import GatewayClient, GatewayLockedError

    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    src = DemoSource(store, cfg)
    cmd = CommandClient(src, cfg)
    gate = ControlGate(enabled=True, pin='5678', admin_pin='95678', allow_local_auto=False)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    base = f'http://127.0.0.1:{server.server_address[1]}'

    src.start()
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        time.sleep(0.05)
        hub.tick(send=True)
        cli = GatewayClient(base, pin='5678', operator='team_a')

        # 제어권 없이도 상태·station 조회 가능
        st = cli.get_state()
        assert st['connected'] is True and 'posx' in st and 'operation' in st
        station = cli.get_station()
        assert station['data']['version'] == 2

        # AUTO 세션: MoveIt 궤적 + move_line + 힘제어 + 그리퍼 실행, HMI 수동 조그는 AUTO 중 423 차단
        with cli.auto_session('pick_test'):
            assert cli.move_line([310, -20, 150, 0, 180, 0], vel=50, coord_ref='base').ok is True
            assert cli.move_joint([0, 0, 90, 0, 90, 0]).ok is True
            assert cli.move_joint_path([[0, 0, 90, 0, 90, 0], [10, 0, 85, 0, 90, 5]]).ok is True
            assert cli.force_control(enable=True, f_target=[0, 0, -10, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
            assert cli.gripper('close').ok is True
            assert cli.force_control(enable=False).ok is True

            # E-STOP 발동 → 다음 명령에서 즉시 GatewayLockedError(423) 발생!
            assert cli.estop().ok is True
            with pytest.raises(GatewayLockedError) as exc_info:
                cli.move_line([320, 0, 150, 0, 180, 0])
            assert exc_info.value.status_code == 423

        # 세션 종료 시 제어권·AUTO Lease 자동 정리 확인
        assert cli.token is None
        assert cmd.gateway.op_mode == 'manual'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
        src.stop()


def test_record_xpin_remote_worker(tmp_path):
    """v3 S5: /api/record/*는 기존 로컬/토큰 외에 X-Pin 헤더(작업자/관리자 PIN)를 허용 —
    AUTO 중 원격 작업자도 기록 정지·메모 가능. 게이트 비활성 시 PIN은 항상 거부."""
    from m0609_monitor.web.routes_station import handle_station_and_session_post

    gate = ControlGate(enabled=True, pin='4321', admin_pin='94321', allow_local_auto=False)

    class _FakeHub:
        def __init__(self, g):
            self.gate = g
            self.calls = []

        def record(self, on, memo=''):
            self.calls.append(('record', on, memo))

        def memo(self, memo):
            self.calls.append(('memo', memo))

    class _FakeHandler:
        def __init__(self, hub, headers=None):
            self.hub = hub
            self.headers = headers or {}
            self.replies = []

        def _reply_json(self, code, payload):
            self.replies.append((code, payload))

        def _memo(self):
            return 'test-memo'

    hub = _FakeHub(gate)

    def _post(path, headers=None, token=None, is_local=False):
        h = _FakeHandler(hub, headers)
        assert handle_station_and_session_post(h, path, token, is_local) is True
        return h.replies[-1][0] if h.replies else None

    # 원격 + 토큰 없음 + PIN 없음 → 403 (기존 계약 유지)
    assert _post('/api/record/start') == 403
    # 원격 + 잘못된 PIN → 403
    assert _post('/api/record/stop', headers={'X-Pin': '0000'}) == 403
    # 원격 + 유효한 작업자 PIN → 200 + record 호출
    assert _post('/api/record/stop', headers={'X-Pin': '4321'}) == 200
    assert ('record', False, 'test-memo') in hub.calls
    # 원격 + 유효한 관리자 PIN → 200 (메모 추가)
    hub.calls.clear()
    assert _post('/api/record/memo', headers={'X-Pin': '94321'}) == 200
    assert ('memo', 'test-memo') in hub.calls
    # 로컬(토큰/PIN 없음) → 200 (기존 동작 유지)
    hub.calls.clear()
    assert _post('/api/record/start', is_local=True) == 200
    assert ('record', True, 'test-memo') in hub.calls
    # 원격 + 토큰 보유자 → 200 (기존 동작 유지)
    hub.calls.clear()
    _code, ok, tok, _msg, _seq = gate.acquire(pin='4321', operator='jsb', role='operator', is_local=False)
    assert ok and tok
    assert _post('/api/record/start', token=tok) == 200
    # 게이트 비활성 + X-Pin → 403 (PIN은 게이트 꺼짐에서 절대 허용되지 않음)
    hub_off = _FakeHub(ControlGate(enabled=False))
    h_off = _FakeHandler(hub_off, {'X-Pin': '4321'})
    handle_station_and_session_post(h_off, '/api/record/start', None, False)
    assert h_off.replies[-1][0] == 403
