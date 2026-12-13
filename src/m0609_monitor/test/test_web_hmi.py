import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from m0609_monitor.core import config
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


def test_control_gate_pin_and_single_operator():
    # 비활성 시 모두 거부
    off = ControlGate(enabled=False)
    code, ok, tok, _ = off.acquire(pin='1234', operator='a', is_local=True)
    assert code == 403 and not ok and tok is None

    # PIN 검증 + 단일 작업자 잠금 + 강제 인수
    gate = ControlGate(enabled=True, pin='2468', allow_local_auto=False)
    code, ok, tok, _ = gate.acquire(pin='0000', operator='alice')
    assert code == 403 and not ok

    code, ok, tok_a, _ = gate.acquire(pin='2468', operator='alice')
    assert code == 200 and ok and tok_a
    assert gate.verify(tok_a)[0] is True

    # bob이 제어 중 충돌 → 409
    code, ok, tok_b, _ = gate.acquire(pin='2468', operator='bob')
    assert code == 409 and not ok and tok_b is None

    # force=True로 인수 시 alice 토큰 무효화
    code, ok, tok_b, _ = gate.acquire(pin='2468', operator='bob', force=True)
    assert code == 200 and ok and tok_b
    assert gate.verify(tok_a)[0] is False
    assert gate.verify(tok_b)[0] is True

    # 반납
    assert gate.release(tok_b)[0] is True
    assert gate.owner is None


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


def test_web_hmi_api_auth_station_and_estop(tmp_path, robot):
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=True)
    src = DemoSource(store, cfg)
    cmd = CommandClient(src, cfg)
    gate = ControlGate(enabled=True, pin='4321', allow_local_auto=False)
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
        st, _ = _http(f'{base}/panels/control.js')
        assert st == 200
        st, _ = _http(f'{base}/panels/teach.js')
        assert st == 200

        # 잠금 전 station 저장은 403 거부
        st, _ = _http(f'{base}/api/station', method='POST', body={'data': default_station()}, headers={'X-Monitor': '1'})
        assert st == 403

        # 잘못된 PIN → 403
        st, _ = _http(
            f'{base}/api/control/acquire', method='POST',
            body={'pin': '9999', 'operator': 'jsb'}, headers={'X-Monitor': '1'},
        )
        assert st == 403

        # 올바른 PIN → 200 + 토큰 획득
        st, raw = _http(
            f'{base}/api/control/acquire', method='POST',
            body={'pin': '4321', 'operator': 'jsb'}, headers={'X-Monitor': '1'},
        )
        assert st == 200
        tok = json.loads(raw)['token']
        auth_h = {'X-Monitor': '1', 'X-Control-Token': tok}

        # station.yaml 저장 성공 + 디스크 검증
        payload = default_station()
        payload['board']['points']['p00'] = [293.56, -247.24, 40.03, 154.43, 179.28, -174.72]
        st, raw = _http(f'{base}/api/station', method='POST', body={'data': payload}, headers=auth_h)
        assert st == 200
        assert load_station(str(st_path))['board']['points']['p00'] == [293.56, -247.24, 40.03, 154.43, 179.28, -174.72]

        # E-STOP → 데모 실제 정지, 데모 재개 → 해제
        st, _ = _http(f'{base}/api/estop', method='POST', headers=auth_h)
        assert st == 200
        assert src.estopped is True

        st, _ = _http(f'{base}/api/demo/resume', method='POST', headers=auth_h)
        assert st == 200
        assert src.estopped is False
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
        src.stop()
