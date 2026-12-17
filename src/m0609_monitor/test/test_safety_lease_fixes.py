"""S2 (B8) safety/lease 수정 검증: Pre-flight 409 + TOCTOU lease 복구.

- Pre-flight: `check_start_preflight` 위반 → 409 + error_code, **lease를 반납하지 않는다**.
- TOCTOU 복구: 본인 HMI_MANUAL 선반납 후 `start_order` 실패 → lease 재획득 성공
  (`lease_restored=true` + `token/seq/owner/role` 응답, 프론트 setToken 원자 복원 입력).
- TOCTOU 레이스 #1 (타인 선점 보호): 그 사이 타인이 제어권을 획득하면 강제 선점하지
  않는다(`acquire preempt=False`) → `lease_restored=false`, lease는 타인 것 유지.

(S1 무인증 E-STOP / 읽기 전용 403 / `who` 감사 기록은 test_web_hmi.py에서 검증됨.)
"""
import threading
import time
from http.server import ThreadingHTTPServer

import pytest

from robot_gateway.backends.mock_backend import FaultInjectableMockBackend

from m0609_monitor.core import config
from m0609_monitor.core.command_client import CommandClient
from m0609_monitor.core.control_gate import ControlGate
from m0609_monitor.core.robot import ARM, Robot
from m0609_monitor.core.state import Store
from m0609_monitor.web.fsm_bridge import FsmRosBridge
from m0609_monitor.web_server import Handler, Hub
from test_process_routes import HOME_RAD, StubFsmBackend, _req


@pytest.fixture(scope='module')
def robot():
    return Robot()


class FailStartStub(StubFsmBackend):
    """start_order가 실패하는 스텁 (TOCTOU 복구 테스트용).

    `on_start(order_id)`가 주입되면 start_order 호출 시점에 실행된다
    (레이스 #1 시뮬레이션: 선반납 직후·재획득 전 타인 선점).
    """

    def __init__(self):
        super().__init__()
        self.on_start = None

    def start_order(self, order_id):
        self.calls.append(('start_order', order_id))
        if self.on_start is not None:
            self.on_start(order_id)
        return 500, {'ok': False, 'error': '의도된 시작 실패 (테스트)'}


def _start_server(tmp_path, robot, stub):
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=False)
    store.on_joints(ARM, HOME_RAD)
    store.on_state(1)
    store.on_system(0)

    class DummySrc:
        def __init__(self, st):
            self.store = st
            self.node = None

    backend = FaultInjectableMockBackend()
    cmd = CommandClient(DummySrc(store), cfg, backend=backend)
    gate = ControlGate(enabled=True, pin='1234', admin_pin='9999', dev_pin='7777', allow_local_auto=False)
    bridge = FsmRosBridge(node=None, backend=stub)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate, fsm_bridge=bridge)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.daemon_threads = True
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    hub.tick(send=True)
    return server, hub, stub, store, f'http://127.0.0.1:{port}', port


def _acquire_hmi_manual(hub, base, client_id, pin='1234', auth_role='operator'):
    st, res = _req(
        f'{base}/api/lease/acquire', method='POST',
        body={'pin': pin, 'client_id': client_id, 'auth_role': auth_role, 'lease_role': 'HMI_MANUAL'},
        headers={'X-Monitor': '1'},
    )
    assert st == 200, res
    return res['token']


def _submit_order(base):
    st, res = _req(
        f'{base}/api/process/orders', method='POST',
        body={'map_design': {'blocks': [{'id': 'b1'}]}},
        headers={'X-Monitor': '1', 'X-Pin': '1234'},
    )
    assert st == 200, res
    return res['order_id']


def test_preflight_violation_returns_409_and_keeps_lease(tmp_path, robot):
    """Pre-flight 위반(fsm_state 비허용) → 409 + error_code, 본인 HMI_MANUAL lease는 반납되지 않는다."""
    stub = StubFsmBackend()
    server, hub, _stub, _store, base, _port = _start_server(tmp_path, robot, stub)
    try:
        oid = _submit_order(base)
        tok = _acquire_hmi_manual(hub, base, 'op_self')
        # Pre-flight 위반 유도: fsm_state가 IDLE/PAUSED 아님
        stub.fsm_state = 'EXECUTE'
        st, res = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok},
        )
        assert st == 409, res
        assert res['ok'] is False
        assert res.get('error_code') == 'E_FSM_INVALID_STATE', res
        # lease는 반납되지 않고 본인 것 유지 (Pre-flight가 lease 반납 선행)
        assert hub.gate.leases.current is not None
        assert hub.gate.leases.current.role == 'HMI_MANUAL'
        assert hub.gate.leases.current.owner_id == 'op_self'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_toctou_restore_success_after_start_failure(tmp_path, robot):
    """선반납 후 start 실패 → lease 재획득 성공: lease_restored=true + token/seq/owner/role."""
    stub = FailStartStub()
    server, hub, _stub, _store, base, _port = _start_server(tmp_path, robot, stub)
    try:
        oid = _submit_order(base)
        tok = _acquire_hmi_manual(hub, base, 'op_self')
        old_seq = hub.gate.leases.current.seq
        st, res = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok},
        )
        # 시작은 실패(500) but lease 복구
        assert st == 500, res
        assert res['ok'] is False
        assert res.get('lease_restored') is True, res
        assert res.get('token'), res
        assert res.get('owner') == 'op_self'
        # v3 결함수정(결함 4): role은 auth 역할(operator), lease 역할은 lease_role로 분리.
        # (기존 버그: role=lease 역할 'HMI_MANUAL' → 관리자가 복구 후 '작업자'로 표시)
        assert res.get('role') == 'operator', res
        assert res.get('lease_role') == 'HMI_MANUAL', res
        assert isinstance(res.get('seq'), int) and res['seq'] > old_seq
        # 서버 lease가 복구됨 (새 토큰으로 유효)
        cur = hub.gate.leases.current
        assert cur is not None and cur.role == 'HMI_MANUAL' and cur.owner_id == 'op_self'
        assert cur.token == res['token']
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_toctou_restore_admin_role_not_demoted(tmp_path, robot):
    """v3 결함수정(결함 4): 관리자 TOCTOU 복구 후 role이 'admin' 유지(작업자로 강등 아님).

    회귀 테스트: 복구 응답 role에 lease 역할('HMI_MANUAL')을 담아 control.js가
    관리자를 '작업자'로 표시하던 버그 — role은 auth 역할로 전달되어야 한다.
    """
    stub = FailStartStub()
    server, hub, _stub, _store, base, _port = _start_server(tmp_path, robot, stub)
    try:
        oid = _submit_order(base)
        tok = _acquire_hmi_manual(hub, base, 'admin_self', pin='9999', auth_role='admin')
        st, res = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok},
        )
        assert st == 500, res
        assert res.get('lease_restored') is True, res
        # role은 auth 역할 'admin' — lease 역할이나 operator로 강등되면 안 됨
        assert res.get('role') == 'admin', res
        assert res.get('lease_role') == 'HMI_MANUAL', res
        # 서버 lease의 auth_role도 admin 보존
        cur = hub.gate.leases.current
        assert cur is not None and cur.auth_role == 'admin' and cur.role == 'HMI_MANUAL'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_toctou_no_restore_when_other_took_lease(tmp_path, robot):
    """레이스 #1: 선반납·시작 중 타인이 선점 → 강제 선점せず lease_restored=false, lease는 타인 유지."""
    stub = FailStartStub()
    server, hub, _stub, _store, base, _port = _start_server(tmp_path, robot, stub)
    try:
        oid = _submit_order(base)
        tok = _acquire_hmi_manual(hub, base, 'op_self')
        # start_order 호출 시점에 타인이 제어권을 선점하는 것을 시뮬레이션
        stub.on_start = lambda _oid: hub.gate.leases.acquire(
            owner_id='other_op', role='HMI_MANUAL', auth_role='operator')
        st, res = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok},
        )
        assert st == 500, res
        assert res.get('lease_restored') is False, res
        # lease는 타인 것 유지 (강제 선점 없음)
        cur = hub.gate.leases.current
        assert cur is not None and cur.owner_id == 'other_op'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()