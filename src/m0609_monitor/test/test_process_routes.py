"""공정 관리(Process/FSM) 라우터 · Lease Handoff · SSE 병합 · --use-ros2-arbiter 단위/통합 테스트."""
import http.client
import json
import threading
import urllib.error
import urllib.request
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
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        raw = e.read().decode('utf-8')
        try:
            return e.code, json.loads(raw)
        except ValueError:
            return e.code, {'raw': raw}


class StubFsmBackend:
    """단위 테스트용 인메모리 FSM 백엔드 스텁."""

    def __init__(self):
        self.fsm_state = 'IDLE'
        self.active_order_id = ''
        self.current_step_order = -1
        self.completed_blocks = 0
        self.total_blocks = 0
        self.active_block_id = ''
        self.substep = ''
        self.unresolved_count = 0
        self.interrupted_steps = []
        self.orders = []
        self.station_version = 1
        self.alert = ''
        self.calls = []
        self.calibration_notifs = []
        self.discard_retries = 1

    def process_status(self):
        return {
            'connected': True,
            'fsm_state': self.fsm_state,
            'active_order_id': self.active_order_id,
            'current_step_order': self.current_step_order,
            'completed_blocks': self.completed_blocks,
            'total_blocks': self.total_blocks,
            'active_block_id': self.active_block_id,
            'substep': self.substep,
            'holding_block': None,
            'placed_count': self.completed_blocks,
            'queued_count': sum(1 for o in self.orders if o['status'] == 'QUEUED'),
            'unresolved_count': self.unresolved_count,
            'interrupted_steps': list(self.interrupted_steps),
            'orders': list(self.orders),
            'station_version': self.station_version,
            'alert': self.alert,
        }

    def submit_order(self, map_design_dict, requester):
        self.calls.append(('submit_order', map_design_dict, requester))
        oid = f'ORD-{len(self.orders) + 1:03d}'
        blocks = map_design_dict.get('blocks', []) if isinstance(map_design_dict, dict) else []
        order = {'order_id': oid, 'status': 'QUEUED', 'completed_blocks': 0, 'total_blocks': len(blocks)}
        self.orders.append(order)
        return 200, {
            'ok': True,
            'order_id': oid,
            'total_blocks': len(blocks),
            'order': order,
            'violations': [],
            'message': f'주문 {oid} 등록 완료',
        }

    def start_order(self, order_id):
        self.calls.append(('start_order', order_id))
        self.fsm_state = 'RUNNING'
        self.active_order_id = order_id
        for o in self.orders:
            if o['order_id'] == order_id:
                o['status'] = 'RUNNING'
        return 200, {'ok': True, 'order_id': order_id, 'message': f'주문 {order_id} 시작됨'}

    def pause_order(self):
        self.calls.append(('pause_order',))
        self.fsm_state = 'PAUSED'
        for o in self.orders:
            if o['order_id'] == self.active_order_id:
                o['status'] = 'PAUSED'
        return 200, {'ok': True, 'message': '일시정지 요청됨'}

    def cancel_order(self, order_id, reason=''):
        self.calls.append(('cancel_order', order_id, reason))
        for o in self.orders:
            if o['order_id'] == order_id:
                o['status'] = 'CANCELLED'
        if self.active_order_id == order_id:
            self.fsm_state = 'IDLE'
            self.active_order_id = ''
        return 200, {'ok': True, 'new_order_status': 'CANCELLED', 'message': '주문 취소 완료'}

    def brick_decision(
        self,
        *,
        order_id,
        decision,
        step_order=-1,
        gripper_cleared=False,
        regrasp_station_cleared=False,
        gripper_open_verified=False,
    ):
        self.calls.append((
            'brick_decision',
            order_id,
            decision,
            step_order,
            gripper_cleared,
            regrasp_station_cleared,
            gripper_open_verified,
        ))
        if decision in ('RETRY', 'SKIP'):
            if not gripper_cleared:
                return 400, {'ok': False, 'error': 'gripper_cleared 확인이 필요합니다'}
            matching = [s for s in self.interrupted_steps if s.get('step_order') == step_order]
            if matching and matching[0].get('substep') == 'REGRASPING' and not regrasp_station_cleared:
                return 400, {'ok': False, 'error': 'REGRASPING 중단 시 regrasp_station_cleared 확인이 필요합니다'}
            self.interrupted_steps = [s for s in self.interrupted_steps if s.get('step_order') != step_order]
            self.unresolved_count = len(self.interrupted_steps)
            self.fsm_state = 'PAUSED' if self.unresolved_count == 0 else 'ABORTED'
            return 200, {
                'ok': True,
                'new_fsm_state': self.fsm_state,
                'new_order_status': 'PAUSED',
                'unresolved_count': self.unresolved_count,
                'message': f'{decision} 처리 완료',
            }
        if decision == 'REFILL_DONE':
            self.fsm_state = 'PAUSED'
            return 200, {'ok': True, 'new_fsm_state': 'PAUSED', 'new_order_status': 'PAUSED', 'unresolved_count': 0, 'message': '보충 완료'}
        if decision in ('VERIFY_RETRY', 'VERIFY_SKIP'):
            self.fsm_state = 'PAUSED'
            return 200, {'ok': True, 'new_fsm_state': 'PAUSED', 'new_order_status': 'PAUSED', 'unresolved_count': 0, 'message': f'{decision} 완료'}
        return 400, {'ok': False, 'error': 'unknown decision'}

    def confirm_pickup(self, order_id, operator_id):
        self.calls.append(('confirm_pickup', order_id, operator_id))
        if self.fsm_state != 'WAITING_PICKUP':
            return 409, {'ok': False, 'error': 'WAITING_PICKUP 상태가 아닙니다'}
        self.fsm_state = 'IDLE'
        self.active_order_id = ''
        return 200, {'ok': True, 'new_fsm_state': 'IDLE', 'message': '완성품 수거 확인 완료'}

    def notify_station_calibration(self, filename, station_data):
        self.calibration_notifs.append((filename, station_data))

    def get_discard_retries(self):
        return self.discard_retries

    def set_discard_retries(self, retries):
        self.calls.append(('set_discard_retries', retries))
        self.discard_retries = int(retries)
        return 200, {'ok': True, 'discard_retries': self.discard_retries, 'message': 'ok'}
        return True


def _start_process_server(tmp_path, robot, *, with_bridge=True, system_mode='real'):
    st_path = tmp_path / 'station.yaml'
    cfg = {**config.DEFAULTS, 'station_config': str(st_path), 'log_dir': str(tmp_path / 'logs')}
    store = Store(robot, cfg, demo=False)
    store.on_joints(ARM, HOME_RAD)
    store.on_state(1)
    store.on_system(0 if system_mode == 'real' else 1)

    class DummySrc:
        def __init__(self, st):
            self.store = st
            self.node = None

    backend = FaultInjectableMockBackend()
    cmd = CommandClient(DummySrc(store), cfg, backend=backend)
    gate = ControlGate(enabled=True, pin='1234', admin_pin='9999', dev_pin='7777', allow_local_auto=False)
    stub = StubFsmBackend() if with_bridge else None
    bridge = FsmRosBridge(node=None, backend=stub) if with_bridge else None
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate, fsm_bridge=bridge)
    Handler.hub = hub
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.daemon_threads = True
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    hub.tick(send=True)
    return server, hub, stub, store, f'http://127.0.0.1:{port}', port


def test_process_rbac_viewer_403_vs_operator_200(tmp_path, robot):
    server, hub, stub, _store, base, _port = _start_process_server(tmp_path, robot)
    try:
        # 1) viewer: GET /api/process/status는 허용(200), POST는 모두 403
        st, body = _req(f'{base}/api/process/status')
        assert st == 200 and body['connected'] is True and body['fsm_state'] == 'IDLE'

        for ep, payload in (
            ('/api/process/orders', {'map_design': {'blocks': [{'id': 'b1'}]}}),
            ('/api/process/start', {'order_id': 'ORD-001'}),
            ('/api/process/pause', {}),
            ('/api/process/cancel', {'order_id': 'ORD-001'}),
            ('/api/process/brick_decision', {'order_id': 'ORD-001', 'decision': 'REFILL_DONE'}),
            ('/api/process/confirm_pickup', {'order_id': 'ORD-001'}),
        ):
            code, _ = _req(f'{base}{ep}', method='POST', body=payload, headers={'X-Monitor': '1'})
            assert code == 403, f'viewer should be rejected on {ep}'

        # 잘못된 PIN -> 403
        code, _ = _req(
            f'{base}/api/process/orders', method='POST',
            body={'map_design': {'blocks': []}},
            headers={'X-Monitor': '1', 'X-Pin': '0000'},
        )
        assert code == 403

        # 2) operator PIN -> 200
        code, res = _req(
            f'{base}/api/process/orders', method='POST',
            body={'map_design': {'blocks': [{'id': 'b1'}, {'id': 'b2'}]}},
            headers={'X-Monitor': '1', 'X-Pin': '1234'},
        )
        assert code == 200 and res['ok'] is True and res['order_id'] == 'ORD-001'
        assert res['total_blocks'] == 2

        # 3) operator X-Control-Token -> 200
        st_l, res_l = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op1', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st_l == 200
        tok = res_l['token']
        code, res = _req(
            f'{base}/api/process/orders', method='POST',
            body={'map_design': {'blocks': [{'id': 'b3'}]}},
            headers={'X-Monitor': '1', 'X-Control-Token': tok},
        )
        assert code == 200 and res['order_id'] == 'ORD-002'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_process_start_lease_handoff_and_conflicts(tmp_path, robot):
    server, hub, stub, _store, base, _port = _start_process_server(tmp_path, robot)
    try:
        # 주문 1건 등록
        code, res = _req(
            f'{base}/api/process/orders', method='POST',
            body={'map_design': {'blocks': [{'id': 'b1'}]}},
            headers={'X-Monitor': '1', 'X-Pin': '1234'},
        )
        assert code == 200
        oid = res['order_id']

        # Case 1) 호출자 본인이 HMI_MANUAL Lease 보유 -> /api/process/start가 자동 반납 후 시작(200)!
        st_a, res_a = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'op_self', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st_a == 200
        tok_self = res_a['token']
        assert hub.gate.leases.current is not None
        assert hub.gate.leases.current.role == 'HMI_MANUAL'

        code, res_s = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok_self},
        )
        assert code == 200 and res_s['ok'] is True
        assert hub.gate.leases.current is None  # HMI_MANUAL 자동 반납 확인!
        assert stub.fsm_state == 'RUNNING'

        # pause + cancel
        code_p, _ = _req(f'{base}/api/process/pause', method='POST', body={}, headers={'X-Monitor': '1', 'X-Pin': '1234'})
        assert code_p == 200 and stub.fsm_state == 'PAUSED'

        # Case 2) 다른 사용자가 HMI_MANUAL Lease 보유 중 -> PIN 호출 시 409 Conflict (탈취 금지!)
        st_o, res_o = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '1234', 'client_id': 'other_op', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
            headers={'X-Monitor': '1'},
        )
        assert st_o == 200
        tok_other = res_o['token']
        code_c, _ = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Pin': '1234'},
        )
        assert code_c == 409
        assert hub.gate.leases.current is not None
        assert hub.gate.leases.current.owner_id == 'other_op'
        _req(f'{base}/api/lease/release', method='POST', body={}, headers={'X-Monitor': '1', 'X-Control-Token': tok_other})

        # Case 3) DEV Lease 점유 중 -> DEV 토큰 본인이든 PIN이든 409 Conflict (탈취 금지!)
        st_d, res_d = _req(
            f'{base}/api/lease/acquire', method='POST',
            body={'pin': '7777', 'client_id': 'dev_user', 'auth_role': 'operator', 'lease_role': 'DEV'},
            headers={'X-Monitor': '1'},
        )
        assert st_d == 200
        tok_dev = res_d['token']
        code_dev, _ = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Control-Token': tok_dev},
        )
        assert code_dev == 409
        assert hub.gate.leases.current is not None
        assert hub.gate.leases.current.role == 'DEV'
        _req(f'{base}/api/lease/release', method='POST', body={}, headers={'X-Monitor': '1', 'X-Control-Token': tok_dev})

        # Case 4) unlocked 상태 -> PIN만으로 바로 시작 가능(200)
        code_u, _ = _req(
            f'{base}/api/process/start', method='POST',
            body={'order_id': oid},
            headers={'X-Monitor': '1', 'X-Pin': '1234'},
        )
        assert code_u == 200 and stub.fsm_state == 'RUNNING'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_waiting_pickup_and_all_five_brick_decisions_and_regrasp_guard(tmp_path, robot):
    server, hub, stub, store, base, _port = _start_process_server(tmp_path, robot, system_mode='real')
    try:
        hdr = {'X-Monitor': '1', 'X-Pin': '1234'}

        # 1) WAITING_PICKUP -> confirm_pickup -> IDLE
        stub.fsm_state = 'WAITING_PICKUP'
        stub.active_order_id = 'ORD-010'
        code, res = _req(f'{base}/api/process/confirm_pickup', method='POST', body={'order_id': 'ORD-010', 'operator_id': 'op_a'}, headers=hdr)
        assert code == 200 and res['ok'] is True and res['new_fsm_state'] == 'IDLE'
        assert stub.fsm_state == 'IDLE'

        # 2) REFILL_DONE, VERIFY_RETRY, VERIFY_SKIP
        for dec in ('REFILL_DONE', 'VERIFY_RETRY', 'VERIFY_SKIP'):
            code, res = _req(
                f'{base}/api/process/brick_decision', method='POST',
                body={'order_id': 'ORD-010', 'decision': dec, 'step_order': 2},
                headers=hdr,
            )
            assert code == 200 and res['ok'] is True

        # 3) REGRASPING 중단 단계: regrasp_station_cleared=False -> 400, True -> 200
        #    동시에 실기 그리퍼 열림(< 0.25 rad) -> gripper_open_verified=True 자동 계산 검증
        store.on_joints(['rg2_finger_joint'], [0.10])
        hub.tick(send=True)
        stub.fsm_state = 'ABORTED'
        stub.unresolved_count = 1
        stub.interrupted_steps = [{'order_id': 'ORD-010', 'step_order': 4, 'block_id': 'blk_4', 'substep': 'REGRASPING'}]

        code_fail, _ = _req(
            f'{base}/api/process/brick_decision', method='POST',
            body={'order_id': 'ORD-010', 'decision': 'RETRY', 'step_order': 4, 'gripper_cleared': True, 'regrasp_station_cleared': False},
            headers=hdr,
        )
        assert code_fail == 400

        code_ok, res_ok = _req(
            f'{base}/api/process/brick_decision', method='POST',
            body={'order_id': 'ORD-010', 'decision': 'RETRY', 'step_order': 4, 'gripper_cleared': True, 'regrasp_station_cleared': True},
            headers=hdr,
        )
        assert code_ok == 200 and res_ok['ok'] is True and res_ok['unresolved_count'] == 0
        last_call = stub.calls[-1]
        assert last_call[0] == 'brick_decision' and last_call[2] == 'RETRY'
        assert last_call[6] is True  # gripper_open_verified == True (< 0.25 rad, real, fresh)

        # 4) SKIP + 그리퍼 닫힘(>= 0.25 rad) -> gripper_open_verified=False
        store.on_joints(['rg2_finger_joint'], [0.55])
        hub.tick(send=True)
        stub.interrupted_steps = [{'order_id': 'ORD-010', 'step_order': 5, 'block_id': 'blk_5', 'substep': 'PLACING'}]
        stub.unresolved_count = 1
        code_sk, _ = _req(
            f'{base}/api/process/brick_decision', method='POST',
            body={'order_id': 'ORD-010', 'decision': 'SKIP', 'step_order': 5, 'gripper_cleared': True},
            headers=hdr,
        )
        assert code_sk == 200
        assert stub.calls[-1][6] is False

        # 5) 잘못된 decision -> 400
        code_bad, _ = _req(
            f'{base}/api/process/brick_decision', method='POST',
            body={'order_id': 'ORD-010', 'decision': 'INVALID'},
            headers=hdr,
        )
        assert code_bad == 400
    finally:
        hub.close()
        server.shutdown()
        server.server_close()


def test_sse_process_payload_merge_online_and_offline_and_station_notify(tmp_path, robot):
    # Online SSE
    server, hub, stub, _store, _base, port = _start_process_server(tmp_path, robot, with_bridge=True)
    try:
        stub.fsm_state = 'RUNNING'
        stub.active_order_id = 'ORD-099'
        stub.completed_blocks = 3
        stub.total_blocks = 10
        hub.tick(send=True)

        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/api/stream')
        resp = conn.getresponse()
        line = resp.fp.readline().decode('utf-8')
        conn.close()
        assert line.startswith('data: ')
        payload = json.loads(line[6:])
        assert payload['process']['connected'] is True
        assert payload['process']['fsm_state'] == 'RUNNING'
        assert payload['process']['active_order_id'] == 'ORD-099'
        assert payload['process']['completed_blocks'] == 3

        # save_station_data -> notify_station_calibration 호출 확인
        hub.save_station_data({'version': 2, 'points': []}, filename='station.yaml')
        assert len(stub.calibration_notifs) == 1
        assert stub.calibration_notifs[0][0] == 'station.yaml'
    finally:
        hub.close()
        server.shutdown()
        server.server_close()

    # Offline SSE (fsm_bridge=None)
    server2, hub2, _stub2, _store2, _base2, port2 = _start_process_server(tmp_path / 'off', robot, with_bridge=False)
    try:
        conn2 = http.client.HTTPConnection('127.0.0.1', port2, timeout=5)
        conn2.request('GET', '/api/stream')
        resp2 = conn2.getresponse()
        line2 = resp2.fp.readline().decode('utf-8')
        conn2.close()
        payload2 = json.loads(line2[6:])
        assert payload2['process']['connected'] is False
        assert payload2['process']['fsm_state'] == 'OFFLINE'
        assert payload2['process']['orders'] == []
        assert payload2['process']['interrupted_steps'] == []
        assert payload2['process']['unresolved_count'] == 0
    finally:
        hub2.close()
        server2.shutdown()
        server2.server_close()


def test_command_client_use_ros2_arbiter_wiring(monkeypatch, robot):
    created = {}

    class FakeRos2Proxy:
        def __init__(self, node, callback_group=None):
            created['node'] = node
            created['callback_group'] = callback_group
            self.leases = None

    import robot_gateway.ros2_proxy as ros2_proxy_mod
    monkeypatch.setattr(ros2_proxy_mod, 'Ros2GatewayProxy', FakeRos2Proxy)

    fake_node = object()
    fake_cb = object()

    class DummyRosSource:
        store = None
        node = fake_node
        io_cb_group = fake_cb

    cmd = CommandClient(DummyRosSource(), config.DEFAULTS, use_ros2_arbiter=True)
    assert isinstance(cmd.gateway, FakeRos2Proxy)
    assert cmd._backend is None
    assert cmd.is_demo is False
    assert created['node'] is fake_node
    assert created['callback_group'] is fake_cb


def test_discard_toggle_rbac_and_status(tmp_path, robot):
    server, hub, stub, _store, base, _port = _start_process_server(tmp_path, robot)
    try:
        st, body = _req(f'{base}/api/process/status')
        assert st == 200 and body['discard_retries'] == 1

        # viewer는 바꿀 수 없음
        code, _ = _req(f'{base}/api/process/discard', method='POST', body={'enabled': False}, headers={'X-Monitor': '1'})
        assert code == 403 and stub.discard_retries == 1

        op = {'X-Monitor': '1', 'X-Pin': '1234'}
        code, res = _req(f'{base}/api/process/discard', method='POST', body={'enabled': False}, headers=op)
        assert code == 200 and res['discard_retries'] == 0 and stub.discard_retries == 0
        st, body = _req(f'{base}/api/process/status')
        assert body['discard_retries'] == 0

        code, res = _req(f'{base}/api/process/discard', method='POST', body={'enabled': True}, headers=op)
        assert code == 200 and stub.discard_retries == 1

        code, res = _req(f'{base}/api/process/discard', method='POST', body={'retries': 2}, headers=op)
        assert code == 200 and stub.discard_retries == 2

        for bad in ({}, {'retries': -1}, {'retries': 'x'}):
            code, _ = _req(f'{base}/api/process/discard', method='POST', body=bad, headers=op)
            assert code == 400, bad
        assert stub.discard_retries == 2
    finally:
        hub.close()
        server.shutdown()
        server.server_close()
