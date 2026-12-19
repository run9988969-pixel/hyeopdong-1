"""Tests for client_web HTTP/SSE server, least-privilege ROS 2 bridge, and sanitization."""

from __future__ import annotations

import http.client
import json
from pathlib import Path
import threading
import time
from typing import Any

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus
from hyeopdong_interfaces.srv import SubmitOrder

from client_web.web_server import (
    ClientRosBridge,
    MAX_BODY_BYTES,
    OVERLAY_SCRIPT_TAG,
    StandaloneBridge,
    _find_repo_root,
    create_server,
)

REPO_ROOT = _find_repo_root()
SAMPLE_HOUSE_PATH = REPO_ROOT / 'block_world_game' / 'examples' / 'sample-house.json'

FLOATING_DESIGN = {
    'version': 1,
    'blocks': [
        {
            'id': 1,
            'type': '2x2',
            'color': 'red',
            'x': 5,
            'y': 5,
            'layer': 3,
            'base_mm': 38.0,
            'rotation': 0,
        }
    ],
}


def _http_request(
    port: int,
    method: str,
    path: str,
    body: bytes | None = None,
    headers: dict[str, str] | None = None,
) -> tuple[int, dict[str, str], bytes]:
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=10.0)
    try:
        req_headers = dict(headers or {})
        if body is not None and 'Content-Type' not in req_headers:
            req_headers['Content-Type'] = 'application/json'
        conn.request(method, path, body=body, headers=req_headers)
        resp = conn.getresponse()
        data = resp.read()
        resp_headers = {k.lower(): v for k, v in resp.getheaders()}
        return resp.status, resp_headers, data
    finally:
        conn.close()


def _read_first_sse_event(port: int, path: str = '/api/watch/stream') -> tuple[str, dict[str, Any]]:
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5.0)
    try:
        conn.request('GET', path, headers={'Accept': 'text/event-stream'})
        resp = conn.getresponse()
        assert resp.status == 200
        event_name = ''
        data_lines: list[str] = []
        while True:
            raw = resp.fp.readline()
            if not raw:
                break
            line = raw.decode('utf-8').rstrip('\r\n')
            if line == '':
                if data_lines:
                    return event_name, json.loads('\n'.join(data_lines))
                continue
            if line.startswith('event:'):
                event_name = line[len('event:'):].strip()
            elif line.startswith('data:'):
                data_lines.append(line[len('data:'):].strip())
        raise AssertionError('SSE stream closed before yielding an event')
    finally:
        conn.close()


@pytest.fixture()
def standalone_server():
    bridge = StandaloneBridge()
    srv = create_server('127.0.0.1', 0, bridge=bridge, sse_heartbeat_sec=0.5)
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        yield srv, port, bridge
    finally:
        srv.shutdown()
        srv.server_close()
        thread.join(timeout=3.0)


def test_get_root_injects_overlay_and_no_restrictive_csp(standalone_server):
    _srv, port, _bridge = standalone_server

    status, headers, body = _http_request(port, 'GET', '/')
    assert status == 200
    html = body.decode('utf-8')
    assert OVERLAY_SCRIPT_TAG in html
    assert html.index(OVERLAY_SCRIPT_TAG) < html.lower().index('</body>')

    # Critical CSP check: must NOT send restrictive "default-src 'self'"
    csp = headers.get('content-security-policy', '')
    assert "default-src 'self'" not in csp

    # Disk file must remain completely untouched
    disk_html = (REPO_ROOT / 'block_world_game' / 'index.html').read_text(encoding='utf-8')
    assert 'order_overlay.js' not in disk_html

    # Static assets & health endpoint
    for route, expected_ct in (
        ('/order_overlay.js', 'application/javascript'),
        ('/watch', 'text/html'),
        ('/watch.js', 'application/javascript'),
    ):
        st, hdrs, raw = _http_request(port, 'GET', route)
        assert st == 200
        assert expected_ct in hdrs.get('content-type', '')
        assert len(raw) > 0

    st, _hdrs, raw = _http_request(port, 'GET', '/health')
    assert st == 200
    health = json.loads(raw.decode('utf-8'))
    assert health == {'ok': True, 'fsm_connected': True}


def test_plan_check_valid_and_invalid_and_oversized(standalone_server):
    _srv, port, _bridge = standalone_server

    # Valid sample-house.json
    sample_bytes = SAMPLE_HOUSE_PATH.read_bytes()
    st, _hdrs, raw = _http_request(port, 'POST', '/api/plan/check', body=sample_bytes)
    assert st == 200
    data = json.loads(raw.decode('utf-8'))
    assert data['ok'] is True
    assert data['robot_ready'] is True
    assert data['total_blocks'] > 0
    assert data['violations'] == []
    assert data['ungrippable'] == []

    # Invalid floating block
    st, _hdrs, raw = _http_request(
        port, 'POST', '/api/plan/check', body=json.dumps(FLOATING_DESIGN).encode('utf-8')
    )
    assert st == 200
    data = json.loads(raw.decode('utf-8'))
    assert data['ok'] is True
    assert data['robot_ready'] is False
    assert len(data['violations']) > 0

    # Oversized payload (> 256 KB) -> 413
    oversized = b'{"blocks":[' + (b' ' * (MAX_BODY_BYTES + 1024)) + b']}'
    st, _hdrs, _raw = _http_request(port, 'POST', '/api/plan/check', body=oversized)
    assert st == 413


def test_ros2_bridge_least_privilege_orders_and_sanitization():
    ctx = Context()
    rclpy.init(args=None, context=ctx)

    received_requests: list[tuple[str, str]] = []
    status_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    class MockCellNode(Node):
        def __init__(self) -> None:
            super().__init__('mock_cell_for_client_web_test', context=ctx)
            self.srv = self.create_service(
                SubmitOrder, '/cell/fsm/submit_order', self._on_submit
            )
            self.fsm_pub = self.create_publisher(FsmStatus, '/cell/fsm/status', status_qos)
            self.arb_pub = self.create_publisher(
                ArbiterStatus, '/cell/arbiter/status', status_qos
            )

        def _on_submit(
            self, req: SubmitOrder.Request, resp: SubmitOrder.Response
        ) -> SubmitOrder.Response:
            received_requests.append((req.requester, req.map_design_json))
            parsed = json.loads(req.map_design_json)
            resp.ok = True
            resp.http_equiv_code = 201
            resp.order_id = 'ord-ros-001'
            resp.total_blocks = len(parsed.get('blocks', []))
            resp.order_json = '{}'
            resp.violations_json = '[]'
            resp.message = 'Queued by mock FSM'
            return resp

    mock_node = MockCellNode()
    bridge = ClientRosBridge(context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(mock_node)
    executor.add_node(bridge)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    srv = create_server('127.0.0.1', 0, bridge=bridge, sse_heartbeat_sec=0.5)
    port = srv.server_address[1]
    http_thread = threading.Thread(target=srv.serve_forever, daemon=True)
    http_thread.start()

    try:
        # 1. Least-privilege check: 주문 제출 1개 + 읽기 전용 단계 조회 client, 상태 구독 3개만
        client_names = sorted(c.srv_name for c in bridge.clients)
        sub_names = sorted(s.topic_name for s in bridge.subscriptions)
        assert client_names == ['/cell/fsm/get_order_steps', '/cell/fsm/submit_order']
        assert sub_names == ['/cell/arbiter/status', '/cell/fsm/status', '/cell/station/config']

        # Wait for service discovery
        deadline = time.monotonic() + 5.0
        while not bridge.fsm_connected and time.monotonic() < deadline:
            time.sleep(0.05)
        assert bridge.fsm_connected is True

        # 2. POST /api/orders > 256 KB -> 413
        oversized = b'{"blocks":[' + (b' ' * (MAX_BODY_BYTES + 1024)) + b']}'
        st, _hdrs, _raw = _http_request(port, 'POST', '/api/orders', body=oversized)
        assert st == 413
        assert len(received_requests) == 0

        # 3. POST /api/orders robot_ready=False -> 422 (FSM NOT called)
        st, _hdrs, raw = _http_request(
            port, 'POST', '/api/orders', body=json.dumps(FLOATING_DESIGN).encode('utf-8')
        )
        assert st == 422
        body = json.loads(raw.decode('utf-8'))
        assert body['ok'] is False
        assert body['robot_ready'] is False
        assert len(received_requests) == 0

        # 4. POST /api/orders valid sample-house.json -> 201 via mock ROS 2 SubmitOrder service
        sample_bytes = SAMPLE_HOUSE_PATH.read_bytes()
        st, _hdrs, raw = _http_request(port, 'POST', '/api/orders', body=sample_bytes)
        assert st == 201
        created = json.loads(raw.decode('utf-8'))
        assert created['ok'] is True
        assert created['order_id'] == 'ord-ros-001'
        assert created['total_blocks'] > 0
        assert created['message'] == 'Queued by mock FSM'
        assert len(received_requests) == 1
        assert received_requests[0][0] == 'client_web'

        # 5. Publish ArbiterStatus & FsmStatus containing sensitive internal fields
        arb_msg = ArbiterStatus()
        arb_msg.packml_state = 'EXECUTE'
        arb_msg.joint_deg = [10.0, -20.5, 30.25, 0.0, 45.0, -90.0]
        arb_msg.lease_locked = True
        arb_msg.lease_owner = 'SECRET-LEASE-OWNER'
        arb_msg.lease_role = 'ADMIN-ROLE'
        arb_msg.lease_auth_role = 'DEV-PIN-9999'
        arb_msg.estop_reason = 'INTERNAL-ESTOP-TOKEN'
        arb_msg.auto_owner = 'INTERNAL-AUTO-OWNER'
        mock_node.arb_pub.publish(arb_msg)

        fsm_msg = FsmStatus()
        fsm_msg.fsm_state = 'EXECUTING'
        fsm_msg.active_order_id = 'ord-ros-001'
        fsm_msg.current_step_order = 3
        fsm_msg.completed_blocks = 2
        fsm_msg.total_blocks = 12
        fsm_msg.active_block_id = 'blk-3'
        fsm_msg.substep = 'PLACE_WIGGLE'
        fsm_msg.placed_count = 2
        fsm_msg.queued_count = 1
        fsm_msg.alert = 'INTERNAL-ALERT-SECRET'
        fsm_msg.orders_summary_json = json.dumps(
            [
                {
                    'order_id': 'ord-ros-001',
                    'status': 'EXECUTING',
                    'completed_blocks': 2,
                    'total_blocks': 12,
                    'queue_position': 0,
                    'lease_token': 'TOK-SECRET-123',
                    'pin': '0000-PIN',
                    'internal_error': 'stacktrace-secret',
                    'audit_log': ['sensitive-audit-entry'],
                }
            ]
        )
        mock_node.fsm_pub.publish(fsm_msg)

        # Wait until bridge receives both status messages
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            snap = bridge.get_public_snapshot()
            if snap['packml_state'] == 'EXECUTE' and snap['active_order_id'] == 'ord-ros-001':
                break
            time.sleep(0.05)

        forbidden_markers = (
            'SECRET-LEASE-OWNER',
            'ADMIN-ROLE',
            'DEV-PIN-9999',
            'INTERNAL-ESTOP-TOKEN',
            'INTERNAL-AUTO-OWNER',
            'INTERNAL-ALERT-SECRET',
            'TOK-SECRET-123',
            '0000-PIN',
            'stacktrace-secret',
            'sensitive-audit-entry',
            'lease_token',
            'lease_owner',
            'lease_role',
            'lease_auth_role',
            'internal_error',
            'audit_log',
        )

        # Check GET /api/orders
        st, _hdrs, raw = _http_request(port, 'GET', '/api/orders')
        assert st == 200
        raw_text = raw.decode('utf-8')
        for marker in forbidden_markers:
            assert marker not in raw_text
        orders_payload = json.loads(raw_text)
        assert orders_payload['packml_state'] == 'EXECUTE'
        assert orders_payload['fsm_state'] == 'EXECUTING'
        assert orders_payload['joint_deg'] == [10.0, -20.5, 30.25, 0.0, 45.0, -90.0]
        assert orders_payload['completed_blocks'] == 2
        assert orders_payload['total_blocks'] == 12
        assert orders_payload['substep'] == 'PLACE_WIGGLE'

        # Check GET /api/orders/<order_id>
        st, _hdrs, raw = _http_request(port, 'GET', '/api/orders/ord-ros-001')
        assert st == 200
        order_text = raw.decode('utf-8')
        for marker in forbidden_markers:
            assert marker not in order_text
        order_data = json.loads(order_text)['order']
        assert order_data['order_id'] == 'ord-ros-001'
        assert order_data['completed_blocks'] == 2
        assert order_data['total_blocks'] == 12
        assert order_data['joint_deg'] == [10.0, -20.5, 30.25, 0.0, 45.0, -90.0]

        # Unknown order -> 404
        st, _hdrs, _raw = _http_request(port, 'GET', '/api/orders/nonexistent-id')
        assert st == 404

        # Check SSE /api/watch/stream sanitization
        event_name, sse_data = _read_first_sse_event(port)
        assert event_name == 'snapshot'
        sse_text = json.dumps(sse_data)
        for marker in forbidden_markers:
            assert marker not in sse_text
        assert sse_data['packml_state'] == 'EXECUTE'
        assert sse_data['joint_deg'] == [10.0, -20.5, 30.25, 0.0, 45.0, -90.0]
        assert sse_data['completed_blocks'] == 2
        assert sse_data['substep'] == 'PLACE_WIGGLE'
    finally:
        srv.shutdown()
        srv.server_close()
        http_thread.join(timeout=3.0)
        executor.shutdown()
        bridge.destroy_node()
        mock_node.destroy_node()
        rclpy.try_shutdown(context=ctx)
        spin_thread.join(timeout=3.0)


def test_post_orders_returns_503_when_fsm_unavailable():
    ctx = Context()
    rclpy.init(args=None, context=ctx)
    bridge = ClientRosBridge(context=ctx)
    srv = create_server('127.0.0.1', 0, bridge=bridge)
    port = srv.server_address[1]
    http_thread = threading.Thread(target=srv.serve_forever, daemon=True)
    http_thread.start()

    try:
        sample_bytes = SAMPLE_HOUSE_PATH.read_bytes()
        st, _hdrs, raw = _http_request(port, 'POST', '/api/orders', body=sample_bytes)
        assert st == 503
        data = json.loads(raw.decode('utf-8'))
        assert data['ok'] is False
    finally:
        srv.shutdown()
        srv.server_close()
        http_thread.join(timeout=3.0)
        bridge.destroy_node()
        rclpy.try_shutdown(context=ctx)


def test_post_designs_saves_json_and_sqlite_db(tmp_path):
    srv = create_server('127.0.0.1', 0, standalone=True, design_root=tmp_path)
    port = srv.server_address[1]
    http_thread = threading.Thread(target=srv.serve_forever, daemon=True)
    http_thread.start()
    try:
        # 1) Valid design -> 201 + folder containing JSON and block_world.db
        sample_text = SAMPLE_HOUSE_PATH.read_text(encoding='utf-8')
        body = json.dumps({'filename': 'sample.json', 'name': '테스트 집', 'game_json': sample_text}).encode('utf-8')
        st, _hdrs, raw = _http_request(port, 'POST', '/api/designs', body=body)
        assert st == 201
        res = json.loads(raw.decode('utf-8'))
        assert res['ok'] is True
        assert res['design_id'].startswith('DSN-')
        assert (tmp_path / res['folder'].split('/')[-1] / 'sample.json').is_file()
        assert (tmp_path / res['folder'].split('/')[-1] / 'block_world.db').is_file()

        # 2) Invalid game_json -> 422 (no extra folder created)
        before_dirs = list(tmp_path.iterdir())
        bad_body = json.dumps({'game_json': '{"blocks": []}'}).encode('utf-8')
        st, _hdrs, raw = _http_request(port, 'POST', '/api/designs', body=bad_body)
        assert st == 422
        assert json.loads(raw.decode('utf-8'))['ok'] is False
        assert list(tmp_path.iterdir()) == before_dirs

        # 3) Missing game_json -> 400
        st, _hdrs, raw = _http_request(port, 'POST', '/api/designs', body=b'{"nope": 1}')
        assert st == 400
        assert json.loads(raw.decode('utf-8'))['ok'] is False
    finally:
        srv.shutdown()
        srv.server_close()
        http_thread.join(timeout=3.0)
