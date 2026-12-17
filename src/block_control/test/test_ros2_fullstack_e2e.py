"""Full-stack Path B ROS 2 DDS + Web Bridges E2E integration test.

Spins all real Path B components in one isolated rclpy.context.Context():
  - ArbiterLifecycleNode (mock=True)
  - StationTfNode
  - BlockFsmLifecycleNode (real AssemblyPlanner + StateDB + Ros2GatewayAdapter + GatewaySkills)
  - client_web HTTP server (ClientRosBridge on ephemeral port)
  - m0609_monitor HTTP server (Ros2GatewayProxy + FsmRosBridge on ephemeral port)

Verifies:
  1) client_web POST /api/orders -> QUEUED on block_fsm_node (no auto-start)
  2) HMI acquires HMI_MANUAL Lease -> POST /api/process/start performs automatic Lease Handoff
     -> RunOrder Action executes GatewaySkills -> ExecuteMotion on ArbiterLifecycleNode
     -> finishes in WAITING_PICKUP
  3) client_web GET /api/orders/<id> reflects WAITING_PICKUP with zero token/PIN leakage
  4) HMI POST /api/process/confirm_pickup -> IDLE
  5) Remote GatewayClient (DEV Lease via HMI /api/gateway/*) executes move_line & gripper
"""
from __future__ import annotations

import json
from pathlib import Path
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node

REPO = Path(__file__).resolve().parents[3]
for pkg in ('assembly_planner', 'robot_gateway', 'block_control', 'm0609_monitor', 'client_web'):
    p = str(REPO / 'src' / pkg)
    if p not in sys.path:
        sys.path.insert(0, p)

from block_control.block_fsm_node import BlockFsmLifecycleNode  # noqa: E402
from block_control.station_tf_node import StationTfNode  # noqa: E402
from client_web.web_server import ClientRosBridge, create_server as create_client_server  # noqa: E402
from m0609_monitor.core import config as mon_cfg  # noqa: E402
from m0609_monitor.core.command_client import CommandClient  # noqa: E402
from m0609_monitor.core.control_gate import ControlGate  # noqa: E402
from m0609_monitor.core.robot import ARM, Robot  # noqa: E402
from m0609_monitor.core.state import Store  # noqa: E402
from m0609_monitor.web.fsm_bridge import FsmRosBridge  # noqa: E402
from m0609_monitor.web_server import Handler as HmiHandler, Hub as HmiHub  # noqa: E402
from robot_gateway.arbiter_node import ArbiterLifecycleNode  # noqa: E402
from robot_gateway.http_client import GatewayClient  # noqa: E402

HOME_RAD = [0.0, 0.0, 1.5707963, 0.0, 1.5707963, 0.0]

TWO_BLOCK_DESIGN = {
    'version': 1,
    'blocks': [
        {'id': 1, 'type': '2x2', 'color': 'red', 'x': 4, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
        {'id': 2, 'type': '2x2', 'color': 'blue', 'x': 10, 'y': 4, 'layer': 1, 'base_mm': 0.0, 'rotation': 0},
    ],
}


def _http_json(url: str, method: str = 'GET', body=None, headers=None):
    hdrs = dict(headers or {})
    if method != 'GET':
        hdrs.setdefault('X-Monitor', '1')
    data = None
    if body is not None:
        data = json.dumps(body, ensure_ascii=False).encode('utf-8')
        hdrs.setdefault('Content-Type', 'application/json')
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=10.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        raw = e.read().decode('utf-8', errors='replace')
        try:
            return e.code, json.loads(raw)
        except ValueError:
            return e.code, {'raw': raw}


def _wait_until(pred, timeout: float = 15.0, interval: float = 0.05) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(interval)
    return False


class _FakeRosSource:
    """Provides a real rclpy Node + Store to CommandClient(use_ros2_arbiter=True)."""

    def __init__(self, node: Node, store: Store):
        self.node = node
        self.store = store
        self.io_cb_group = ReentrantCallbackGroup()


def test_ros2_fullstack_client_hmi_fsm_arbiter_e2e(tmp_path):
    ctx = Context()
    ctx.init()
    executor = MultiThreadedExecutor(num_threads=8, context=ctx)

    arb_node = ArbiterLifecycleNode(mock=True, context=ctx)
    st_node = StationTfNode(context=ctx)
    fsm_node = BlockFsmLifecycleNode(
        db_path=str(tmp_path / 'fullstack.db'),
        context=ctx,
    )
    client_bridge = ClientRosBridge(context=ctx)
    hmi_node = Node('e2e_hmi_web_bridge', context=ctx)

    for n in (arb_node, st_node, fsm_node, client_bridge, hmi_node):
        executor.add_node(n)

    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    client_srv = None
    hmi_srv = None
    hmi_hub = None
    try:
        # 1) Ordered Lifecycle activation: arbiter -> block_fsm
        assert arb_node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert arb_node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert fsm_node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert fsm_node.trigger_activate() == TransitionCallbackReturn.SUCCESS

        # 2) Start client_web HTTP server (:ephemeral)
        client_srv = create_client_server('127.0.0.1', 0, bridge=client_bridge, sse_heartbeat_sec=0.5)
        client_port = client_srv.server_address[1]
        threading.Thread(target=client_srv.serve_forever, daemon=True).start()

        # 3) Start m0609_monitor HTTP server (:ephemeral) backed by Ros2GatewayProxy + FsmRosBridge
        cfg = mon_cfg.load()
        cfg['log_dir'] = str(tmp_path / 'logs')
        cfg['station_config'] = str(tmp_path / 'station.yaml')
        robot = Robot()
        store = Store(robot, cfg, demo=False)
        store.on_joints(list(ARM), list(HOME_RAD))
        store.on_state(1)
        source = _FakeRosSource(hmi_node, store)
        cmd = CommandClient(source, cfg, use_ros2_arbiter=True)
        fsm_bridge = FsmRosBridge(hmi_node, callback_group=source.io_cb_group)
        gate = ControlGate(enabled=True, pin='1234', admin_pin='91234', dev_pin='1234')
        hmi_hub = HmiHub(cfg, robot, store, cmd=cmd, gate=gate, fsm_bridge=fsm_bridge)

        class _LocalHmiHandler(HmiHandler):
            hub = hmi_hub

        hmi_srv = ThreadingHTTPServer(('127.0.0.1', 0), _LocalHmiHandler)
        hmi_port = hmi_srv.server_address[1]
        threading.Thread(target=hmi_srv.serve_forever, daemon=True).start()

        # Wait for TRANSIENT_LOCAL status caches to populate
        assert _wait_until(lambda: hmi_hub.fsm_bridge.process_status().get('connected') is True, timeout=8.0)
        assert _wait_until(lambda: cmd.gateway.status().get('safe_home_ok') is True, timeout=8.0)

        hmi_url = f'http://127.0.0.1:{hmi_port}'
        client_url = f'http://127.0.0.1:{client_port}'

        # 4) Customer submits 2-block design via client_web (:8610)
        code, res = _http_json(f'{client_url}/api/orders', method='POST', body=TWO_BLOCK_DESIGN)
        assert code == 201, f'submit failed: {code} {res}'
        assert res['ok'] is True
        order_id = res['order_id']
        assert res['total_blocks'] == 2

        # Must remain QUEUED (no auto-start)
        code_st, st_before = _http_json(f'{hmi_url}/api/process/status')
        assert code_st == 200
        assert st_before['fsm_state'] == 'IDLE'

        # 5) Operator acquires HMI_MANUAL lease, then starts order -> automatic Lease Handoff
        code_acq, acq = _http_json(
            f'{hmi_url}/api/lease/acquire',
            method='POST',
            body={'pin': '1234', 'client_id': 'op_e2e', 'auth_role': 'operator', 'lease_role': 'HMI_MANUAL'},
        )
        assert code_acq == 200 and acq['ok'] is True
        hmi_token = acq['token']

        code_start, started = _http_json(
            f'{hmi_url}/api/process/start',
            method='POST',
            body={'order_id': order_id},
            headers={'X-Control-Token': hmi_token},
        )
        assert code_start == 200, f'start failed: {code_start} {started}'
        assert started['ok'] is True

        # 6) Wait for full 2-block assembly to reach WAITING_PICKUP
        assert _wait_until(
            lambda: hmi_hub.fsm_bridge.process_status().get('fsm_state') == 'WAITING_PICKUP',
            timeout=15.0,
        ), f"FSM state was {hmi_hub.fsm_bridge.process_status()}"

        # 7) Verify client_web spectator endpoint sees WAITING_PICKUP and leaks no secrets
        assert _wait_until(
            lambda: (_http_json(f'{client_url}/api/orders/{order_id}')[1].get('order') or {}).get('fsm_state') == 'WAITING_PICKUP',
            timeout=5.0,
        )
        code_w, watch_data = _http_json(f'{client_url}/api/orders/{order_id}')
        assert code_w == 200
        raw_watch = json.dumps(watch_data)
        assert hmi_token not in raw_watch
        assert '1234' not in raw_watch

        # 8) Operator confirms pickup -> FSM returns to IDLE
        code_pk, pk = _http_json(
            f'{hmi_url}/api/process/confirm_pickup',
            method='POST',
            body={'order_id': order_id, 'pin': '1234'},
        )
        assert code_pk == 200 and pk['ok'] is True
        assert _wait_until(
            lambda: hmi_hub.fsm_bridge.process_status().get('fsm_state') == 'IDLE',
            timeout=5.0,
        )

        # 9) Remote developer CLI (GatewayClient) DEV Lease compatibility via HMI /api/gateway/*
        gw_cli = GatewayClient(base_url=hmi_url, pin='1234', operator='e2e_dev')
        with gw_cli.dev_session(task_name='e2e_smoke', ttl_sec=15.0):
            r_move = gw_cli.move_line([350.0, 0.0, 220.0, 0.0, 180.0, 0.0], vel=50.0, acc=80.0)
            assert r_move.ok, f'DEV move_line failed: {r_move.message}'
            r_grip = gw_cli.gripper('open')
            assert r_grip.ok, f'DEV gripper failed: {r_grip.message}'

        # DEV lease cleanly released after exiting dev_session
        assert _wait_until(lambda: not cmd.gateway.leases.status_dict().get('locked'), timeout=5.0)

    finally:
        if hmi_srv is not None:
            hmi_srv.shutdown()
            hmi_srv.server_close()
        if hmi_hub is not None:
            hmi_hub.close()
        if client_srv is not None:
            client_srv.shutdown()
            client_srv.server_close()
        try:
            fsm_node.trigger_deactivate()
        except Exception:
            pass
        try:
            arb_node.trigger_deactivate()
        except Exception:
            pass
        executor.shutdown(timeout_sec=2.0)
        for n in (hmi_node, client_bridge, fsm_node, st_node, arb_node):
            try:
                n.destroy_node()
            except Exception:
                pass
        ctx.shutdown()
        spin_th.join(timeout=2.0)
