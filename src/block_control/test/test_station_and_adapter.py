"""Unit & integration tests for StationTfNode, Ros2GatewayAdapter, and CellLifecycleManager.

All ROS 2 tests run in isolated rclpy.context.Context() instances with MultiThreadedExecutor
and threading.Event synchronization (never spin_until_future_complete).
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Dict, List

import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from hyeopdong_interfaces.action import ExecuteMotion
from hyeopdong_interfaces.msg import ArbiterStatus, StationConfig
from hyeopdong_interfaces.srv import (
    ManageLease,
    SaveCalibration,
    SetForceControl,
    SetGripper,
    SyncStatus,
    Transition,
)
from lifecycle_msgs.msg import State, Transition as LcTransition
from lifecycle_msgs.srv import ChangeState, GetState

from block_control.cell_lifecycle_manager import CellLifecycleManager
from block_control.ros2_adapter import Ros2GatewayAdapter
from block_control.station_loader import StationLoader
from block_control.station_tf_node import (
    StationTfNode,
    rot3x3_to_quat,
    zyz_deg_to_quat,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _quat_to_rot3x3(qx: float, qy: float, qz: float, qw: float) -> List[List[float]]:
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def _zyz_matrix(a_deg: float, b_deg: float, c_deg: float) -> List[List[float]]:
    ra, rb, rc = math.radians(a_deg), math.radians(b_deg), math.radians(c_deg)
    ca, sa = math.cos(ra), math.sin(ra)
    cb, sb = math.cos(rb), math.sin(rb)
    cc, sc = math.cos(rc), math.sin(rc)
    return [
        [ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
        [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
        [-sb * cc, sb * sc, cb],
    ]


def _call_srv_event(client: Any, req: Any, timeout_sec: float = 5.0) -> Any:
    assert client.wait_for_service(timeout_sec=timeout_sec)
    ev = threading.Event()
    box: Dict[str, Any] = {'res': None, 'err': None}
    fut = client.call_async(req)

    def _done(f: Any) -> None:
        try:
            box['res'] = f.result()
        except Exception as exc:
            box['err'] = exc
        finally:
            ev.set()

    fut.add_done_callback(_done)
    assert ev.wait(timeout=timeout_sec), f'service {client.srv_name} timed out'
    assert box['err'] is None, f'service error: {box["err"]}'
    return box['res']


# ---------------------------------------------------------------------------
# 1. Pure-Python Shepperd Quaternion & ZYZ Tests
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(
    'r',
    [
        # Branch 1: tr > 0 (Identity)
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        # Branch 2: 180 deg around X (m00 largest)
        [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
        # Branch 3: 180 deg around Y (m11 largest)
        [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
        # Branch 4: 180 deg around Z (m22 largest)
        [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
    ],
)
def test_rot3x3_to_quat_all_shepperd_branches(r):
    q = rot3x3_to_quat(r)
    norm = math.sqrt(sum(v * v for v in q))
    assert norm == pytest.approx(1.0, abs=1e-9)

    r_rec = _quat_to_rot3x3(*q)
    for i in range(3):
        for j in range(3):
            assert r_rec[i][j] == pytest.approx(r[i][j], abs=1e-6)


@pytest.mark.parametrize(
    'a,b,c',
    [
        (0.0, 0.0, 0.0),
        (142.4, 180.0, 172.8),
        (35.0, 72.5, -110.0),
        (-90.0, 90.0, 45.0),
        (180.0, 180.0, 0.0),
    ],
)
def test_zyz_deg_to_quat_unit_norm_and_orthogonality(a, b, c):
    q = zyz_deg_to_quat(a, b, c)
    norm = math.sqrt(sum(v * v for v in q))
    assert norm == pytest.approx(1.0, abs=1e-9)

    r_expected = _zyz_matrix(a, b, c)
    r_rec = _quat_to_rot3x3(*q)
    for i in range(3):
        for j in range(3):
            assert r_rec[i][j] == pytest.approx(r_expected[i][j], abs=1e-6)
        # Verify R * R^T == I
        for k in range(3):
            dot = sum(r_rec[i][m] * r_rec[k][m] for m in range(3))
            assert dot == pytest.approx(1.0 if i == k else 0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# 2. StationTfNode Tests (isolated rclpy.context.Context)
# ---------------------------------------------------------------------------

def test_station_tf_node_tf_config_and_save_calibration(tmp_path: Path):
    station_file = tmp_path / 'station.yaml'
    initial_station = {
        'version': 2,
        'board': {
            'plate_top_z_mm': -9.95,
            'board_frame_mode': 'software_mapper',
        },
        'board_frame': {
            'p00': [300.0, -180.0, 50.0],
            'p_x': [650.0, -180.0, 50.0],
            'p_y': [300.0, 170.0, 50.0],
            'plate_top_z_mm': -9.95,
        },
        'lanes': {
            '2x2/red': {'pick': [400.0, -250.0, 100.0, 0.0, 180.0, 30.0]},
        },
        'regrasp_station': {
            'pose': [500.0, 200.0, 120.0, 90.0, 180.0, 0.0],
        },
    }
    station_file.write_text(json.dumps(initial_station), encoding='utf-8')
    # Empty rules & robot_config so StationLoader uses station_file cleanly
    rules_file = tmp_path / 'rules.json'
    rules_file.write_text('{}', encoding='utf-8')
    rcfg_file = tmp_path / 'rcfg.json'
    rcfg_file.write_text('{}', encoding='utf-8')

    loader = StationLoader(
        station_path=station_file,
        rules_path=rules_file,
        robot_config_path=rcfg_file,
    )

    ctx = Context()
    rclpy.init(context=ctx)
    executor = MultiThreadedExecutor(num_threads=2, context=ctx)
    st_node = StationTfNode(
        station_loader=loader,
        config_dir=tmp_path,
        context=ctx,
    )
    observer = Node('test_station_observer', context=ctx)
    executor.add_node(st_node)
    executor.add_node(observer)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # Late-joining subscriber for TRANSIENT_LOCAL /cell/station/config
        cfg_msgs: List[StationConfig] = []
        cfg_ev = threading.Event()
        qos_tl = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        observer.create_subscription(
            StationConfig,
            '/cell/station/config',
            lambda m: (cfg_msgs.append(m), cfg_ev.set()),
            qos_tl,
        )

        # Late-joining subscriber for /tf_static
        tf_frames: Dict[str, Any] = {}
        tf_ev = threading.Event()

        def _on_tf(m: TFMessage) -> None:
            for tr in m.transforms:
                tf_frames[tr.child_frame_id] = tr
            if {'board_frame', 'lane_2x2_red', 'regrasp_frame'}.issubset(tf_frames.keys()):
                tf_ev.set()

        observer.create_subscription(TFMessage, '/tf_static', _on_tf, qos_tl)

        assert cfg_ev.wait(timeout=5.0), 'Did not receive TRANSIENT_LOCAL StationConfig'
        assert tf_ev.wait(timeout=5.0), f'Missing static TF frames: {list(tf_frames.keys())}'

        # Verify StationConfig v1
        assert cfg_msgs[-1].station_version == 1
        assert cfg_msgs[-1].plate_top_z_mm == pytest.approx(-9.95)
        assert cfg_msgs[-1].board_frame_mode == 'software_mapper'
        parsed_cfg = json.loads(cfg_msgs[-1].station_yaml_json)
        assert parsed_cfg['board_frame']['p00'] == [300.0, -180.0, 50.0]

        # Verify meter scaling (mm / 1000.0)
        bf_tr = tf_frames['board_frame'].transform
        assert tf_frames['board_frame'].header.frame_id == 'base_link'
        assert bf_tr.translation.x == pytest.approx(0.300, abs=1e-6)
        assert bf_tr.translation.y == pytest.approx(-0.180, abs=1e-6)
        assert bf_tr.translation.z == pytest.approx(0.050, abs=1e-6)

        lane_tr = tf_frames['lane_2x2_red'].transform
        assert lane_tr.translation.x == pytest.approx(0.400, abs=1e-6)
        assert lane_tr.translation.y == pytest.approx(-0.250, abs=1e-6)
        assert lane_tr.translation.z == pytest.approx(0.100, abs=1e-6)

        rs_tr = tf_frames['regrasp_frame'].transform
        assert rs_tr.translation.x == pytest.approx(0.500, abs=1e-6)
        assert rs_tr.translation.y == pytest.approx(0.200, abs=1e-6)
        assert rs_tr.translation.z == pytest.approx(0.120, abs=1e-6)

        # SaveCalibration client
        save_cli = observer.create_client(SaveCalibration, '/cell/station/save_calibration')

        # Path-traversal rejection
        for bad_name in ('../escape.yaml', 'sub/dir.yaml', 'sub\\dir.yaml', '..', ''):
            req_bad = SaveCalibration.Request()
            req_bad.filename = bad_name
            req_bad.station_yaml_json = json.dumps(initial_station)
            resp_bad = _call_srv_event(save_cli, req_bad)
            assert resp_bad.ok is False
            assert resp_bad.station_version == 1

        # Valid SaveCalibration -> increments version and republishes
        updated_station = json.loads(json.dumps(initial_station))
        updated_station['board_frame']['p00'] = [310.0, -170.0, 55.0]
        updated_station['board_frame']['p_x'] = [660.0, -170.0, 55.0]
        updated_station['board_frame']['p_y'] = [310.0, 180.0, 55.0]
        updated_station['board_frame']['plate_top_z_mm'] = -8.5

        cfg_ev.clear()
        req_ok = SaveCalibration.Request()
        req_ok.filename = 'station.yaml'
        req_ok.station_yaml_json = json.dumps(updated_station)
        resp_ok = _call_srv_event(save_cli, req_ok)
        assert resp_ok.ok is True
        assert resp_ok.station_version == 2

        assert cfg_ev.wait(timeout=5.0), 'Did not receive republished StationConfig v2'
        assert cfg_msgs[-1].station_version == 2
        assert cfg_msgs[-1].plate_top_z_mm == pytest.approx(-8.5)
    finally:
        executor.shutdown()
        st_node.destroy_node()
        observer.destroy_node()
        rclpy.shutdown(context=ctx)
        spin_thread.join(timeout=2.0)


# ---------------------------------------------------------------------------
# 3. Ros2GatewayAdapter Tests (against lightweight mock arbiter node)
# ---------------------------------------------------------------------------

class _MockArbiterNode(Node):
    """Lightweight mock ROS 2 server implementing /cell/arbiter/* endpoints."""

    def __init__(self, *, context: Context):
        super().__init__('mock_arbiter_node', context=context)
        self._cb = ReentrantCallbackGroup()
        qos_tl = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_pub = self.create_publisher(ArbiterStatus, '/cell/arbiter/status', qos_tl)

        self.lease_ops: List[int] = []
        self.transitions: List[str] = []
        self.sync_calls: List[Dict[str, Any]] = []
        self.force_calls: List[bool] = []
        self.gripper_calls: List[int] = []
        self.motion_delay_sec: float = 0.0
        self.motion_cancelled = threading.Event()
        self.motion_started = threading.Event()

        self.create_service(
            ManageLease, '/cell/arbiter/lease', self._on_lease, callback_group=self._cb
        )
        self.create_service(
            Transition, '/cell/arbiter/transition', self._on_transition, callback_group=self._cb
        )
        self.create_service(
            SyncStatus, '/cell/arbiter/sync_status', self._on_sync, callback_group=self._cb
        )
        self.create_service(
            SetForceControl,
            '/cell/arbiter/set_force_control',
            self._on_force,
            callback_group=self._cb,
        )
        self.create_service(
            SetGripper, '/cell/arbiter/set_gripper', self._on_gripper, callback_group=self._cb
        )
        self._motion_srv = ActionServer(
            self,
            ExecuteMotion,
            '/cell/arbiter/execute_motion',
            execute_callback=self._on_execute_motion,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb,
        )

    def publish_status(
        self,
        *,
        packml_state: str = 'IDLE',
        estop_latched: bool = False,
        system_mode: str = 'mock',
    ) -> None:
        msg = ArbiterStatus()
        msg.packml_state = packml_state
        msg.dsr_state = 1
        msg.system_mode = system_mode
        msg.estop_latched = estop_latched
        msg.safe_home_ok = True
        msg.db_synced = True
        msg.scene_synced = True
        msg.joint_deg = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        msg.tcp_pose_mm_deg = [350.0, 10.0, 200.0, 90.0, 180.0, 30.0]
        msg.tcp_pose_valid = True
        msg.force_xyz_n = [0.5, -0.5, -12.0]
        msg.force_mag_n = 12.02
        msg.ext_torque_nm = [0.0] * 6
        msg.gripper_rad = -0.12
        msg.gripper_fresh = True
        self.status_pub.publish(msg)

    def _on_lease(self, req: ManageLease.Request, resp: ManageLease.Response):
        self.lease_ops.append(int(req.op))
        resp.ok = True
        resp.http_equiv_code = 200
        resp.owner_id = req.owner_id
        resp.role = req.role or 'AUTO'
        resp.token = 'tok_auto_123' if req.op != ManageLease.Request.OP_RELEASE else ''
        resp.seq = len(self.lease_ops)
        resp.ttl_sec = req.ttl_sec if req.ttl_sec > 0 else 1.5
        resp.message = 'OK'
        return resp

    def _on_transition(self, req: Transition.Request, resp: Transition.Response):
        self.transitions.append(req.command)
        resp.ok = True
        resp.http_equiv_code = 200
        resp.packml_state = 'EXECUTE' if req.command == 'START_AUTO' else 'IDLE'
        resp.message = f'transitioned:{req.command}'
        return resp

    def _on_sync(self, req: SyncStatus.Request, resp: SyncStatus.Response):
        self.sync_calls.append({
            'db_synced': req.db_synced,
            'scene_synced': req.scene_synced,
            'interrupted_block_json': req.interrupted_block_json,
        })
        resp.ok = True
        resp.message = 'synced'
        return resp

    def _on_force(self, req: SetForceControl.Request, resp: SetForceControl.Response):
        self.force_calls.append(bool(req.enable))
        resp.ok = True
        resp.http_equiv_code = 200
        resp.message = f'force:{req.enable}'
        return resp

    def _on_gripper(self, req: SetGripper.Request, resp: SetGripper.Response):
        self.gripper_calls.append(int(req.action))
        resp.ok = True
        resp.http_equiv_code = 200
        resp.finger_rad = 0.25 if req.action == SetGripper.Request.ACTION_OPEN else -0.15
        resp.gripper_fresh = True
        resp.message = 'gripper_ok'
        return resp

    def _on_execute_motion(self, goal_handle: Any):
        self.motion_started.set()
        delay = self.motion_delay_sec
        if delay > 0.0:
            deadline = time.monotonic() + delay
            while time.monotonic() < deadline:
                if goal_handle.is_cancel_requested:
                    self.motion_cancelled.set()
                    goal_handle.canceled()
                    res = ExecuteMotion.Result()
                    res.ok = False
                    res.error_code = 'CANCELLED'
                    res.message = 'motion cancelled'
                    res.final_pose = list(goal_handle.request.target_pose)
                    return res
                time.sleep(0.02)

        goal_handle.succeed()
        res = ExecuteMotion.Result()
        res.ok = True
        res.http_equiv_code = 200
        res.message = 'motion_done'
        res.final_pose = list(goal_handle.request.target_pose)
        return res


def test_ros2_gateway_adapter_end_to_end():
    ctx = Context()
    rclpy.init(context=ctx)
    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    mock_srv = _MockArbiterNode(context=ctx)
    client_node = Node('test_adapter_client', context=ctx)

    status_events: List[Dict[str, Any]] = []
    abort_events: List[Dict[str, Any]] = []
    abort_ev = threading.Event()

    def _on_status(st: Dict[str, Any]) -> None:
        status_events.append(st)

    def _on_abort(st: Dict[str, Any]) -> None:
        abort_events.append(st)
        abort_ev.set()

    adapter = Ros2GatewayAdapter(
        client_node,
        owner='block_fsm_test',
        lease_ttl_sec=0.6,
        service_timeout_sec=5.0,
        motion_timeout_sec=10.0,
        on_status_callback=_on_status,
        on_abort_callback=_on_abort,
    )

    executor.add_node(mock_srv)
    executor.add_node(client_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # 1) Status cache mapping
        mock_srv.publish_status(packml_state='IDLE', estop_latched=False, system_mode='real')
        assert adapter.wait_for_status(timeout_sec=5.0)
        st = adapter.status()
        assert st['packml_state'] == 'IDLE'
        assert st['dsr_state'] == 1
        assert st['system'] == 'real'
        assert st['estop_latched'] is False
        assert st['safe_home_ok'] is True
        assert st['db_synced'] is True
        assert st['scene_synced'] is True
        assert st['q'] == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        assert st['posx'] == [350.0, 10.0, 200.0, 90.0, 180.0, 30.0]
        assert st['gripper_rad'] == pytest.approx(-0.12, abs=1e-5)
        assert st['gripper_fresh'] is True
        assert st['force'] == [0.5, -0.5, -12.0]
        assert st['force_mag'] == pytest.approx(12.02, abs=1e-5)
        assert len(abort_events) == 0

        # 2) Immediate on_abort_callback when ABORTED / estop_latched
        mock_srv.publish_status(packml_state='ABORTED', estop_latched=True)
        assert abort_ev.wait(timeout=3.0), 'on_abort_callback was not triggered'
        assert abort_events[-1]['packml_state'] == 'ABORTED'
        assert abort_events[-1]['estop_latched'] is True
        ok_chk, _ = adapter.check_auto_ok()
        assert ok_chk is False

        # Restore IDLE
        mock_srv.publish_status(packml_state='IDLE', estop_latched=False)

        # 3) Lease acquire + heartbeat renew + release
        acq = adapter.acquire_auto_lease(ttl_sec=0.45)
        assert acq.ok is True
        assert adapter.lease_token == 'tok_auto_123'
        # Wait enough for at least one OP_RENEW heartbeat (ttl / 3 = 0.15s)
        time.sleep(0.35)
        assert ManageLease.Request.OP_ACQUIRE in mock_srv.lease_ops
        assert ManageLease.Request.OP_RENEW in mock_srv.lease_ops

        rel = adapter.release_auto_lease()
        assert rel.ok is True
        assert adapter.lease_token == ''
        assert ManageLease.Request.OP_RELEASE in mock_srv.lease_ops

        # 4) Transition
        tr = adapter.transition('START_AUTO', reason='unit_test')
        assert tr.ok is True
        assert tr.data['packml_state'] == 'EXECUTE'
        assert 'START_AUTO' in mock_srv.transitions

        # 5) report_sync_status
        sr = adapter.report_sync_status(True, False, {'order': 3, 'id': 'b3'})
        assert sr.ok is True
        assert len(mock_srv.sync_calls) == 1
        assert mock_srv.sync_calls[0]['db_synced'] is True
        assert mock_srv.sync_calls[0]['scene_synced'] is False
        assert json.loads(mock_srv.sync_calls[0]['interrupted_block_json']) == {
            'order': 3,
            'id': 'b3',
        }

        # 6) force_control & gripper
        fc_on = adapter.force_control(
            enable=True,
            f_target=[0, 0, -15, 0, 0, 0],
            f_dir=[0, 0, 1, 0, 0, 0],
            stiffness=[3000, 3000, 500, 200, 200, 200],
        )
        fc_off = adapter.force_control(enable=False)
        assert fc_on.ok is True and fc_off.ok is True
        assert mock_srv.force_calls == [True, False]

        g_open = adapter.gripper('open')
        g_close = adapter.gripper('close')
        assert g_open.ok is True and g_close.ok is True
        assert mock_srv.gripper_calls == [
            SetGripper.Request.ACTION_OPEN,
            SetGripper.Request.ACTION_CLOSE,
        ]

        # 7) move_line Action (normal)
        mock_srv.motion_delay_sec = 0.0
        mv = adapter.move_line([410.0, 20.0, 180.0, 0.0, 180.0, 30.0])
        assert mv.ok is True
        assert mv.data['final_pose'] == [410.0, 20.0, 180.0, 0.0, 180.0, 30.0]

        # 8) move_line Action + cancel_active_motion()
        mock_srv.motion_delay_sec = 5.0
        mock_srv.motion_started.clear()
        mock_srv.motion_cancelled.clear()
        res_box: Dict[str, Any] = {}

        def _run_slow_move() -> None:
            res_box['res'] = adapter.move_line([420.0, 30.0, 190.0, 0.0, 180.0, 30.0])

        th = threading.Thread(target=_run_slow_move, daemon=True)
        th.start()
        assert mock_srv.motion_started.wait(timeout=3.0), 'Slow motion did not start'
        assert adapter.cancel_active_motion(timeout_sec=3.0) is True
        th.join(timeout=5.0)
        assert not th.is_alive()
        assert mock_srv.motion_cancelled.is_set()
        assert res_box['res'].ok is False
    finally:
        adapter.shutdown()
        executor.shutdown()
        mock_srv.destroy_node()
        client_node.destroy_node()
        rclpy.shutdown(context=ctx)
        spin_thread.join(timeout=2.0)


# ---------------------------------------------------------------------------
# 4. CellLifecycleManager Ordered Startup / Reverse Shutdown Test
# ---------------------------------------------------------------------------

class _MockLifecycleNode(Node):
    def __init__(self, node_name: str, log: List[str], *, context: Context):
        super().__init__(node_name, context=context)
        self._state = State.PRIMARY_STATE_UNCONFIGURED
        self._log = log
        self._name = node_name
        self.create_service(GetState, f'/{node_name}/get_state', self._on_get)
        self.create_service(ChangeState, f'/{node_name}/change_state', self._on_change)

    def _on_get(self, _req: GetState.Request, resp: GetState.Response):
        resp.current_state.id = self._state
        return resp

    def _on_change(self, req: ChangeState.Request, resp: ChangeState.Response):
        tid = req.transition.id
        if tid == LcTransition.TRANSITION_CONFIGURE and self._state == State.PRIMARY_STATE_UNCONFIGURED:
            self._state = State.PRIMARY_STATE_INACTIVE
            self._log.append(f'{self._name}:CONFIGURE')
            resp.success = True
        elif tid == LcTransition.TRANSITION_ACTIVATE and self._state == State.PRIMARY_STATE_INACTIVE:
            self._state = State.PRIMARY_STATE_ACTIVE
            self._log.append(f'{self._name}:ACTIVATE')
            resp.success = True
        elif tid == LcTransition.TRANSITION_DEACTIVATE and self._state == State.PRIMARY_STATE_ACTIVE:
            self._state = State.PRIMARY_STATE_INACTIVE
            self._log.append(f'{self._name}:DEACTIVATE')
            resp.success = True
        else:
            resp.success = False
        return resp


def test_cell_lifecycle_manager_order():
    ctx = Context()
    rclpy.init(context=ctx)
    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    log: List[str] = []

    arb = _MockLifecycleNode('m0609_arbiter_node', log, context=ctx)
    fsm = _MockLifecycleNode('block_fsm_node', log, context=ctx)
    station_pub_node = Node('mock_station_pub', context=ctx)
    qos_tl = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    station_pub_node.create_publisher(StationConfig, '/cell/station/config', qos_tl)

    mgr = CellLifecycleManager(context=ctx, service_timeout_sec=5.0)

    for n in (arb, fsm, station_pub_node, mgr):
        executor.add_node(n)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        assert mgr.startup_sequence(timeout_sec=5.0) is True
        assert log == [
            'm0609_arbiter_node:CONFIGURE',
            'm0609_arbiter_node:ACTIVATE',
            'block_fsm_node:CONFIGURE',
            'block_fsm_node:ACTIVATE',
        ]
        assert mgr.shutdown_sequence(timeout_sec=5.0) is True
        assert log[-2:] == [
            'block_fsm_node:DEACTIVATE',
            'm0609_arbiter_node:DEACTIVATE',
        ]
    finally:
        executor.shutdown()
        for n in (arb, fsm, station_pub_node, mgr):
            n.destroy_node()
        rclpy.shutdown(context=ctx)
        spin_thread.join(timeout=2.0)


def test_station_loader_v2_list_format_and_override(tmp_path):
    """m0609_monitor station.yaml v2(points/lanes list) 포맷 로드 및 override 호환성 검증."""
    import yaml

    station_file = tmp_path / 'station.yaml'
    v2_data = {
        'version': 2,
        'board_frame': {
            'mode': 'software_mapper',
            'plate_top_z_mm': -9.5,
        },
        'points': [
            {'id': 'p00', 'group': 'board_ref', 'pose': [300.0, -180.0, 45.0, 0.0, 180.0, 0.0]},
            {'id': 'p_x', 'group': 'board_ref', 'pose': [650.0, -180.0, 45.0, 0.0, 180.0, 0.0]},
            {'id': 'p_y', 'group': 'board_ref', 'pose': [300.0, 170.0, 45.0, 0.0, 180.0, 0.0]},
            {
                'id': 'lane_1',
                'group': 'feeder',
                'pose': [380.0, -260.0, 46.0, 144.0, 177.0, 176.0],
                'meta': {'block_type': '2x2', 'color': 'red', 'top_z_range': [5.0, 65.0]},
            },
            {
                'id': 'regrasp_1',
                'group': 'regrasp',
                'pose': [459.0, 232.0, 47.0, 16.0, -178.0, 47.0],
                'meta': {'for': ['3x2', 'slope']},
            },
        ],
        'lanes': [
            {
                'id': 'lane_1',
                'block_type': '2x2',
                'color': 'red',
                'pose': [380.0, -260.0, 46.0, 144.0, 177.0, 176.0],
            },
            {
                'id': 'lane_2',
                'block_type': '3x2',
                'color': 'blue',
                'pose': [420.0, -260.0, 46.0, 144.0, 177.0, 176.0],
            },
        ],
    }
    station_file.write_text(yaml.safe_dump(v2_data, sort_keys=False), encoding='utf-8')
    rules_file = tmp_path / 'rules.json'
    rules_file.write_text('{}', encoding='utf-8')
    rcfg_file = tmp_path / 'rcfg.json'
    rcfg_file.write_text(
        json.dumps({
            'lanes': {
                '2x2/red': {
                    'pick': [1.0, 2.0, 3.0, 0.0, 180.0, 0.0],
                    'place_off': {'tool': [1.0, 0.0]},
                }
            }
        }),
        encoding='utf-8',
    )

    loader = StationLoader(
        station_path=station_file,
        rules_path=rules_file,
        robot_config_path=rcfg_file,
    )

    # 1) board_ref points 추출 검증
    bx0, by0, _ = loader.board_transform.board_to_base_mm(0.0, 0.0, 0.0)
    assert bx0 == pytest.approx(300.0)
    assert by0 == pytest.approx(-180.0)
    assert loader.board_transform.plate_top_z_mm == pytest.approx(-9.5)

    # 2) lanes list + feeder points 추출 및 robot_config place_off 병합 유지 검증
    red_pick = loader.get_lane_pick_pose('2x2', 'red')
    assert red_pick is not None
    assert red_pick[0] == pytest.approx(380.0)
    blue_pick = loader.get_lane_pick_pose('3x2', 'blue')
    assert blue_pick is not None
    assert blue_pick[0] == pytest.approx(420.0)
    assert loader.lane_place_offset_mm('2x2', 'red', 0.0) == pytest.approx((-1.0, 0.0))

    # 3) regrasp point 추출 검증
    rg = loader.get_regrasp_pose()
    assert rg is not None
    assert rg[0] == pytest.approx(459.0)

    # 4) apply_station_override로 v2 list 포맷 갱신 검증
    loader.apply_station_override(
        {
            'points': [
                {'id': 'p00', 'group': 'board_ref', 'pose': [310.0, -175.0, 45.0, 0.0, 180.0, 0.0]},
                {'id': 'p_x', 'group': 'board_ref', 'pose': [660.0, -175.0, 45.0, 0.0, 180.0, 0.0]},
                {'id': 'p_y', 'group': 'board_ref', 'pose': [310.0, 175.0, 45.0, 0.0, 180.0, 0.0]},
            ],
            'lanes': [
                {'id': 'lane_1', 'block_type': '2x2', 'color': 'red', 'pose': [390.0, -255.0, 46.0, 144.0, 177.0, 176.0]},
            ],
        },
        plate_top_z_mm=-8.0,
    )
    bx1, _, _ = loader.board_transform.board_to_base_mm(0.0, 0.0, 0.0)
    assert bx1 == pytest.approx(310.0)
    assert loader.board_transform.plate_top_z_mm == pytest.approx(-8.0)
    assert loader.get_lane_pick_pose('2x2', 'red')[0] == pytest.approx(390.0)
