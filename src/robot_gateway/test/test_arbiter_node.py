"""ROS 2 Native ArbiterLifecycleNode & Ros2GatewayProxy 통합 테스트."""
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from hyeopdong_interfaces.action import ExecuteMotion
from hyeopdong_interfaces.srv import ManageLease

from robot_gateway.arbiter_node import ArbiterLifecycleNode
from robot_gateway.backends.mock_backend import FaultInjectableMockBackend
from robot_gateway.gateway import RobotGateway
from robot_gateway.ros2_proxy import Ros2GatewayProxy


@pytest.fixture
def ros_arbiter_env():
    """격리된 rclpy Context + MultiThreadedExecutor + ArbiterLifecycleNode + 클라이언트 노드."""
    ctx = rclpy.context.Context()
    rclpy.init(args=None, context=ctx)

    backend = FaultInjectableMockBackend()
    gateway = RobotGateway(backend)
    arbiter = ArbiterLifecycleNode(
        'test_arbiter_node',
        mock=True,
        gateway=gateway,
        context=ctx,
    )
    client_node = rclpy.create_node('test_arbiter_client', context=ctx)

    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    executor.add_node(arbiter)
    executor.add_node(client_node)

    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    try:
        yield {
            'ctx': ctx,
            'backend': backend,
            'gateway': gateway,
            'arbiter': arbiter,
            'client_node': client_node,
            'executor': executor,
        }
    finally:
        try:
            arbiter.trigger_shutdown()
        except Exception:
            pass
        try:
            executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            client_node.destroy_node()
        except Exception:
            pass
        try:
            arbiter.destroy_node()
        except Exception:
            pass
        if rclpy.ok(context=ctx):
            rclpy.shutdown(context=ctx)
        spin_th.join(timeout=2.0)


def _wait_until(predicate, timeout: float = 3.0, interval: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return bool(predicate())


def test_lifecycle_configure_activate_deactivate_and_transient_local(ros_arbiter_env):
    arbiter = ros_arbiter_env['arbiter']
    client_node = ros_arbiter_env['client_node']
    gateway = ros_arbiter_env['gateway']
    ctx = ros_arbiter_env['ctx']
    executor = ros_arbiter_env['executor']

    # 1) configure -> INACTIVE 상태: 서비스 503 거부, 액션 goal 거부
    arbiter.trigger_configure()
    assert arbiter.is_active is False

    proxy = Ros2GatewayProxy(client_node)
    code, ok, rec, msg = proxy.leases.acquire('op1', role='HMI_MANUAL', auth_role='operator')
    assert ok is False and code == 503 and 'not active' in msg.lower()

    res_jog = proxy.step_jog(owner='op1', dx=5.0)
    assert res_jog.ok is False and res_jog.data.get('http_code') == 503

    # 2) activate -> ACTIVE 상태 + TRANSIENT_LOCAL 상태 캐시 수신
    arbiter.trigger_activate()
    assert arbiter.is_active is True
    assert proxy.wait_for_status(timeout=3.0) is True
    assert proxy.packml_state == 'IDLE'
    assert proxy.estop_latched is False
    assert proxy.op_mode == 'manual'

    # 속도 변경 후 늦게 합류하는(late-joining) 프록시도 TRANSIENT_LOCAL로 즉시 최신 상태 수신
    res_spd = proxy.set_speed(owner='op1', percent=42)
    assert res_spd.ok is True
    assert _wait_until(lambda: proxy.speed_pct == 42)

    late_node = rclpy.create_node('test_late_proxy_node', context=ctx)
    executor.add_node(late_node)
    try:
        late_proxy = Ros2GatewayProxy(late_node)
        assert late_proxy.wait_for_status(timeout=3.0) is True
        assert late_proxy.speed_pct == 42
        assert late_proxy.packml_state == 'IDLE'
    finally:
        executor.remove_node(late_node)
        late_node.destroy_node()

    # 3) deactivate -> 안전 정지(E-STOP) + 힘제어 해제 + Lease 회수 + 이후 요청 503
    code, ok, rec, _ = proxy.leases.acquire('op1', role='HMI_MANUAL', auth_role='operator')
    assert ok is True and code == 200
    assert gateway.leases.current is not None

    arbiter.trigger_deactivate()
    assert arbiter.is_active is False
    assert gateway.estop_latched is True
    assert gateway.leases.current is None

    code2, ok2, _, msg2 = proxy.leases.acquire('op2', role='HMI_MANUAL', auth_role='operator')
    assert ok2 is False and code2 == 503 and 'not active' in msg2.lower()


def test_manage_lease_all_six_ops_and_409_conflict(ros_arbiter_env):
    arbiter = ros_arbiter_env['arbiter']
    client_node = ros_arbiter_env['client_node']

    arbiter.trigger_configure()
    arbiter.trigger_activate()
    proxy = Ros2GatewayProxy(client_node)
    assert proxy.wait_for_status(timeout=3.0) is True

    # 1) OP_ACQUIRE
    code, ok, rec, _ = proxy.leases.acquire('op1', role='HMI_MANUAL', auth_role='operator', ttl_sec=20.0)
    assert code == 200 and ok is True and rec is not None and rec.token
    tok1 = rec.token

    # 409 Conflict (다른 사용자가 preempt 없이 획득 시도)
    code_c, ok_c, rec_c, _ = proxy.leases.acquire('op2', role='HMI_MANUAL', auth_role='operator')
    assert code_c == 409 and ok_c is False and rec_c is None

    # 2) OP_VALIDATE
    v_ok, v_rec, reason = proxy.leases.validate(tok1, allowed_lease_roles=('HMI_MANUAL',), touch=True)
    assert v_ok is True and v_rec is not None and reason == 'OK'
    v_bad, _, _ = proxy.leases.validate('wrong_token')
    assert v_bad is False

    # 3) OP_RENEW
    assert proxy.leases.renew(tok1, ttl_sec=25.0) is True
    assert proxy.leases.renew('wrong_token') is False

    # 4) OP_UPGRADE (HMI_MANUAL -> AUTO)
    u_ok, u_rec, _ = proxy.leases.upgrade_role(tok1, 'AUTO', owner_id='fsm_1', ttl_sec=15.0)
    assert u_ok is True and u_rec is not None and u_rec.role == 'AUTO' and u_rec.owner_id == 'fsm_1'
    assert _wait_until(lambda: proxy.op_mode == 'auto' and proxy.auto_owner == 'fsm_1')

    # 5) OP_SET_DEV_MODE
    proxy.leases.dev_enabled = False
    assert _wait_until(lambda: proxy.leases.dev_enabled is False)
    proxy.leases.dev_enabled = True
    assert _wait_until(lambda: proxy.leases.dev_enabled is True)

    # 6) OP_RELEASE
    rel_ok, _, rel_seq = proxy.leases.release(tok1)
    assert rel_ok is True and rel_seq > 0
    assert _wait_until(lambda: proxy.leases.status_dict()['locked'] is False)
    assert proxy.leases.current is None


def test_execute_motion_feedback_cancel_and_estop_abort(ros_arbiter_env):
    arbiter = ros_arbiter_env['arbiter']
    client_node = ros_arbiter_env['client_node']
    backend = ros_arbiter_env['backend']

    arbiter.trigger_configure()
    arbiter.trigger_activate()
    proxy = Ros2GatewayProxy(client_node)
    assert proxy.wait_for_status(timeout=3.0) is True

    # AUTO Lease 획득 (MOVE_LINE caller='auto' 허용)
    res_auto = proxy.acquire_auto_lease(owner='fsm')
    assert res_auto.ok is True
    tok = proxy.leases._last_token

    cb_grp = ReentrantCallbackGroup()
    ac = ActionClient(client_node, ExecuteMotion, '/cell/arbiter/execute_motion', callback_group=cb_grp)
    assert ac.wait_for_server(timeout_sec=3.0) is True

    def _send_and_wait_goal(goal, fb_list=None):
        send_evt = threading.Event()
        send_fut = ac.send_goal_async(
            goal,
            feedback_callback=(lambda fb: fb_list.append(fb.feedback)) if fb_list is not None else None,
        )
        send_fut.add_done_callback(lambda _f: send_evt.set())
        assert send_evt.wait(timeout=3.0) is True
        gh = send_fut.result()
        assert gh is not None and gh.accepted is True
        return gh

    def _get_result(gh, timeout=5.0):
        res_evt = threading.Event()
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(lambda _f: res_evt.set())
        assert res_evt.wait(timeout=timeout) is True
        return res_fut.result().result

    # A) MOVE_LINE 성공 + 피드백 수신
    backend.motion_delay_sec = 0.25
    feedbacks = []
    goal = ExecuteMotion.Goal()
    goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_LINE
    goal.lease_token = tok
    goal.owner_id = 'fsm'
    goal.caller = 'auto'
    goal.target_pose = [400.0, 10.0, 220.0, 140.0, 180.0, 170.0]
    goal.vel = 60.0
    goal.acc = 80.0
    goal.coord_ref = 'base'
    goal.mode = 'abs'

    gh = _send_and_wait_goal(goal, fb_list=feedbacks)
    r_ok = _get_result(gh)
    assert r_ok.ok is True and r_ok.http_equiv_code == 200 and r_ok.error_code == ''
    assert len(feedbacks) >= 1
    assert list(r_ok.final_pose)[:3] == pytest.approx([400.0, 10.0, 220.0], abs=0.1)

    # B) 잘못된 lease_token -> LOCKED_423
    bad_goal = ExecuteMotion.Goal()
    bad_goal.motion_type = ExecuteMotion.Goal.TYPE_MOVE_LINE
    bad_goal.lease_token = 'invalid_token_xyz'
    bad_goal.owner_id = 'fsm'
    bad_goal.caller = 'auto'
    bad_goal.target_pose = [400.0, 10.0, 220.0, 140.0, 180.0, 170.0]
    gh_bad = _send_and_wait_goal(bad_goal)
    r_bad = _get_result(gh_bad)
    assert r_bad.ok is False and r_bad.http_equiv_code == 423 and r_bad.error_code == 'LOCKED_423'

    # C) CancelGoal -> CANCELED (http_equiv_code=499, E-STOP 래치 없음)
    backend.motion_delay_sec = 2.0
    gh_cancel = _send_and_wait_goal(goal)
    time.sleep(0.1)
    cancel_evt = threading.Event()
    cancel_fut = gh_cancel.cancel_goal_async()
    cancel_fut.add_done_callback(lambda _f: cancel_evt.set())
    assert cancel_evt.wait(timeout=3.0) is True
    r_cancel = _get_result(gh_cancel)
    assert r_cancel.ok is False and r_cancel.http_equiv_code == 499 and r_cancel.error_code == 'CANCELED'
    assert proxy.estop_latched is False

    # D) 모션 중 /cell/arbiter/estop -> ABORTED (http_equiv_code=423, estop_latched=True)
    backend.motion_delay_sec = 2.0
    gh_estop = _send_and_wait_goal(goal)
    time.sleep(0.1)
    estop_res = proxy.estop(owner='hmi', reason='mid_motion_test')
    assert estop_res.ok is True
    r_estop = _get_result(gh_estop)
    assert r_estop.ok is False and r_estop.http_equiv_code == 423 and r_estop.error_code == 'ABORTED'
    assert _wait_until(lambda: proxy.estop_latched is True and proxy.packml_state == 'ABORTED')


def test_force_control_gripper_and_sync_status(ros_arbiter_env):
    arbiter = ros_arbiter_env['arbiter']
    client_node = ros_arbiter_env['client_node']
    backend = ros_arbiter_env['backend']
    gateway = ros_arbiter_env['gateway']

    arbiter.trigger_configure()
    arbiter.trigger_activate()
    proxy = Ros2GatewayProxy(client_node)
    assert proxy.wait_for_status(timeout=3.0) is True

    # SetGripper (manual)
    r_close = proxy.gripper(owner='hmi', action='close', caller='manual')
    assert r_close.ok is True and backend.gripper_state == 'close'
    r_open = proxy.gripper(owner='hmi', action='open', caller='manual')
    assert r_open.ok is True and backend.gripper_state == 'open'

    # SetForceControl (enable -> disable)
    r_auto = proxy.acquire_auto_lease(owner='fsm')
    assert r_auto.ok is True
    r_fc_on = proxy.force_control(
        owner='fsm',
        enable=True,
        f_target=[0.0, 0.0, -10.0, 0.0, 0.0, 0.0],
        f_dir=[0, 0, 1, 0, 0, 0],
        stiffness=[3000.0, 3000.0, 1000.0, 200.0, 200.0, 200.0],
        coord_ref='base',
        caller='auto',
    )
    assert r_fc_on.ok is True
    assert _wait_until(lambda: proxy.status()['force_active'] is True and proxy.status()['comp_active'] is True)

    r_fc_off = proxy.force_control(owner='fsm', enable=False, caller='auto')
    assert r_fc_off.ok is True
    assert _wait_until(lambda: proxy.status()['force_active'] is False and proxy.status()['comp_active'] is False)

    # SyncStatus
    r_sync = proxy.sync_status(db_synced=False, scene_synced=True, interrupted_block={'id': 7})
    assert r_sync.ok is True
    assert gateway.packml.db_synced is False
    assert gateway.packml.interrupted_block == {'id': 7}
    assert _wait_until(lambda: proxy.status()['db_synced'] is False and proxy.status()['interrupted_block'] == {'id': 7})

    # Audit log
    audit = proxy.audit_log(limit=10)
    assert isinstance(audit, list) and len(audit) > 0


def test_jog_command_250ms_watchdog_auto_stop(ros_arbiter_env):
    arbiter = ros_arbiter_env['arbiter']
    client_node = ros_arbiter_env['client_node']
    backend = ros_arbiter_env['backend']

    arbiter.trigger_configure()
    arbiter.trigger_activate()
    proxy = Ros2GatewayProxy(client_node)
    assert proxy.wait_for_status(timeout=3.0) is True

    # Hold-to-run 조그 시작
    proxy.jog_hold(owner='hmi', axis=6, ref=0, speed_pct=25.0, deadman_pressed=True, seq=1, session_key='s1')
    assert _wait_until(lambda: len(backend.jog_calls) >= 1, timeout=2.0)
    assert backend.jog_stop_count == 0

    # 250ms 이상 하트비트 중단 -> 20 Hz 워치독 타이머가 자동 정지 호출
    assert _wait_until(lambda: backend.jog_stop_count >= 1, timeout=1.5)
