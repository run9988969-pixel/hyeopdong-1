"""원자적 힘 제어 프리미티브 3종(force_down · wiggle_place · slide_to) 단위/통합 테스트."""
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor

from robot_gateway import RobotGateway
from robot_gateway.arbiter_node import ArbiterLifecycleNode
from robot_gateway.backends.mock_backend import FaultInjectableMockBackend
from robot_gateway.ros2_proxy import Ros2GatewayProxy


def test_force_down_normal_bias_timeout_and_false_trigger():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True

    # 1) 정상 접촉: Z 하강 + force/comp 자동 해제
    z0 = backend.pose[2]
    r = gw.force_down(owner='fsm', push_n=8.0, threshold_n=6.0, hold_sec=0.1, min_travel_mm=1.0)
    assert r.ok is True
    assert r.data['condition_met'] is True
    assert r.data['contact_z_mm'] < z0 - 1.0
    assert backend.force_active is False and backend.comp_active is False
    assert gw.force_active is False and gw.comp_active is False

    # 2) 초기 바이어스 > 10N -> FORCE_BIAS 실패
    backend.force_down_bias_n = 12.5
    r_bias = gw.force_down(owner='fsm', push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r_bias.ok is False
    assert r_bias.data.get('error_code') == 'FORCE_BIAS'
    backend.force_down_bias_n = 0.0

    # 3) 최소 이동량 미달 -> FORCE_FALSE_TRIGGER
    backend.force_down_z_override = backend.pose[2] - 0.2
    r_ft = gw.force_down(owner='fsm', push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r_ft.ok is False
    assert r_ft.data.get('error_code') == 'FORCE_FALSE_TRIGGER'
    backend.force_down_z_override = None

    # 4) 타임아웃 -> FORCE_TIMEOUT + force 해제 보장
    backend.force_down_timeout = True
    r_to = gw.force_down(owner='fsm', push_n=8.0, threshold_n=6.0)
    assert r_to.ok is False
    assert r_to.data.get('error_code') == 'FORCE_TIMEOUT'
    assert backend.force_active is False and backend.comp_active is False


def test_wiggle_place_and_slide_to_normal_and_estop_cleanup():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True

    # 1) wiggle_place 맞물림 성공
    r_w = gw.wiggle_place(owner='fsm', target_z_max_mm=100.0, push_n=20.0)
    assert r_w.ok is True
    assert r_w.data['condition_met'] is True
    assert r_w.data['contact_z_mm'] <= 100.0
    assert backend.force_active is False and backend.comp_active is False

    # 2) wiggle_place 미맞물림 (ok=True, condition_met=False)
    backend.wiggle_engaged = False
    r_w2 = gw.wiggle_place(owner='fsm', target_z_max_mm=100.0, push_n=20.0)
    assert r_w2.ok is True
    assert r_w2.data['condition_met'] is False
    backend.wiggle_engaged = True

    # 3) slide_to 측면 접촉 정지 (condition_met=True)
    backend.slide_hit = True
    r_s = gw.slide_to(owner='fsm', target_pose_base=[400.0, 20.0, 100.0, 0.0, 180.0, 0.0])
    assert r_s.ok is True
    assert r_s.data['condition_met'] is True
    assert backend.force_active is False and backend.comp_active is False

    # 4) 실행 중 E-STOP -> 즉시 중단 및 힘/순응 해제 보장
    backend.motion_delay_sec = 0.6
    box = {}
    t = threading.Thread(
        target=lambda: box.setdefault('res', gw.force_down(owner='fsm', push_n=15.0, threshold_n=10.0)),
        daemon=True,
    )
    t.start()
    time.sleep(0.08)
    gw.estop(owner='hmi', reason='force_test_estop')
    t.join(timeout=2.0)
    assert box['res'].ok is False
    assert backend.force_active is False and backend.comp_active is False
    assert gw.force_active is False and gw.comp_active is False


def test_ros2_execute_motion_force_primitives_e2e():
    ctx = rclpy.context.Context()
    rclpy.init(context=ctx)
    backend = FaultInjectableMockBackend()
    arbiter = ArbiterLifecycleNode(mock=True, backend=backend, context=ctx)
    proxy_node = rclpy.create_node('test_force_proxy', context=ctx)
    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    executor.add_node(arbiter)
    executor.add_node(proxy_node)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()
    try:
        assert arbiter.trigger_configure().name == 'SUCCESS'
        assert arbiter.trigger_activate().name == 'SUCCESS'
        proxy = Ros2GatewayProxy(proxy_node, ctrl_timeout=5.0, motion_timeout=15.0)
        assert proxy.acquire_auto_lease(owner='fsm').ok is True

        r_fd = proxy.force_down(owner='fsm', push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
        assert r_fd.ok is True
        assert r_fd.data['condition_met'] is True
        assert r_fd.data['travel_mm'] >= 1.0

        r_wp = proxy.wiggle_place(owner='fsm', target_z_max_mm=100.0, push_n=20.0)
        assert r_wp.ok is True
        assert r_wp.data['condition_met'] is True

        backend.slide_hit = True
        r_sl = proxy.slide_to(owner='fsm', target_pose_base=[400.0, 20.0, 100.0, 0.0, 180.0, 0.0])
        assert r_sl.ok is True
        assert r_sl.data['condition_met'] is True
        assert backend.force_active is False and backend.comp_active is False
    finally:
        arbiter.trigger_deactivate()
        executor.shutdown()
        arbiter.destroy_node()
        proxy_node.destroy_node()
        rclpy.shutdown(context=ctx)
        spin_th.join(timeout=2.0)
