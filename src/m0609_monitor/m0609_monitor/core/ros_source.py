"""ROS 2에서 값을 받아 Store에 넣는다. 읽기 전용: 로봇을 움직이는 서비스는 호출하지 않는다."""
import threading
import time

import rclpy
from dsr_msgs2.msg import RobotDisconnection, RobotError
from dsr_msgs2.srv import (GetCurrentPosx, GetCurrentTcp, GetExternalTorque, GetRobotMode,
                           GetRobotSpeedMode, GetRobotState, GetRobotSystem, GetToolForce)
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from sensor_msgs.msg import JointState

from .nodes import NodeWatcher


class Poller:
    """서비스를 주기적으로 부른다. 응답이 오기 전에는 다시 부르지 않는다.

    movej/movel(동기)이 실행되는 동안 드라이버는 다른 서비스에 답하지 않으므로,
    요청을 쌓지 않고 기다린다.
    """
    DROP_SEC = 60.0

    def __init__(self, node, srv_type, name, hz, on_result, on_metric=None):
        self.node, self.srv_type, self.on_result, self.on_metric = node, srv_type, on_result, on_metric
        self.client = node.create_client(srv_type, name)
        self.pending, self.sent = None, 0.0
        node.create_timer(1.0 / hz, self.tick)

    def tick(self):
        if self.pending is not None:
            if self.client.service_is_ready() and time.monotonic() - self.sent < self.DROP_SEC:
                return
            self.client.remove_pending_request(self.pending)
            self.pending = None
            if self.on_metric is not None:
                self.on_metric(False, None)
        if not self.client.service_is_ready():
            return
        self.sent = time.monotonic()
        fut = self.pending = self.client.call_async(self.srv_type.Request())
        fut.add_done_callback(self.done)

    def done(self, fut):
        if fut is not self.pending:
            return
        self.pending = None
        rtt_ms = (time.monotonic() - self.sent) * 1000.0
        try:
            res = fut.result()
            if res is not None and res.success:
                if self.on_metric is not None:
                    self.on_metric(True, rtt_ms)
                self.on_result(res)
            elif self.on_metric is not None:
                self.on_metric(False, None)
        except Exception as e:
            if self.on_metric is not None:
                self.on_metric(False, None)
            self.node.get_logger().warn(f'{self.srv_type.__name__}: {e}', throttle_duration_sec=5.0)


class RosSource:
    def __init__(self, store, cfg):
        self.store, self.cfg = store, cfg
        rclpy.init(args=None)
        self.node = rclpy.create_node(cfg.get('node_name', 'm0609_monitor'), namespace=cfg['namespace'])
        n, hz = self.node, cfg['poll_hz']
        n.create_subscription(JointState, 'joint_states', lambda m: store.on_joints(m.name, m.position), 10)
        n.create_subscription(JointState, 'gripper_joint_states', lambda m: store.on_joints(m.name, m.position), 10)
        n.create_subscription(RobotError, 'error', lambda m: store.on_alarm(
            m.level, m.group, m.code, (m.msg1, m.msg2, m.msg3)), 10)
        n.create_subscription(RobotDisconnection, 'robot_disconnection', lambda m: store.on_disconnected(), 10)

        # 서비스 요청값은 기본값(ref=0: 베이스 좌표계)을 쓴다
        self.poll(GetRobotState, 'system/get_robot_state', hz['state'], lambda r: store.on_state(r.robot_state))
        self.poll(GetToolForce, 'aux_control/get_tool_force', hz['force'], lambda r: store.on_force(r.tool_force))
        self.poll(GetExternalTorque, 'aux_control/get_external_torque', hz['force'],
                  lambda r: store.on_ext_torque(r.ext_torque))
        self.poll(GetCurrentPosx, 'aux_control/get_current_posx', hz['posx'],
                  lambda r: r.task_pos_info and store.on_posx(r.task_pos_info[0].data))
        self.poll(GetRobotSystem, 'system/get_robot_system', hz['info'], lambda r: store.on_system(r.robot_system))
        self.poll(GetCurrentTcp, 'tcp/get_current_tcp', hz['info'], lambda r: store.on_info(tcp_name=r.info))
        self.poll(GetRobotMode, 'system/get_robot_mode', hz['info'], lambda r: store.on_info(mode=r.robot_mode))
        self.poll(GetRobotSpeedMode, 'system/get_robot_speed_mode', hz['info'],
                  lambda r: store.on_info(speed_mode=r.speed_mode))

        # 다른 PC에서 실행한 프로그램도 디스커버리 서버를 통해 노드로 보인다
        self.watch = NodeWatcher(n.get_fully_qualified_name())
        n.create_timer(cfg.get('node_scan_sec', 2.0), self._scan_nodes)

    def _scan_nodes(self):
        try:
            names = [f"{ns.rstrip('/')}/{nm}" for nm, ns in self.node.get_node_names_and_namespaces()]
        except Exception as e:
            self.node.get_logger().warn(f'노드 목록: {e}', throttle_duration_sec=30.0)
            return
        self.store.on_nodes(*self.watch.update(names))

    # ---- 추가 모듈이 쓰는 함수 --------------------------------------------
    def poll(self, srv_type, name, hz, on_result):
        """드라이버 서비스를 hz 주기로 조회한다. name은 컨트롤러 이름 뒤의 경로."""
        Poller(self.node, srv_type, f"{self.cfg['controller']}/{name}", hz, on_result,
               on_metric=self.store.on_poll_metric)

    def subscribe(self, msg_type, topic, key):
        """토픽을 구독해 최신 메시지를 snapshot.extra[key]에 넣는다."""
        self.node.create_subscription(msg_type, topic, lambda m: self.store.set_extra(key, m), 10)

    def start(self):
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except (ExternalShutdownException, Exception) as e:
            if rclpy.ok():
                self.node.get_logger().error(f'수신 중단: {e}')

    def stop(self):
        if rclpy.ok():
            rclpy.shutdown()
        self.thread.join(timeout=2.0)
