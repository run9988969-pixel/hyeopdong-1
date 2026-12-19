"""ROS 2에서 값을 받아 Store에 넣는다. MultiThreadedExecutor + 안전/IO 콜백그룹 분리 + 폴링 감속 지원."""
import threading
import time

import rclpy
from dsr_msgs2.msg import RobotDisconnection, RobotError
from dsr_msgs2.srv import (GetCurrentPosx, GetCurrentTcp, GetExternalTorque, GetRobotMode,
                           GetRobotSpeedMode, GetRobotState, GetRobotSystem, GetToolForce)
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from .nodes import NodeWatcher


class Poller:
    """서비스를 주기적으로 부른다. 응답이 오기 전에는 다시 부르지 않으며, 감속 모드(1 Hz)를 지원한다."""
    DROP_SEC = 5.0

    def __init__(self, node, srv_type, name, hz, on_result, on_metric=None,
                 callback_group=None, non_essential: bool = False, skip_if=None):
        self.node, self.srv_type, self.on_result, self.on_metric = node, srv_type, on_result, on_metric
        self.non_essential = bool(non_essential)
        self.skip_if = skip_if
        self.min_interval_sec = 0.0
        self.last_done = 0.0
        self.client = node.create_client(srv_type, name, callback_group=callback_group)
        self.pending, self.sent = None, 0.0
        node.create_timer(1.0 / hz, self.tick, callback_group=callback_group)

    def tick(self):
        if self.skip_if is not None and self.skip_if():
            return
        now = time.monotonic()
        if self.min_interval_sec > 0.0 and (now - self.last_done) < self.min_interval_sec:
            return
        if self.pending is not None:
            if self.client.service_is_ready() and now - self.sent < self.DROP_SEC:
                return
            self.client.remove_pending_request(self.pending)
            self.pending = None
            if self.on_metric is not None:
                self.on_metric(False, None)
        if not self.client.service_is_ready():
            return
        self.sent = now
        fut = self.pending = self.client.call_async(self.srv_type.Request())
        fut.add_done_callback(self.done)

    def done(self, fut):
        if fut is not self.pending:
            return
        self.pending = None
        now = time.monotonic()
        self.last_done = now
        rtt_ms = (now - self.sent) * 1000.0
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
        self.safety_cb_group = MutuallyExclusiveCallbackGroup()
        self.io_cb_group = ReentrantCallbackGroup()
        self._pollers = []
        self._state_listeners = []
        self._alarm_listeners = []
        self._disconnect_listeners = []
        self._last_rt_force = 0.0
        self._last_rt_torque = 0.0
        self._rt_fallback_sec = float(cfg.get('rt_fallback_sec', 2.0))

        n, hz = self.node, cfg['poll_hz']
        n.create_subscription(
            JointState, 'joint_states',
            lambda m: store.on_joints(m.name, m.position), 10, callback_group=self.io_cb_group,
        )
        n.create_subscription(
            JointState, 'gripper_joint_states',
            lambda m: store.on_joints(m.name, m.position), 10, callback_group=self.io_cb_group,
        )
        n.create_subscription(
            RobotError, 'error', self._on_error, 10, callback_group=self.safety_cb_group,
        )
        n.create_subscription(
            RobotDisconnection, 'robot_disconnection', self._on_disconnection, 10,
            callback_group=self.safety_cb_group,
        )
        # RT 토픽 구독 (dsr_controller2: use_rt_topic_pub=true 시 절대 경로 /rt_topic/<key> 로 발행)
        # 수신 중에는 서비스 폴링을 건너뛰어 모션 중 DRFL 단일 콜백 그룹 경합을 피한다.
        n.create_subscription(
            Float64MultiArray, '/rt_topic/external_tcp_force',
            self._on_rt_force, 10, callback_group=self.io_cb_group,
        )
        n.create_subscription(
            Float64MultiArray, '/rt_topic/external_joint_torque',
            self._on_rt_torque, 10, callback_group=self.io_cb_group,
        )

        # 상태 폴링은 safety_cb_group, 비필수 폴링은 io_cb_group + 감속 대상
        self.poll(GetRobotState, 'system/get_robot_state', hz['state'], self._on_robot_state,
                  callback_group=self.safety_cb_group, non_essential=False)
        self.poll(GetToolForce, 'aux_control/get_tool_force', hz['force'], lambda r: store.on_force(r.tool_force),
                  callback_group=self.io_cb_group, non_essential=True,
                  skip_if=lambda: (time.monotonic() - self._last_rt_force) < self._rt_fallback_sec)
        self.poll(GetExternalTorque, 'aux_control/get_external_torque', hz['force'],
                  lambda r: store.on_ext_torque(r.ext_torque),
                  callback_group=self.io_cb_group, non_essential=True,
                  skip_if=lambda: (time.monotonic() - self._last_rt_torque) < self._rt_fallback_sec)
        self.poll(GetCurrentPosx, 'aux_control/get_current_posx', hz['posx'],
                  lambda r: r.task_pos_info and store.on_posx(r.task_pos_info[0].data),
                  callback_group=self.io_cb_group, non_essential=True)
        self.poll(GetRobotSystem, 'system/get_robot_system', hz['info'], lambda r: store.on_system(r.robot_system),
                  callback_group=self.io_cb_group, non_essential=True)
        self.poll(GetCurrentTcp, 'tcp/get_current_tcp', hz['info'], lambda r: store.on_info(tcp_name=r.info),
                  callback_group=self.io_cb_group, non_essential=True)
        self.poll(GetRobotMode, 'system/get_robot_mode', hz['info'], lambda r: store.on_info(mode=r.robot_mode),
                  callback_group=self.io_cb_group, non_essential=True)
        self.poll(GetRobotSpeedMode, 'system/get_robot_speed_mode', hz['info'],
                  lambda r: store.on_info(speed_mode=r.speed_mode),
                  callback_group=self.io_cb_group, non_essential=True)

        self.watch = NodeWatcher(n.get_fully_qualified_name())
        n.create_timer(cfg.get('node_scan_sec', 2.0), self._scan_nodes, callback_group=self.io_cb_group)

    def add_safety_listener(self, *, on_state=None, on_alarm=None, on_disconnect=None):
        if on_state is not None:
            self._state_listeners.append(on_state)
        if on_alarm is not None:
            self._alarm_listeners.append(on_alarm)
        if on_disconnect is not None:
            self._disconnect_listeners.append(on_disconnect)

    def set_poll_throttle(self, throttled: bool):
        """모션/조그/CLEARING 중 비필수 폴링을 1 Hz로 감속해 드라이버 단일 큐 포화를 방지한다."""
        interval = 1.0 if throttled else 0.0
        for p in self._pollers:
            if p.non_essential:
                p.min_interval_sec = interval

    def _on_robot_state(self, res):
        code = int(res.robot_state)
        self.store.on_state(code)
        for fn in list(self._state_listeners):
            try:
                fn(code)
            except Exception:
                pass

    def _on_error(self, msg):
        params = (msg.msg1, msg.msg2, msg.msg3)
        self.store.on_alarm(msg.level, msg.group, msg.code, params)
        for fn in list(self._alarm_listeners):
            try:
                fn(int(msg.level), int(msg.group), int(msg.code), params)
            except Exception:
                pass

    def _on_rt_force(self, msg):
        if len(msg.data) >= 6:
            self._last_rt_force = time.monotonic()
            self.store.on_force(list(msg.data[:6]))

    def _on_rt_torque(self, msg):
        if len(msg.data) >= 6:
            self._last_rt_torque = time.monotonic()
            self.store.on_ext_torque(list(msg.data[:6]))

    def _on_disconnection(self, _msg):
        self.store.on_disconnected()
        for fn in list(self._disconnect_listeners):
            try:
                fn()
            except Exception:
                pass

    def _scan_nodes(self):
        try:
            names = [f"{ns.rstrip('/')}/{nm}" for nm, ns in self.node.get_node_names_and_namespaces()]
        except Exception as e:
            self.node.get_logger().warn(f'노드 목록: {e}', throttle_duration_sec=30.0)
            return
        self.store.on_nodes(*self.watch.update(names))

    # ---- 추가 모듈이 쓰는 함수 --------------------------------------------
    def poll(self, srv_type, name, hz, on_result, *, callback_group=None, non_essential: bool = False, skip_if=None):
        """드라이버 서비스를 hz 주기로 조회한다. name은 컨트롤러 이름 뒤의 경로."""
        p = Poller(
            self.node, srv_type, f"{self.cfg['controller']}/{name}", hz, on_result,
            on_metric=self.store.on_poll_metric,
            callback_group=callback_group or self.io_cb_group,
            non_essential=non_essential,
            skip_if=skip_if,
        )
        self._pollers.append(p)
        return p

    def subscribe(self, msg_type, topic, key):
        """토픽을 구독해 최신 메시지를 snapshot.extra[key]에 넣는다."""
        self.node.create_subscription(
            msg_type, topic, lambda m: self.store.set_extra(key, m), 10, callback_group=self.io_cb_group,
        )

    def start(self):
        # ROS 2 Jazzy rclpy MultiThreadedExecutor 100Hz GIL 스핀 버그 회피 (모든 콜백은 비차단 async)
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
