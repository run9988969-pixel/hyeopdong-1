"""HMI 쓰기 채널 (CommandClient) — 범용 RobotGateway 래퍼.

기본 실행(읽기 전용)에서는 생성하지 않으며, --enable-control 옵션일 때만 활성화된다.
내부적으로 기종 무관 패키지 `robot_gateway`의 RobotGateway + Backend(Doosan/Mock)를 사용한다.
"""
import math

from robot_gateway import CommandResult, RobotGateway
from robot_gateway.arbiter_proxy import RemoteGatewayProxy
from robot_gateway.backends.doosan_backend import DR_QSTOP, DoosanBackend
from robot_gateway.backends.mock_backend import MockBackend

from .robot import ARM

__all__ = ['CommandClient', 'DR_QSTOP']


class CommandClient:
    """로봇 제어 명령 전송 창구 (RobotGateway 기반)."""

    def __init__(self, source, cfg, owner_id='hmi', backend=None, arbiter_url=None, use_ros2_arbiter=False):
        self.source = source
        self.cfg = cfg
        self.owner_id = owner_id
        self.store = getattr(source, 'store', None)
        self.arbiter_url = arbiter_url
        self.use_ros2_arbiter = bool(use_ros2_arbiter)
        node = getattr(source, 'node', None)

        if arbiter_url:
            self._backend = None
            self._is_demo = False
            self.gateway = RemoteGatewayProxy(arbiter_url)
            return

        if self.use_ros2_arbiter and node is not None:
            from robot_gateway.ros2_proxy import Ros2GatewayProxy
            self._backend = None
            self._is_demo = False
            self.gateway = Ros2GatewayProxy(
                node,
                callback_group=getattr(source, 'io_cb_group', None),
            )
            return

        if backend is not None:
            self._backend = backend
            self._is_demo = False
        elif node is not None:
            self._backend = DoosanBackend(
                node,
                controller=cfg['controller'],
                safety_cb_group=getattr(source, 'safety_cb_group', None),
                io_cb_group=getattr(source, 'io_cb_group', None),
                throttle_cb=getattr(source, 'set_poll_throttle', None),
                joint_reader=self._read_store_joints_deg,
            )
            self._is_demo = False
        else:
            self._backend = MockBackend(demo_source=source)
            self._is_demo = True

        self.gateway = RobotGateway(self._backend, on_event=self._log_event)

        # 실기/가상 ROS 소스인 경우에만 드라이버 상태·안전알람·연결끊김 푸시를 게이트웨이에 연결
        # (DemoSource의 30초 장식용 정지 애니메이션은 자동 래치하지 않음)
        if not self._is_demo and hasattr(source, 'add_safety_listener'):
            def _on_state(code):
                if hasattr(self._backend, 'notify_dsr_state'):
                    self._backend.notify_dsr_state(code)
                self.gateway.on_robot_state_sample(code)

            def _on_alarm(level, group, code, params):
                detail = ', '.join(str(p) for p in params if p)
                if hasattr(self._backend, 'notify_error'):
                    self._backend.notify_error(level, group, code, detail)
                self.gateway.on_safety_alarm(level, group, code, params)

            def _on_disconnect():
                self.gateway.on_disconnected()

            source.add_safety_listener(on_state=_on_state, on_alarm=_on_alarm, on_disconnect=_on_disconnect)

    def _read_store_joints_deg(self):
        if self.store is None:
            return None
        with self.store._lock:
            if not all(n in self.store._q for n in ARM):
                return None
            return [math.degrees(float(self.store._q[n])) for n in ARM]

    @property
    def is_demo(self):
        return self._is_demo

    def _log_event(self, level, text):
        if self.store is not None and hasattr(self.store, '_log'):
            with self.store._lock:
                self.store._log(level, text)

    def tick_watchdog(self):
        return self.gateway.tick_watchdog()

    def audit_log(self, limit=30):
        return self.gateway.audit_log(limit=limit)

    def estop(self, owner=None, on_done=None):
        res = self.gateway.estop(owner=owner or self.owner_id)
        if on_done:
            on_done(res.ok, res.message)
        return res.ok, res.message

    def servo_off(self, owner=None):
        res = self.gateway.servo_off(owner=owner or self.owner_id)
        return res.ok, res.message

    def clear_estop(self, owner=None):
        res = self.gateway.clear_estop(owner=owner or self.owner_id)
        return res.ok, res.message

    def transition(self, owner=None, command='', reason=None, moving=False):
        return self.gateway.transition(owner=owner or self.owner_id, command=command, reason=reason, moving=moving)

    def operation_status(self):
        return self.gateway.status()

    def reset_demo_estop(self, owner=None):
        if not self._is_demo:
            return False, '데모 모드에서만 사용할 수 있습니다'
        res = self.gateway.reset_demo_estop(owner=owner or self.owner_id)
        return res.ok, res.message

    def reset_safety(self, owner=None, robot_state=None):
        res = self.gateway.reset_safety(owner=owner or self.owner_id, robot_state=robot_state)
        return res.ok, res.message

    def step_jog(self, owner=None, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base',
                 drx=0.0, dry=0.0):
        res = self.gateway.step_jog(
            owner=owner or self.owner_id, dx=dx, dy=dy, dz=dz,
            drx=drx, dry=dry, drz=drz, vel=vel, coord_ref=coord_ref)
        return res.ok, res.message, res.data

    def jog_hold(self, owner=None, *, axis=6, ref=0, speed_pct=20.0, deadman_pressed=False, seq=0, session_key=None):
        res = self.gateway.jog_hold(
            owner=owner or self.owner_id,
            axis=axis, ref=ref, speed_pct=speed_pct,
            deadman_pressed=deadman_pressed, seq=seq, session_key=session_key,
        )
        return res.ok, res.message, res.data

    def retract_z(self, owner=None, dz=50.0, vel=30.0):
        res = self.gateway.retract_z(owner=owner or self.owner_id, dz=dz, vel=vel)
        return res.ok, res.message, res.data

    def move_home(self, owner=None, current_z=None, safe_z=120.0, vel_j=25.0):
        res = self.gateway.move_home(
            owner=owner or self.owner_id, current_z=current_z, safe_z=safe_z, vel_j=vel_j)
        return res.ok, res.message

    def gripper(self, owner=None, action='open'):
        res = self.gateway.gripper(owner=owner or self.owner_id, action=action)
        return res.ok, res.message, res.data

    def set_robot_mode(self, owner=None, mode='auto', moving=False):
        res = self.gateway.set_robot_mode(owner=owner or self.owner_id, mode=mode, moving=moving)
        return res.ok, res.message

    def set_speed(self, owner=None, percent=100):
        res = self.gateway.set_speed(owner=owner or self.owner_id, percent=percent)
        return res.ok, res.message

    @property
    def speed_pct(self):
        return self.gateway.speed_pct
