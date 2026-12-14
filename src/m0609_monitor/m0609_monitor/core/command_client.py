"""HMI 쓰기 채널 (CommandClient) — 범용 RobotGateway 래퍼.

기본 실행(읽기 전용)에서는 생성하지 않으며, --enable-control 옵션일 때만 활성화된다.
내부적으로 기종 무관 패키지 `robot_gateway`의 RobotGateway + Backend(Doosan/Mock)를 사용한다.
"""
from robot_gateway import CommandResult, RobotGateway
from robot_gateway.backends.doosan_backend import DR_QSTOP, DoosanBackend
from robot_gateway.backends.mock_backend import MockBackend

__all__ = ['CommandClient', 'DR_QSTOP']


class CommandClient:
    """로봇 제어 명령 전송 창구 (RobotGateway 기반)."""

    def __init__(self, source, cfg, owner_id='hmi', backend=None):
        self.source = source
        self.cfg = cfg
        self.owner_id = owner_id
        self.store = getattr(source, 'store', None)
        node = getattr(source, 'node', None)

        if backend is not None:
            self._backend = backend
            self._is_demo = False
        elif node is not None:
            self._backend = DoosanBackend(node, controller=cfg['controller'])
            self._is_demo = False
        else:
            self._backend = MockBackend(demo_source=source)
            self._is_demo = True

        self.gateway = RobotGateway(self._backend, on_event=self._log_event)

    @property
    def is_demo(self):
        return self._is_demo

    def _log_event(self, level, text):
        if self.store is not None and hasattr(self.store, '_log'):
            with self.store._lock:
                self.store._log(level, text)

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

    def step_jog(self, owner=None, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base'):
        res = self.gateway.step_jog(
            owner=owner or self.owner_id, dx=dx, dy=dy, dz=dz, drz=drz, vel=vel, coord_ref=coord_ref)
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
