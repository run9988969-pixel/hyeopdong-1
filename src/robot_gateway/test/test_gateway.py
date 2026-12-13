import threading
import time

from robot_gateway import CommandResult, RobotBackend, RobotGateway
from robot_gateway.backends.mock_backend import MockBackend


def test_gateway_mock_operations_and_audit():
    backend = MockBackend()
    events = []
    gw = RobotGateway(backend, on_event=lambda lv, msg: events.append((lv, msg)))

    # 스텝 조그 정상 + 한계 초과 차단
    r = gw.step_jog(owner='jsb', dx=5.0, dy=-10.0, dz=2.0, drz=5.0, vel=30.0)
    assert r.ok is True
    assert backend.pose[0] == 372.3
    assert gw.step_jog(owner='jsb', dx=100.0).ok is False  # > 50mm 거부
    assert gw.step_jog(owner='jsb', drz=45.0).ok is False  # > 30deg 거부
    assert gw.step_jog(owner='jsb').ok is False            # 0 이동 거부

    # 수직 후퇴 + 안전 홈 복귀 + 그리퍼 + 안전정지 리셋
    assert gw.retract_z(owner='jsb', dz=50.0).ok is True
    assert gw.retract_z(owner='jsb', dz=200.0).ok is False
    assert gw.move_home(owner='jsb', current_z=60.0, safe_z=120.0).ok is True
    assert gw.gripper(owner='jsb', action='close').ok is True
    assert backend.gripper_state == 'close'
    assert gw.gripper(owner='jsb', action='invalid').ok is False
    assert gw.reset_safety(owner='jsb', robot_state=5).ok is True

    # 감사 로그 기록 확인
    logs = gw.audit_log(limit=20)
    assert len(logs) >= 6
    assert logs[0]['action'] == 'reset_safety'


def test_gateway_estop_bypasses_motion_lock():
    started = threading.Event()
    release_move = threading.Event()

    class SlowBackend(RobotBackend):
        name = 'slow'

        def __init__(self):
            self.estopped = False

        def estop(self) -> CommandResult:
            self.estopped = True
            return CommandResult(True, '즉시 정지')

        def reset_safety(self, robot_state=None) -> CommandResult:
            return CommandResult(True, 'ok')

        def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0) -> CommandResult:
            started.set()
            release_move.wait(timeout=2.0)
            return CommandResult(True, 'done')

        def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
            return CommandResult(True, 'ok')

        def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
            return CommandResult(True, 'ok')

        def gripper(self, action: str) -> CommandResult:
            return CommandResult(True, 'ok')

    backend = SlowBackend()
    gw = RobotGateway(backend)
    t = threading.Thread(target=lambda: gw.step_jog(owner='a', dx=5.0))
    t.start()
    assert started.wait(timeout=1.0)
    assert gw.busy is True

    # 다른 모션은 busy로 거부되어야 함
    busy_res = gw.gripper(owner='b', action='open')
    assert busy_res.ok is False and '실행 중' in busy_res.message

    # E-STOP은 모션 락을 기다리지 않고 즉시 실행되어야 함!
    t0 = time.monotonic()
    estop_res = gw.estop(owner='any')
    assert estop_res.ok is True and backend.estopped is True
    assert time.monotonic() - t0 < 0.2

    release_move.set()
    t.join(timeout=2.0)
