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


def test_gateway_robot_mode_and_speed():
    backend = MockBackend()
    gw = RobotGateway(backend)

    # 모드 전환: 잘못된 값, 움직이는 중에는 거부
    assert gw.set_robot_mode(owner='kyo', mode='turbo').ok is False
    assert gw.set_robot_mode(owner='kyo', mode='manual', moving=True).ok is False
    assert backend.mode == 'auto'
    assert gw.set_robot_mode(owner='kyo', mode='manual').ok is True
    assert backend.mode == 'manual'
    assert gw.set_robot_mode(owner='kyo', mode='AUTO').ok is True
    assert backend.mode == 'auto'

    # 속도: 범위 밖·숫자 아님은 거부하고 마지막 성공 값만 기억
    assert gw.speed_pct is None
    assert gw.set_speed(owner='kyo', percent=0).ok is False
    assert gw.set_speed(owner='kyo', percent=101).ok is False
    assert gw.set_speed(owner='kyo', percent='fast').ok is False
    assert gw.speed_pct is None
    assert gw.set_speed(owner='kyo', percent=30).ok is True
    assert gw.speed_pct == 30 and backend.speed == 30
    assert gw.audit_log(limit=1)[0]['action'] == 'set_speed'


def test_gateway_speed_not_blocked_by_running_motion():
    started = threading.Event()
    release_move = threading.Event()

    class SlowBackend(MockBackend):
        def step_jog(self, *a, **k):
            started.set()
            release_move.wait(2)
            return CommandResult(True, 'jog done')

    gw = RobotGateway(SlowBackend())
    t = threading.Thread(target=lambda: gw.step_jog(owner='a', dx=5.0))
    t.start()
    assert started.wait(1)
    # 동작 중: 감속은 바로 적용, 모드 전환은 거부
    assert gw.set_speed(owner='b', percent=20).ok is True
    assert gw.set_robot_mode(owner='b', mode='manual').ok is False
    release_move.set()
    t.join(2)


def test_base_backend_reports_unsupported():
    class Minimal(RobotBackend):
        name = 'minimal'
        def estop(self): return CommandResult(True, '')
        def reset_safety(self, robot_state=None): return CommandResult(True, '')
        def step_jog(self, *a, **k): return CommandResult(True, '')
        def retract_z(self, *a, **k): return CommandResult(True, '')
        def move_home(self, *a, **k): return CommandResult(True, '')
        def gripper(self, action): return CommandResult(True, '')

    gw = RobotGateway(Minimal())
    assert gw.set_robot_mode(mode='manual').ok is False
    assert gw.set_speed(percent=50).ok is False
    assert gw.speed_pct is None


def _path(start, n=5, step=3.0):
    return [[a + (step * i if j == 0 else 0.0) for j, a in enumerate(start)] for i in range(n)]


def test_follow_joint_path_runs_valid_path():
    backend = MockBackend()
    gw = RobotGateway(backend)
    path = _path(backend.joints)
    r = gw.follow_joint_path(owner='planner', path_deg=path, vel=200.0)
    assert r.ok is True, r.message
    assert backend.paths == [path]
    assert backend.joints == path[-1]
    assert gw.audit_log(limit=1)[0]['action'] == 'joint_path'


def test_follow_joint_path_rejects_bad_paths():
    backend = MockBackend()
    gw = RobotGateway(backend)
    start = backend.joints
    bad = [
        [start],                                                   # 경유점 1개
        _path(start, n=101, step=0.1),                             # 100개 초과
        [start, start[:5]],                                        # 관절 5개
        [start, [*start[:2], 151.0, *start[3:]]],                  # J3 범위 밖
        [start, [start[0] + 25.0, *start[1:]]],                    # 이웃 간 25° 점프
        [start, [float('nan'), *start[1:]]],                       # NaN
        _path([start[0] + 5.0, *start[1:]]),                       # 출발점이 현재와 5° 다름
    ]
    for p in bad:
        r = gw.follow_joint_path(owner='planner', path_deg=p)
        assert r.ok is False
        assert r.message.startswith('관절 경로 거부')
    assert backend.paths == []          # 하나도 실행되지 않음


def test_follow_joint_path_needs_current_joints():
    class NoJoints(MockBackend):
        def current_joints(self):
            return None
    backend = NoJoints()
    r = RobotGateway(backend).follow_joint_path(path_deg=_path(backend.joints))
    assert r.ok is False and '현재 관절각' in r.message
    assert backend.paths == []
