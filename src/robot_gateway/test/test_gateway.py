import threading
import time

from robot_gateway import CommandResult, RobotBackend, RobotGateway
from robot_gateway.backends.mock_backend import MockBackend


def test_gateway_mock_operations_and_audit():
    backend = MockBackend()
    events = []
    gw = RobotGateway(backend, on_event=lambda lv, msg: events.append((lv, msg)))

    # 스텝 조그 정상(Base/TCP) + 한계 초과·잘못된 좌표계 차단
    r = gw.step_jog(owner='jsb', dx=5.0, dy=-10.0, dz=2.0, drz=5.0, vel=30.0)
    assert r.ok is True and r.data.get('coord_ref') == 'base'
    assert backend.pose[0] == 372.3
    r_tcp = gw.step_jog(owner='jsb', dz=10.0, vel=25.0, coord_ref='tool')
    assert r_tcp.ok is True and r_tcp.data.get('coord_ref') == 'tool'
    assert gw.step_jog(owner='jsb', dx=5.0, coord_ref='world').ok is False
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

        def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base') -> CommandResult:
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
    assert gw.servo_off().ok is False
    assert gw.estop_latched is True  # 백엔드가 미지원이어도 서버 래치는 반드시 잠긴다
    assert gw.speed_pct is None


def test_gateway_estop_latch_blocks_subsequent_commands_until_cleared():
    backend = MockBackend()
    gw = RobotGateway(backend)

    # 1단계 E-STOP → 서버 래치 활성화
    r = gw.estop(owner='op1')
    assert r.ok is True
    assert gw.estop_latched is True

    # 래치 상태에서는 후속 모션·그리퍼·모드 전환·AUTO 권한이 모두 거부됨
    for res in (
        gw.step_jog(owner='op1', dx=5.0),
        gw.retract_z(owner='op1', dz=20.0),
        gw.move_home(owner='op1'),
        gw.gripper(owner='op1', action='close'),
        gw.set_robot_mode(owner='op1', mode='manual'),
        gw.acquire_auto_lease(owner='fsm'),
    ):
        assert res.ok is False
        assert res.data.get('locked') is True

    # 감속(set_speed)은 잠금 중에도 사전 안전 설정으로 허용
    assert gw.set_speed(owner='op1', percent=15).ok is True

    # 명시적 해제 후 정상 재개
    assert gw.clear_estop(owner='op1').ok is True
    assert gw.estop_latched is False
    assert gw.step_jog(owner='op1', dx=5.0).ok is True


def test_gateway_servo_off_ss1_and_reset_safety_recovery():
    backend = MockBackend()
    gw = RobotGateway(backend)

    # 2단계 서보 차단(SS1) → 백엔드 서보 OFF + 서버 래치 잠금
    r = gw.servo_off(owner='admin')
    assert r.ok is True
    assert backend.servo_powered is False
    assert gw.estop_latched is True
    assert gw.step_jog(owner='admin', dx=5.0).ok is False

    # 안전정지·서보 리셋은 래치 중에도 허용되며, 성공 시 래치도 함께 해제
    r_reset = gw.reset_safety(owner='admin', robot_state=3)
    assert r_reset.ok is True
    assert backend.servo_powered is True
    assert gw.estop_latched is False
    assert gw.step_jog(owner='admin', dx=5.0).ok is True


def test_gateway_auto_lease_mediation_and_estop_revocation():
    backend = MockBackend()
    gw = RobotGateway(backend)

    # AUTO 권한 획득 → 수동 조그/그리퍼 차단, 체크포인트 통과
    assert gw.acquire_auto_lease(owner='block_fsm').ok is True
    assert gw.op_mode == 'auto'
    assert gw.check_auto_ok('block_fsm')[0] is True
    assert gw.check_auto_ok('other_fsm')[0] is False
    assert gw.acquire_auto_lease(owner='other_fsm').ok is False

    jog_res = gw.step_jog(owner='hmi', dx=5.0)
    assert jog_res.ok is False and jog_res.data.get('locked') is True

    # E-STOP 발동 → AUTO 권한 즉시 회수 + 체크포인트 즉시 실패
    assert gw.estop(owner='hmi').ok is True
    assert gw.op_mode == 'manual'
    assert gw.estop_latched is True
    ok, reason = gw.check_auto_ok('block_fsm')
    assert ok is False and '비상정지' in reason

    # 해제 후 다시 수동/AUTO 정상 전환 가능
    assert gw.clear_estop(owner='hmi').ok is True
    assert gw.step_jog(owner='hmi', dx=5.0).ok is True
    assert gw.acquire_auto_lease(owner='block_fsm').ok is True
    assert gw.release_auto_lease(owner='block_fsm').ok is True
    assert gw.op_mode == 'manual'


def _path(start, n=5, step=3.0):
    return [[a + (step * i if j == 0 else 0.0) for j, a in enumerate(start)] for i in range(n)]


def test_follow_joint_path_runs_valid_path():
    backend = MockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='planner').ok is True
    path = _path(backend.joints)
    r = gw.follow_joint_path(owner='planner', path_deg=path, vel=200.0)
    assert r.ok is True, r.message
    assert backend.paths == [path]
    assert backend.joints == path[-1]
    assert gw.audit_log(limit=1)[0]['action'] == 'joint_path'


def test_follow_joint_path_rejects_bad_paths():
    backend = MockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='planner').ok is True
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
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='planner').ok is True
    r = gw.follow_joint_path(owner='planner', path_deg=_path(backend.joints))
    assert r.ok is False and '현재 관절각' in r.message
    assert backend.paths == []


def test_follow_joint_path_needs_auto_lease_and_respects_estop():
    backend = MockBackend()
    gw = RobotGateway(backend)
    path = _path(backend.joints)

    # AUTO 권한 없이 실행 → 거부
    r = gw.follow_joint_path(owner='planner', path_deg=path)
    assert r.ok is False and r.data.get('locked') is True and 'AUTO' in r.message

    # 다른 owner 가 권한을 가지고 있으면 거부
    assert gw.acquire_auto_lease(owner='block_fsm').ok is True
    assert gw.follow_joint_path(owner='planner', path_deg=path).ok is False
    assert gw.release_auto_lease(owner='block_fsm').ok is True

    # 권한 획득 후 E-STOP → 권한 회수 + 잠금 → 거부
    assert gw.acquire_auto_lease(owner='planner').ok is True
    assert gw.estop(owner='hmi').ok is True
    r = gw.follow_joint_path(owner='planner', path_deg=path)
    assert r.ok is False and '비상정지' in r.message
    assert backend.paths == []

    # 해제 + 권한 다시 획득 후에는 실행
    assert gw.clear_estop(owner='hmi').ok is True
    assert gw.acquire_auto_lease(owner='planner').ok is True
    assert gw.follow_joint_path(owner='planner', path_deg=path).ok is True
    assert len(backend.paths) == 1

    # AUTO 중에는 HMI 수동 조그가 막힘 (문서의 AUTO/MANUAL 중재)
    assert gw.step_jog(owner='hmi', dx=5.0).ok is False


def test_auto_owner_can_use_gripper_and_move_line_others_cannot():
    backend = MockBackend()
    gw = RobotGateway(backend)
    pose = [400.0, 0.0, 200.0, 0.0, 180.0, 0.0]
    assert gw.move_line(owner='fsm', pose=pose).ok is False               # 권한 없음
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    assert gw.gripper(owner='fsm', action='close').ok is True             # 소유자는 AUTO 중 그리퍼 가능
    assert gw.gripper(owner='hmi', action='open').ok is False             # HMI 는 여전히 차단
    assert gw.move_line(owner='fsm', pose=pose).ok is True
    assert backend.pose == pose
    assert gw.move_line(owner='fsm', pose=pose[:5]).ok is False           # 형식 오류
    assert gw.move_line(owner='hmi', pose=pose).ok is False               # 다른 owner
    gw.estop(owner='hmi')
    assert gw.move_line(owner='fsm', pose=pose).ok is False               # E-STOP 잠금
    assert gw.gripper(owner='fsm', action='open').ok is False
