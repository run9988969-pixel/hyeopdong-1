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


def test_gateway_generic_primitives_and_moveit_path():
    backend = MockBackend()
    gw = RobotGateway(backend)

    # AUTO 권한 없이는 caller='auto' 거부
    assert gw.move_line(owner='fsm', pos=[300, 0, 200, 0, 180, 0]).ok is False
    assert gw.acquire_auto_lease(owner='fsm').ok is True

    # move_line (Base / User 좌표계 + 잘못된 user_coord_id 차단)
    r = gw.move_line(owner='fsm', pos=[300, 10, 150, 0, 180, 0], coord_ref='base', mode='abs')
    assert r.ok is True and backend.pose[0] == 300.0
    r_u = gw.move_line(owner='fsm', pos=[15.95, 31.9, 28.5, 0, 180, 0], coord_ref='user', user_coord_id=101)
    assert r_u.ok is True and r_u.data['user_coord_id'] == 101
    assert gw.move_line(owner='fsm', pos=[0]*6, coord_ref='user', user_coord_id=99).ok is False

    # move_joint + move_joint_path (MoveIt 궤적 실행)
    assert gw.move_joint(owner='fsm', pos_deg=[10, 0, 90, 0, 90, 0]).ok is True
    waypoints = [[0, 0, 90, 0, 90, 0], [10, 5, 85, 0, 90, 10], [20, 10, 80, 0, 90, 20]]
    rp = gw.move_joint_path(owner='fsm', waypoints_deg=waypoints, vel=40.0)
    assert rp.ok is True and rp.data['waypoints'] == 3 and backend.joints == [20.0, 10.0, 80.0, 0.0, 90.0, 20.0]
    assert gw.move_joint_path(owner='fsm', waypoints_deg=[]).ok is False

    # force_control 활성 → E-STOP 발동 → force_control 해제(안전 정리는 래치 중에도 허용!)
    assert gw.force_control(owner='fsm', enable=True, f_target=[0, 0, -10, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    assert backend.force_active is True
    assert gw.gripper(owner='fsm', action='close', caller='auto').ok is True
    assert gw.estop(owner='hmi').ok is True
    assert gw.move_line(owner='fsm', pos=[300, 0, 200, 0, 180, 0]).ok is False  # E-STOP 차단
    assert gw.force_control(owner='hmi', enable=False, caller='manual').ok is True  # 힘 해제는 허용
    assert backend.force_active is False


def test_gateway_reset_safety_not_blocked_by_motion():
    """안전정지 순간 진행 중이던 이동 호출이 잠금을 쥐고 있어도 리셋은 거부되지 않아야 한다."""
    started = threading.Event()
    release_move = threading.Event()

    class StuckBackend(MockBackend):
        def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base') -> CommandResult:
            started.set()
            release_move.wait(timeout=2.0)
            return CommandResult(False, '안전정지로 이동 중단')

    gw = RobotGateway(StuckBackend())
    t = threading.Thread(target=lambda: gw.step_jog(owner='a', dx=5.0))
    t.start()
    assert started.wait(timeout=1.0)
    assert gw.busy is True

    r = gw.reset_safety(owner='b', robot_state=5)
    assert r.ok is True, r.message
    release_move.set()
    t.join(timeout=2.0)


def _fake_doosan(responses):
    """서비스 없이 DoosanBackend.reset_safety 의 명령 순서만 확인하는 가짜 백엔드."""
    from robot_gateway.backends.doosan_backend import DoosanBackend

    class Req:
        robot_control = None

    class Srv:
        Request = Req

    be = DoosanBackend.__new__(DoosanBackend)
    be._srvs = {'set_robot_control': (Srv, None)}
    be.sent = []

    def _call(key, req, timeout=None):
        be.sent.append(req.robot_control)
        ok = responses.get(req.robot_control, True)
        return ok, '' if ok else 'rejected'

    be._call = _call
    return be


def test_doosan_reset_safety_sequence_by_state(monkeypatch):
    import robot_gateway.backends.doosan_backend as db
    monkeypatch.setattr(db.time, 'sleep', lambda s: None)

    for state, codes in {5: [2], 3: [3], 9: [4, 7], 10: [5, 7], 8: [7], None: [2]}.items():
        be = _fake_doosan({})
        r = be.reset_safety(robot_state=state)
        assert r.ok is True, (state, r.message)
        assert be.sent == codes, (state, be.sent)

    # 비상정지(6)는 명령을 보내지 않고 물리 버튼 해제를 안내
    be = _fake_doosan({})
    r = be.reset_safety(robot_state=6)
    assert r.ok is False and '물리' in r.message and be.sent == []

    # 대기(1)는 보낼 것 없음
    be = _fake_doosan({})
    assert be.reset_safety(robot_state=1).ok is True and be.sent == []

    # 복구 진입은 됐는데 복구 해제가 거부되면 어디서 멈췄는지 알려 준다
    be = _fake_doosan({7: False})
    r = be.reset_safety(robot_state=9)
    assert r.ok is False and be.sent == [4, 7] and '복구 모드 해제 실패' in r.message
