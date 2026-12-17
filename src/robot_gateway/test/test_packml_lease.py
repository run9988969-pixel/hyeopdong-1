"""Phase 1 L1/L2 테스트: PackML · 단일 Lease · 경로 안전 · abort_epoch · 힘제어 누수 방지 · 결함 주입."""
import threading
import time

from robot_gateway import (
    CommandResult,
    DsrState,
    LeaseManager,
    PackMLMachine,
    PackMLState,
    RobotGateway,
    check_joint_path,
    compute_safe_home_ok,
)
from robot_gateway.backends.mock_backend import FaultInjectableMockBackend


def test_packml_transitions_and_emergency_stop_guard():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.packml_state == 'IDLE'

    # 1) 물리 E-STOP(6) 주입 → 즉시 ABORTED, CLEAR_FAULT는 409 거부
    backend.inject_dsr_state(DsrState.EMERGENCY_STOP)
    assert gw.packml_state == 'ABORTED'
    assert gw.estop_latched is True
    r_clr = gw.transition(owner='op1', command='CLEAR_FAULT')
    assert r_clr.ok is False and r_clr.data.get('http_code') == 409

    # 2) SAFE_STOP2(9) → CLEAR_FAULT → RECOVERY(8) + MANUAL_RECOVERY → EXIT_RECOVERY → STANDBY(1) + IDLE
    backend.inject_dsr_state(DsrState.SAFE_STOP2)
    r_clr2 = gw.transition(owner='op1', command='CLEAR_FAULT')
    assert r_clr2.ok is True
    assert backend.dsr_state == int(DsrState.RECOVERY)
    assert gw.packml_state == 'MANUAL_RECOVERY'

    # RECOVERY(8) 중 수동 탈출 조그는 허용, AUTO 모션은 차단
    assert gw.step_jog(owner='op1', dz=10.0).ok is True
    assert gw.acquire_auto_lease(owner='fsm').ok is False

    # EXIT_RECOVERY → CONTROL_RESET_RECOVERY(7) 실행 → STANDBY(1) → IDLE
    r_exit = gw.transition(owner='op1', command='EXIT_RECOVERY')
    assert r_exit.ok is True
    assert backend.dsr_state == int(DsrState.STANDBY)
    assert gw.packml_state == 'IDLE'


def test_clear_estop_in_recovery_mode_goes_to_manual_recovery_not_idle():
    """ABORTED + DsrState=8(RECOVERY)에서 clear_estop은 IDLE이 아니라 MANUAL_RECOVERY로 보내야 한다.

    IDLE로 보내면 EXIT_RECOVERY가 MANUAL_RECOVERY 전용 검증에 막혀
    탈출 조그 후 복구 종료 자체가 불가해지는 교착이 발생한다.
    """
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # 1) SAFE_STOP2(9) 주입 → ABORTED (래치)
    backend.inject_dsr_state(DsrState.SAFE_STOP2)
    assert gw.packml_state == 'ABORTED'
    assert gw.estop_latched is True

    # 2) 드라이버를 RECOVERY(8)로 천이 — FSM은 ABORTED 유지 (8은 abort 트리거 아님)
    backend.inject_dsr_state(DsrState.RECOVERY)
    assert gw.packml.dsr_state == int(DsrState.RECOVERY)
    assert gw.packml_state == 'ABORTED'
    assert gw.estop_latched is True

    # 3) clear_estop → MANUAL_RECOVERY로 전이 (IDLE 아님!)
    r_clr = gw.clear_estop(owner='op1')
    assert r_clr.ok is True
    assert gw.packml_state == 'MANUAL_RECOVERY'
    assert gw.estop_latched is False

    # 4) RECOVERY 모드에서 탈출 조그는 허용
    assert gw.step_jog(owner='op1', dz=10.0).ok is True

    # 5) EXIT_RECOVERY 정상 동작 (교착 없음) → IDLE
    r_exit = gw.transition(owner='op1', command='EXIT_RECOVERY')
    assert r_exit.ok is True
    assert gw.packml_state == 'IDLE'


def test_clear_fault_and_exit_recovery_preserve_hmi_manual_lease():
    """v3 S3: CLEAR_FAULT는 호출자의 기존 HMI_MANUAL lease를 보존(새 토큰 overwrite 금지),
    EXIT_RECOVERY는 복구 종료 시 HMI_MANUAL lease를 강제 반납하지 않는다."""
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # SAFE_STOP2(9) → ABORTED (비공정 IDLE에서 발생 → db/scene sync 유지)
    backend.inject_dsr_state(DsrState.SAFE_STOP2)
    assert gw.packml_state == 'ABORTED'

    # 작업자 HMI_MANUAL lease 획득
    _, ok_l, rec, _ = gw.leases.acquire('op1', role='HMI_MANUAL', auth_role='operator')
    assert ok_l is True
    token_before = rec.token

    # CLEAR_FAULT → MANUAL_RECOVERY(dsr=8), lease는 보존 (동일 토큰)
    assert gw.transition(owner='op1', command='CLEAR_FAULT').ok is True
    assert gw.packml_state == 'MANUAL_RECOVERY'
    cur = gw.leases.current
    assert cur is not None and cur.role == 'HMI_MANUAL'
    assert cur.owner_id == 'op1'
    assert cur.token == token_before  # system 선점으로 덮어쓰지 않음

    # EXIT_RECOVERY → IDLE (dsr 8→1), HMI_MANUAL lease는 여전히 보존
    assert gw.transition(owner='op1', command='EXIT_RECOVERY').ok is True
    assert gw.packml_state == 'IDLE'
    cur2 = gw.leases.current
    assert cur2 is not None and cur2.role == 'HMI_MANUAL'
    assert cur2.token == token_before  # 강제 반납되지 않음


def test_release_auto_lease_preserves_held_and_op_mode():
    """v3 B6-1: HELD 중 AUTO lease 해제 시 PackML은 HELD 유지(IDLE 전이 아님),
    op_mode는 AUTO lease 없으면 'auto'를 주장하지 않는다."""
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # EXECUTE 진입 → HOLD → HELD
    # (acquire_auto_lease는 안전조건 충족 시 IDLE→EXECUTE로 동기 전이시킨다)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    assert gw.packml_state == 'EXECUTE'
    assert gw.transition(owner='op1', command='HOLD', reason='일시정지').ok is True
    assert gw.packml_state == 'HELD'

    # HELD 중 AUTO lease 해제 → HELD 유지 (IDLE 아님)
    assert gw.release_auto_lease(owner='fsm').ok is True
    assert gw.packml_state == 'HELD'

    # op_mode: AUTO lease 없는 HELD는 'auto' 주장 안 함
    assert gw.op_mode == 'manual'

    # HELD 유지 → AUTO lease 재획득 후 RESUME 가능 (데드락 없음)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    assert gw.transition(owner='fsm', command='RESUME').ok is True
    assert gw.packml_state == 'EXECUTE'


def test_non_process_estop_invariant_and_server_computed_safe_home():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # 수동 티칭 중 홈에서 멀어진 상태
    backend.joints = [25.0, -10.0, 80.0, 0.0, 90.0, 0.0]
    assert compute_safe_home_ok(backend.joints) is False

    # 비공정 상태(IDLE)에서 E-STOP 발생 → db_synced/scene_synced는 True 유지!
    assert gw.estop(owner='op1').ok is True
    assert gw.packml_state == 'ABORTED'
    assert gw.packml.db_synced is True
    assert gw.packml.scene_synced is True

    # 복구 후 IDLE로 복귀 (비공정이므로 safe_home_ok 없이도 EXIT_RECOVERY 허용)
    assert gw.transition(owner='op1', command='CLEAR_FAULT').ok is True
    assert gw.transition(owner='op1', command='EXIT_RECOVERY').ok is True
    assert gw.packml_state == 'IDLE'
    # v3 S3: EXIT_RECOVERY는 HMI_MANUAL lease를 보존한다 — AUTO 시작 전 작업자가 반납(인수인계)
    assert gw.leases.release_by_owner('op1', role='HMI_MANUAL') is True

    # AUTO Lease 획득 후에도 홈 오차 > 2° 이면 START_AUTO 거부
    _, ok_l, _, _ = gw.leases.acquire('fsm', role='AUTO', auth_role='system')
    assert ok_l is True
    r_start = gw.transition(owner='fsm', command='START_AUTO')
    assert r_start.ok is False and 'safe_home_ok' in r_start.message

    # IDLE 상태에서 move_home 허용 → 홈 복귀 후 safe_home_ok == True → START_AUTO 성공!
    gw.leases.release_by_owner('fsm', role='AUTO')
    assert gw.move_home(owner='op1').ok is True
    assert gw.status()['safe_home_ok'] is True
    _, ok_l2, _, _ = gw.leases.acquire('fsm', role='AUTO', auth_role='system')
    assert ok_l2 is True
    assert gw.transition(owner='fsm', command='START_AUTO').ok is True
    assert gw.packml_state == 'EXECUTE'


def test_process_estop_requires_db_and_scene_resync():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # 자동 공정 실행(EXECUTE) 진입
    assert gw.acquire_auto_lease(owner='block_fsm').ok is True
    assert gw.packml_state == 'EXECUTE'

    # 실행 중 SAFE_STOP(5) 주입 → db_synced=False, scene_synced=False, safe_home_ok=False
    backend.inject_dsr_state(DsrState.SAFE_STOP)
    assert gw.packml_state == 'ABORTED'
    assert gw.packml.db_synced is False
    assert gw.packml.scene_synced is False
    assert gw.leases.current is None  # Lease 즉시 회수

    # CLEAR_FAULT → MANUAL_RECOVERY, 하지만 db/scene 미동기화 상태에서는 EXIT_RECOVERY 차단
    assert gw.transition(owner='op1', command='CLEAR_FAULT').ok is True
    assert gw.packml_state == 'MANUAL_RECOVERY'
    assert gw.transition(owner='op1', command='EXIT_RECOVERY').ok is False

    # 내부 동기화(sync_status) + 홈 복귀 완료 시 EXIT_RECOVERY → IDLE 통과
    gw.packml.update_sync_status(db_synced=True, scene_synced=True, interrupted_block=None)
    assert gw.move_home(owner='op1').ok is True
    assert gw.transition(owner='op1', command='EXIT_RECOVERY').ok is True
    assert gw.packml_state == 'IDLE'


def test_abort_epoch_prevents_check_then_clear_race_in_move_home():
    """move_home 1단계 retract_z 직후 2단계 move_joint 직전에 E-STOP이 들어와도 2단계가 실행되지 않아야 한다."""
    retract_done = threading.Event()
    allow_proceed = threading.Event()
    joint_move_called = {'flag': False}

    class RaceBackend(FaultInjectableMockBackend):
        def retract_z(self, dz=50.0, vel=30.0):
            res = super().retract_z(dz=dz, vel=vel)
            retract_done.set()
            allow_proceed.wait(timeout=2.0)
            return res

        def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0):
            if current_z is not None and current_z < safe_z:
                r = self.retract_z(dz=safe_z - current_z, vel=30.0)
                if not r.ok:
                    return r
            if self.is_cancelled():
                return CommandResult(False, '홈 복귀 중단됨 (abort_epoch)', data={'locked': True})
            joint_move_called['flag'] = True
            return super().move_home(current_z=safe_z, safe_z=safe_z, vel_j=vel_j)

    backend = RaceBackend()
    gw = RobotGateway(backend)
    out = {}

    def _run():
        out['res'] = gw.move_home(owner='op1', current_z=40.0, safe_z=120.0)

    t = threading.Thread(target=_run)
    t.start()
    assert retract_done.wait(timeout=1.0)
    epoch_before = gw.abort_epoch
    assert gw.estop(owner='op1').ok is True
    assert gw.abort_epoch == epoch_before + 1
    allow_proceed.set()
    t.join(timeout=2.0)

    assert out['res'].ok is False
    assert joint_move_called['flag'] is False


def test_force_leak_prevention_and_pure_compliance():
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)

    # 1) 순수 순응 모드 (f_target=None 또는 f_dir=[0]*6)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    r_comp = gw.force_control(owner='fsm', enable=True, f_target=None, f_dir=[0, 0, 0, 0, 0, 0])
    assert r_comp.ok is True
    assert gw.comp_active is True and gw.force_active is False
    assert backend.comp_active is True and backend.force_active is False

    # 2) 힘+순응 활성 후 HOLD 전이 → release_force -> release_compliance_ctrl 역순 자동 해제!
    assert gw.force_control(owner='fsm', enable=True, f_target=[0, 0, -15, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    assert gw.force_active is True and gw.comp_active is True
    backend.release_calls.clear()
    assert gw.transition(owner='op1', command='HOLD', reason='일시정지').ok is True
    assert gw.packml_state == 'HELD'
    assert gw.force_active is False and gw.comp_active is False
    assert backend.release_calls == ['release_force', 'release_compliance_ctrl']

    # HELD 중 AUTO 모션 차단, RESUME 후 다시 허용
    assert gw.move_line(owner='fsm', pos=[350, 0, 200, 0, 180, 0]).ok is False
    assert gw.transition(owner='op1', command='RESUME').ok is True
    assert gw.packml_state == 'EXECUTE'

    # 3) AUTO Lease TTL 만료 → tick_watchdog이 HELD 전이 + 힘제어 역순 해제!
    assert gw.force_control(owner='fsm', enable=True, f_target=[0, 0, -12, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    backend.release_calls.clear()
    future_t = time.monotonic() + 120.0
    act = gw.tick_watchdog(now=future_t)
    assert act['lease_expired'] == 'fsm'
    assert gw.packml_state == 'HELD'
    assert gw.force_active is False and gw.comp_active is False
    assert backend.release_calls == ['release_force', 'release_compliance_ctrl']

    # 4) HW SAFE_STOP 주입 시에도 힘제어 역순 해제!
    assert gw.transition(owner='op1', command='STOP_AUTO').ok is True
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    assert gw.force_control(owner='fsm', enable=True, f_target=[0, 0, -10, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    backend.release_calls.clear()
    backend.inject_dsr_state(DsrState.SAFE_STOP)
    assert gw.force_active is False and gw.comp_active is False
    assert backend.release_calls == ['release_force', 'release_compliance_ctrl']


def test_lease_manager_ttl_preemption_and_dev_mode():
    lm = LeaseManager(dev_enabled=True)
    t0 = 1000.0

    # DEV 발급 + 갱신 + 만료
    code, ok, rec, _ = lm.acquire('dev_a', role='DEV', auth_role='operator', ttl_sec=10.0, now=t0)
    assert code == 200 and ok and rec.role == 'DEV'
    assert lm.renew(rec.token, ttl_sec=10.0, now=t0 + 6.0) is True
    assert lm.pop_expired(now=t0 + 12.0) is None
    exp = lm.pop_expired(now=t0 + 17.0)
    assert exp is not None and exp.owner_id == 'dev_a'

    # operator 선점 거부(409), admin preempt=True 성공(200)
    code, ok, rec_op, _ = lm.acquire('alice', role='HMI_MANUAL', auth_role='operator', ttl_sec=30.0, now=t0 + 20.0)
    assert code == 200 and ok
    c2, ok2, _, _ = lm.acquire('bob', role='HMI_MANUAL', auth_role='operator', preempt=True, now=t0 + 21.0)
    assert c2 == 409 and not ok2
    c3, ok3, rec_adm, _ = lm.acquire('chief', role='HMI_MANUAL', auth_role='admin', preempt=True, now=t0 + 22.0)
    assert c3 == 200 and ok3 and rec_adm.seq > rec_op.seq
    assert lm.validate(rec_op.token, now=t0 + 22.0)[0] is False
    assert lm.release(rec_adm.token, now=t0 + 23.0)[0] is True

    # dev_enabled=False → operator의 DEV Lease 요청 403 차단
    lm.dev_enabled = False
    c4, ok4, _, _ = lm.acquire('dev_b', role='DEV', auth_role='operator', now=t0 + 24.0)
    assert c4 == 403 and not ok4


def test_check_joint_path_limits_step_and_start_tolerance():
    cur = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
    ok_path = [[0.0, 0.0, 90.0, 0.0, 90.0, 0.0], [10.0, 5.0, 85.0, 0.0, 90.0, 10.0]]
    assert check_joint_path(ok_path, min_points=2, current_joints_deg=cur) is None

    # J3 ±150° 초과 거부
    assert check_joint_path([[0, 0, 155, 0, 90, 0]], check_start=False) is not None
    # 이웃 경유점 > 20° 거부
    assert check_joint_path([[0, 0, 90, 0, 90, 0], [25, 0, 90, 0, 90, 0]], current_joints_deg=cur) is not None
    # 출발 자세 > 2° 거부
    assert check_joint_path([[5, 0, 90, 0, 90, 0], [10, 0, 90, 0, 90, 0]], current_joints_deg=cur) is not None
    # follow_joint_path는 최소 2점 요구
    backend = FaultInjectableMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='planner').ok is True
    assert gw.follow_joint_path(owner='planner', path_deg=[cur]).ok is False
    assert gw.follow_joint_path(owner='planner', path_deg=ok_path, vel=100.0, acc=200.0).ok is True


def test_sanitize_joint_path_min_step_and_estop_order_and_board_transform():
    from robot_gateway import sanitize_joint_path
    from robot_gateway.board_transform import compute_board_transform

    # 1) 최소 경유점 간격 필터(< 0.5° 중간 중복점 제거, 시작·마지막 목표점 보존)
    raw_path = [
        [0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
        [0.1, 0.0, 90.0, 0.0, 90.0, 0.0],   # < 0.5° 제거
        [5.0, 0.0, 90.0, 0.0, 90.0, 0.0],
        [5.2, 0.0, 90.0, 0.0, 90.0, 0.0],   # < 0.5° 제거
        [10.0, 0.0, 90.0, 0.0, 90.0, 0.0],
    ]
    cleaned = sanitize_joint_path(raw_path)
    assert len(cleaned) == 3
    assert cleaned[0] == raw_path[0] and cleaned[-1] == raw_path[-1]

    # 2) E-STOP 시 MoveStop(backend.estop)이 release_force보다 반드시 먼저 호출되어야 함!
    order = []

    class OrderBackend(FaultInjectableMockBackend):
        def estop(self):
            order.append('move_stop')
            return super().estop()

        def force_control(self, enable=True, **kw):
            if not enable:
                order.append('release_force')
            return super().force_control(enable=enable, **kw)

    be = OrderBackend()
    gw = RobotGateway(be)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    assert gw.force_control(owner='fsm', enable=True, f_target=[0, 0, -10, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    assert gw.estop(owner='hmi').ok is True
    assert order == ['move_stop', 'release_force']

    # 3) Gram-Schmidt 4x4 보드 변환: 실측 3점(12/14) 오른손 법칙(+Z 상향) · plate_top_z_mm=-9.95 적용 · 0.5° 기울기 반영
    tf = compute_board_transform(
        [301.1, -179.0, 40.0],
        [652.0, -179.0, 43.0],   # +X 방향 약 0.5° 상향 기울기
        [301.1, 172.0, 40.0],
        plate_top_z_mm=-9.95,
    )
    assert abs(tf.det() - 1.0) < 1e-6
    assert tf.z_axis[2] > 0.99
    bx, by, bz = tf.board_to_base_mm(0.0, 0.0, 0.0)
    assert abs(bz - (40.0 - 9.95)) < 0.05
    _, _, bz_far = tf.board_to_base_mm(350.9, 0.0, 19.0)
    assert bz_far > (40.0 - 9.95 + 19.0 + 2.5)  # 0.5° 기울기로 끝단 Z +3 mm 반영 확인


def test_stale_dsr_state_invalidated_on_alarm_and_timeout_blocks_clear_estop():
    """안전 알람(예: 인버터 1017) 또는 드라이버 무응답 후 옛날 dsr_state=1 캐시로 clear_estop이 오통과하면 안 된다."""
    be = FaultInjectableMockBackend()
    gw = RobotGateway(be)
    gw.on_robot_state_sample(int(DsrState.STANDBY))
    assert gw.packml.dsr_state == int(DsrState.STANDBY)
    assert gw.packml.driver_unresponsive is False

    # 치명 안전 알람(group=4, level=3, code=1017) 수신 → ABORTED + dsr_state 무효화 + driver_unresponsive=True
    assert gw.on_safety_alarm(3, 4, 1017, ('1', '0x7307')) is True
    assert gw.packml.state == PackMLState.ABORTED
    assert gw.packml.dsr_state is None
    assert gw.packml.driver_unresponsive is True

    # 드라이버 무응답 상태에서 단순 SW E-STOP 해제(clear_estop)는 반드시 conflict(409) 거부!
    res = gw.clear_estop(owner='hmi')
    assert res.ok is False
    assert res.data.get('conflict') is True
    assert gw.packml.state == PackMLState.ABORTED

    # 드라이버가 실제로 신선한 STANDBY(1)을 응답한 뒤에는 해제 허용
    gw.on_robot_state_sample(int(DsrState.STANDBY))
    assert gw.packml.driver_unresponsive is False
    res_ok = gw.clear_estop(owner='hmi')
    assert res_ok.ok is True
    assert gw.packml.state == PackMLState.IDLE
