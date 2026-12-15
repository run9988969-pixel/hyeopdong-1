"""Phase 2 단위테스트: DoosanBackend 비동기 모션 · 무이동 교차검증(ZYZ Gimbal-lock) · 전상태 복구 · jog_stop 폴백."""
from types import SimpleNamespace
import threading
import time

from robot_gateway import DsrState, RobotGateway
from robot_gateway.backends.doosan_backend import DoosanBackend, joints_reached, pose_reached


class _FakeFuture:
    def __init__(self, res=None, delay=0.0, hang=False):
        self._res = res
        self._delay = delay
        self._hang = hang
        self._cbs = []
        self._done = False
        if not hang:
            if delay > 0:
                t = threading.Timer(delay, self._finish)
                t.daemon = True
                t.start()
            else:
                self._done = True

    def _finish(self):
        self._done = True
        for cb in list(self._cbs):
            cb(self)

    def add_done_callback(self, cb):
        self._cbs.append(cb)
        if self._done:
            cb(self)

    def result(self):
        return self._res


class _FakeClient:
    def __init__(self, name, handler, cb_group=None):
        self.name = name
        self.handler = handler
        self.cb_group = cb_group
        self.calls = []
        self.ready = True

    def service_is_ready(self):
        return self.ready

    def call_async(self, req):
        self.calls.append(req)
        return self.handler(req)

    def remove_pending_request(self, fut):
        pass


class _FakeNode:
    def __init__(self, handlers):
        self.handlers = handlers
        self.clients = {}

    def create_client(self, srv_type, name, callback_group=None):
        short = name.split('/', 1)[1] if '/' in name else name
        cli = _FakeClient(short, self.handlers.get(short, lambda _r: _FakeFuture(SimpleNamespace(success=True))), callback_group)
        self.clients[short] = cli
        return cli


def test_zyz_gimbal_lock_pose_reached():
    # M0609 수직 하향 자세 B=180°: (140, 180, 170)과 (0, 180, 30)은 동일한 3D 자세!
    ok, _ = pose_reached([301.1, -179.0, 40.0, 0.0, 180.0, 30.0], [301.1, -179.0, 40.0, 140.0, 180.0, 170.0])
    assert ok is True
    # 실제 위치 오차 5 mm → 실패
    ok2, _ = pose_reached([306.1, -179.0, 40.0, 0.0, 180.0, 30.0], [301.1, -179.0, 40.0, 140.0, 180.0, 170.0])
    assert ok2 is False
    assert joints_reached([0.1, -0.1, 90.2, 0.0, 89.8, 0.0], [0, 0, 90, 0, 90, 0])[0] is True
    assert joints_reached([2.0, 0.0, 90.0, 0.0, 90.0, 0.0], [0, 0, 90, 0, 90, 0])[0] is False


def test_async_motion_normal_lifecycle_and_throttle():
    statuses = iter([1, 2, 0])
    throttles = []

    def check_motion(_req):
        st = next(statuses, 0)
        return _FakeFuture(SimpleNamespace(status=st, success=True))

    node = _FakeNode({
        'motion/move_joint': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'motion/check_motion': check_motion,
        'aux_control/get_current_posj': lambda _r: _FakeFuture(SimpleNamespace(pos=[10.0, 0.0, 90.0, 0.0, 90.0, 0.0], success=True)),
    })
    be = DoosanBackend(node, throttle_cb=throttles.append, poll_interval_sec=0.01, grace_sec=0.03)
    res = be.move_joint([10.0, 0.0, 90.0, 0.0, 90.0, 0.0], vel=30.0, acc=40.0)
    assert res.ok is True
    assert node.clients['motion/move_joint'].calls[0].sync_type == 1
    assert throttles == [True, False]


def test_async_motion_false_success_rejected_when_target_not_reached():
    # DRCF가 내부 거부하여 amovel은 success=True지만 check_motion이 계속 0(IDLE)이고 로봇이 안 움직인 경우
    cur_pose = [300.0, 0.0, 100.0, 0.0, 180.0, 30.0]

    def get_posx(_req):
        return _FakeFuture(SimpleNamespace(task_pos_info=[SimpleNamespace(data=list(cur_pose))], success=True))

    node = _FakeNode({
        'motion/move_line': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'motion/check_motion': lambda _r: _FakeFuture(SimpleNamespace(status=0, success=True)),
        'aux_control/get_current_posx': get_posx,
    })
    be = DoosanBackend(node, poll_interval_sec=0.01, grace_sec=0.03)

    # 목표가 100 mm 멀리 있는데 status=0 유지 → False-Success 거부!
    r_fail = be.move_line([400.0, 0.0, 100.0, 140.0, 180.0, 170.0], mode='abs')
    assert r_fail.ok is False and '미실행' in r_fail.message

    # 이미 목표 위치(Gimbal-lock 동일 자세)에 있으면 status=0이어도 정상 완료!
    r_ok = be.move_line([300.0, 0.0, 100.0, 140.0, 180.0, 170.0], mode='abs')
    assert r_ok.ok is True


def test_async_motion_mid_cancel_fires_move_stop():
    stop_called = threading.Event()

    def move_stop(_req):
        stop_called.set()
        return _FakeFuture(SimpleNamespace(success=True))

    node = _FakeNode({
        'motion/move_joint': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'motion/check_motion': lambda _r: _FakeFuture(SimpleNamespace(status=2, success=True)),
        'motion/move_stop': move_stop,
    })
    be = DoosanBackend(node, poll_interval_sec=0.01, grace_sec=0.03)
    gw = RobotGateway(be)
    assert gw.acquire_auto_lease(owner='fsm').ok is True

    out = {}
    t = threading.Thread(target=lambda: out.setdefault('res', gw.move_joint(owner='fsm', pos_deg=[10, 0, 90, 0, 90, 0])))
    t.start()
    time.sleep(0.03)
    assert gw.estop(owner='hmi').ok is True
    t.join(timeout=1.0)
    assert stop_called.is_set()
    assert out['res'].ok is False and gw.busy is False


def test_reset_safety_full_state_matrix_and_get_robot_state_verification():
    state_box = {'dsr': int(DsrState.SAFE_STOP), 'ignore_reset': False}
    reset_types = []
    controls = []

    def set_reset_type(req):
        reset_types.append(req.reset_type)
        return _FakeFuture(SimpleNamespace(success=True))

    def set_control(req):
        controls.append(req.robot_control)
        if not state_box['ignore_reset']:
            if req.robot_control in (2, 3, 7):
                state_box['dsr'] = int(DsrState.STANDBY)
            elif req.robot_control in (4, 5):
                state_box['dsr'] = int(DsrState.RECOVERY)
        return _FakeFuture(SimpleNamespace(success=True))  # 드라이버 버그 모사: 무조건 True

    node = _FakeNode({
        'system/get_robot_state': lambda _r: _FakeFuture(SimpleNamespace(robot_state=state_box['dsr'], success=True)),
        'system/set_safe_stop_reset_type': set_reset_type,
        'system/set_robot_control': set_control,
    })
    be = DoosanBackend(node, poll_interval_sec=0.01, grace_sec=0.03)

    # 1) EMERGENCY_STOP(6) → set_robot_control 미호출, 즉시 거부
    r6 = be.reset_safety(robot_state=DsrState.EMERGENCY_STOP)
    assert r6.ok is False and r6.data.get('conflict') is True and controls == []

    # 2) SAFE_STOP(5)인데 실제로 안 풀린 경우 → SetRobotControl은 True였지만 GetRobotState 검증으로 실패 반환!
    state_box['dsr'] = int(DsrState.SAFE_STOP)
    state_box['ignore_reset'] = True
    be.poll_interval_sec = 0.01
    # 짧은 타임아웃으로 빠르게 검증하기 위해 _wait_robot_state 검증
    orig_wait = be._wait_robot_state
    be._wait_robot_state = lambda exp, timeout: orig_wait(exp, 0.05)
    r5_fail = be.reset_safety(robot_state=DsrState.SAFE_STOP)
    assert r5_fail.ok is False and reset_types == [0] and controls == [2]

    # 3) 정상 복구: 5 -> 1, 3 -> 1, 9 -> 8, 10 -> 8, 8 -> 1
    state_box['ignore_reset'] = False
    assert be.reset_safety(robot_state=DsrState.SAFE_STOP).ok is True and state_box['dsr'] == 1
    state_box['dsr'] = int(DsrState.SAFE_OFF)
    assert be.reset_safety(robot_state=DsrState.SAFE_OFF).ok is True and state_box['dsr'] == 1
    state_box['dsr'] = int(DsrState.SAFE_STOP2)
    assert be.reset_safety(robot_state=DsrState.SAFE_STOP2).ok is True and state_box['dsr'] == 8
    state_box['dsr'] = int(DsrState.SAFE_OFF2)
    assert be.reset_safety(robot_state=DsrState.SAFE_OFF2).ok is True and state_box['dsr'] == 8
    assert be.reset_safety(robot_state=DsrState.RECOVERY).ok is True and state_box['dsr'] == 1


def test_jog_stop_timeout_falls_back_to_move_stop():
    stop_called = threading.Event()
    node = _FakeNode({
        'motion/jog': lambda _r: _FakeFuture(hang=True),   # 100ms 초과 지연 모사
        'motion/move_stop': lambda _r: (stop_called.set(), _FakeFuture(SimpleNamespace(success=True)))[1],
    })
    be = DoosanBackend(node)
    res = be.jog_stop()
    assert res.ok is True
    assert stop_called.is_set()


def test_force_active_skips_false_success_position_rejection_and_tool_rel_transform():
    # 1) 힘·순응 제어 활성 중 접촉 평형으로 목표 Z에 못 미치고 status=0이 나와도 알람이 없으면 정상 완료!
    cur_pose = [300.0, 0.0, 100.0, 0.0, 180.0, 0.0]

    def get_posx(_req):
        return _FakeFuture(SimpleNamespace(task_pos_info=[SimpleNamespace(data=list(cur_pose))], success=True))

    node = _FakeNode({
        'motion/move_line': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'motion/check_motion': lambda _r: _FakeFuture(SimpleNamespace(status=0, success=True)),
        'aux_control/get_current_posx': get_posx,
        'force/task_compliance_ctrl': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'force/set_desired_force': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'force/release_force': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
        'force/release_compliance_ctrl': lambda _r: _FakeFuture(SimpleNamespace(success=True)),
    })
    be = DoosanBackend(node, poll_interval_sec=0.01, grace_sec=0.03)
    assert be.force_control(enable=True, f_target=[0, 0, -15, 0, 0, 0], f_dir=[0, 0, 1, 0, 0, 0]).ok is True
    # 목표 Z=80 mm인데 접촉으로 100 mm에서 멈춤 → 힘제어 중이므로 정상 완료
    assert be.move_line([300.0, 0.0, 80.0, 0.0, 180.0, 0.0], mode='abs').ok is True
    assert be.force_control(enable=False).ok is True

    # 2) coord_ref='tool', mode='rel': B=180°(하향 TCP)에서 Tool +Z=+10mm는 Base -Z=-10mm!
    poses = iter([
        [300.0, 0.0, 100.0, 0.0, 180.0, 0.0],   # before
        [300.0, 0.0, 90.0, 0.0, 180.0, 0.0],    # after (Tool +Z = Base -Z)
    ])
    node.handlers['aux_control/get_current_posx'] = lambda _r: _FakeFuture(
        SimpleNamespace(task_pos_info=[SimpleNamespace(data=next(poses))], success=True)
    )
    node.clients['aux_control/get_current_posx'].handler = node.handlers['aux_control/get_current_posx']
    assert be.step_jog(dz=10.0, coord_ref='tool').ok is True


def test_step_jog_rx_ry_rotation_uses_exact_matrix_abs_move():
    from robot_gateway.backends.doosan_backend import _mat_mul, _rot_geodesic_deg, _rot_x, _zyz_rot_matrix

    sent = []
    cur = [300.0, 0.0, 200.0, 90.0, 180.0, 120.0]

    def on_move(req):
        sent.append((req.mode, req.ref, list(req.pos)))
        cur[:] = list(req.pos)
        return _FakeFuture(SimpleNamespace(success=True))

    node = _FakeNode({
        'motion/move_line': on_move,
        'motion/check_motion': lambda _r: _FakeFuture(SimpleNamespace(status=0, success=True)),
        'aux_control/get_current_posx': lambda _r: _FakeFuture(
            SimpleNamespace(task_pos_info=[SimpleNamespace(data=list(cur))], success=True)
        ),
    })
    be = DoosanBackend(node, poll_interval_sec=0.01, grace_sec=0.03)
    r_before = _zyz_rot_matrix(90.0, 180.0, 120.0)
    res = be.step_jog(drx=10.0, coord_ref='tool')
    assert res.ok is True
    assert len(sent) == 1
    mode, ref, pos = sent[0]
    assert mode == 0 and ref == 0  # ABS / BASE
    assert abs(pos[0] - 300.0) < 1e-3 and abs(pos[2] - 200.0) < 1e-3
    r_after = _zyz_rot_matrix(pos[3], pos[4], pos[5])
    r_expected = _mat_mul(r_before, _rot_x(10.0))
    assert _rot_geodesic_deg(r_after, r_expected) < 0.05
