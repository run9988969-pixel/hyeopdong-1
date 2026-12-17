"""두산 M0609 + RG2 전용 RobotBackend v2 구현 (비동기 모션 · 콜백 분리 · 무이동 교차검증 · 전상태 복구).

주의: ROS 2 노드(node)는 MultiThreadedExecutor(num_threads=4) 백그라운드 스레드에서 spin 중이다.
따라서 rclpy.spin_until_future_complete() 대신 threading.Event 콜백으로 대기해 스레드 충돌을 방지한다.
"""
import math
import threading
import time
from typing import Callable, Iterable, Optional, Tuple

from ..backend import CommandResult, RobotBackend
from ..packml import ABORT_TRIGGER_STATES, DsrState, HOME_JOINTS_DEG

# MoveStop.srv: 0=DR_QSTOP_STO, 1=DR_QSTOP(급정지 Cat2), 2=DR_SSTO(부드러운 정지)
DR_QSTOP = 1
DR_SSTO = 2
# ServoOff.srv: 0=STOP_TYPE_QUICK_STO(STO), 1=STOP_TYPE_QUICK(SS1)
STOP_TYPE_QUICK = 1
# SetRobotControl.srv
CONTROL_RESET_SAFE_STOP = 2
CONTROL_RESET_SAFE_OFF = 3
CONTROL_RECOVERY_SAFE_STOP = 4
CONTROL_RECOVERY_SAFE_OFF = 5
CONTROL_RESET_RECOVERY = 7
# DSR_ROBOT2.py: ON=1, OFF=0 / RG2: DO 1=닫기(잡기), DO 2=열기(놓기)
DO_ON = 1
DO_OFF = 0
RG2_CLOSE_DO = 1
RG2_OPEN_DO = 2
# SetRobotMode.srv: 0=ROBOT_MODE_MANUAL(직접교시 가능), 1=ROBOT_MODE_AUTONOMOUS
ROBOT_MODES = {'manual': 0, 'auto': 1}


def _zyz_rot_matrix(a_deg: float, b_deg: float, c_deg: float):
    """두산 ZYZ 오일러 각도(deg)를 3x3 회전 행렬로 변환한다 (Gimbal-lock 무관 비교용)."""
    a, b, c = math.radians(a_deg), math.radians(b_deg), math.radians(c_deg)
    ca, sa = math.cos(a), math.sin(a)
    cb, sb = math.cos(b), math.sin(b)
    cc, sc = math.cos(c), math.sin(c)
    return (
        (ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb),
        (sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb),
        (-sb * cc, sb * sc, cb),
    )


def _rot_x(deg: float):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(deg: float):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(deg: float):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _rot_to_zyz(r) -> Tuple[float, float, float]:
    """3x3 회전 행렬을 두산 ZYZ 오일러 각도(A, B, C deg)로 변환한다."""
    cb = max(-1.0, min(1.0, r[2][2]))
    b = math.acos(cb)
    sb = math.sin(b)
    if abs(sb) > 1e-6:
        a = math.atan2(r[1][2], r[0][2])
        c = math.atan2(r[2][1], -r[2][0])
    elif cb > 0.0:  # B ≈ 0°
        a = math.atan2(r[1][0], r[0][0])
        c = 0.0
    else:           # B ≈ 180°
        a = math.atan2(-r[1][0], -r[0][0])
        c = 0.0
    return math.degrees(a), math.degrees(b), math.degrees(c)


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _rot_geodesic_deg(r1, r2) -> float:
    """두 3x3 회전 행렬 사이의 측지 회전 각도(deg)를 계산한다."""
    tr = 0.0
    for i in range(3):
        for k in range(3):
            tr += r1[k][i] * r2[k][i]
    cos_theta = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    return math.degrees(math.acos(cos_theta))


def pose_reached(cur_posx, target_posx, pos_tol_mm: float = 1.5, ang_tol_deg: float = 1.5) -> Tuple[bool, str]:
    """직교 좌표 [X,Y,Z,A,B,C]가 목표치 허용 오차 이내인지 검증한다 (B=180° Gimbal-lock 안전)."""
    if cur_posx is None or len(cur_posx) < 6:
        return False, '현재 직교 좌표 조회 불가'
    dx = float(cur_posx[0]) - float(target_posx[0])
    dy = float(cur_posx[1]) - float(target_posx[1])
    dz = float(cur_posx[2]) - float(target_posx[2])
    pos_err = math.sqrt(dx * dx + dy * dy + dz * dz)
    r_cur = _zyz_rot_matrix(float(cur_posx[3]), float(cur_posx[4]), float(cur_posx[5]))
    r_tgt = _zyz_rot_matrix(float(target_posx[3]), float(target_posx[4]), float(target_posx[5]))
    ang_err = _rot_geodesic_deg(r_cur, r_tgt)
    if pos_err <= pos_tol_mm and ang_err <= ang_tol_deg:
        return True, 'OK'
    return False, f'위치 오차 {pos_err:.2f} mm, 자세 오차 {ang_err:.2f}°'


def joints_reached(cur_q, target_q, tol_deg: float = 0.5) -> Tuple[bool, str]:
    """6축 관절각이 목표치 허용 오차(기본 0.5°) 이내인지 검증한다."""
    if cur_q is None or len(cur_q) < 6:
        return False, '현재 관절각 조회 불가'
    err = max(abs(float(a) - float(b)) for a, b in zip(cur_q, target_q))
    if err <= tol_deg:
        return True, 'OK'
    return False, f'관절 오차 {err:.2f}° (허용 {tol_deg:.1f}°)'


def _make_client(node, srv_type, name: str, cb_group=None):
    if cb_group is not None:
        try:
            return node.create_client(srv_type, name, callback_group=cb_group)
        except TypeError:
            pass
    return node.create_client(srv_type, name)


class DoosanBackend(RobotBackend):
    name = 'doosan'

    def __init__(
        self,
        node,
        controller: str = 'dsr_controller2',
        timeout_sec: float = 15.0,
        *,
        safety_cb_group=None,
        io_cb_group=None,
        throttle_cb: Optional[Callable[[bool], None]] = None,
        joint_reader: Optional[Callable[[], Optional[list]]] = None,
        use_async_spline: bool = True,
        poll_interval_sec: float = 0.1,
        grace_sec: float = 0.25,
    ):
        self.node = node
        self.controller = controller
        self.timeout_sec = float(timeout_sec)
        self._throttle_cb = throttle_cb
        self._joint_reader = joint_reader
        self.use_async_spline = bool(use_async_spline)
        self.poll_interval_sec = float(poll_interval_sec)
        self.grace_sec = float(grace_sec)

        self._err_lock = threading.Lock()
        self._error_seq = 0
        self._last_error_text = ''
        self._latest_dsr_state: Optional[int] = None
        self._last_jog_axis = 0
        self._last_jog_ref = 0
        self._force_active = False
        self._comp_active = False

        if safety_cb_group is None or io_cb_group is None:
            try:
                from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
                if safety_cb_group is None:
                    safety_cb_group = MutuallyExclusiveCallbackGroup()
                if io_cb_group is None:
                    io_cb_group = ReentrantCallbackGroup()
            except Exception:
                pass
        self.safety_cb_group = safety_cb_group
        self.io_cb_group = io_cb_group
        self._last_pose_base: Optional[list] = None
        self._last_pose_ts: float = 0.0
        self._system_kind: str = 'unknown'
        self._throttled: bool = False

        from dsr_msgs2.srv import (
            ChangeOperationSpeed,
            CheckForceCondition,
            CheckMotion,
            CheckPositionCondition,
            GetCurrentPosj,
            GetCurrentPosx,
            GetRobotState,
            GetRobotSystem,
            GetToolForce,
            Jog,
            MoveJoint,
            MoveLine,
            MovePeriodic,
            MoveSplineJoint,
            MoveStop,
            ReleaseComplianceCtrl,
            ReleaseForce,
            ServoOff,
            SetCtrlBoxDigitalOutput,
            SetDesiredForce,
            SetRobotControl,
            SetRobotMode,
            SetSafeStopResetType,
            TaskComplianceCtrl,
        )

        self._srvs = {
            # 안전 독립 그룹 (dsr_controller2의 독립 cb_group_와 매칭)
            'move_stop': (MoveStop, _make_client(node, MoveStop, f'{controller}/motion/move_stop', safety_cb_group)),
            # 일반 IO 그룹 (Reentrant)
            'servo_off': (ServoOff, _make_client(node, ServoOff, f'{controller}/system/servo_off', io_cb_group)),
            'get_robot_state': (
                GetRobotState,
                _make_client(node, GetRobotState, f'{controller}/system/get_robot_state', io_cb_group),
            ),
            'get_robot_system': (
                GetRobotSystem,
                _make_client(node, GetRobotSystem, f'{controller}/system/get_robot_system', io_cb_group),
            ),
            'set_safe_stop_reset_type': (
                SetSafeStopResetType,
                _make_client(node, SetSafeStopResetType, f'{controller}/system/set_safe_stop_reset_type', io_cb_group),
            ),
            'set_robot_control': (
                SetRobotControl,
                _make_client(node, SetRobotControl, f'{controller}/system/set_robot_control', io_cb_group),
            ),
            'set_robot_mode': (
                SetRobotMode,
                _make_client(node, SetRobotMode, f'{controller}/system/set_robot_mode', io_cb_group),
            ),
            'change_speed': (
                ChangeOperationSpeed,
                _make_client(node, ChangeOperationSpeed, f'{controller}/motion/change_operation_speed', io_cb_group),
            ),
            'move_line': (MoveLine, _make_client(node, MoveLine, f'{controller}/motion/move_line', io_cb_group)),
            'move_joint': (MoveJoint, _make_client(node, MoveJoint, f'{controller}/motion/move_joint', io_cb_group)),
            'move_spline_joint': (
                MoveSplineJoint,
                _make_client(node, MoveSplineJoint, f'{controller}/motion/move_spline_joint', io_cb_group),
            ),
            'move_periodic': (
                MovePeriodic,
                _make_client(node, MovePeriodic, f'{controller}/motion/move_periodic', io_cb_group),
            ),
            'check_motion': (
                CheckMotion,
                _make_client(node, CheckMotion, f'{controller}/motion/check_motion', io_cb_group),
            ),
            'jog': (Jog, _make_client(node, Jog, f'{controller}/motion/jog', io_cb_group)),
            'get_posj': (
                GetCurrentPosj,
                _make_client(node, GetCurrentPosj, f'{controller}/aux_control/get_current_posj', io_cb_group),
            ),
            'get_posx': (
                GetCurrentPosx,
                _make_client(node, GetCurrentPosx, f'{controller}/aux_control/get_current_posx', io_cb_group),
            ),
            'get_tool_force': (
                GetToolForce,
                _make_client(node, GetToolForce, f'{controller}/aux_control/get_tool_force', io_cb_group),
            ),
            'check_force': (
                CheckForceCondition,
                _make_client(node, CheckForceCondition, f'{controller}/force/check_force_condition', io_cb_group),
            ),
            'check_pos': (
                CheckPositionCondition,
                _make_client(node, CheckPositionCondition, f'{controller}/force/check_position_condition', io_cb_group),
            ),
            'release_force': (
                ReleaseForce,
                _make_client(node, ReleaseForce, f'{controller}/force/release_force', io_cb_group),
            ),
            'release_comp': (
                ReleaseComplianceCtrl,
                _make_client(node, ReleaseComplianceCtrl, f'{controller}/force/release_compliance_ctrl', io_cb_group),
            ),
            'task_comp': (
                TaskComplianceCtrl,
                _make_client(node, TaskComplianceCtrl, f'{controller}/force/task_compliance_ctrl', io_cb_group),
            ),
            'set_force': (
                SetDesiredForce,
                _make_client(node, SetDesiredForce, f'{controller}/force/set_desired_force', io_cb_group),
            ),
            'set_do': (
                SetCtrlBoxDigitalOutput,
                _make_client(node, SetCtrlBoxDigitalOutput, f'{controller}/io/set_ctrl_box_digital_output', io_cb_group),
            ),
        }

    # ---- 외부 상태/알람 푸시 수신 (RosSource / ArbiterServer 연동) ---------
    def notify_error(self, level: int, group: int, code: int, msg: str = '') -> None:
        with self._err_lock:
            self._error_seq += 1
            self._last_error_text = f'group={group}, level={level}, code={code}' + (f' ({msg})' if msg else '')

    def notify_dsr_state(self, code: Optional[int]) -> None:
        with self._err_lock:
            self._latest_dsr_state = None if code is None else int(code)

    def notify_pose_base(self, pose) -> None:
        if pose is not None and len(pose) >= 6:
            vec = [float(v) for v in pose[:6]]
            if any(abs(v) > 1e-6 for v in vec):
                with self._err_lock:
                    self._last_pose_base = vec
                    self._last_pose_ts = time.monotonic()

    def notify_system_kind(self, kind: Optional[str]) -> None:
        val = str(kind or '').strip().lower()
        if val in ('real', 'virtual', 'mock'):
            with self._err_lock:
                self._system_kind = val

    def query_robot_system(self) -> str:
        srv_cls, _ = self._srvs['get_robot_system']
        ok, res, _ = self._call_raw('get_robot_system', srv_cls.Request(), timeout=2.0)
        if ok and res is not None:
            code = int(getattr(res, 'robot_system', -1))
            kind = {0: 'real', 1: 'virtual'}.get(code)
            if kind:
                self.notify_system_kind(kind)
                return kind
        return self.system_kind

    @property
    def system_kind(self) -> str:
        with self._err_lock:
            return self._system_kind

    @property
    def pose_ts(self) -> float:
        with self._err_lock:
            return float(self._last_pose_ts)

    @property
    def is_throttled(self) -> bool:
        return bool(self._throttled)

    def _set_throttle(self, throttled: bool) -> None:
        self._throttled = bool(throttled)
        if self._throttle_cb is not None:
            try:
                self._throttle_cb(bool(throttled))
            except Exception:
                pass

    # ---- 저수준 서비스 호출 ------------------------------------------------
    def _call_raw(self, key: str, req, timeout: Optional[float] = None):
        """백그라운드 spin 스레드와 충돌 없이 서비스를 동기 대기하고 응답 객체 전체를 반환한다."""
        _, cli = self._srvs[key]
        if not cli.service_is_ready():
            return False, None, f'{key} 서비스가 준비되지 않았습니다'
        done = threading.Event()
        box = {'res': None, 'err': None}
        fut = cli.call_async(req)

        def _cb(f):
            try:
                box['res'] = f.result()
            except Exception as e:
                box['err'] = e
            finally:
                done.set()

        fut.add_done_callback(_cb)
        if not done.wait(timeout=timeout if timeout is not None else self.timeout_sec):
            try:
                cli.remove_pending_request(fut)
            except Exception:
                pass
            return False, None, f'{key} 서비스 응답 시간 초과'
        if box['err'] is not None:
            return False, None, f'{key} 오류: {box["err"]}'
        res = box['res']
        ok = bool(res is not None and getattr(res, 'success', True))
        return ok, res, ('OK' if ok else f'{key} 요청이 드라이버에서 거부되었습니다')

    def _call(self, key: str, req, timeout: Optional[float] = None):
        ok, _, msg = self._call_raw(key, req, timeout=timeout)
        return ok, msg

    # ---- 상태 · 관절 · 직교 좌표 조회 --------------------------------------
    def get_robot_state(self) -> Optional[int]:
        srv_cls, _ = self._srvs['get_robot_state']
        ok, res, _ = self._call_raw('get_robot_state', srv_cls.Request(), timeout=2.0)
        if ok and res is not None:
            st = int(res.robot_state)
            self.notify_dsr_state(st)
            return st
        with self._err_lock:
            return self._latest_dsr_state

    def current_joints(self) -> Optional[list]:
        if self._joint_reader is not None:
            try:
                q = self._joint_reader()
                if q is not None and len(q) == 6:
                    return [float(v) for v in q]
            except Exception:
                pass
        srv_cls, _ = self._srvs['get_posj']
        ok, res, _ = self._call_raw('get_posj', srv_cls.Request(), timeout=2.0)
        if ok and res is not None and len(getattr(res, 'pos', ())) == 6:
            return [float(v) for v in res.pos]
        return None

    @property
    def pose(self) -> Optional[list]:
        return list(self._last_pose_base) if self._last_pose_base is not None else None

    def current_posx(self, ref: int = 0) -> Optional[list]:
        srv_cls, _ = self._srvs['get_posx']
        req = srv_cls.Request()
        req.ref = int(ref)
        ok, res, _ = self._call_raw('get_posx', req, timeout=2.0)
        if ok and res is not None and getattr(res, 'task_pos_info', None):
            data = res.task_pos_info[0].data
            if len(data) >= 6:
                pose = [float(v) for v in data[:6]]
                if int(ref) == 0 and any(abs(v) > 1e-6 for v in pose):
                    self.notify_pose_base(pose)
                return pose
        return None

    def _fire_move_stop(self, stop_mode: int = DR_QSTOP) -> bool:
        srv_cls, cli = self._srvs['move_stop']
        if not cli.service_is_ready():
            return False
        req = srv_cls.Request()
        req.stop_mode = int(stop_mode)
        cli.call_async(req)
        return True

    # ---- 비동기 모션(sync_type=1) + check_motion + 무이동 교차검증 ----------
    def _exec_async_motion(
        self,
        key: str,
        req,
        *,
        timeout: float,
        label: str,
        verify_fn: Optional[Callable[[], Tuple[bool, str]]] = None,
    ) -> CommandResult:
        with self._err_lock:
            err_before = self._error_seq
        self._set_throttle(True)
        try:
            req.sync_type = 1   # amovel / amovej / amovesj (콜백 그룹 점유 0ms)
            ok, msg = self._call(key, req, timeout=5.0)
            if not ok:
                return CommandResult(False, f'{label} 실패: {msg}')

            t0 = time.monotonic()
            deadline = t0 + float(timeout)
            saw_busy = False
            idle_zeros = 0
            chk_cls, _ = self._srvs['check_motion']

            while time.monotonic() < deadline:
                if self.is_cancelled():
                    self._fire_move_stop(DR_QSTOP)
                    return CommandResult(False, f'{label} 중단됨 (취소/E-STOP)', data={'locked': True})

                with self._err_lock:
                    cur_dsr = self._latest_dsr_state
                    err_now = self._error_seq
                    err_txt = self._last_error_text
                if cur_dsr in ABORT_TRIGGER_STATES:
                    return CommandResult(False, f'{label} 안전정지 중단 (DsrState={cur_dsr})', data={'locked': True})
                if err_now > err_before:
                    return CommandResult(False, f'{label} 드라이버 알람 중단: {err_txt}')

                ok_c, res_c, msg_c = self._call_raw('check_motion', chk_cls.Request(), timeout=1.5)
                if not ok_c or res_c is None:
                    return CommandResult(False, f'{label} 상태 확인 실패: {msg_c}')

                status = int(res_c.status)
                if status in (1, 2):
                    saw_busy = True
                    idle_zeros = 0
                elif status == 0:
                    if saw_busy:
                        with self._err_lock:
                            if self._error_seq > err_before:
                                return CommandResult(False, f'{label} 드라이버 알람 발생: {self._last_error_text}')
                        return CommandResult(True, f'{label} 완료')
                    idle_zeros += 1
                    elapsed = time.monotonic() - t0
                    if elapsed >= self.grace_sec or idle_zeros >= 3:
                        # status in (1,2) 미관측 채 0 종료 → False-Success 교차 검증 필수!
                        with self._err_lock:
                            if self._error_seq > err_before:
                                return CommandResult(False, f'{label} 드라이버 알람으로 거부됨: {self._last_error_text}')
                        # 힘·순응 제어 활성 중에는 접촉 평형으로 목표 Z 미도달 정지가 정상 동작이므로 위치 검증 예외
                        if verify_fn is not None and not (self._force_active or self._comp_active):
                            v_ok, v_why = verify_fn()
                            if not v_ok:
                                return CommandResult(False, f'{label} 비동기 모션 미실행(목표 미도달: {v_why})')
                        return CommandResult(True, f'{label} 완료')

                time.sleep(self.poll_interval_sec)

            self._fire_move_stop(DR_QSTOP)
            return CommandResult(False, f'{label} 응답 시간 초과 ({timeout:.0f}s)')
        finally:
            self._set_throttle(False)

    # ---- 최우선 정지 · 전상태 안전 복구 ------------------------------------
    def estop(self) -> CommandResult:
        if not self._fire_move_stop(DR_QSTOP):
            return CommandResult(False, 'E-STOP 실패: move_stop 서비스 준비 안 됨')
        for key in ('release_force', 'release_comp'):
            s_cls, s_cli = self._srvs[key]
            if s_cli.service_is_ready():
                try:
                    s_cli.call_async(s_cls.Request())
                except Exception:
                    pass
        return CommandResult(True, 'E-STOP (DR_QSTOP) 전송 완료')

    def servo_off(self) -> CommandResult:
        self.estop()
        time.sleep(0.05)
        srv_cls, _ = self._srvs['servo_off']
        req = srv_cls.Request()
        req.stop_type = STOP_TYPE_QUICK
        ok, msg = self._call('servo_off', req, timeout=5.0)
        return CommandResult(
            ok,
            '서보 차단(SS1 · STATE_SAFE_OFF) 완료' if ok else f'서보 차단(SS1) 실패: {msg}',
        )

    def _wait_robot_state(self, expected: Iterable[int], timeout: float) -> Tuple[bool, Optional[int]]:
        """SetRobotControl 버그(무조건 success=true) 우회: 10 Hz GetRobotState로 실제 전이 확인."""
        targets = set(int(x) for x in expected)
        deadline = time.monotonic() + float(timeout)
        last_st = None
        while time.monotonic() < deadline:
            st = self.get_robot_state()
            last_st = st
            if st in targets:
                return True, st
            time.sleep(self.poll_interval_sec)
        return False, last_st

    def reset_safety(self, robot_state=None) -> CommandResult:
        st = self.get_robot_state() if robot_state is None else int(robot_state)
        if st is None:
            return CommandResult(
                False,
                '드라이버 상태를 읽지 못했습니다 — 브링업 연결을 확인한 뒤 다시 시도하세요',
                data={'conflict': True, 'dsr_state': None},
            )
        if st == int(DsrState.EMERGENCY_STOP):
            return CommandResult(
                False,
                '물리 E-STOP 버튼을 먼저 해제하세요',
                data={'conflict': True, 'dsr_state': st},
            )
        if st == int(DsrState.STANDBY):
            return CommandResult(True, '이미 대기(STANDBY) 상태입니다', data={'dsr_state': st})

        self._set_throttle(True)
        try:
            ctrl_cls, _ = self._srvs['set_robot_control']
            req = ctrl_cls.Request()

            if st == int(DsrState.SAFE_OFF):
                req.robot_control = CONTROL_RESET_SAFE_OFF
                ok, msg = self._call('set_robot_control', req, timeout=5.0)
                if not ok:
                    return CommandResult(False, f'서보 꺼짐(SAFE_OFF) 리셋 실패: {msg}')
                ok_w, cur = self._wait_robot_state({DsrState.STANDBY}, timeout=5.0)
                if not ok_w:
                    return CommandResult(False, f'서보 ON 미완료 (현재 상태: {cur})', data={'dsr_state': cur})
                return CommandResult(True, '서보 꺼짐(SAFE_OFF) 리셋 완료 → STANDBY', data={'dsr_state': cur})

            if st == int(DsrState.SAFE_STOP2):
                req.robot_control = CONTROL_RECOVERY_SAFE_STOP
                ok, msg = self._call('set_robot_control', req, timeout=5.0)
                if not ok:
                    return CommandResult(False, f'SAFE_STOP2 복구 진입 실패: {msg}')
                ok_w, cur = self._wait_robot_state({DsrState.RECOVERY, DsrState.STANDBY}, timeout=3.0)
                if not ok_w:
                    return CommandResult(False, f'RECOVERY 모드 진입 실패 (현재 상태: {cur})', data={'dsr_state': cur})
                return CommandResult(True, f'SAFE_STOP2 복구 진입 완료 (DsrState={cur})', data={'dsr_state': cur})

            if st == int(DsrState.SAFE_OFF2):
                req.robot_control = CONTROL_RECOVERY_SAFE_OFF
                ok, msg = self._call('set_robot_control', req, timeout=5.0)
                if not ok:
                    return CommandResult(False, f'SAFE_OFF2 복구 진입 실패: {msg}')
                ok_w, cur = self._wait_robot_state({DsrState.RECOVERY, DsrState.STANDBY}, timeout=5.0)
                if not ok_w:
                    return CommandResult(False, f'RECOVERY 모드 진입 실패 (현재 상태: {cur})', data={'dsr_state': cur})
                return CommandResult(True, f'SAFE_OFF2 복구 진입 완료 (DsrState={cur})', data={'dsr_state': cur})

            if st == int(DsrState.RECOVERY):
                req.robot_control = CONTROL_RESET_RECOVERY
                ok, msg = self._call('set_robot_control', req, timeout=5.0)
                if not ok:
                    return CommandResult(False, f'RECOVERY 탈출 실패: {msg}')
                ok_w, cur = self._wait_robot_state({DsrState.STANDBY}, timeout=3.0)
                if not ok_w:
                    return CommandResult(
                        False,
                        f'RECOVERY 탈출 실패 (관절 한계·충돌 구간 확인, 현재 상태: {cur})',
                        data={'dsr_state': cur},
                    )
                return CommandResult(True, 'RECOVERY 탈출 완료 → STANDBY', data={'dsr_state': cur})

            # 기본 SAFE_STOP(5) 또는 미확인 상태
            rst_cls, _ = self._srvs['set_safe_stop_reset_type']
            rst_req = rst_cls.Request()
            rst_req.reset_type = 0  # DEFAULT (PROGRAM_STOP)
            self._call('set_safe_stop_reset_type', rst_req, timeout=3.0)

            req.robot_control = CONTROL_RESET_SAFE_STOP
            ok, msg = self._call('set_robot_control', req, timeout=5.0)
            if not ok:
                return CommandResult(False, f'안전정지(SAFE_STOP) 리셋 실패: {msg}')
            ok_w, cur = self._wait_robot_state({DsrState.STANDBY}, timeout=3.0)
            if not ok_w:
                return CommandResult(False, f'SAFE_STOP 미해제 (현재 상태: {cur})', data={'dsr_state': cur})
            return CommandResult(True, '안전정지(SAFE_STOP) 리셋 완료 → STANDBY', data={'dsr_state': cur})
        finally:
            self._set_throttle(False)

    # ---- 연속 조그 (Hold-to-Run) -------------------------------------------
    def jog(self, axis: int, ref: int, speed_pct: float) -> CommandResult:
        srv_cls, _ = self._srvs['jog']
        req = srv_cls.Request()
        req.jog_axis = int(axis)
        req.move_reference = int(ref)
        req.speed = max(-100.0, min(100.0, float(speed_pct)))
        self._last_jog_axis = req.jog_axis
        self._last_jog_ref = req.move_reference
        self._set_throttle(req.speed != 0.0)
        ok, msg = self._call('jog', req, timeout=1.0)
        if not ok and req.speed == 0.0:
            self._fire_move_stop(DR_QSTOP)
        return CommandResult(
            ok,
            f'연속 조그 적용 (axis={req.jog_axis}, ref={req.move_reference}, speed={req.speed:.1f}%)'
            if ok else f'연속 조그 실패: {msg}',
        )

    def jog_stop(self) -> CommandResult:
        srv_cls, _ = self._srvs['jog']
        req = srv_cls.Request()
        req.jog_axis = int(self._last_jog_axis)
        req.move_reference = int(self._last_jog_ref)
        req.speed = 0.0
        try:
            ok, msg = self._call('jog', req, timeout=0.1)
            if not ok:
                self._fire_move_stop(DR_QSTOP)
                return CommandResult(True, f'jog(0) 지연/실패({msg}) → MoveStop(DR_QSTOP) 폴백 정지 완료')
            return CommandResult(True, '연속 조그 정지 완료')
        finally:
            self._set_throttle(False)

    # ---- 스텝 조그 · 후퇴 · 홈 · 일반 모션 (모두 비동기) --------------------
    def _make_rel_line_verifier(self, before_posx, dx, dy, dz, drz, ref_code: int = 0):
        expected_dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        def _verify():
            if expected_dist <= 1.0 and abs(drz) <= 1.0:
                return True, 'OK'
            after = self.current_posx(ref=0)
            if before_posx is None or after is None:
                return False, '상대 이동 후 현재 좌표 확인 불가'
            r_before = _zyz_rot_matrix(float(before_posx[3]), float(before_posx[4]), float(before_posx[5]))
            if ref_code == 1:  # DR_TOOL: 시작 TCP 회전행렬로 변위/회전을 Base 기준 기대 목표 포즈로 변환
                d_base = _mat_vec(r_before, (dx, dy, dz))
                exp_pos = (before_posx[0] + d_base[0], before_posx[1] + d_base[1], before_posx[2] + d_base[2])
                exp_r = _mat_mul(r_before, _rot_z(drz))
            else:              # DR_BASE
                exp_pos = (before_posx[0] + dx, before_posx[1] + dy, before_posx[2] + dz)
                exp_r = _mat_mul(_rot_z(drz), r_before)
            pos_err = math.sqrt(
                (after[0] - exp_pos[0]) ** 2
                + (after[1] - exp_pos[1]) ** 2
                + (after[2] - exp_pos[2]) ** 2
            )
            r_after = _zyz_rot_matrix(float(after[3]), float(after[4]), float(after[5]))
            ang_err = _rot_geodesic_deg(r_after, exp_r)
            if pos_err <= 1.5 and ang_err <= 1.5:
                return True, 'OK'
            return False, f'상대 이동 목표 오차: 위치 {pos_err:.2f} mm, 자세 {ang_err:.2f}°'

        return _verify

    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base',
                 drx=0.0, dry=0.0) -> CommandResult:
        srv_cls, _ = self._srvs['move_line']
        ref_code = 1 if coord_ref == 'tool' else 0
        ref_tag = 'TCP' if ref_code == 1 else 'Base'
        before = self.current_posx(ref=0)
        dx, dy, dz = float(dx), float(dy), float(dz)
        drx, dry, drz = float(drx), float(dry), float(drz)
        req = srv_cls.Request()
        req.vel = [float(vel), 20.0]
        req.acc = [60.0, 40.0]
        req.time = 0.0
        req.radius = 0.0
        req.blend_type = 0
        if drx != 0.0 or dry != 0.0:
            # 두산 REL movel의 (A,B,C)는 ZYZ 오일러각이므로 Rx/Ry 회전은 회전행렬 합성 후 ABS(Base)로 전송
            if before is None or len(before) < 6:
                return CommandResult(False, f'스텝 조그 [{ref_tag}] 실패: 현재 직교 좌표 조회 불가')
            r_before = _zyz_rot_matrix(float(before[3]), float(before[4]), float(before[5]))
            r_delta = _mat_mul(_mat_mul(_rot_x(drx), _rot_y(dry)), _rot_z(drz))
            if ref_code == 1:
                d_base = _mat_vec(r_before, (dx, dy, dz))
                tx, ty, tz = before[0] + d_base[0], before[1] + d_base[1], before[2] + d_base[2]
                r_target = _mat_mul(r_before, r_delta)
            else:
                tx, ty, tz = before[0] + dx, before[1] + dy, before[2] + dz
                r_target = _mat_mul(r_delta, r_before)
            ta, tb, tc = _rot_to_zyz(r_target)
            target_abs = [tx, ty, tz, ta, tb, tc]
            req.pos = target_abs
            req.ref = 0     # DR_BASE
            req.mode = 0    # DR_MV_MOD_ABS
            verify_fn = lambda: pose_reached(self.current_posx(ref=0), target_abs)
        else:
            req.pos = [dx, dy, dz, 0.0, 0.0, drz]
            req.ref = ref_code
            req.mode = 1    # DR_MV_MOD_REL
            verify_fn = self._make_rel_line_verifier(before, dx, dy, dz, drz, ref_code=ref_code)
        res = self._exec_async_motion(
            'move_line',
            req,
            timeout=15.0,
            label=f'스텝 조그 [{ref_tag}]',
            verify_fn=verify_fn,
        )
        if res.ok:
            rot_txt = f'dRx={drx:+.1f}, dRy={dry:+.1f}, dRz={drz:+.1f}°' if (drx or dry) else f'dRz={drz:+.1f}°'
            return CommandResult(
                True,
                f'스텝 조그 완료 [{ref_tag}] (dX={dx:+.1f}, dY={dy:+.1f}, dZ={dz:+.1f} mm, {rot_txt})',
                data={'coord_ref': coord_ref},
            )
        return res

    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        res = self.step_jog(dz=dz, vel=vel)
        if res.ok:
            return CommandResult(True, f'수직 후퇴 완료 (+{dz:.1f} mm)')
        return CommandResult(False, f'수직 후퇴 실패: {res.message}', data=res.data)

    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        if current_z is not None and current_z < safe_z:
            lift = min(150.0, max(20.0, safe_z - current_z))
            r = self.retract_z(dz=lift, vel=30.0)
            if not r.ok:
                return CommandResult(False, f'홈 복귀 전 안전 후퇴 실패: {r.message}', data=r.data)

        if self.is_cancelled():
            return CommandResult(False, '홈 복귀 중단됨 (취소/E-STOP)', data={'locked': True})

        srv_cls, _ = self._srvs['move_joint']
        req = srv_cls.Request()
        req.pos = list(HOME_JOINTS_DEG)
        req.vel = float(vel_j)
        req.acc = 30.0
        req.time = 0.0
        req.radius = 0.0
        req.mode = 0
        req.blend_type = 0
        return self._exec_async_motion(
            'move_joint',
            req,
            timeout=25.0,
            label='홈 위치 복귀',
            verify_fn=lambda: joints_reached(self.current_joints(), HOME_JOINTS_DEG),
        )

    def set_robot_mode(self, mode: str) -> CommandResult:
        srv_cls, _ = self._srvs['set_robot_mode']
        req = srv_cls.Request()
        req.robot_mode = ROBOT_MODES[mode]
        ok, msg = self._call('set_robot_mode', req, timeout=5.0)
        ko = '직접교시(손 조작)' if mode == 'manual' else 'PC 원격제어'
        return CommandResult(ok, f'{ko} 모드로 전환' if ok else f'{ko} 모드 전환 실패: {msg}')

    def set_speed(self, percent: int) -> CommandResult:
        srv_cls, _ = self._srvs['change_speed']
        req = srv_cls.Request()
        req.speed = int(percent)
        ok, msg = self._call('change_speed', req, timeout=3.0)
        return CommandResult(ok, f'운전 속도 {percent}%' if ok else f'운전 속도 변경 실패: {msg}')

    @staticmethod
    def _ref_code(coord_ref, user_coord_id=None):
        if coord_ref == 'tool':
            return 1
        if coord_ref == 'user' and user_coord_id is not None:
            return int(user_coord_id)
        return 0

    def move_line(self, pos, vel=60.0, acc=80.0, coord_ref='base', mode='abs', user_coord_id=None) -> CommandResult:
        srv_cls, _ = self._srvs['move_line']
        ref_code = self._ref_code(coord_ref, user_coord_id)
        target = [float(v) for v in pos]
        before = self.current_posx(ref=0) if mode == 'rel' else None
        req = srv_cls.Request()
        req.pos = target
        req.vel = [float(vel), 30.0]
        req.acc = [float(acc), 60.0]
        req.time = 0.0
        req.radius = 0.0
        req.ref = ref_code
        req.mode = 1 if mode == 'rel' else 0
        req.blend_type = 0
        if mode == 'abs':
            verify = lambda: pose_reached(self.current_posx(ref=ref_code if ref_code != 1 else 0), target)
        else:
            verify = self._make_rel_line_verifier(before, target[0], target[1], target[2], target[5], ref_code=ref_code)
        return self._exec_async_motion(
            'move_line',
            req,
            timeout=30.0,
            label=f'move_line ({coord_ref}/{mode})',
            verify_fn=verify,
        )

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        srv_cls, _ = self._srvs['move_joint']
        vec = [float(v) for v in pos_deg]
        if mode == 'rel':
            q0 = self.current_joints()
            target_q = [q0[i] + vec[i] for i in range(6)] if q0 is not None else None
        else:
            target_q = vec
        req = srv_cls.Request()
        req.pos = vec
        req.vel = float(vel)
        req.acc = float(acc)
        req.time = 0.0
        req.radius = 0.0
        req.mode = 1 if mode == 'rel' else 0
        req.blend_type = 0
        verify = (lambda: joints_reached(self.current_joints(), target_q)) if target_q is not None else None
        return self._exec_async_motion(
            'move_joint',
            req,
            timeout=30.0,
            label=f'move_joint ({mode})',
            verify_fn=verify,
        )

    def move_joint_path(self, waypoints_deg, vel=30.0, acc=40.0) -> CommandResult:
        if len(waypoints_deg) == 1:
            return self.move_joint(waypoints_deg[0], vel=vel, acc=acc, mode='abs')
        from std_msgs.msg import Float64MultiArray
        srv_cls, _ = self._srvs['move_spline_joint']
        req = srv_cls.Request()
        req.pos = [Float64MultiArray(data=[float(v) for v in wp]) for wp in waypoints_deg]
        req.pos_cnt = len(waypoints_deg)
        req.vel = [float(vel)] * 6
        req.acc = [float(acc)] * 6
        req.time = 0.0
        req.mode = 0
        target_end = [float(v) for v in waypoints_deg[-1]]
        if not self.use_async_spline:
            req.sync_type = 0
            ok, msg = self._call('move_spline_joint', req, timeout=60.0)
            return CommandResult(
                ok,
                f'move_joint_path 완료 ({len(waypoints_deg)}점)' if ok else f'move_joint_path 실패: {msg}',
                data={'waypoints': len(waypoints_deg)},
            )
        res = self._exec_async_motion(
            'move_spline_joint',
            req,
            timeout=60.0,
            label=f'move_joint_path ({len(waypoints_deg)}점)',
            verify_fn=lambda: joints_reached(self.current_joints(), target_end),
        )
        return CommandResult(res.ok, res.message, data={**res.data, 'waypoints': len(waypoints_deg)})

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0, timeout: float = 5.0) -> CommandResult:
        t_out = float(timeout)
        if not enable:
            # 활성화 역순 강제 해제: release_force -> release_compliance_ctrl
            ok1, m1 = self._call('release_force', self._srvs['release_force'][0].Request(), timeout=t_out)
            ok2, m2 = self._call('release_comp', self._srvs['release_comp'][0].Request(), timeout=t_out)
            ok = ok1 and ok2
            self._force_active = False
            self._comp_active = False
            return CommandResult(ok, '힘·순응제어 해제 완료' if ok else f'힘·순응제어 해제 일부 실패: {m1}, {m2}')
        ref = self._ref_code(coord_ref, user_coord_id)
        comp_cls, _ = self._srvs['task_comp']
        comp_req = comp_cls.Request()
        comp_req.stx = list(stiffness) if stiffness is not None else [3000.0, 3000.0, 3000.0, 200.0, 200.0, 200.0]
        comp_req.ref = ref
        comp_req.time = 0.0
        ok, msg = self._call('task_comp', comp_req, timeout=t_out)
        if not ok:
            return CommandResult(False, f'순응제어 시작 실패: {msg}')
        self._comp_active = True
        has_desired = f_target is not None and f_dir is not None and any(int(x) != 0 for x in f_dir)
        if has_desired:
            f_cls, _ = self._srvs['set_force']
            f_req = f_cls.Request()
            f_req.fd = [float(v) for v in f_target]
            f_req.dir = [int(v) for v in f_dir]
            f_req.ref = ref
            f_req.time = 0.0
            f_req.mod = int(mod)
            ok, msg = self._call('set_force', f_req, timeout=t_out)
            if not ok:
                return CommandResult(False, f'목표 힘 설정 실패: {msg}')
            self._force_active = True
            return CommandResult(True, f'힘·순응제어 활성 ({coord_ref})')
        self._force_active = False
        return CommandResult(True, f'순수 순응제어 활성 ({coord_ref})')

    # ---- 원자적 힘 제어 프리미티브 (25 Hz 스로틀링 · 안전 종료 순서 강제) ---
    _DR_COND_NONE = -10000.0
    _FORCE_POLL_SEC = 0.04   # 25 Hz (dsr_controller2 서비스 큐 보호)
    _FZ_BIAS_MAX_N = 10.0
    _STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
    _STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
    _STX_SLIDE = [3000.0, 3000.0, 300.0, 200.0, 200.0, 200.0]
    _DEFAULT_WIGGLE_AMP = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
    _DEFAULT_WIGGLE_PERIOD = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]

    def _get_tool_force_base(self) -> Optional[list]:
        srv_cls, _ = self._srvs['get_tool_force']
        req = srv_cls.Request()
        req.ref = 0  # DR_BASE
        ok, res, _ = self._call_raw('get_tool_force', req, timeout=1.5)
        if ok and res is not None and getattr(res, 'success', False):
            tf = getattr(res, 'tool_force', None)
            if tf is not None and len(tf) >= 6:
                return [float(v) for v in tf[:6]]
        return None

    def _sleep_cancelable(self, sec: float) -> bool:
        """sec 동안 20ms 간격으로 취소를 감시하며 대기. 취소되면 True."""
        end = time.monotonic() + max(0.0, float(sec))
        while time.monotonic() < end:
            if self.is_cancelled():
                return True
            time.sleep(min(0.02, max(0.0, end - time.monotonic())))
        return self.is_cancelled()

    def _wait_motion_stopped(self, timeout_sec: float = 1.5) -> bool:
        """비동기 모션이 완전히 정지(check_motion == 0)할 때까지 대기한다."""
        chk_cls, _ = self._srvs['check_motion']
        deadline = time.monotonic() + max(0.2, float(timeout_sec))
        while time.monotonic() < deadline:
            ok, res, _ = self._call_raw('check_motion', chk_cls.Request(), timeout=1.0)
            if ok and res is not None and int(getattr(res, 'status', 0)) == 0:
                return True
            time.sleep(self._FORCE_POLL_SEC)
        return False

    def _stop_and_release_force(self, stop_motion: bool = False, settle_sec: float = 0.0) -> None:
        """비동기 모션 정지(check_motion==0) 확인 후 force -> compliance 역순 해제."""
        if stop_motion:
            self._fire_move_stop(DR_SSTO)
            if not self._wait_motion_stopped(timeout_sec=1.5):
                self._fire_move_stop(DR_QSTOP)
                self._wait_motion_stopped(timeout_sec=0.8)
            if settle_sec > 0.0:
                time.sleep(settle_sec)
        try:
            self.force_control(enable=False, timeout=2.0)
        except Exception:
            pass

    def _safety_aborted(self) -> Optional[int]:
        cur = self.get_robot_state()
        if cur in (3, 5, 6, 9, 10):
            return cur
        return None

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        stx = [float(v) for v in stiffness[:6]] if (stiffness is not None and len(stiffness) == 6 and any(v > 0 for v in stiffness)) else list(self._STX_HARD)
        tries = 2 if float(min_travel_mm) > 0.0 else 1
        last_travel = 0.0
        last_pose = None

        for attempt in range(tries):
            if self.is_cancelled():
                return CommandResult(False, 'force_down 시작 전 중단됨', data={'locked': True})
            p0 = self.current_posx(ref=0)
            z0 = float(p0[2]) if p0 is not None else None
            push_eff = float(push_n)
            th_eff = float(threshold_n)

            if float(min_travel_mm) > 0.0:
                tf = self._get_tool_force_base()
                if tf is not None:
                    fz0 = float(tf[2])
                    if abs(fz0) > self._FZ_BIAS_MAX_N:
                        return CommandResult(
                            False,
                            f'힘 센서 초기 바이어스 초과 (Fz={fz0:.2f} N > {self._FZ_BIAS_MAX_N:.1f} N)',
                            data={'error_code': 'FORCE_BIAS'},
                        )
                    bias = max(fz0, 0.0)
                    push_eff += bias
                    th_eff += bias

            met = False
            aborted_msg = ''
            aborted_locked = False
            try:
                fc_res = self.force_control(
                    enable=True,
                    f_target=[0.0, 0.0, -push_eff, 0.0, 0.0, 0.0],
                    f_dir=[0, 0, 1, 0, 0, 0],
                    stiffness=stx,
                    coord_ref='base',
                    mod=0,
                )
                if not fc_res.ok:
                    return CommandResult(False, f'force_down 시작 실패: {fc_res.message}')
                if self._sleep_cancelable(0.15):
                    aborted_msg = 'force_down 중단됨 (취소 감지)'
                    aborted_locked = True
                else:
                    cf_cls, _ = self._srvs['check_force']
                    cf_req = cf_cls.Request()
                    cf_req.axis = 2  # DR_AXIS_Z
                    cf_req.min = float(th_eff)
                    cf_req.max = self._DR_COND_NONE
                    cf_req.ref = 0   # DR_BASE
                    deadline = time.monotonic() + max(0.5, float(timeout_sec))
                    while time.monotonic() < deadline:
                        if self.is_cancelled():
                            aborted_msg = 'force_down 중단됨 (취소 감지)'
                            aborted_locked = True
                            break
                        bad_dsr = self._safety_aborted()
                        if bad_dsr is not None:
                            aborted_msg = f'force_down 안전정지 중단 (DsrState={bad_dsr})'
                            aborted_locked = True
                            break
                        ok_cf, res_cf, _ = self._call_raw('check_force', cf_req, timeout=1.5)
                        if ok_cf and res_cf is not None and bool(getattr(res_cf, 'success', False)):
                            met = True
                            break
                        time.sleep(self._FORCE_POLL_SEC)
                    if met and float(hold_sec) > 0.0:
                        if self._sleep_cancelable(float(hold_sec)):
                            aborted_msg = 'force_down 유지 중 중단됨 (취소 감지)'
                            aborted_locked = True
                            met = False
                    last_pose = self.current_posx(ref=0)
            finally:
                self._stop_and_release_force(stop_motion=False)

            if aborted_msg:
                return CommandResult(False, aborted_msg, data={'locked': aborted_locked})
            if not met:
                return CommandResult(
                    False,
                    f'force_down 접촉 타임아웃 ({push_eff:.1f} N, {timeout_sec:.1f} s)',
                    data={
                        'error_code': 'FORCE_TIMEOUT',
                        'condition_met': False,
                        'final_pose': last_pose or self.pose or [0.0] * 6,
                    },
                )
            z1 = float(last_pose[2]) if last_pose is not None else 0.0
            last_travel = (z0 - z1) if (z0 is not None and last_pose is not None) else float(min_travel_mm)
            if float(min_travel_mm) <= 0.0 or last_travel >= float(min_travel_mm):
                return CommandResult(
                    True,
                    f'force_down 접촉 완료 (push={push_eff:.1f}N, z={z1:.2f}mm, travel={last_travel:.2f}mm)',
                    data={
                        'condition_met': True,
                        'contact_z_mm': z1,
                        'travel_mm': round(last_travel, 3),
                        'final_pose': list(last_pose) if last_pose is not None else (self.pose or [0.0] * 6),
                        'pose': list(last_pose) if last_pose is not None else (self.pose or [0.0] * 6),
                    },
                )
            if attempt + 1 < tries:
                if self._sleep_cancelable(0.3):
                    return CommandResult(False, 'force_down 재시도 대기 중 중단됨', data={'locked': True})

        return CommandResult(
            False,
            f'힘 센서 오검출 (하강 {last_travel:+.2f} mm < 최소 {float(min_travel_mm):.2f} mm)',
            data={
                'error_code': 'FORCE_FALSE_TRIGGER',
                'condition_met': False,
                'contact_z_mm': float(last_pose[2]) if last_pose is not None else 0.0,
                'travel_mm': round(last_travel, 3),
                'final_pose': list(last_pose) if last_pose is not None else (self.pose or [0.0] * 6),
            },
        )

    def wiggle_place(
        self,
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp=None,
        period=None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness=None,
    ) -> CommandResult:
        if self.is_cancelled():
            return CommandResult(False, 'wiggle_place 시작 전 중단됨', data={'locked': True})
        stx = [float(v) for v in stiffness[:6]] if (stiffness is not None and len(stiffness) == 6 and any(v > 0 for v in stiffness)) else list(self._STX_SOFT)
        amp_vec = [float(v) for v in amp[:6]] if (amp is not None and len(amp) == 6 and any(abs(v) > 1e-9 for v in amp)) else list(self._DEFAULT_WIGGLE_AMP)
        per_vec = [float(v) for v in period[:6]] if (period is not None and len(period) == 6 and all(v > 0 for v in period)) else list(self._DEFAULT_WIGGLE_PERIOD)
        ref_code = 1 if str(periodic_ref or 'tool').strip().lower() == 'tool' else 0

        p0 = self.current_posx(ref=0)
        z0 = float(p0[2]) if p0 is not None else 0.0
        engaged = False
        motion_started = False
        aborted_msg = ''
        aborted_locked = False
        try:
            fc_res = self.force_control(
                enable=True,
                f_target=[0.0, 0.0, -float(push_n), 0.0, 0.0, 0.0],
                f_dir=[0, 0, 1, 0, 0, 0],
                stiffness=stx,
                coord_ref='base',
                mod=0,
            )
            if not fc_res.ok:
                return CommandResult(False, f'wiggle_place 힘 제어 시작 실패: {fc_res.message}')
            if self._sleep_cancelable(0.15):
                aborted_msg = 'wiggle_place 중단됨 (취소 감지)'
                aborted_locked = True
            else:
                mp_cls, _ = self._srvs['move_periodic']
                mp_req = mp_cls.Request()
                mp_req.amp = amp_vec
                mp_req.periodic = per_vec
                mp_req.acc = 0.2
                mp_req.repeat = 20
                mp_req.ref = ref_code
                mp_req.sync_type = 1  # ASYNC
                ok_mp, msg_mp = self._call('move_periodic', mp_req, timeout=3.0)
                if not ok_mp:
                    return CommandResult(False, f'wiggle_place move_periodic 실패: {msg_mp}')
                motion_started = True

                cp_cls, _ = self._srvs['check_pos']
                cp_req = cp_cls.Request()
                cp_req.axis = 2  # DR_AXIS_Z
                cp_req.min = self._DR_COND_NONE
                cp_req.max = float(target_z_max_mm)
                cp_req.ref = 0   # DR_BASE
                cp_req.mode = 0  # DR_MV_MOD_ABS
                cp_req.pos = [0.0] * 6

                chk_cls, _ = self._srvs['check_motion']
                deadline = time.monotonic() + max(0.5, float(timeout_sec))
                while time.monotonic() < deadline:
                    if self.is_cancelled():
                        aborted_msg = 'wiggle_place 중단됨 (취소 감지)'
                        aborted_locked = True
                        break
                    bad_dsr = self._safety_aborted()
                    if bad_dsr is not None:
                        aborted_msg = f'wiggle_place 안전정지 중단 (DsrState={bad_dsr})'
                        aborted_locked = True
                        break
                    ok_cp, res_cp, _ = self._call_raw('check_pos', cp_req, timeout=1.5)
                    if ok_cp and res_cp is not None and bool(getattr(res_cp, 'success', False)):
                        engaged = True
                        break
                    ok_cm, res_cm, _ = self._call_raw('check_motion', chk_cls.Request(), timeout=1.0)
                    if ok_cm and res_cm is not None and int(getattr(res_cm, 'status', 1)) == 0:
                        break
                    time.sleep(self._FORCE_POLL_SEC)
        finally:
            self._stop_and_release_force(stop_motion=motion_started, settle_sec=0.2)

        if aborted_msg:
            return CommandResult(False, aborted_msg, data={'locked': aborted_locked})
        p1 = self.current_posx(ref=0) or p0 or [0.0] * 6
        z1 = float(p1[2])
        return CommandResult(
            True,
            f'wiggle_place {"맞물림 완료" if engaged else "타임아웃(미맞물림)"} (z={z1:.2f}mm, 목표<={target_z_max_mm:.2f}mm)',
            data={
                'condition_met': engaged,
                'contact_z_mm': z1,
                'travel_mm': round(z0 - z1, 3),
                'final_pose': list(p1),
                'pose': list(p1),
            },
        )

    def slide_to(
        self,
        target_pose_base,
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness=None,
    ) -> CommandResult:
        if self.is_cancelled():
            return CommandResult(False, 'slide_to 시작 전 중단됨', data={'locked': True})
        stx = [float(v) for v in stiffness[:6]] if (stiffness is not None and len(stiffness) == 6 and any(v > 0 for v in stiffness)) else list(self._STX_SLIDE)
        p0 = self.current_posx(ref=0)
        tf0 = self._get_tool_force_base()
        fx0, fy0 = (float(tf0[0]), float(tf0[1])) if tf0 is not None else (0.0, 0.0)

        hit = False
        motion_started = False
        aborted_msg = ''
        aborted_locked = False
        try:
            fc_res = self.force_control(
                enable=True,
                f_target=[0.0, 0.0, -float(push_n), 0.0, 0.0, 0.0],
                f_dir=[0, 0, 1, 0, 0, 0],
                stiffness=stx,
                coord_ref='base',
                mod=0,
            )
            if not fc_res.ok:
                return CommandResult(False, f'slide_to 힘 제어 시작 실패: {fc_res.message}')
            if self._sleep_cancelable(0.15):
                aborted_msg = 'slide_to 중단됨 (취소 감지)'
                aborted_locked = True
            else:
                ml_cls, _ = self._srvs['move_line']
                ml_req = ml_cls.Request()
                ml_req.pos = [float(v) for v in target_pose_base[:6]]
                v = max(1.0, float(vel))
                ml_req.vel = [v, 30.0]
                ml_req.acc = [v * 2.0, 60.0]
                ml_req.time = 0.0
                ml_req.radius = 0.0
                ml_req.ref = 0    # DR_BASE
                ml_req.mode = 0   # ABS
                ml_req.blend_type = 0
                ml_req.sync_type = 1  # ASYNC
                ok_ml, msg_ml = self._call('move_line', ml_req, timeout=3.0)
                if not ok_ml:
                    return CommandResult(False, f'slide_to move_line 실패: {msg_ml}')
                motion_started = True

                # 초기 가속 구간 스킵
                if self._sleep_cancelable(0.15):
                    aborted_msg = 'slide_to 중단됨 (취소 감지)'
                    aborted_locked = True
                else:
                    chk_cls, _ = self._srvs['check_motion']
                    deadline = time.monotonic() + max(0.5, float(timeout_sec))
                    while time.monotonic() < deadline:
                        if self.is_cancelled():
                            aborted_msg = 'slide_to 중단됨 (취소 감지)'
                            aborted_locked = True
                            break
                        bad_dsr = self._safety_aborted()
                        if bad_dsr is not None:
                            aborted_msg = f'slide_to 안전정지 중단 (DsrState={bad_dsr})'
                            aborted_locked = True
                            break
                        tf = self._get_tool_force_base()
                        if tf is not None:
                            dfxy = math.hypot(float(tf[0]) - fx0, float(tf[1]) - fy0)
                            if dfxy > float(force_limit_n):
                                hit = True
                                break
                        ok_cm, res_cm, _ = self._call_raw('check_motion', chk_cls.Request(), timeout=1.0)
                        if ok_cm and res_cm is not None and int(getattr(res_cm, 'status', 1)) == 0:
                            break
                        time.sleep(self._FORCE_POLL_SEC)
        finally:
            self._stop_and_release_force(stop_motion=motion_started, settle_sec=0.2)

        if aborted_msg:
            return CommandResult(False, aborted_msg, data={'locked': aborted_locked})
        p1 = self.current_posx(ref=0) or p0 or [0.0] * 6
        travel = math.hypot(float(p1[0]) - float(p0[0]), float(p1[1]) - float(p0[1])) if p0 is not None else 0.0
        return CommandResult(
            True,
            f'slide_to {"측면 접촉 정지" if hit else "목표 도달"} (travel={travel:.2f}mm)',
            data={
                'condition_met': hit,
                'contact_z_mm': float(p1[2]),
                'travel_mm': round(travel, 3),
                'final_pose': list(p1),
                'pose': list(p1),
            },
        )

    def _set_do(self, index, value):
        srv_cls, _ = self._srvs['set_do']
        req = srv_cls.Request()
        req.index = int(index)
        req.value = int(value)
        return self._call('set_do', req, timeout=3.0)

    def gripper(self, action: str) -> CommandResult:
        for idx in (RG2_CLOSE_DO, RG2_OPEN_DO):
            ok, msg = self._set_do(idx, DO_OFF)
            if not ok:
                return CommandResult(False, f'그리퍼 초기화 실패: {msg}')
        time.sleep(0.2)
        target = RG2_OPEN_DO if action == 'open' else RG2_CLOSE_DO
        ok, msg = self._set_do(target, DO_ON)
        ko = '열기' if action == 'open' else '닫기'
        return CommandResult(ok, f'그리퍼 {ko} 완료' if ok else f'그리퍼 {ko} 실패: {msg}')
