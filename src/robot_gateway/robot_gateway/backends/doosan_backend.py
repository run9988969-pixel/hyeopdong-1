"""두산 M0609 + RG2 전용 RobotBackend 구현 (dsr_msgs2 서비스 직결).

주의: ROS 2 노드(node)는 이미 별도 백그라운드 스레드에서 spin 중인 노드를 공유한다.
따라서 rclpy.spin_until_future_complete() 대신 threading.Event 콜백으로 대기해 스레드 충돌을 방지한다.
"""
import threading
import time

from ..backend import CommandResult, RobotBackend

# MoveStop.srv: 0=DR_QSTOP_STO, 1=DR_QSTOP(급정지 Cat2), 2=DR_SSTO(부드러운 정지)
DR_QSTOP = 1
# ServoOff.srv: 0=STOP_TYPE_QUICK_STO(STO), 1=STOP_TYPE_QUICK(SS1)
STOP_TYPE_QUICK = 1
# SetRobotControl.srv: 2=CONTROL_RESET_SAFET_STOP, 3=CONTROL_RESET_SAFET_OFF
CONTROL_RESET_SAFE_STOP = 2
CONTROL_RESET_SAFE_OFF = 3
# DSR_ROBOT2.py: ON=1, OFF=0 / RG2: DO 1=닫기(잡기), DO 2=열기(놓기)
DO_ON = 1
DO_OFF = 0
RG2_CLOSE_DO = 1
RG2_OPEN_DO = 2
HOME_JOINTS_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
# SetRobotMode.srv: 0=ROBOT_MODE_MANUAL(직접교시 가능), 1=ROBOT_MODE_AUTONOMOUS
ROBOT_MODES = {'manual': 0, 'auto': 1}


class DoosanBackend(RobotBackend):
    name = 'doosan'

    def __init__(self, node, controller='dsr_controller2', timeout_sec=15.0):
        self.node = node
        self.controller = controller
        self.timeout_sec = float(timeout_sec)

        from dsr_msgs2.srv import (ChangeOperationSpeed, GetCurrentPosj, MoveJoint, MoveLine, MoveSplineJoint, MoveStop,
                                   ReleaseComplianceCtrl, ReleaseForce, ServoOff,
                                   SetCtrlBoxDigitalOutput, SetRobotControl, SetRobotMode)
        self._srvs = {
            'move_stop': (MoveStop, node.create_client(MoveStop, f'{controller}/motion/move_stop')),
            'servo_off': (ServoOff, node.create_client(ServoOff, f'{controller}/system/servo_off')),
            'release_force': (ReleaseForce, node.create_client(ReleaseForce, f'{controller}/force/release_force')),
            'release_comp': (ReleaseComplianceCtrl,
                             node.create_client(ReleaseComplianceCtrl, f'{controller}/force/release_compliance_ctrl')),
            'set_robot_control': (SetRobotControl,
                                  node.create_client(SetRobotControl, f'{controller}/system/set_robot_control')),
            'move_line': (MoveLine, node.create_client(MoveLine, f'{controller}/motion/move_line')),
            'move_joint': (MoveJoint, node.create_client(MoveJoint, f'{controller}/motion/move_joint')),
            'move_spline_joint': (MoveSplineJoint,
                                  node.create_client(MoveSplineJoint, f'{controller}/motion/move_spline_joint')),
            'get_posj': (GetCurrentPosj, node.create_client(GetCurrentPosj, f'{controller}/aux_control/get_current_posj')),
            'set_do': (SetCtrlBoxDigitalOutput,
                       node.create_client(SetCtrlBoxDigitalOutput, f'{controller}/io/set_ctrl_box_digital_output')),
            'set_robot_mode': (SetRobotMode,
                               node.create_client(SetRobotMode, f'{controller}/system/set_robot_mode')),
            'change_speed': (ChangeOperationSpeed,
                             node.create_client(ChangeOperationSpeed, f'{controller}/motion/change_operation_speed')),
        }

    def _call(self, key, req, timeout=None):
        """백그라운드 spin 스레드와 충돌 없이 서비스를 동기 대기한다."""
        _, cli = self._srvs[key]
        if not cli.service_is_ready():
            return False, f'{key} 서비스가 준비되지 않았습니다'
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
        if not done.wait(timeout=timeout or self.timeout_sec):
            try:
                cli.remove_pending_request(fut)
            except Exception:
                pass
            return False, f'{key} 서비스 응답 시간 초과'
        if box['err'] is not None:
            return False, f'{key} 오류: {box["err"]}'
        res = box['res']
        ok = bool(res is not None and getattr(res, 'success', True))
        return ok, 'OK' if ok else f'{key} 요청이 드라이버에서 거부되었습니다'

    def estop(self) -> CommandResult:
        srv_cls, cli = self._srvs['move_stop']
        if not cli.service_is_ready():
            return CommandResult(False, 'E-STOP 실패: move_stop 서비스 준비 안 됨')
        req = srv_cls.Request()
        req.stop_mode = DR_QSTOP
        cli.call_async(req)
        # 힘/순응제어가 켜져 있을 수 있으므로 함께 비동기 해제
        for key in ('release_force', 'release_comp'):
            s_cls, s_cli = self._srvs[key]
            if s_cli.service_is_ready():
                try:
                    s_cli.call_async(s_cls.Request())
                except Exception:
                    pass
        return CommandResult(True, 'E-STOP (DR_QSTOP) 전송 완료')

    def servo_off(self) -> CommandResult:
        # dsr_controller2에서 system/servo_off는 기본 콜백 그룹이므로 move_stop(독립 스레드)을 먼저 쏴 블로킹 모션을 깬다.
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

    def reset_safety(self, robot_state=None) -> CommandResult:
        srv_cls, _ = self._srvs['set_robot_control']
        # STATE_SAFE_OFF(3)이면 3, 기본(STATE_SAFE_STOP=5)이면 2
        code = CONTROL_RESET_SAFE_OFF if robot_state == 3 else CONTROL_RESET_SAFE_STOP
        req = srv_cls.Request()
        req.robot_control = code
        ok, msg = self._call('set_robot_control', req, timeout=5.0)
        label = '서보 꺼짐(SAFE_OFF)' if code == CONTROL_RESET_SAFE_OFF else '안전정지(SAFE_STOP)'
        return CommandResult(ok, f'{label} 리셋 완료' if ok else f'{label} 리셋 실패: {msg}')

    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base') -> CommandResult:
        srv_cls, _ = self._srvs['move_line']
        ref_code = 1 if coord_ref == 'tool' else 0   # 0=DR_BASE(월드), 1=DR_TOOL(TCP)
        ref_tag = 'TCP' if ref_code == 1 else 'Base'
        req = srv_cls.Request()
        req.pos = [float(dx), float(dy), float(dz), 0.0, 0.0, float(drz)]
        req.vel = [float(vel), 20.0]
        req.acc = [60.0, 40.0]
        req.time = 0.0
        req.radius = 0.0
        req.ref = ref_code
        req.mode = 1        # DR_MV_MOD_REL (상대 이동)
        req.blend_type = 0
        req.sync_type = 0   # SYNC
        ok, msg = self._call('move_line', req, timeout=15.0)
        if ok:
            return CommandResult(
                True,
                f'스텝 조그 완료 [{ref_tag}] (dX={dx:+.1f}, dY={dy:+.1f}, dZ={dz:+.1f} mm, dRz={drz:+.1f}°)',
                data={'coord_ref': coord_ref},
            )
        return CommandResult(False, f'스텝 조그 실패 [{ref_tag}]: {msg}')

    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        res = self.step_jog(dz=dz, vel=vel)
        if res.ok:
            return CommandResult(True, f'수직 후퇴 완료 (+{dz:.1f} mm)')
        return CommandResult(False, f'수직 후퇴 실패: {res.message}')

    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        # 블록/판 충돌 방지: 현재 Z가 낮으면 먼저 수직 후퇴
        if current_z is not None and current_z < safe_z:
            lift = min(150.0, max(20.0, safe_z - current_z))
            r = self.retract_z(dz=lift, vel=30.0)
            if not r.ok:
                return CommandResult(False, f'홈 복귀 전 안전 후퇴 실패: {r.message}')

        srv_cls, _ = self._srvs['move_joint']
        req = srv_cls.Request()
        req.pos = list(HOME_JOINTS_DEG)
        req.vel = float(vel_j)
        req.acc = 30.0
        req.time = 0.0
        req.radius = 0.0
        req.mode = 0        # MOVE_MODE_ABSOLUTE
        req.blend_type = 0
        req.sync_type = 0   # SYNC
        ok, msg = self._call('move_joint', req, timeout=25.0)
        return CommandResult(ok, '홈 위치 복귀 완료' if ok else f'홈 위치 복귀 실패: {msg}')

    def current_joints(self):
        srv_cls, cli = self._srvs['get_posj']
        if not cli.service_is_ready():
            return None
        done, box = threading.Event(), {}
        fut = cli.call_async(srv_cls.Request())
        fut.add_done_callback(lambda f: (box.update(res=f.result()), done.set()))
        if not done.wait(timeout=3.0):
            return None
        res = box.get('res')
        if res is None or not res.success:
            return None
        return [float(v) for v in res.pos]

    def move_line(self, pose, vel=50.0, acc=100.0) -> CommandResult:
        srv_cls, _ = self._srvs['move_line']
        req = srv_cls.Request()
        req.pos = [float(v) for v in pose]
        req.vel = [float(vel), 30.0]
        req.acc = [float(acc), 60.0]
        req.time = 0.0
        req.radius = 0.0
        req.ref = 0         # DR_BASE
        req.mode = 0        # DR_MV_MOD_ABS
        req.blend_type = 0
        req.sync_type = 0   # SYNC
        ok, msg = self._call('move_line', req, timeout=60.0)
        return CommandResult(ok, '직선 이동 완료' if ok else f'직선 이동 실패: {msg}')

    def move_joint_path(self, path_deg, vel=20.0, acc=40.0) -> CommandResult:
        from std_msgs.msg import Float64MultiArray
        srv_cls, _ = self._srvs['move_spline_joint']
        req = srv_cls.Request()
        req.pos = [Float64MultiArray(data=[float(v) for v in q]) for q in path_deg]
        req.pos_cnt = len(path_deg)
        req.vel = [float(vel)] * 6
        req.acc = [float(acc)] * 6
        req.time = 0.0
        req.mode = 0        # MOVE_MODE_ABSOLUTE
        req.sync_type = 0   # SYNC: 끝날 때까지 기다림
        # 느린 속도로 긴 경로를 가면 오래 걸리므로 넉넉히 기다린다
        ok, msg = self._call('move_spline_joint', req, timeout=120.0)
        n = len(path_deg)
        return CommandResult(ok, f'관절 경로 {n}점 실행 완료' if ok else f'관절 경로 실행 실패: {msg}')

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

    def _set_do(self, index, value):
        srv_cls, _ = self._srvs['set_do']
        req = srv_cls.Request()
        req.index = int(index)
        req.value = int(value)
        return self._call('set_do', req, timeout=3.0)

    def gripper(self, action: str) -> CommandResult:
        # RG2 엣지 트리거 안전 시퀀스: DO 1·2 모두 OFF → 0.2초 대기 → 목표 DO ON
        for idx in (RG2_CLOSE_DO, RG2_OPEN_DO):
            ok, msg = self._set_do(idx, DO_OFF)
            if not ok:
                return CommandResult(False, f'그리퍼 초기화 실패: {msg}')
        time.sleep(0.2)
        target = RG2_OPEN_DO if action == 'open' else RG2_CLOSE_DO
        ok, msg = self._set_do(target, DO_ON)
        ko = '열기' if action == 'open' else '닫기'
        return CommandResult(ok, f'그리퍼 {ko} 완료' if ok else f'그리퍼 {ko} 실패: {msg}')
