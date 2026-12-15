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
# SetRobotControl.srv: 2=CONTROL_RESET_SAFET_STOP, 3=CONTROL_RESET_SAFET_OFF,
# 4=CONTROL_RECOVERY_SAFE_STOP(SAFE_STOP2→RECOVERY), 5=CONTROL_RECOVERY_SAFE_OFF(SAFE_OFF2→RECOVERY),
# 7=CONTROL_RESET_RECOVERY(RECOVERY→STANDBY)
CONTROL_RESET_SAFE_STOP = 2
CONTROL_RESET_SAFE_OFF = 3
CONTROL_RECOVERY_SAFE_STOP = 4
CONTROL_RECOVERY_SAFE_OFF = 5
CONTROL_RESET_RECOVERY = 7
# 로봇 상태(GetRobotState) → 리셋에 보낼 SetRobotControl 순서
#   3 SAFE_OFF → 3 / 5 SAFE_STOP → 2 / 9 SAFE_STOP2 → 4, 7 / 10 SAFE_OFF2 → 5, 7 / 8 RECOVERY → 7
#   6 EMERGENCY_STOP 은 소프트웨어로 풀 수 없음 (물리 비상정지 버튼 해제 필요)
RESET_SEQUENCE = {
    3: ((CONTROL_RESET_SAFE_OFF, '서보 꺼짐(SAFE_OFF) 리셋'),),
    5: ((CONTROL_RESET_SAFE_STOP, '안전정지(SAFE_STOP) 리셋'),),
    9: ((CONTROL_RECOVERY_SAFE_STOP, '안전정지2(SAFE_STOP2) → 복구 모드'),
        (CONTROL_RESET_RECOVERY, '복구 모드 해제')),
    10: ((CONTROL_RECOVERY_SAFE_OFF, '서보 꺼짐2(SAFE_OFF2) → 복구 모드'),
         (CONTROL_RESET_RECOVERY, '복구 모드 해제')),
    8: ((CONTROL_RESET_RECOVERY, '복구 모드 해제'),),
}
STATE_EMERGENCY_STOP = 6
STATE_STANDBY = 1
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

        from dsr_msgs2.srv import (ChangeOperationSpeed, MoveJoint, MoveLine, MoveSplineJoint,
                                   MoveStop, ReleaseComplianceCtrl, ReleaseForce, ServoOff,
                                   SetCtrlBoxDigitalOutput, SetDesiredForce, SetRobotControl,
                                   SetRobotMode, TaskComplianceCtrl)
        self._srvs = {
            'move_stop': (MoveStop, node.create_client(MoveStop, f'{controller}/motion/move_stop')),
            'servo_off': (ServoOff, node.create_client(ServoOff, f'{controller}/system/servo_off')),
            'release_force': (ReleaseForce, node.create_client(ReleaseForce, f'{controller}/force/release_force')),
            'release_comp': (ReleaseComplianceCtrl,
                             node.create_client(ReleaseComplianceCtrl, f'{controller}/force/release_compliance_ctrl')),
            'task_comp': (TaskComplianceCtrl,
                          node.create_client(TaskComplianceCtrl, f'{controller}/force/task_compliance_ctrl')),
            'set_force': (SetDesiredForce,
                          node.create_client(SetDesiredForce, f'{controller}/force/set_desired_force')),
            'set_robot_control': (SetRobotControl,
                                  node.create_client(SetRobotControl, f'{controller}/system/set_robot_control')),
            'move_line': (MoveLine, node.create_client(MoveLine, f'{controller}/motion/move_line')),
            'move_joint': (MoveJoint, node.create_client(MoveJoint, f'{controller}/motion/move_joint')),
            'move_spline_joint': (MoveSplineJoint,
                                  node.create_client(MoveSplineJoint, f'{controller}/motion/move_spline_joint')),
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
        """로봇 상태에 맞는 SetRobotControl 명령(들)을 보낸다 (RESET_SEQUENCE).
        상태를 모르면(None) 예전처럼 SAFE_STOP 리셋(2)만 시도한다."""
        if robot_state == STATE_EMERGENCY_STOP:
            return CommandResult(False, '비상정지(EMERGENCY_STOP) 상태: 소프트웨어로 해제할 수 없습니다 — '
                                        '물리 비상정지 버튼을 돌려 해제한 뒤 다시 리셋하세요')
        if robot_state == STATE_STANDBY:
            return CommandResult(True, '이미 대기(STANDBY) 상태입니다 — 리셋할 안전정지가 없습니다')
        seq = RESET_SEQUENCE.get(robot_state, ((CONTROL_RESET_SAFE_STOP, '안전정지(SAFE_STOP) 리셋'),))
        srv_cls, _ = self._srvs['set_robot_control']
        done = []
        for code, label in seq:
            req = srv_cls.Request()
            req.robot_control = code
            ok, msg = self._call('set_robot_control', req, timeout=5.0)
            if not ok:
                prev = f" ({' → '.join(done)} 완료 후)" if done else ''
                return CommandResult(False, f'{label} 실패{prev}: {msg} [상태 {robot_state}, 명령 {code}]',
                                     data={'robot_state': robot_state, 'control': code})
            done.append(label)
            time.sleep(0.2)          # 상태 전이(SAFE_STOP2 → RECOVERY 등) 대기
        return CommandResult(True, ' → '.join(done) + ' 완료', data={'robot_state': robot_state})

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
        req = srv_cls.Request()
        req.pos = [float(v) for v in pos]
        req.vel = [float(vel), 30.0]
        req.acc = [float(acc), 60.0]
        req.time = 0.0
        req.radius = 0.0
        req.ref = self._ref_code(coord_ref, user_coord_id)
        req.mode = 1 if mode == 'rel' else 0
        req.blend_type = 0
        req.sync_type = 0
        ok, msg = self._call('move_line', req, timeout=30.0)
        return CommandResult(ok, f'move_line 완료 ({coord_ref}/{mode})' if ok else f'move_line 실패: {msg}')

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        srv_cls, _ = self._srvs['move_joint']
        req = srv_cls.Request()
        req.pos = [float(v) for v in pos_deg]
        req.vel = float(vel)
        req.acc = float(acc)
        req.time = 0.0
        req.radius = 0.0
        req.mode = 1 if mode == 'rel' else 0
        req.blend_type = 0
        req.sync_type = 0
        ok, msg = self._call('move_joint', req, timeout=30.0)
        return CommandResult(ok, f'move_joint 완료 ({mode})' if ok else f'move_joint 실패: {msg}')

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
        req.sync_type = 0
        ok, msg = self._call('move_spline_joint', req, timeout=60.0)
        return CommandResult(
            ok,
            f'move_joint_path 완료 ({len(waypoints_deg)}점)' if ok else f'move_joint_path 실패: {msg}',
            data={'waypoints': len(waypoints_deg)},
        )

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0) -> CommandResult:
        if not enable:
            ok1, m1 = self._call('release_force', self._srvs['release_force'][0].Request(), timeout=5.0)
            ok2, m2 = self._call('release_comp', self._srvs['release_comp'][0].Request(), timeout=5.0)
            ok = ok1 and ok2
            return CommandResult(ok, '힘·순응제어 해제 완료' if ok else f'힘·순응제어 해제 일부 실패: {m1}, {m2}')
        ref = self._ref_code(coord_ref, user_coord_id)
        comp_cls, _ = self._srvs['task_comp']
        comp_req = comp_cls.Request()
        comp_req.stx = list(stiffness) if stiffness is not None else [3000.0, 3000.0, 3000.0, 200.0, 200.0, 200.0]
        comp_req.ref = ref
        comp_req.time = 0.0
        ok, msg = self._call('task_comp', comp_req, timeout=5.0)
        if not ok:
            return CommandResult(False, f'순응제어 시작 실패: {msg}')
        if f_target is not None and f_dir is not None:
            f_cls, _ = self._srvs['set_force']
            f_req = f_cls.Request()
            f_req.fd = [float(v) for v in f_target]
            f_req.dir = [int(v) for v in f_dir]
            f_req.ref = ref
            f_req.time = 0.0
            f_req.mod = int(mod)
            ok, msg = self._call('set_force', f_req, timeout=5.0)
            if not ok:
                return CommandResult(False, f'목표 힘 설정 실패: {msg}')
        return CommandResult(True, f'힘·순응제어 활성 ({coord_ref})')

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
