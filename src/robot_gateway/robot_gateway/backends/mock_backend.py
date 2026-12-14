"""로봇 없이 PC에서 웹 HMI 수동 제어·복구를 테스트하기 위한 가상 백엔드."""
from ..backend import CommandResult, RobotBackend


class MockBackend(RobotBackend):
    name = 'mock'

    def __init__(self, demo_source=None):
        self.demo_source = demo_source
        self.gripper_state = 'open'
        self.pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
        self.joints = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
        self.force_active = False
        self.safety_stopped = False
        self.servo_powered = True
        self.mode = 'auto'
        self.speed = 100

    def estop(self) -> CommandResult:
        self.safety_stopped = True
        if self.demo_source is not None and hasattr(self.demo_source, 'trigger_estop'):
            self.demo_source.trigger_estop()
        return CommandResult(True, 'E-STOP 적용됨 (Mock 정지)')

    def servo_off(self) -> CommandResult:
        self.safety_stopped = True
        self.servo_powered = False
        if self.demo_source is not None and hasattr(self.demo_source, 'trigger_servo_off'):
            self.demo_source.trigger_servo_off()
        elif self.demo_source is not None and hasattr(self.demo_source, 'trigger_estop'):
            self.demo_source.trigger_estop()
        return CommandResult(True, '서보 차단(SS1 · Mock → STATE_SAFE_OFF) 완료')

    def reset_demo_estop(self) -> CommandResult:
        self.safety_stopped = False
        self.servo_powered = True
        if self.demo_source is not None and hasattr(self.demo_source, 'reset_estop'):
            self.demo_source.reset_estop()
        return CommandResult(True, '데모 E-STOP 해제 (재개)')

    def reset_safety(self, robot_state=None) -> CommandResult:
        self.safety_stopped = False
        self.servo_powered = True
        if self.demo_source is not None and hasattr(self.demo_source, 'reset_estop'):
            self.demo_source.reset_estop()
        return CommandResult(True, '안전정지·서보 리셋 완료 (Mock → STANDBY)')

    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base') -> CommandResult:
        self.pose[0] = round(self.pose[0] + dx, 2)
        self.pose[1] = round(self.pose[1] + dy, 2)
        self.pose[2] = round(self.pose[2] + dz, 2)
        self.pose[5] = round(self.pose[5] + drz, 2)
        ref_tag = 'TCP' if coord_ref == 'tool' else 'Base'
        return CommandResult(
            True,
            f'스텝 조그 완료 [{ref_tag}] (Mock: dX={dx:+.1f}, dY={dy:+.1f}, dZ={dz:+.1f} mm, dRz={drz:+.1f}° @ {vel:.0f} mm/s)',
            data={'pose': list(self.pose), 'coord_ref': coord_ref},
        )

    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        self.pose[2] = round(self.pose[2] + dz, 2)
        return CommandResult(
            True,
            f'수직 후퇴 완료 (Mock: +{dz:.1f} mm → Z={self.pose[2]:.1f} mm)',
            data={'pose': list(self.pose)},
        )

    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        pre = ''
        if current_z is not None and current_z < safe_z:
            pre = f'Z {current_z:.0f}→{safe_z:.0f}mm 안전 후퇴 후 '
        self.pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
        return CommandResult(True, f'{pre}홈 위치 이동 완료 (Mock, {vel_j:.0f} deg/s)')

    def set_robot_mode(self, mode: str) -> CommandResult:
        self.mode = mode
        store = getattr(self.demo_source, 'store', None)
        if store is not None and hasattr(store, 'on_info'):
            store.on_info(mode=0 if mode == 'manual' else 1)
        ko = '직접교시(손 조작)' if mode == 'manual' else 'PC 원격제어'
        return CommandResult(True, f'{ko} 모드로 전환 (Mock)')

    def set_speed(self, percent: int) -> CommandResult:
        self.speed = int(percent)
        return CommandResult(True, f'운전 속도 {self.speed}% (Mock)')

    def move_line(self, pos, vel=60.0, acc=80.0, coord_ref='base', mode='abs', user_coord_id=None) -> CommandResult:
        if mode == 'rel':
            self.pose = [round(self.pose[i] + float(pos[i]), 3) for i in range(6)]
        else:
            self.pose = [round(float(v), 3) for v in pos]
        return CommandResult(
            True,
            f'move_line 완료 (Mock {coord_ref}/{mode}, vel={vel:.0f})',
            data={'pose': list(self.pose), 'coord_ref': coord_ref, 'mode': mode, 'user_coord_id': user_coord_id},
        )

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        if mode == 'rel':
            self.joints = [round(self.joints[i] + float(pos_deg[i]), 3) for i in range(6)]
        else:
            self.joints = [round(float(v), 3) for v in pos_deg]
        return CommandResult(
            True,
            f'move_joint 완료 (Mock {mode}, vel={vel:.0f})',
            data={'joints': list(self.joints), 'mode': mode},
        )

    def move_joint_path(self, waypoints_deg, vel=30.0, acc=40.0) -> CommandResult:
        self.joints = [round(float(v), 3) for v in waypoints_deg[-1]]
        return CommandResult(
            True,
            f'move_joint_path 완료 (Mock {len(waypoints_deg)}점, vel={vel:.0f})',
            data={'waypoints': len(waypoints_deg), 'joints': list(self.joints)},
        )

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0) -> CommandResult:
        self.force_active = bool(enable)
        return CommandResult(
            True,
            f'힘·순응제어 {"활성" if enable else "해제"} 완료 (Mock)',
            data={'force_active': self.force_active, 'coord_ref': coord_ref},
        )

    def gripper(self, action: str) -> CommandResult:
        self.gripper_state = action
        ko = '열기' if action == 'open' else '닫기'
        return CommandResult(True, f'그리퍼 {ko} 완료 (Mock)', data={'gripper': action})
