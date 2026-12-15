"""로봇 없이 PC에서 웹 HMI 수동 제어·복구를 테스트하기 위한 가상 백엔드."""
from ..backend import CommandResult, RobotBackend


class MockBackend(RobotBackend):
    name = 'mock'

    def __init__(self, demo_source=None):
        self.demo_source = demo_source
        self.gripper_state = 'open'
        self.pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
        self.safety_stopped = False
        self.servo_powered = True
        self.mode = 'auto'
        self.speed = 100
        self.joints = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
        self.paths = []                         # 실행한 관절 경로 (시험 확인용)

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

    def gripper(self, action: str) -> CommandResult:
        self.gripper_state = action
        ko = '열기' if action == 'open' else '닫기'
        return CommandResult(True, f'그리퍼 {ko} 완료 (Mock)', data={'gripper': action})

    def current_joints(self):
        return list(self.joints)

    def move_joint_path(self, path_deg, vel=20.0, acc=40.0) -> CommandResult:
        self.paths.append([list(q) for q in path_deg])
        self.joints = list(path_deg[-1])
        return CommandResult(True, f'관절 경로 {len(path_deg)}점 실행 완료 (Mock, {vel:.0f} deg/s)')

    def move_line(self, pose, vel=50.0, acc=100.0) -> CommandResult:
        self.pose = [round(float(v), 3) for v in pose]
        return CommandResult(True, f'직선 이동 완료 (Mock → {self.pose[:3]})', data={'pose': list(self.pose)})
