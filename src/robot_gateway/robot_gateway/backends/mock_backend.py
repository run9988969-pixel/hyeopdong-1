"""로봇 없이 PC에서 웹 HMI 수동 제어·복구·결함 주입을 테스트하기 위한 가상 백엔드."""
import threading
import time
from typing import Optional

from ..backend import CommandResult, RobotBackend
from ..packml import DsrState, HOME_JOINTS_DEG


class MockBackend(RobotBackend):
    name = 'mock'

    def __init__(self, demo_source=None):
        self.demo_source = demo_source
        self.gripper_state = 'open'
        self.pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
        self.joints = list(HOME_JOINTS_DEG)
        self.force_active = False
        self.comp_active = False
        self.release_calls = []
        self.safety_stopped = False
        self.servo_powered = True
        self.mode = 'auto'
        self.speed = 100
        self.jog_state = (0, 0, 0.0)
        self.jog_calls = []
        self.jog_stop_count = 0
        self.estop_count = 0

    def get_robot_state(self) -> Optional[int]:
        if not self.servo_powered:
            return int(DsrState.SAFE_OFF)
        if self.mode == 'manual':
            return int(DsrState.TEACHING)
        return int(DsrState.STANDBY)

    def current_joints(self) -> Optional[list]:
        return list(self.joints)

    @property
    def system_kind(self) -> str:
        return 'mock'

    @property
    def pose_ts(self) -> float:
        return time.monotonic()

    def estop(self) -> CommandResult:
        self.estop_count += 1
        self.safety_stopped = True
        self.jog_state = (0, 0, 0.0)
        if self.demo_source is not None and hasattr(self.demo_source, 'trigger_estop'):
            self.demo_source.trigger_estop()
        return CommandResult(True, 'E-STOP 적용됨 (Mock 정지)')

    def servo_off(self) -> CommandResult:
        self.safety_stopped = True
        self.servo_powered = False
        self.jog_state = (0, 0, 0.0)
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
        if self.demo_source is None and robot_state == int(DsrState.EMERGENCY_STOP):
            return CommandResult(
                False,
                '물리 E-STOP 버튼을 먼저 해제하세요',
                data={'conflict': True, 'dsr_state': int(DsrState.EMERGENCY_STOP)},
            )
        self.safety_stopped = False
        self.servo_powered = True
        if self.demo_source is not None and hasattr(self.demo_source, 'reset_estop'):
            self.demo_source.reset_estop()
        return CommandResult(True, '안전정지·서보 리셋 완료 (Mock → STANDBY)', data={'dsr_state': int(DsrState.STANDBY)})

    def step_jog(self, dx=0.0, dy=0.0, dz=0.0, drz=0.0, vel=30.0, coord_ref='base',
                 drx=0.0, dry=0.0) -> CommandResult:
        if self.is_cancelled():
            return CommandResult(False, '스텝 조그 중단됨', data={'locked': True})
        self.pose[0] = round(self.pose[0] + dx, 2)
        self.pose[1] = round(self.pose[1] + dy, 2)
        self.pose[2] = round(self.pose[2] + dz, 2)
        self.pose[3] = round(self.pose[3] + drx, 2)
        self.pose[4] = round(self.pose[4] + dry, 2)
        self.pose[5] = round(self.pose[5] + drz, 2)
        ref_tag = 'TCP' if coord_ref == 'tool' else 'Base'
        return CommandResult(
            True,
            f'스텝 조그 완료 [{ref_tag}] (Mock: dX={dx:+.1f}, dY={dy:+.1f}, dZ={dz:+.1f} mm, '
            f'dRx={drx:+.1f}, dRy={dry:+.1f}, dRz={drz:+.1f}° @ {vel:.0f} mm/s)',
            data={'pose': list(self.pose), 'coord_ref': coord_ref},
        )

    def jog(self, axis: int, ref: int, speed_pct: float) -> CommandResult:
        self.jog_state = (int(axis), int(ref), float(speed_pct))
        self.jog_calls.append(self.jog_state)
        return CommandResult(
            True,
            f'연속 조그 적용 (Mock: axis={axis}, ref={ref}, speed={speed_pct:.1f}%)',
            data={'axis': int(axis), 'ref': int(ref), 'speed_pct': float(speed_pct)},
        )

    def jog_stop(self) -> CommandResult:
        self.jog_state = (0, 0, 0.0)
        self.jog_stop_count += 1
        return CommandResult(True, '연속 조그 정지 완료 (Mock)')

    def retract_z(self, dz=50.0, vel=30.0) -> CommandResult:
        if self.is_cancelled():
            return CommandResult(False, '수직 후퇴 중단됨', data={'locked': True})
        self.pose[2] = round(self.pose[2] + dz, 2)
        return CommandResult(
            True,
            f'수직 후퇴 완료 (Mock: +{dz:.1f} mm → Z={self.pose[2]:.1f} mm)',
            data={'pose': list(self.pose)},
        )

    def move_home(self, current_z=None, safe_z=120.0, vel_j=25.0) -> CommandResult:
        pre = ''
        if current_z is not None and current_z < safe_z:
            lift = min(150.0, max(20.0, safe_z - current_z))
            r = self.retract_z(dz=lift, vel=30.0)
            if not r.ok:
                return CommandResult(False, f'홈 복귀 전 안전 후퇴 실패: {r.message}', data=r.data)
            pre = f'Z {current_z:.0f}→{safe_z:.0f}mm 안전 후퇴 후 '
        if self.is_cancelled():
            return CommandResult(False, '홈 복귀 중단됨 (취소 감지)', data={'locked': True})
        self.pose = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]
        self.joints = list(HOME_JOINTS_DEG)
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
        if self.is_cancelled():
            return CommandResult(False, 'move_line 중단됨', data={'locked': True})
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
        if self.is_cancelled():
            return CommandResult(False, 'move_joint 중단됨', data={'locked': True})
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
        if self.is_cancelled():
            return CommandResult(False, 'move_joint_path 중단됨', data={'locked': True})
        self.joints = [round(float(v), 3) for v in waypoints_deg[-1]]
        return CommandResult(
            True,
            f'move_joint_path 완료 (Mock {len(waypoints_deg)}점, vel={vel:.0f})',
            data={'waypoints': len(waypoints_deg), 'joints': list(self.joints)},
        )

    def force_control(self, enable=True, f_target=None, f_dir=None, stiffness=None,
                      coord_ref='base', user_coord_id=None, mod=0, timeout=5.0) -> CommandResult:
        if not enable:
            self.release_calls.extend(['release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False
            return CommandResult(
                True,
                '힘·순응제어 해제 완료 (Mock)',
                data={'force_active': False, 'comp_active': False, 'coord_ref': coord_ref},
            )
        has_desired = f_target is not None and f_dir is not None and any(int(x) != 0 for x in f_dir)
        self.comp_active = True
        self.force_active = bool(has_desired)
        mode_lbl = '힘·순응제어' if has_desired else '순수 순응제어'
        return CommandResult(
            True,
            f'{mode_lbl} 활성 완료 (Mock)',
            data={'force_active': self.force_active, 'comp_active': self.comp_active, 'coord_ref': coord_ref},
        )

    def gripper(self, action: str) -> CommandResult:
        self.gripper_state = action
        ko = '열기' if action == 'open' else '닫기'
        return CommandResult(True, f'그리퍼 {ko} 완료 (Mock)', data={'gripper': action})

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        if self.is_cancelled():
            return CommandResult(False, 'force_down 중단됨', data={'locked': True})
        z0 = float(self.pose[2])
        self.comp_active = True
        self.force_active = True
        try:
            # 기본 Mock: min_travel 이상 내려간 위치(최소 2.0 mm 하강)에서 접촉 성공 시뮬레이션
            drop = max(2.0, float(min_travel_mm) + 1.0)
            z1 = round(z0 - drop, 3)
            self.pose[2] = z1
            travel = round(z0 - z1, 3)
            return CommandResult(
                True,
                f'force_down 접촉 완료 (Mock, push={push_n:.1f}N, z={z1:.2f}mm)',
                data={
                    'condition_met': True,
                    'contact_z_mm': z1,
                    'travel_mm': travel,
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False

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
            return CommandResult(False, 'wiggle_place 중단됨', data={'locked': True})
        z0 = float(self.pose[2])
        self.comp_active = True
        self.force_active = True
        try:
            z1 = round(min(z0, float(target_z_max_mm) - 0.5), 3)
            self.pose[2] = z1
            return CommandResult(
                True,
                f'wiggle_place 맞물림 완료 (Mock, z={z1:.2f} <= {target_z_max_mm:.2f}mm)',
                data={
                    'condition_met': True,
                    'contact_z_mm': z1,
                    'travel_mm': round(z0 - z1, 3),
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['move_stop', 'release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False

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
            return CommandResult(False, 'slide_to 중단됨', data={'locked': True})
        p0 = list(self.pose)
        self.comp_active = True
        self.force_active = True
        try:
            self.pose = [round(float(v), 3) for v in target_pose_base[:6]]
            travel = round(((self.pose[0] - p0[0]) ** 2 + (self.pose[1] - p0[1]) ** 2) ** 0.5, 3)
            return CommandResult(
                True,
                f'slide_to 완료 (Mock, travel={travel:.2f}mm)',
                data={
                    'condition_met': False,
                    'contact_z_mm': float(self.pose[2]),
                    'travel_mm': travel,
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['move_stop', 'release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False


class FaultInjectableMockBackend(MockBackend):
    """L2 SIL 결함 주입 테스트용 MockBackend (DsrState 전이 · 리셋 실패 · 모션 중 취소 시뮬레이션)."""

    name = 'fault_mock'

    def __init__(self, demo_source=None):
        super().__init__(demo_source=demo_source)
        self.dsr_state: int = int(DsrState.STANDBY)
        self._reset_fail: bool = False
        self.motion_delay_sec: float = 0.0
        self._gateway = None
        self._timers = []
        # 힘 프리미티브 결함 주입 훅 (단위테스트용)
        self.force_down_z_override = None     # Optional[float | list[float] | callable]
        self.force_down_bias_n: float = 0.0   # > 10.0 N이면 FORCE_BIAS 실패 주입
        self.force_down_timeout: bool = False
        self.wiggle_engaged: bool = True
        self.slide_hit: bool = False
        self.force_calls = []

    def attach_gateway(self, gateway) -> None:
        self._gateway = gateway

    def get_robot_state(self) -> Optional[int]:
        return self.dsr_state

    def inject_reset_failure(self, flag: bool) -> None:
        self._reset_fail = bool(flag)

    def inject_dsr_state(self, code: int, delay_sec: float = 0.0) -> None:
        c = int(code)

        def _apply():
            self.dsr_state = c
            if c in (int(DsrState.SAFE_OFF), int(DsrState.SAFE_OFF2)):
                self.servo_powered = False
            if self._gateway is not None:
                self._gateway.on_robot_state_sample(c)

        if delay_sec and delay_sec > 0.0:
            t = threading.Timer(float(delay_sec), _apply)
            t.daemon = True
            self._timers.append(t)
            t.start()
        else:
            _apply()

    def servo_off(self) -> CommandResult:
        res = super().servo_off()
        self.dsr_state = int(DsrState.SAFE_OFF)
        return res

    def reset_safety(self, robot_state=None) -> CommandResult:
        st = self.dsr_state if robot_state is None else int(robot_state)
        if st == int(DsrState.EMERGENCY_STOP):
            return CommandResult(
                False,
                '물리 E-STOP 버튼을 먼저 해제하세요',
                data={'conflict': True, 'dsr_state': st},
            )
        if self._reset_fail:
            return CommandResult(
                False,
                f'안전정지 미해제 (주입된 리셋 실패, 현재 상태: {self.dsr_state})',
                data={'dsr_state': self.dsr_state},
            )
        if st in (int(DsrState.SAFE_STOP2), int(DsrState.SAFE_OFF2)):
            self.dsr_state = int(DsrState.RECOVERY)
            self.servo_powered = True
            self.safety_stopped = False
            return CommandResult(
                True,
                'RECOVERY(8) 모드 진입 완료 (Mock)',
                data={'dsr_state': self.dsr_state},
            )
        self.dsr_state = int(DsrState.STANDBY)
        self.servo_powered = True
        self.safety_stopped = False
        return CommandResult(
            True,
            '안전정지·서보 리셋 완료 (Mock → STANDBY)',
            data={'dsr_state': self.dsr_state},
        )

    def _wait_motion(self) -> bool:
        """motion_delay_sec 동안 10ms 간격으로 취소 여부를 감시한다. 취소되면 True."""
        if self.motion_delay_sec <= 0.0:
            return self.is_cancelled()
        deadline = time.monotonic() + self.motion_delay_sec
        while time.monotonic() < deadline:
            if self.is_cancelled():
                return True
            time.sleep(0.01)
        return self.is_cancelled()

    def move_line(self, pos, vel=60.0, acc=80.0, coord_ref='base', mode='abs', user_coord_id=None) -> CommandResult:
        if self._wait_motion():
            return CommandResult(False, 'move_line 중단됨 (취소 감지)', data={'locked': True})
        return super().move_line(pos, vel=vel, acc=acc, coord_ref=coord_ref, mode=mode, user_coord_id=user_coord_id)

    def move_joint(self, pos_deg, vel=30.0, acc=40.0, mode='abs') -> CommandResult:
        if self._wait_motion():
            return CommandResult(False, 'move_joint 중단됨 (취소 감지)', data={'locked': True})
        return super().move_joint(pos_deg, vel=vel, acc=acc, mode=mode)

    def move_joint_path(self, waypoints_deg, vel=30.0, acc=40.0) -> CommandResult:
        if self._wait_motion():
            return CommandResult(False, 'move_joint_path 중단됨 (취소 감지)', data={'locked': True})
        return super().move_joint_path(waypoints_deg, vel=vel, acc=acc)

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        self.force_calls.append(('force_down', push_n, threshold_n, hold_sec, min_travel_mm))
        if min_travel_mm > 0.0 and abs(self.force_down_bias_n) > 10.0:
            return CommandResult(
                False,
                f'힘 센서 초기 바이어스 초과 (Fz={self.force_down_bias_n:.2f} N > 10.0 N)',
                data={'error_code': 'FORCE_BIAS'},
            )
        self.comp_active = True
        self.force_active = True
        try:
            if self._wait_motion():
                return CommandResult(False, 'force_down 중단됨 (취소 감지)', data={'locked': True})
            if self.force_down_timeout:
                return CommandResult(
                    False,
                    f'force_down 접촉 타임아웃 ({push_n:.1f} N, {timeout_sec:.1f} s)',
                    data={'error_code': 'FORCE_TIMEOUT', 'condition_met': False},
                )
            z0 = float(self.pose[2])
            ov = self.force_down_z_override
            if callable(ov):
                z1 = float(ov(self, push_n, threshold_n))
            elif isinstance(ov, list) and ov:
                z1 = float(ov.pop(0))
            elif ov is not None:
                z1 = float(ov)
            else:
                z1 = round(z0 - max(2.0, float(min_travel_mm) + 1.0), 3)
            self.pose[2] = round(z1, 3)
            travel = round(z0 - self.pose[2], 3)
            if min_travel_mm > 0.0 and travel < min_travel_mm:
                return CommandResult(
                    False,
                    f'힘 센서 오검출 (하강 {travel:+.2f} mm < 최소 {min_travel_mm:.2f} mm)',
                    data={'error_code': 'FORCE_FALSE_TRIGGER', 'contact_z_mm': self.pose[2], 'travel_mm': travel},
                )
            return CommandResult(
                True,
                f'force_down 접촉 완료 (Mock, push={push_n:.1f}N, z={self.pose[2]:.2f}mm)',
                data={
                    'condition_met': True,
                    'contact_z_mm': float(self.pose[2]),
                    'travel_mm': travel,
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False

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
        self.force_calls.append(('wiggle_place', target_z_max_mm, push_n, periodic_ref))
        self.comp_active = True
        self.force_active = True
        try:
            if self._wait_motion():
                return CommandResult(False, 'wiggle_place 중단됨 (취소 감지)', data={'locked': True})
            z0 = float(self.pose[2])
            if self.wiggle_engaged:
                z1 = round(min(z0, float(target_z_max_mm) - 0.5), 3)
            else:
                z1 = round(float(target_z_max_mm) + 2.0, 3)
            self.pose[2] = z1
            return CommandResult(
                True,
                f'wiggle_place {"맞물림 완료" if self.wiggle_engaged else "타임아웃(미맞물림)"} (Mock, z={z1:.2f}mm)',
                data={
                    'condition_met': bool(self.wiggle_engaged),
                    'contact_z_mm': z1,
                    'travel_mm': round(z0 - z1, 3),
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['move_stop', 'release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False

    def slide_to(
        self,
        target_pose_base,
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness=None,
    ) -> CommandResult:
        self.force_calls.append(('slide_to', list(target_pose_base[:6]), vel, force_limit_n, push_n))
        self.comp_active = True
        self.force_active = True
        try:
            if self._wait_motion():
                return CommandResult(False, 'slide_to 중단됨 (취소 감지)', data={'locked': True})
            p0 = list(self.pose)
            if self.slide_hit:
                self.pose = [
                    round((p0[0] + float(target_pose_base[0])) * 0.5, 3),
                    round((p0[1] + float(target_pose_base[1])) * 0.5, 3),
                    round(float(target_pose_base[2]), 3),
                    round(float(target_pose_base[3]), 3),
                    round(float(target_pose_base[4]), 3),
                    round(float(target_pose_base[5]), 3),
                ]
            else:
                self.pose = [round(float(v), 3) for v in target_pose_base[:6]]
            travel = round(((self.pose[0] - p0[0]) ** 2 + (self.pose[1] - p0[1]) ** 2) ** 0.5, 3)
            return CommandResult(
                True,
                f'slide_to {"측면 접촉 정지" if self.slide_hit else "목표 도달"} (Mock, travel={travel:.2f}mm)',
                data={
                    'condition_met': bool(self.slide_hit),
                    'contact_z_mm': float(self.pose[2]),
                    'travel_mm': travel,
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['move_stop', 'release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False
