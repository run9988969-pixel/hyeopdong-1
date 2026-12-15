"""RobotGateway / GatewayClient 전용 조립 스킬 (DSR_ROBOT2 직접 임포트 금지).

- GatewayAdapter: HTTP GatewayClient(:8609)와 로컬 RobotGateway / RemoteGatewayProxy를 단일 인터페이스로 추상화.
- GatewaySkills: pick · regrasp · transport · place · press_and_verify.
  * 빈 집기(REFILL) 판정은 system == 'real' and gripper_fresh is True 일 때만 수행 (virtual/Mock 오탐 방지).
  * 힘 제어는 try/finally로 누수 없이 해제한다.
"""
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from robot_gateway.backend import CommandResult
from .skills import ABORT, OK, REFILL, VERIFY_FAIL, AssemblySkills, SkillResult
from .station_loader import StationLoader, normalize_zyz_pose
from .transport import SafeZTransport, TransportPlanner


class GatewayAdapter:
    """GatewayClient(HTTP) 또는 RobotGateway / RemoteGatewayProxy 통합 어댑터."""

    def __init__(
        self,
        gateway: Any,
        *,
        owner: str = 'block_fsm',
        caller: str = 'auto',
        state_provider: Optional[Callable[[], Dict[str, Any]]] = None,
    ):
        self.gw = gateway
        self.owner = str(owner)
        self.caller = str(caller)
        self._state_provider = state_provider
        self._is_http_client = hasattr(gateway, 'get_state') and not hasattr(gateway, 'status')
        self._last_pose_base: List[float] = [367.3, 3.8, 214.1, 142.4, 180.0, 172.8]

    def status(self) -> Dict[str, Any]:
        if self._is_http_client:
            st = self.gw.get_state()
            return st if isinstance(st, dict) else {}
        if hasattr(self.gw, 'status'):
            return dict(self.gw.status())
        return {}

    def get_state(self) -> Dict[str, Any]:
        if self._state_provider is not None:
            st = self._state_provider()
            if isinstance(st, dict):
                return st
        return self.status()

    def get_current_pose_base(self) -> List[float]:
        st = self.get_state()
        for key in ('tcp_base', 'pose_base', 'pose'):
            val = st.get(key)
            if isinstance(val, (list, tuple)) and len(val) >= 6:
                return [float(v) for v in val[:6]]
        backend = getattr(self.gw, 'backend', None)
        if backend is not None and hasattr(backend, 'pose'):
            p = getattr(backend, 'pose')
            if isinstance(p, (list, tuple)) and len(p) >= 6:
                return [float(v) for v in p[:6]]
        return list(self._last_pose_base)

    def acquire_auto_lease(self, owner: Optional[str] = None, ttl_sec: Optional[float] = None) -> CommandResult:
        who = owner or self.owner
        if ttl_sec is not None:
            return self.gw.acquire_auto_lease(owner=who, ttl_sec=ttl_sec)
        return self.gw.acquire_auto_lease(owner=who)

    def release_auto_lease(self, owner: Optional[str] = None) -> CommandResult:
        who = owner or self.owner
        return self.gw.release_auto_lease(owner=who)

    def check_auto_ok(self, owner: Optional[str] = None) -> Tuple[bool, str]:
        who = owner or self.owner
        if hasattr(self.gw, 'check_auto_ok'):
            return self.gw.check_auto_ok(who)
        st = self.get_state()
        if st.get('estop_latched') or st.get('packml_state') == 'ABORTED':
            return False, '비상정지(ABORTED) 상태입니다'
        if st.get('packml_state') == 'HELD':
            return False, '일시정지(HELD) 상태입니다'
        return True, 'OK'

    def transition(self, command: str, reason: Optional[str] = None, owner: Optional[str] = None) -> CommandResult:
        if self._is_http_client:
            return self.gw.transition(command, reason=reason)
        return self.gw.transition(owner=owner or self.owner, command=command, reason=reason)

    def move_line(
        self,
        pos: Sequence[float],
        vel: float = 60.0,
        acc: float = 80.0,
        coord_ref: str = 'base',
        mode: str = 'abs',
        user_coord_id: Optional[int] = None,
    ) -> CommandResult:
        vec = [float(v) for v in pos[:6]]
        if self._is_http_client:
            res = self.gw.move_line(
                vec, vel=vel, acc=acc, coord_ref=coord_ref, mode=mode, user_coord_id=user_coord_id,
            )
        else:
            res = self.gw.move_line(
                owner=self.owner, pos=vec, vel=vel, acc=acc,
                coord_ref=coord_ref, mode=mode, user_coord_id=user_coord_id, caller=self.caller,
            )
        if res.ok and coord_ref == 'base' and mode == 'abs':
            self._last_pose_base = list(vec)
        return res

    def move_joint(
        self,
        pos_deg: Sequence[float],
        vel: float = 30.0,
        acc: float = 40.0,
        mode: str = 'abs',
    ) -> CommandResult:
        vec = [float(v) for v in pos_deg[:6]]
        if self._is_http_client:
            return self.gw.move_joint(vec, vel=vel, acc=acc, mode=mode)
        return self.gw.move_joint(
            owner=self.owner, pos_deg=vec, vel=vel, acc=acc, mode=mode, caller=self.caller,
        )

    def force_control(
        self,
        enable: bool = True,
        f_target: Optional[Sequence[float]] = None,
        f_dir: Optional[Sequence[int]] = None,
        stiffness: Optional[Sequence[float]] = None,
        coord_ref: str = 'base',
        user_coord_id: Optional[int] = None,
        mod: int = 0,
    ) -> CommandResult:
        if self._is_http_client:
            return self.gw.force_control(
                enable=enable, f_target=f_target, f_dir=f_dir, stiffness=stiffness,
                coord_ref=coord_ref, user_coord_id=user_coord_id, mod=mod,
            )
        return self.gw.force_control(
            owner=self.owner, enable=enable, f_target=f_target, f_dir=f_dir, stiffness=stiffness,
            coord_ref=coord_ref, user_coord_id=user_coord_id, mod=mod, caller=self.caller,
        )

    def gripper(self, action: str = 'open') -> CommandResult:
        if self._is_http_client:
            return self.gw.gripper(action=action)
        return self.gw.gripper(owner=self.owner, action=action, caller=self.caller)


class GatewaySkills(AssemblySkills):
    """robot_gateway 경유 5단계 조립 스킬 (pick · regrasp · transport · place · press_and_verify)."""

    name = 'gateway'

    def __init__(
        self,
        station_loader: Optional[StationLoader] = None,
        transport_planner: Optional[TransportPlanner] = None,
        *,
        state_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        verify_hook: Optional[Callable[[Dict[str, Any]], Any]] = None,
        dry_run: bool = False,
        caller: str = 'auto',
    ):
        self.station = station_loader if station_loader is not None else StationLoader()
        self.transport_planner: TransportPlanner = (
            transport_planner if transport_planner is not None else SafeZTransport()
        )
        self._state_provider = state_provider
        self.verify_hook = verify_hook
        self.dry_run = bool(dry_run)
        self.caller = str(caller)
        self.adapter: Optional[GatewayAdapter] = None
        self.holding: Optional[Dict[str, Any]] = None
        self.last_target_base: Optional[List[float]] = None

    def begin(self, gateway, owner):
        super().begin(gateway, owner)
        if isinstance(gateway, GatewayAdapter):
            self.adapter = gateway
        else:
            self.adapter = GatewayAdapter(
                gateway, owner=owner, caller=self.caller, state_provider=self._state_provider,
            )

    def end(self):
        self.holding = None

    def _adapter(self) -> GatewayAdapter:
        if self.adapter is None:
            raise RuntimeError('GatewaySkills.begin(gateway, owner)이 호출되지 않았습니다')
        return self.adapter

    def _motion_cfg(self) -> Dict[str, float]:
        m = self.station.station.get('motion') or {}
        return {
            'approach_above_mm': float(m.get('approach_above_mm', 30.0)),
            'force_place_fz_n': float(m.get('force_place_fz_n', -15.0)),
            'roof_grip_press_n': float(m.get('roof_grip_press_n', 30.0)),
        }

    def _empty_threshold_rad(self) -> float:
        g = self.station.station.get('gripper') or {}
        return float(g.get('empty_close_threshold_rad', -0.35))

    def _state(self) -> Dict[str, Any]:
        if self._state_provider is not None:
            st = self._state_provider()
            if isinstance(st, dict):
                return st
        return self._adapter().get_state()

    def _exec_move(self, pose: Sequence[float], vel: float = 60.0, acc: float = 80.0) -> CommandResult:
        if self.dry_run:
            self._adapter()._last_pose_base = [float(v) for v in pose[:6]]
            return CommandResult(True, f'dry-run move_line {list(pose[:3])}')
        return self._adapter().move_line(pose, vel=vel, acc=acc, coord_ref='base', mode='abs')

    def _exec_gripper(self, action: str) -> CommandResult:
        if self.dry_run:
            return CommandResult(True, f'dry-run gripper {action}')
        return self._adapter().gripper(action)

    def _exec_force(self, enable: bool, fz_n: float = -15.0) -> CommandResult:
        if self.dry_run:
            return CommandResult(True, f'dry-run force enable={enable}')
        if not enable:
            return self._adapter().force_control(enable=False)
        return self._adapter().force_control(
            enable=True,
            f_target=[0.0, 0.0, float(fz_n), 0.0, 0.0, 0.0],
            f_dir=[0, 0, 1, 0, 0, 0],
            stiffness=[3000.0, 3000.0, 500.0, 200.0, 200.0, 200.0],
            coord_ref='base',
        )

    # ---- 5단계 조립 스킬 ----------------------------------------------------
    def pick(self, task: Dict[str, Any]) -> SkillResult:
        btype = str(task.get('type', '2x2'))
        color = str(task.get('color', 'red'))
        pick_pose = self.station.get_lane_pick_pose(btype, color)
        if pick_pose is None:
            return SkillResult.fail(ABORT, f'공급 레인 좌표를 찾을 수 없습니다: {btype}/{color}')

        approach_dz = self._motion_cfg()['approach_above_mm']
        above_pose = list(pick_pose)
        above_pose[2] += approach_dz

        for fn in (
            lambda: self._exec_gripper('open'),
            lambda: self._exec_move(above_pose, vel=80.0, acc=100.0),
            lambda: self._exec_move(pick_pose, vel=40.0, acc=60.0),
            lambda: self._exec_gripper('close'),
        ):
            res = fn()
            if not res.ok:
                return SkillResult.fail(ABORT, f'pick 실패: {res.message}')

        # 빈 집기(REFILL) 판정은 real 시스템 + 신선한 그리퍼 각도일 때만 수행 (virtual/Mock 오탐 방지)
        st = self._state()
        if st.get('system') == 'real' and st.get('gripper_fresh') is True:
            g_rad = st.get('gripper_rad')
            if g_rad is not None and float(g_rad) <= self._empty_threshold_rad():
                self._exec_gripper('open')
                self._exec_move(above_pose, vel=60.0, acc=80.0)
                return SkillResult.fail(
                    REFILL,
                    f'레인 {btype}/{color} 빈 집기 감지 (gripper_rad={float(g_rad):.3f} <= {self._empty_threshold_rad():.3f})',
                    gripper_rad=float(g_rad),
                )

        res_up = self._exec_move(above_pose, vel=60.0, acc=80.0)
        if not res_up.ok:
            return SkillResult.fail(ABORT, f'pick 상승 실패: {res_up.message}')

        self.holding = {'order': task.get('order'), 'id': task.get('id'), 'type': btype, 'color': color}
        return SkillResult.success(f'레인 {btype}/{color} 집기 완료', pick_pose=pick_pose)

    def regrasp(self, task: Dict[str, Any]) -> SkillResult:
        if not task.get('needs_regrasp'):
            return SkillResult.success('재파지 불필요')

        rs_pose = self.station.get_regrasp_pose()
        if rs_pose is None:
            return SkillResult.fail(ABORT, '재파지 스테이션(regrasp_station) 좌표가 설정되지 않았습니다')

        approach_dz = self._motion_cfg()['approach_above_mm']
        above = list(rs_pose)
        above[2] += approach_dz

        rotated = normalize_zyz_pose(
            [rs_pose[0], rs_pose[1], rs_pose[2], rs_pose[3], rs_pose[4], rs_pose[5] + 90.0],
            ref_pose=rs_pose,
        )
        rotated_above = list(rotated)
        rotated_above[2] += approach_dz

        for fn in (
            lambda: self._exec_move(above, vel=80.0, acc=100.0),
            lambda: self._exec_move(rs_pose, vel=40.0, acc=60.0),
            lambda: self._exec_gripper('open'),
            lambda: self._exec_move(above, vel=60.0, acc=80.0),
            lambda: self._exec_move(rotated_above, vel=60.0, acc=80.0),
            lambda: self._exec_move(rotated, vel=40.0, acc=60.0),
            lambda: self._exec_gripper('close'),
            lambda: self._exec_move(rotated_above, vel=60.0, acc=80.0),
        ):
            res = fn()
            if not res.ok:
                return SkillResult.fail(ABORT, f'regrasp 실패: {res.message}')

        return SkillResult.success('재파지 완료', regrasp_pose=rotated)

    def transport(self, task: Dict[str, Any], placed: Sequence[Dict[str, Any]]) -> SkillResult:
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = self.station.block_target_base_pose(task, ref_pose=cur_pose)
        self.last_target_base = dst_pose

        plan = self.transport_planner.plan(
            cur_pose, dst_pose, task, placed,
            board_transform=self.station.board_transform,
            station=self.station,
        )
        if not plan.ok:
            return SkillResult.fail(ABORT, f'운반 경로 거부: {plan.reason}', collision_id=plan.collision_id)

        for idx, wp in enumerate(plan.waypoints_base):
            res = self._exec_move(wp, vel=80.0, acc=100.0)
            if not res.ok:
                return SkillResult.fail(ABORT, f'transport 경유점 #{idx + 1} 실패: {res.message}')

        return SkillResult.success(
            f'운반 완료 (safe_z={plan.safe_z_base_mm:.1f} mm)',
            safe_z_base_mm=plan.safe_z_base_mm,
            waypoints=plan.waypoints_base,
        )

    def place(self, task: Dict[str, Any]) -> SkillResult:
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = self.last_target_base or self.station.block_target_base_pose(task, ref_pose=cur_pose)
        mcfg = self._motion_cfg()
        above = list(dst_pose)
        above[2] += mcfg['approach_above_mm']

        res = self._exec_move(dst_pose, vel=30.0, acc=50.0)
        if not res.ok:
            return SkillResult.fail(ABORT, f'place 하강 실패: {res.message}')

        try:
            f_res = self._exec_force(True, fz_n=mcfg['force_place_fz_n'])
            if not f_res.ok:
                return SkillResult.fail(ABORT, f'place 힘 제어 실패: {f_res.message}')
        finally:
            self._exec_force(False)

        g_res = self._exec_gripper('open')
        if not g_res.ok:
            return SkillResult.fail(ABORT, f'place 그리퍼 열기 실패: {g_res.message}')

        up_res = self._exec_move(above, vel=60.0, acc=80.0)
        if not up_res.ok:
            return SkillResult.fail(ABORT, f'place 상승 실패: {up_res.message}')

        self.holding = None
        return SkillResult.success('내려놓기 완료', target_pose=dst_pose)

    def press_and_verify(self, task: Dict[str, Any]) -> SkillResult:
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = self.last_target_base or self.station.block_target_base_pose(task, ref_pose=cur_pose)
        mcfg = self._motion_cfg()
        above = list(dst_pose)
        above[2] += mcfg['approach_above_mm']

        g_res = self._exec_gripper('close')
        if not g_res.ok:
            return SkillResult.fail(ABORT, f'verify 그리퍼 닫기 실패: {g_res.message}')

        res_dn = self._exec_move(dst_pose, vel=25.0, acc=40.0)
        if not res_dn.ok:
            return SkillResult.fail(ABORT, f'verify 하강 실패: {res_dn.message}')

        try:
            f_res = self._exec_force(True, fz_n=mcfg['force_place_fz_n'])
            if not f_res.ok:
                return SkillResult.fail(ABORT, f'verify 누름 힘 제어 실패: {f_res.message}')
        finally:
            self._exec_force(False)

        up_res = self._exec_move(above, vel=60.0, acc=80.0)
        if not up_res.ok:
            return SkillResult.fail(ABORT, f'verify 상승 실패: {up_res.message}')

        if self.verify_hook is not None:
            vr = self.verify_hook(task)
            if isinstance(vr, SkillResult):
                return vr
            if vr is False:
                return SkillResult.fail(VERIFY_FAIL, f"순서 {task.get('order')} 끼움 높이 검증 실패")

        return SkillResult.success(f"순서 {task.get('order')} 눌러 끼우기·검증 완료")
