"""RobotGateway / GatewayClient 전용 조립 스킬 (DSR_ROBOT2 직접 임포트 금지).

- GatewayAdapter: HTTP GatewayClient(:8609)와 로컬 RobotGateway / RemoteGatewayProxy를 단일 인터페이스로 추상화.
- GatewaySkills: pick · regrasp · transport · place · press_and_verify.
  * 빈 집기(REFILL) 판정은 system == 'real' and gripper_fresh is True 일 때만 수행 (virtual/Mock 오탐 방지).
  * 힘 제어는 try/finally로 누수 없이 해제한다.
"""
import math
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from robot_gateway.backend import CommandResult
from .scene_plan import STUD_H, side_shift_plan
from .skills import ABORT, OK, REFILL, VERIFY_FAIL, AssemblySkills, SkillResult
from .station_loader import StationLoader, normalize_zyz_pose
from .transport import AStarSceneTransport, SafeZTransport, TransportPlanner

# ---- 실기 검증 힘/높이 기본 상수 (`build_run.py` 기준) ------------------------
LANE_PUSH_N = 8.0
LANE_TH_N = 6.0
LANE_EMPTY_MM = 8.0
LANE_Z_TOL_MM = 10.0
LANE_FORCE_START_MM = 30.0
PRESS_LIFT_MM = 2.5
TOUCH_PUSH_N = 15.0
TOUCH_TH_N = 10.0
PLATE_CAL_TOL_MM = 8.0
MIN_TRAVEL_MM = 1.0

PLACE_START_MM = 6.0
ENGAGE_MARGIN_MM = 3.0
SLIDE_LIFT_MM = 1.0
SLIDE_OVER_MM = 1.0
SLIDE_VEL_MM_S = 5.0
SLIDE_FLIM_N = 5.0
SLIDE_PUSH_N = 5.0

HOLD_PRESS_STEPS_N = (25.0, 30.0, 35.0)
HOLD_TOL_MM = 1.0
HOLD_SLIP_MM = 3.0

CENTER_PRESS_N = 30.0
PRESS_STEPS_N = (20.0, 25.0, 30.0, 35.0)
PRESS_ALL_N = 35.0
PRESS_RETRY_N = (35.0, 40.0, 45.0)
PRESS_HOLD_SEC = 0.6
TOL_UP_MM = 1.0
TOL_DOWN_MM = 4.0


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
        self._last_pose_base: Optional[List[float]] = None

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

    def get_current_pose_base(self) -> Optional[List[float]]:
        st = self.get_state()
        for key in ('posx', 'tcp_base', 'pose_base', 'pose'):
            val = st.get(key)
            if isinstance(val, (list, tuple)) and len(val) >= 6:
                vec = [float(v) for v in val[:6]]
                if any(abs(v) > 1e-6 for v in vec):
                    self._last_pose_base = vec
                    return vec
        backend = getattr(self.gw, 'backend', None)
        if backend is not None and hasattr(backend, 'pose'):
            p = getattr(backend, 'pose')
            if isinstance(p, (list, tuple)) and len(p) >= 6:
                vec = [float(v) for v in p[:6]]
                if any(abs(v) > 1e-6 for v in vec):
                    self._last_pose_base = vec
                    return vec
        if self._last_pose_base is not None:
            return list(self._last_pose_base)
        return None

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

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        if self._is_http_client:
            res = self.gw.force_down(
                push_n=push_n, threshold_n=threshold_n, hold_sec=hold_sec,
                timeout_sec=timeout_sec, min_travel_mm=min_travel_mm, stiffness=stiffness,
            )
        else:
            res = self.gw.force_down(
                owner=self.owner, push_n=push_n, threshold_n=threshold_n, hold_sec=hold_sec,
                timeout_sec=timeout_sec, min_travel_mm=min_travel_mm, stiffness=stiffness, caller=self.caller,
            )
        fp = res.data.get('final_pose') or res.data.get('pose')
        if res.ok and isinstance(fp, (list, tuple)) and len(fp) >= 6 and any(abs(v) > 1e-6 for v in fp[:6]):
            self._last_pose_base = [float(v) for v in fp[:6]]
        return res

    def wiggle_place(
        self,
        target_z_max_mm: float = 0.0,
        push_n: float = 20.0,
        amp: Optional[Sequence[float]] = None,
        period: Optional[Sequence[float]] = None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        if self._is_http_client:
            res = self.gw.wiggle_place(
                target_z_max_mm=target_z_max_mm, push_n=push_n, amp=amp, period=period,
                timeout_sec=timeout_sec, periodic_ref=periodic_ref, stiffness=stiffness,
            )
        else:
            res = self.gw.wiggle_place(
                owner=self.owner, target_z_max_mm=target_z_max_mm, push_n=push_n, amp=amp, period=period,
                timeout_sec=timeout_sec, periodic_ref=periodic_ref, stiffness=stiffness, caller=self.caller,
            )
        fp = res.data.get('final_pose') or res.data.get('pose')
        if res.ok and isinstance(fp, (list, tuple)) and len(fp) >= 6 and any(abs(v) > 1e-6 for v in fp[:6]):
            self._last_pose_base = [float(v) for v in fp[:6]]
        return res

    def slide_to(
        self,
        target_pose_base: Sequence[float],
        vel: float = 5.0,
        force_limit_n: float = 5.0,
        push_n: float = 5.0,
        timeout_sec: float = 8.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        vec = [float(v) for v in target_pose_base[:6]]
        if self._is_http_client:
            res = self.gw.slide_to(
                target_pose_base=vec, vel=vel, force_limit_n=force_limit_n,
                push_n=push_n, timeout_sec=timeout_sec, stiffness=stiffness,
            )
        else:
            res = self.gw.slide_to(
                owner=self.owner, target_pose_base=vec, vel=vel, force_limit_n=force_limit_n,
                push_n=push_n, timeout_sec=timeout_sec, stiffness=stiffness, caller=self.caller,
            )
        fp = res.data.get('final_pose') or res.data.get('pose')
        if res.ok and isinstance(fp, (list, tuple)) and len(fp) >= 6 and any(abs(v) > 1e-6 for v in fp[:6]):
            self._last_pose_base = [float(v) for v in fp[:6]]
        return res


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
        hold_sec: float = 0.0,
        use_lane_entry: bool = True,
        wiggle_mm: float = 0.8,
        verify_z_tol_mm: float = 4.0,
        use_force_skills: bool = True,
        calibrate_first: bool = False,
        strict_force_check: Optional[bool] = None,
    ):
        self.station = station_loader if station_loader is not None else StationLoader()
        self.transport_planner: TransportPlanner = (
            transport_planner if transport_planner is not None else AStarSceneTransport()
        )
        self._state_provider = state_provider
        self.verify_hook = verify_hook
        self.dry_run = bool(dry_run)
        self.caller = str(caller)
        self.hold_sec = max(0.0, float(hold_sec))
        self.use_lane_entry = bool(use_lane_entry)
        self.wiggle_mm = max(0.0, float(wiggle_mm))
        self.verify_z_tol_mm = max(0.5, float(verify_z_tol_mm))
        self.use_force_skills = bool(use_force_skills)
        self.calibrate_first = bool(calibrate_first)
        self.strict_force_check = strict_force_check
        self.adapter: Optional[GatewayAdapter] = None
        self.holding: Optional[Dict[str, Any]] = None
        self.last_target_base: Optional[List[float]] = None
        self.last_placed: List[Dict[str, Any]] = []
        self.plate_z_offset_mm: float = 0.0
        self._calibrated: bool = False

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

    # ---- 그랩 이탈(떨어뜨림) 감지 (v2, 실기 전용, 기본 꺼짐) --------------------
    # RG2 는 잡는 힘을 유지하며 계속 닫으려 하므로, 블록이 빠지면 손가락이 더 닫힌다.
    # 잡은 직후 손가락 각도(grip_rad)를 기준으로 두고, 이동 구간이 끝날 때마다
    #   (1) 빈 집기 기준(empty_close_threshold_rad) 이하로 닫혔거나
    #   (2) 기준보다 drop_margin_rad 이상 더 닫혔으면 이탈로 본다.
    # station.yaml: gripper.drop_check: true 로 켠다 (기본 false).
    def _drop_check_enabled(self) -> bool:
        g = self.station.station.get('gripper') or {}
        return bool(g.get('drop_check', False))

    def _drop_margin_rad(self) -> float:
        g = self.station.station.get('gripper') or {}
        return float(g.get('drop_margin_rad', 0.10))

    def _grip_rad_now(self) -> Optional[float]:
        """실기 + 신선한 값일 때만 손가락 각도를 돌려준다 (그 외 None = 판단 안 함)."""
        st = self._state()
        if st.get('system') != 'real' or st.get('gripper_fresh') is not True:
            return None
        g_rad = st.get('gripper_rad')
        return None if g_rad is None else float(g_rad)

    def _remember_grip_rad(self) -> None:
        if self.holding is None:
            return
        rad = self._grip_rad_now()
        if rad is not None:
            self.holding['grip_rad'] = rad

    def _remember_grip_rad_ok(self) -> CommandResult:
        self._remember_grip_rad()
        return CommandResult(True, 'grip_rad 기준 갱신')

    def _check_still_holding(self, where: str) -> Optional[SkillResult]:
        """들고 있던 블록이 빠졌으면 ABORT 결과를, 아니면 None 을 돌려준다."""
        if self.holding is None or not self._drop_check_enabled():
            return None
        rad = self._grip_rad_now()
        if rad is None:
            return None
        ref = self.holding.get('grip_rad')
        empty_thr = self._empty_threshold_rad()
        closed_to_empty = rad <= empty_thr
        closed_more = ref is not None and rad < float(ref) - self._drop_margin_rad()
        if not (closed_to_empty or closed_more):
            return None
        blk = self.holding
        self.holding = None
        ref_txt = f'{float(ref):.3f}' if ref is not None else '없음'
        why = f'빈 집기 기준 {empty_thr:.3f} 이하' if closed_to_empty else f'잡은 직후보다 {self._drop_margin_rad():.2f} 이상 더 닫힘'
        return SkillResult.fail(
            ABORT,
            f"그랩 이탈 감지: {where}에서 순서 {blk.get('order')} 블록({blk.get('type')}/{blk.get('color')})이 빠짐 "
            f'(gripper_rad={rad:.3f}, 잡은 직후 {ref_txt}, {why}) → 떨어진 블록을 치우고 RETRY',
            dropped=True,
            drop_where=where,
            gripper_rad=rad,
        )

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

    def _exec_force_down(
        self,
        *,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        if self.dry_run:
            cur = self._adapter().get_current_pose_base()
            return CommandResult(
                True,
                f'dry-run force_down push={push_n}',
                data={'condition_met': True, 'contact_z_mm': float(cur[2]), 'travel_mm': max(1.0, min_travel_mm), 'final_pose': list(cur)},
            )
        return self._adapter().force_down(
            push_n=push_n,
            threshold_n=threshold_n,
            hold_sec=hold_sec,
            timeout_sec=timeout_sec,
            min_travel_mm=min_travel_mm,
            stiffness=stiffness,
        )

    def _exec_wiggle_place(
        self,
        *,
        target_z_max_mm: float,
        push_n: float = 20.0,
        amp: Optional[Sequence[float]] = None,
        period: Optional[Sequence[float]] = None,
        timeout_sec: float = 5.0,
        periodic_ref: str = 'tool',
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        if self.dry_run:
            cur = self._adapter().get_current_pose_base() or [0.0, 0.0, 100.0, 0.0, 180.0, 0.0]
            cur = list(cur)
            cur[2] = float(target_z_max_mm) - 0.5
            self._adapter()._last_pose_base = list(cur)
            return CommandResult(
                True,
                f'dry-run wiggle_place z_max={target_z_max_mm:.2f}',
                data={'condition_met': True, 'contact_z_mm': float(cur[2]), 'final_pose': list(cur)},
            )
        return self._adapter().wiggle_place(
            target_z_max_mm=target_z_max_mm,
            push_n=push_n,
            amp=amp,
            period=period,
            timeout_sec=timeout_sec,
            periodic_ref=periodic_ref,
            stiffness=stiffness,
        )

    def _exec_slide_to(
        self,
        target_pose_base: Sequence[float],
        *,
        vel: float = SLIDE_VEL_MM_S,
        force_limit_n: float = SLIDE_FLIM_N,
        push_n: float = SLIDE_PUSH_N,
        timeout_sec: float = 8.0,
        stiffness: Optional[Sequence[float]] = None,
    ) -> CommandResult:
        if self.dry_run:
            self._adapter()._last_pose_base = [float(v) for v in target_pose_base[:6]]
            return CommandResult(
                True,
                'dry-run slide_to',
                data={'condition_met': False, 'contact_z_mm': float(target_pose_base[2]), 'final_pose': list(target_pose_base[:6])},
            )
        return self._adapter().slide_to(
            target_pose_base=target_pose_base,
            vel=vel,
            force_limit_n=force_limit_n,
            push_n=push_n,
            timeout_sec=timeout_sec,
            stiffness=stiffness,
        )

    def _is_strict_force(self) -> bool:
        if self.strict_force_check is not None:
            return bool(self.strict_force_check)
        return self._state().get('system') == 'real'

    def _finger_tip_below_tcp_mm(self) -> float:
        g = self.station.station.get('gripper') or {}
        return float(g.get('finger_tip_below_tcp_mm', 3.0))

    def _grasp_depth_mm(self, btype: str) -> float:
        binfo = (self.station.station.get('blocks') or {}).get(btype) or {}
        return float(binfo.get('grasp_from_top_mm', 23.0 if btype == 'slope' else 13.5))

    def _stud_height_mm(self) -> float:
        b = self.station.station.get('board') or {}
        return float(b.get('stud_height_mm', STUD_H))

    def calibrate_plate(self, task: Dict[str, Any]) -> SkillResult:
        """주문 첫 블록 전 1회: 닫은 손가락 force_down으로 판 윗면 오프셋을 실측 보정한다."""
        if self._calibrated or self.dry_run or not self.use_force_skills:
            self._calibrated = True
            return SkillResult.success('판 보정 생략')
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = self.station.block_target_base_pose(task, ref_pose=cur_pose)
        press_poses = self._press_target_poses(task, dst_pose)
        p0 = list(press_poses[0])
        base_mm = float(task.get('base_mm', 0.0))
        stud_h = self._stud_height_mm()
        tip = self._finger_tip_below_tcp_mm()
        tx, ty, tz_exp = self.station.board_transform.board_to_base_mm(
            self.station.board_transform.base_to_user_mm(p0[0], p0[1], p0[2])[0],
            self.station.board_transform.base_to_user_mm(p0[0], p0[1], p0[2])[1],
            base_mm + stud_h + tip,
        )
        start_p = [tx, ty, tz_exp + 15.0, p0[3], p0[4], p0[5]]
        above_p = [tx, ty, tz_exp + 60.0, p0[3], p0[4], p0[5]]
        for fn in (
            lambda: self._exec_gripper('close'),
            lambda: self._exec_move(above_p, vel=60.0, acc=80.0),
            lambda: self._exec_move(start_p, vel=25.0, acc=40.0),
        ):
            r = fn()
            if not r.ok:
                return SkillResult.fail(ABORT, f'판 보정 접근 실패: {r.message}')
        fd = self._exec_force_down(
            push_n=TOUCH_PUSH_N,
            threshold_n=TOUCH_TH_N,
            hold_sec=0.0,
            timeout_sec=10.0,
            min_travel_mm=MIN_TRAVEL_MM,
        )
        self._exec_move(above_p, vel=50.0, acc=70.0)
        if not fd.ok:
            return SkillResult.fail(ABORT, f'판 보정 접촉 실패: {fd.message}')
        z_meas = float(fd.data.get('contact_z_mm', tz_exp))
        diff = z_meas - tz_exp
        if self._is_strict_force() and abs(diff) > PLATE_CAL_TOL_MM:
            return SkillResult.fail(
                ABORT,
                f'판 높이 보정 오차 초과 (실측={z_meas:.2f}, 기대={tz_exp:.2f}, Δ={diff:+.2f} mm > ±{PLATE_CAL_TOL_MM:g} mm)',
            )
        if self._is_strict_force() or abs(diff) <= PLATE_CAL_TOL_MM:
            self.plate_z_offset_mm = diff
        self._calibrated = True
        return SkillResult.success(f'판 보정 완료 (Δz={self.plate_z_offset_mm:+.2f} mm)', plate_z_offset_mm=self.plate_z_offset_mm)

    def _wait_hold(self, sec: Optional[float] = None) -> None:
        if self.dry_run:
            return
        d = self.hold_sec if sec is None else float(sec)
        if d > 0.0:
            time.sleep(d)

    def _lane_entry_pose(self, pick_pose: Sequence[float], lift_z: float) -> List[float]:
        """공급대 레인에서 보드 중심 쪽 축 방향(60 mm)으로 당긴 수평 출입점 좌표를 만든다.

        - 레인 1~6(보드 -Y 쪽): 보드 +Y 60 mm
        - 레인 7~9(보드 +X 쪽): 보드 -X 60 mm
        """
        px, py, pz = float(pick_pose[0]), float(pick_pose[1]), float(pick_pose[2])
        bt = self.station.board_transform
        bx, by, bz = bt.base_to_board_mm(px, py, pz)
        half_span = 11.0 * self.station.pitch_mm
        dx = half_span - bx
        dy = half_span - by
        if abs(dx) > abs(dy):
            eb_x = bx + (60.0 if dx >= 0.0 else -60.0)
            eb_y = by
        else:
            eb_x = bx
            eb_y = by + (60.0 if dy >= 0.0 else -60.0)
        ex, ey, _ = bt.board_to_base_mm(eb_x, eb_y, bz)
        p = list(pick_pose)
        p[0] = float(ex)
        p[1] = float(ey)
        p[2] = float(lift_z)
        return p

    def _safe_transit_z_base(self, dst_z_base: float) -> float:
        """현재까지 놓인 블록(self.last_placed) 최고 높이 + 안전 여유 기반 Base Z."""
        mcfg = self._motion_cfg()
        margin = float(mcfg.get('safe_z_margin_mm', 40.0))
        layer_mm = float(self.station.station['board'].get('layer_mm', 19.0))
        max_top_board = 0.0
        for blk in self.last_placed:
            btype = str(blk.get('type', '2x2'))
            spec = self.station.block_spec(btype)
            base_mm = float(blk.get('base_mm', float(blk.get('layer', 0)) * layer_mm))
            stud_mm = float(blk.get('stud_total_mm', spec.get('stud_total_mm', 23.7)))
            max_top_board = max(max_top_board, base_mm + stud_mm)
        _, _, board_safe_z = self.station.board_transform.board_to_base_mm(
            0.0, 0.0, max_top_board + margin
        )
        return min(420.0, max(float(dst_z_base), float(board_safe_z)))

    def _move_via_safe_z(
        self,
        target_pose: Sequence[float],
        *,
        vel: float = 80.0,
        acc: float = 100.0,
    ) -> CommandResult:
        """현재 위치에서 안전 높이로 먼저 수직 상승한 뒤 수평 이동해 목표점 위로 진입한다."""
        cur = self._adapter().get_current_pose_base()
        if cur is None:
            if self.dry_run:
                return self._exec_move(target_pose, vel=vel, acc=acc)
            return CommandResult(False, '현재 로봇 TCP 좌표를 확인할 수 없습니다 (드라이버/상태 미수신)')
        safe_z = max(self._safe_transit_z_base(float(target_pose[2])), float(cur[2]))
        if float(cur[2]) < safe_z - 1.0:
            up_cur = list(cur)
            up_cur[2] = safe_z
            r_up = self._exec_move(up_cur, vel=vel, acc=acc)
            if not r_up.ok:
                return r_up
        if float(target_pose[2]) < safe_z - 1.0:
            over_dst = list(target_pose)
            over_dst[2] = safe_z
            r_over = self._exec_move(over_dst, vel=vel, acc=acc)
            if not r_over.ok:
                return r_over
        return self._exec_move(target_pose, vel=vel, acc=acc)

    # ---- 5단계 조립 스킬 ----------------------------------------------------
    def pick(self, task: Dict[str, Any]) -> SkillResult:
        if self.calibrate_first and not self._calibrated:
            cal = self.calibrate_plate(task)
            if not cal.ok:
                return cal

        btype = str(task.get('type', '2x2'))
        color = str(task.get('color', 'red'))
        pick_pose = self.station.get_lane_pick_pose(btype, color)
        if pick_pose is None:
            return SkillResult.fail(ABORT, f'공급 레인 좌표를 찾을 수 없습니다: {btype}/{color}')

        approach_dz = self._motion_cfg()['approach_above_mm']
        grasp_d = self._grasp_depth_mm(btype)
        stud_h = self._stud_height_mm()
        tip = self._finger_tip_below_tcp_mm()
        gz = float(pick_pose[2])
        exp_contact = gz + grasp_d + stud_h + tip
        lift_z = max(gz + max(approach_dz, 50.0), exp_contact + LANE_FORCE_START_MM + 10.0)
        above_pose = list(pick_pose)
        above_pose[2] = max(gz + approach_dz, exp_contact + 15.0)
        lift_pose = list(pick_pose)
        lift_pose[2] = lift_z
        grip_pose = list(pick_pose)

        if self.use_force_skills:
            # 1) 닫은 손가락으로 레인 블록 윗면 접촉 높이 실측 (build_run.py pick_lane 이식)
            force_start_pose = list(pick_pose)
            force_start_pose[2] = exp_contact + LANE_FORCE_START_MM
            pre_steps = [lambda: self._exec_gripper('close')]
            if self.use_lane_entry:
                entry_pose = self._lane_entry_pose(pick_pose, lift_z)
                pre_steps.append(lambda ep=entry_pose: self._move_via_safe_z(ep, vel=80.0, acc=100.0))
                pre_steps.append(lambda lp=lift_pose: self._exec_move(lp, vel=60.0, acc=80.0))
            else:
                pre_steps.append(lambda lp=lift_pose: self._move_via_safe_z(lp, vel=80.0, acc=100.0))
            pre_steps.append(lambda fsp=force_start_pose: self._exec_move(fsp, vel=25.0, acc=40.0))
            for fn in pre_steps:
                res = fn()
                if not res.ok:
                    return SkillResult.fail(ABORT, f'pick 접근 실패: {res.message}')

            fd = self._exec_force_down(
                push_n=LANE_PUSH_N,
                threshold_n=LANE_TH_N,
                hold_sec=0.3 if not self.dry_run else 0.0,
                timeout_sec=30.0,
                min_travel_mm=MIN_TRAVEL_MM,
            )
            if not fd.ok:
                self._exec_move(above_pose, vel=50.0, acc=70.0)
                return SkillResult.fail(ABORT, f'pick 접촉 측정 실패: {fd.message}')

            z_contact = float(fd.data.get('contact_z_mm', exp_contact))
            delta_z = z_contact - exp_contact
            if delta_z < -LANE_EMPTY_MM:
                self._exec_move(lift_pose, vel=50.0, acc=70.0)
                return SkillResult.fail(
                    REFILL,
                    f'레인 {btype}/{color} 비어 있음 감지 (접촉 Z={z_contact:.2f}, 기대={exp_contact:.2f}, Δ={delta_z:+.1f} mm)',
                    contact_z_mm=z_contact,
                    expected_z_mm=exp_contact,
                )
            strict = self._is_strict_force()
            if strict and abs(delta_z) > LANE_Z_TOL_MM:
                self._exec_move(lift_pose, vel=50.0, acc=70.0)
                return SkillResult.fail(
                    ABORT,
                    f'레인 {btype}/{color} 윗면 Z 오차 초과 (실측={z_contact:.2f}, 기대={exp_contact:.2f}, Δ={delta_z:+.1f} mm)',
                    contact_z_mm=z_contact,
                    expected_z_mm=exp_contact,
                )
            top_z = z_contact if (strict or abs(delta_z) <= LANE_Z_TOL_MM) else exp_contact
            grip_z = top_z - tip - stud_h - grasp_d
            grip_pose[2] = grip_z
            clear_pose = list(pick_pose)
            clear_pose[2] = top_z + PRESS_LIFT_MM

            for fn in (
                lambda cp=clear_pose: self._exec_move(cp, vel=15.0, acc=30.0),
                lambda: self._exec_gripper('open'),
                lambda gp=grip_pose: self._exec_move(gp, vel=15.0, acc=30.0),
                lambda: self._exec_gripper('close'),
            ):
                res = fn()
                if not res.ok:
                    return SkillResult.fail(ABORT, f'pick 파지 실패: {res.message}')
        else:
            steps = [lambda: self._exec_gripper('open')]
            if self.use_lane_entry:
                entry_pose = self._lane_entry_pose(pick_pose, lift_z)
                steps.append(lambda ep=entry_pose: self._move_via_safe_z(ep, vel=80.0, acc=100.0))
                steps.append(lambda lp=lift_pose: self._exec_move(lp, vel=60.0, acc=80.0))
            else:
                steps.append(lambda ap=above_pose: self._move_via_safe_z(ap, vel=60.0, acc=80.0))
            steps.extend([
                lambda: self._exec_move(above_pose, vel=60.0, acc=80.0),
                lambda: self._exec_move(pick_pose, vel=35.0, acc=50.0),
                lambda: self._exec_gripper('close'),
            ])
            for fn in steps:
                res = fn()
                if not res.ok:
                    return SkillResult.fail(ABORT, f'pick 실패: {res.message}')

        # 보조 빈 집기(REFILL) 판정: real 시스템 + 신선한 그리퍼 각도 수신 시
        st = self._state()
        if st.get('system') == 'real' and st.get('gripper_fresh') is True:
            g_rad = st.get('gripper_rad')
            if g_rad is not None and float(g_rad) <= self._empty_threshold_rad():
                self._exec_gripper('open')
                self._exec_move(lift_pose, vel=60.0, acc=80.0)
                return SkillResult.fail(
                    REFILL,
                    f'레인 {btype}/{color} 빈 집기 감지 (gripper_rad={float(g_rad):.3f} <= {self._empty_threshold_rad():.3f})',
                    gripper_rad=float(g_rad),
                )

        self.holding = {'order': task.get('order'), 'id': task.get('id'), 'type': btype, 'color': color}
        self._remember_grip_rad()   # 잡은 직후 손가락 각도 = 이탈 판정 기준

        res_up = self._exec_move(lift_pose, vel=50.0, acc=70.0)
        if not res_up.ok:
            self.holding = None
            return SkillResult.fail(ABORT, f'pick 상승 실패: {res_up.message}')
        dropped = self._check_still_holding(f'레인 {btype}/{color} 들어 올린 뒤')
        if dropped is not None:
            return dropped
        if self.use_lane_entry:
            entry_out = self._lane_entry_pose(pick_pose, lift_z)
            res_out = self._exec_move(entry_out, vel=60.0, acc=80.0)
            if not res_out.ok:
                return SkillResult.fail(ABORT, f'pick 출입점 진출 실패: {res_out.message}')
            dropped = self._check_still_holding(f'레인 {btype}/{color} 출입점')
            if dropped is not None:
                return dropped

        return SkillResult.success(f'레인 {btype}/{color} 집기 완료', pick_pose=grip_pose)

    def regrasp(self, task: Dict[str, Any]) -> SkillResult:
        if not (task.get('regrasp') or task.get('needs_regrasp')):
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
            lambda: self._move_via_safe_z(above, vel=80.0, acc=100.0),
            lambda: self._exec_move(rs_pose, vel=40.0, acc=60.0),
            lambda: self._exec_gripper('open'),
            lambda: self._exec_move(above, vel=60.0, acc=80.0),
            lambda: self._exec_move(rotated_above, vel=60.0, acc=80.0),
            lambda: self._exec_move(rotated, vel=40.0, acc=60.0),
            lambda: self._exec_gripper('close'),
            self._remember_grip_rad_ok,   # 다시 잡은 손가락 각도로 기준 갱신
            lambda: self._exec_move(rotated_above, vel=60.0, acc=80.0),
        ):
            res = fn()
            if not res.ok:
                return SkillResult.fail(ABORT, f'regrasp 실패: {res.message}')

        dropped = self._check_still_holding('재파지 자리에서 다시 잡아 올린 뒤')
        if dropped is not None:
            return dropped
        return SkillResult.success('재파지 완료', regrasp_pose=rotated)

    def transport(self, task: Dict[str, Any], placed: Sequence[Dict[str, Any]]) -> SkillResult:
        self.last_placed = list(placed)
        cur_pose = self._adapter().get_current_pose_base()
        if cur_pose is None:
            return SkillResult.fail(ABORT, '현재 로봇 TCP 좌표를 확인할 수 없습니다 (드라이버/상태 미수신)')
        dst_pose = self.station.block_target_base_pose(task, ref_pose=cur_pose)
        if self.plate_z_offset_mm != 0.0:
            dst_pose = list(dst_pose)
            dst_pose[2] += self.plate_z_offset_mm
        self.last_target_base = dst_pose

        plan = self.transport_planner.plan(
            cur_pose, dst_pose, task, placed,
            board_transform=self.station.board_transform,
            station=self.station,
        )
        if not plan.ok:
            return SkillResult.fail(ABORT, f'운반 경로 거부: {plan.reason}', collision_id=plan.collision_id)

        n_wp = len(plan.waypoints_base)
        for idx, wp in enumerate(plan.waypoints_base):
            res = self._exec_move(wp, vel=80.0, acc=100.0)
            if not res.ok:
                return SkillResult.fail(ABORT, f'transport 경유점 #{idx + 1} 실패: {res.message}')
            dropped = self._check_still_holding(
                f'운반 경유점 #{idx + 1}/{n_wp} ({wp[0]:.0f}, {wp[1]:.0f}, {wp[2]:.0f})'
            )
            if dropped is not None:
                return dropped

        return SkillResult.success(
            f'운반 완료 (safe_z={plan.safe_z_base_mm:.1f} mm)',
            safe_z_base_mm=plan.safe_z_base_mm,
            waypoints=plan.waypoints_base,
        )

    def _board_shift_to_base_delta(self, sx_board: float, sy_board: float) -> Tuple[float, float, float]:
        bt = self.station.board_transform
        return (
            sx_board * bt.x_axis[0] + sy_board * bt.y_axis[0],
            sx_board * bt.x_axis[1] + sy_board * bt.y_axis[1],
            sx_board * bt.x_axis[2] + sy_board * bt.y_axis[2],
        )

    def _hold_press(self, z_full_base: float, steps: Sequence[float] = HOLD_PRESS_STEPS_N) -> Optional[bool]:
        """부분 지지(걸침) 또는 지붕 블록: 그리퍼를 열기 전에 잡은 채로 단계 압입한다."""
        for f_n in steps:
            fd = self._exec_force_down(
                push_n=float(f_n),
                threshold_n=float(f_n) * 0.75,
                hold_sec=PRESS_HOLD_SEC if not self.dry_run else 0.0,
                timeout_sec=10.0,
            )
            if not fd.ok:
                return None
            z_m = float(fd.data.get('contact_z_mm', z_full_base))
            if z_m < z_full_base - HOLD_SLIP_MM:
                return False
            if z_m <= z_full_base + HOLD_TOL_MM:
                return True
        return False

    def place(self, task: Dict[str, Any]) -> SkillResult:
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = list(self.last_target_base or self.station.block_target_base_pose(task, ref_pose=cur_pose))
        if self.last_target_base is None and self.plate_z_offset_mm != 0.0:
            dst_pose[2] += self.plate_z_offset_mm
        mcfg = self._motion_cfg()
        above = list(dst_pose)
        above[2] += mcfg['approach_above_mm']
        stud_h = self._stud_height_mm()

        if self.use_force_skills:
            sx, sy, amp_board, _ = side_shift_plan(task, self.last_placed, station=self.station)
            if sx != 0.0 or sy != 0.0:
                # 이웃 블록 인접: 반대쪽으로 비켜 내려간 뒤 측면 외력 감시 밀착(slide_to) -> 자유축 위글
                dx_b, dy_b, dz_b = self._board_shift_to_base_delta(sx, sy)
                zs = dst_pose[2] + stud_h + SLIDE_LIFT_MM
                shift_above = [dst_pose[0] + dx_b, dst_pose[1] + dy_b, above[2], dst_pose[3], dst_pose[4], dst_pose[5]]
                shift_start = [dst_pose[0] + dx_b, dst_pose[1] + dy_b, zs + dz_b, dst_pose[3], dst_pose[4], dst_pose[5]]
                norm_s = math.hypot(sx, sy) or 1.0
                ox_b, oy_b, oz_b = self._board_shift_to_base_delta(-sx / norm_s * SLIDE_OVER_MM, -sy / norm_s * SLIDE_OVER_MM)
                slide_tgt = [dst_pose[0] + ox_b, dst_pose[1] + oy_b, zs + oz_b, dst_pose[3], dst_pose[4], dst_pose[5]]

                for fn in (
                    lambda: self._exec_move(shift_above, vel=40.0, acc=60.0),
                    lambda: self._exec_move(shift_start, vel=15.0, acc=30.0),
                ):
                    r = fn()
                    if not r.ok:
                        return SkillResult.fail(ABORT, f'place 비켜 접근 실패: {r.message}')

                sl = self._exec_slide_to(slide_tgt, vel=SLIDE_VEL_MM_S, force_limit_n=SLIDE_FLIM_N, push_n=SLIDE_PUSH_N)
                if not sl.ok:
                    return SkillResult.fail(ABORT, f'place 측면 밀착 실패: {sl.message}')

                wp_res = self._exec_wiggle_place(
                    target_z_max_mm=dst_pose[2] + ENGAGE_MARGIN_MM,
                    push_n=20.0,
                    amp=amp_board,
                    periodic_ref='base',
                )
                if not wp_res.ok:
                    return SkillResult.fail(ABORT, f'place 위글 실패: {wp_res.message}')
            else:
                # 단독 블록: PLACE_START 위에서 바로 힘-위글(wiggle_place)
                start_pose = list(dst_pose)
                start_pose[2] += PLACE_START_MM
                res_s = self._exec_move(start_pose, vel=35.0, acc=50.0)
                if not res_s.ok:
                    return SkillResult.fail(ABORT, f'place 시작점 이동 실패: {res_s.message}')
                wp_res = self._exec_wiggle_place(
                    target_z_max_mm=dst_pose[2] + ENGAGE_MARGIN_MM,
                    push_n=20.0,
                    periodic_ref='tool',
                )
                if not wp_res.ok:
                    return SkillResult.fail(ABORT, f'place 위글 실패: {wp_res.message}')

            # 부분 지지(걸침) 또는 지붕(slope) 블록은 놓기 전 잡은 채로 hold_press
            sup = task.get('support')
            is_partial = isinstance(sup, (list, tuple)) and len(sup) >= 2 and float(sup[0]) < float(sup[1])
            btype = str(task.get('type', '2x2'))
            if is_partial:
                hp = self._hold_press(dst_pose[2], steps=HOLD_PRESS_STEPS_N)
                if hp is None:
                    return SkillResult.fail(ABORT, 'place 잡은 채 압입(hold_press) 실패')
            elif btype == 'slope' and mcfg['roof_grip_press_n'] > 0.0:
                rf = self._exec_force_down(
                    push_n=mcfg['roof_grip_press_n'],
                    threshold_n=mcfg['roof_grip_press_n'] * 0.75,
                    hold_sec=PRESS_HOLD_SEC if not self.dry_run else 0.0,
                    timeout_sec=10.0,
                )
                if not rf.ok:
                    return SkillResult.fail(ABORT, f'place 지붕 압입 실패: {rf.message}')
        else:
            start_pose = list(dst_pose)
            start_pose[2] += 8.0
            res_s = self._exec_move(start_pose, vel=40.0, acc=60.0)
            if not res_s.ok:
                return SkillResult.fail(ABORT, f'place 시작점 이동 실패: {res_s.message}')

            try:
                f_res = self._exec_force(True, fz_n=mcfg['force_place_fz_n'])
                if not f_res.ok:
                    return SkillResult.fail(ABORT, f'place 힘 제어 실패: {f_res.message}')
                res = self._exec_move(dst_pose, vel=25.0, acc=40.0)
                if not res.ok:
                    return SkillResult.fail(ABORT, f'place 하강 실패: {res.message}')
                if self.wiggle_mm > 0.0:
                    for dx, dy in ((self.wiggle_mm, 0.0), (-self.wiggle_mm, 0.0), (0.0, self.wiggle_mm), (0.0, 0.0)):
                        wp = list(dst_pose)
                        wp[0] += dx
                        wp[1] += dy
                        w_res = self._exec_move(wp, vel=20.0, acc=40.0)
                        if not w_res.ok:
                            return SkillResult.fail(ABORT, f'place 흔들기 실패: {w_res.message}')
                self._wait_hold()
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

    def discard(self, task: Dict[str, Any], placed: Sequence[Dict[str, Any]] = ()) -> SkillResult:
        """끼움 실패 복구: 판에 덜 끼워진 블록을 다시 잡아 버리는 자리에 떨어뜨린다.

        FSM 이 VERIFY_FAIL 뒤에 부르고, 성공하면 같은 블록을 레인에서 새로 집어 다시 시도한다.
          놓은 자리 위 → 그리퍼 열기 → 놓았던 높이로 내려가 잡기 → 잡혔는지 확인(실기)
          → 안전 높이로 버리는 자리 위 → 내려가 열기 → 위로
        이미 들고 있으면(holding) 다시 잡기를 건너뛴다. 실패하면 ABORT (블록 위치를 알 수 없으므로 작업자 확인).
        """
        cur_pose = self._adapter().get_current_pose_base()
        if cur_pose is None:
            return SkillResult.fail(ABORT, '현재 로봇 TCP 좌표를 확인할 수 없습니다 (드라이버/상태 미수신) — 버리기 중단')
        dst_pose = self.last_target_base or self.station.block_target_base_pose(task, ref_pose=cur_pose)
        approach_dz = self._motion_cfg()['approach_above_mm']
        above = list(dst_pose)
        above[2] += approach_dz

        if self.holding is None:
            for label, fn in (
                ('놓은 자리 위', lambda: self._exec_move(above, vel=60.0, acc=80.0)),
                ('그리퍼 열기', lambda: self._exec_gripper('open')),
                ('다시 잡는 높이', lambda: self._exec_move(dst_pose, vel=25.0, acc=40.0)),
                ('그리퍼 닫기', lambda: self._exec_gripper('close')),
            ):
                res = fn()
                if not res.ok:
                    return SkillResult.fail(ABORT, f'discard {label} 실패: {res.message}')
            st = self._state()
            if st.get('system') == 'real' and st.get('gripper_fresh') is True:
                g_rad = st.get('gripper_rad')
                if g_rad is not None and float(g_rad) <= self._empty_threshold_rad():
                    self._exec_gripper('open')
                    self._exec_move(above, vel=60.0, acc=80.0)
                    return SkillResult.fail(
                        ABORT,
                        f"discard: 순서 {task.get('order')} 자리에서 블록이 잡히지 않음 "
                        f'(gripper_rad={float(g_rad):.3f}) → 판 확인 필요',
                    )
            self.holding = {k: task.get(k) for k in ('order', 'id', 'type', 'color')}
            self._remember_grip_rad()
            res = self._exec_move(above, vel=40.0, acc=60.0)
            if not res.ok:
                return SkillResult.fail(ABORT, f'discard 들어 올리기 실패: {res.message}')
            cur_pose = above

        drop_pose, where = self.station.get_discard_pose(cur_pose)
        plan = self.transport_planner.plan(
            cur_pose, drop_pose, task, placed,
            board_transform=self.station.board_transform,
            station=self.station,
        )
        if not plan.ok:
            return SkillResult.fail(ABORT, f'discard 경로 거부: {plan.reason}')
        drop_above = list(drop_pose)
        drop_above[2] = plan.waypoints_base[-1][2]
        for idx, wp in enumerate(plan.waypoints_base):
            res = self._exec_move(wp, vel=80.0, acc=100.0)
            if not res.ok:
                return SkillResult.fail(ABORT, f'discard 운반 경유점 #{idx + 1} 실패: {res.message}')
            dropped = self._check_still_holding(f'버리러 가는 경유점 #{idx + 1}')
            if dropped is not None:
                return dropped
        for label, fn in (
            ('버리는 높이', lambda: self._exec_move(drop_pose, vel=40.0, acc=60.0)),
            ('그리퍼 열기', lambda: self._exec_gripper('open')),
            ('위로', lambda: self._exec_move(drop_above, vel=60.0, acc=80.0)),
        ):
            res = fn()
            if not res.ok:
                return SkillResult.fail(ABORT, f'discard {label} 실패: {res.message}')

        self.holding = None
        self.last_target_base = None
        return SkillResult.success(
            f"순서 {task.get('order')} 덜 끼워진 블록 버림 ({where})",
            discard_pose=drop_pose,
        )

    def _press_target_poses(self, task: Dict[str, Any], fallback_pose: Sequence[float]) -> List[List[float]]:
        """task['press'] 칸별 누름 목표 Base 좌표 목록을 계산한다."""
        press_cells = task.get('press') or []
        if not press_cells:
            return [list(fallback_pose)]
        btype = str(task.get('type', '2x2'))
        binfo = (self.station.station.get('blocks') or {}).get(btype) or {}
        body_h = float(binfo.get('body_height_mm', 19.1))
        stud_h = float((self.station.station.get('board') or {}).get('stud_height_mm', 4.6))
        top_z = float(task.get('base_mm', 0.0)) + body_h + (0.0 if btype == 'slope' else stud_h)
        poses: List[List[float]] = []
        ref = list(fallback_pose)
        for cell in press_cells:
            if not (isinstance(cell, (list, tuple)) and len(cell) >= 2):
                continue
            bx, by = self.station.cell_to_board_mm(int(cell[0]), int(cell[1]), 1, 1)
            tx, ty, tz = self.station.board_transform.board_to_base_mm(bx, by, top_z)
            p = normalize_zyz_pose([tx, ty, tz, ref[3], ref[4], ref[5]], ref_pose=ref)
            poses.append(p)
            ref = p
        return poses or [list(fallback_pose)]

    def press_and_verify(self, task: Dict[str, Any]) -> SkillResult:
        cur_pose = self._adapter().get_current_pose_base()
        dst_pose = list(self.last_target_base or self.station.block_target_base_pose(task, ref_pose=cur_pose))
        mcfg = self._motion_cfg()
        btype = str(task.get('type', '2x2'))

        if self.use_force_skills and btype == 'slope':
            if self.verify_hook is not None:
                vr = self.verify_hook(task)
                if isinstance(vr, SkillResult):
                    return vr
                if vr is False:
                    return SkillResult.fail(VERIFY_FAIL, f"순서 {task.get('order')} 지붕 검증 실패")
            return SkillResult.success(f"순서 {task.get('order')} 지붕 압입 완료 (place 중 선압입)")

        press_poses = self._press_target_poses(task, dst_pose)
        if self.plate_z_offset_mm != 0.0:
            for p in press_poses:
                p[2] += self.plate_z_offset_mm
        tip = self._finger_tip_below_tcp_mm()

        g_res = self._exec_gripper('close')
        if not g_res.ok:
            return SkillResult.fail(ABORT, f'verify 그리퍼 닫기 실패: {g_res.message}')

        if self.use_force_skills:
            strict = self._is_strict_force()

            # 1) 지지 칸 가운데 선압입 (한 귀퉁이부터 누르면 반대쪽 들림 방지)
            if len(press_poses) >= 2:
                cx = sum(p[0] for p in press_poses) / len(press_poses)
                cy = sum(p[1] for p in press_poses) / len(press_poses)
                cz = press_poses[0][2] + tip
                c_above = [cx, cy, cz + 12.0, press_poses[0][3], press_poses[0][4], press_poses[0][5]]
                r_ca = self._exec_move(c_above, vel=40.0, acc=60.0)
                if not r_ca.ok:
                    return SkillResult.fail(ABORT, f'verify 가운데 접근 실패: {r_ca.message}')
                r_cf = self._exec_force_down(
                    push_n=CENTER_PRESS_N,
                    threshold_n=CENTER_PRESS_N * 0.75,
                    hold_sec=PRESS_HOLD_SEC if not self.dry_run else 0.0,
                    timeout_sec=10.0,
                )
                if not r_cf.ok:
                    return SkillResult.fail(ABORT, f'verify 가운데 압입 실패: {r_cf.message}')
                r_cu = self._exec_move(c_above, vel=50.0, acc=70.0)
                if not r_cu.ok:
                    return SkillResult.fail(ABORT, f'verify 가운데 상승 실패: {r_cu.message}')

            # 2) 대각 순서 귀퉁이 선별 (4칸 이상일 때)
            targets = list(press_poses)
            if len(targets) >= 4:
                xs = [p[0] for p in targets]
                ys = [p[1] for p in targets]
                mx, my = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
                corners = [p for p in targets if abs(p[0] - min(xs)) < 2.0 or abs(p[0] - max(xs)) < 2.0]
                corners = [p for p in corners if abs(p[1] - min(ys)) < 2.0 or abs(p[1] - max(ys)) < 2.0]
                if len(corners) == 4:
                    corners.sort(key=lambda q: (q[0] > mx, q[1] > my))
                    targets = [corners[0], corners[3], corners[1], corners[2]]

            def _press_one(p_pose: List[float], steps_n: Sequence[float]) -> Tuple[bool, Optional[str], float, float]:
                exp_z = float(p_pose[2]) + tip
                p_above = [p_pose[0], p_pose[1], exp_z + 12.0, p_pose[3], p_pose[4], p_pose[5]]
                r_a = self._exec_move(p_above, vel=45.0, acc=65.0)
                if not r_a.ok:
                    return False, f'접근 실패: {r_a.message}', 0.0, exp_z
                cell_ok = False
                last_z = exp_z
                for f_n in steps_n:
                    fd = self._exec_force_down(
                        push_n=float(f_n),
                        threshold_n=float(f_n) * 0.75,
                        hold_sec=PRESS_HOLD_SEC if not self.dry_run else 0.0,
                        timeout_sec=10.0,
                    )
                    if not fd.ok:
                        self._exec_move(p_above, vel=50.0, acc=70.0)
                        return False, f'압입 실패({f_n:g}N): {fd.message}', last_z, exp_z
                    last_z = float(fd.data.get('contact_z_mm', exp_z))
                    if (not strict) or (exp_z - TOL_DOWN_MM <= last_z <= exp_z + TOL_UP_MM):
                        cell_ok = True
                        break
                r_u = self._exec_move(p_above, vel=50.0, acc=70.0)
                if not r_u.ok:
                    return False, f'상승 실패: {r_u.message}', last_z, exp_z
                return cell_ok, None, last_z, exp_z

            bad_indices: List[Tuple[int, float, float]] = []
            for idx, p_pose in enumerate(targets, 1):
                ok_c, err_c, mz, ez = _press_one(p_pose, PRESS_STEPS_N)
                if err_c is not None:
                    return SkillResult.fail(ABORT, f'verify 칸 #{idx} {err_c}')
                if not ok_c:
                    bad_indices.append((idx, mz, ez))

            # 3) 2회차 재압입: 덜 들어간 칸이 있으면 전체 35N 선압입 후 미달 칸 35->40->45N 집중 재압입
            if bad_indices and strict:
                for p_all in press_poses:
                    _, err_all, _, _ = _press_one(p_all, (PRESS_ALL_N,))
                    if err_all is not None:
                        return SkillResult.fail(ABORT, f'verify 전체 재압입 {err_all}')
                still_bad: List[Tuple[int, float, float]] = []
                for idx, _, _ in bad_indices:
                    ok_r, err_r, mz, ez = _press_one(targets[idx - 1], PRESS_RETRY_N)
                    if err_r is not None:
                        return SkillResult.fail(ABORT, f'verify 칸 #{idx} 재압입 {err_r}')
                    if not ok_r:
                        still_bad.append((idx, mz, ez))
                bad_indices = still_bad

            if bad_indices:
                c_idx, mz, ez = bad_indices[0]
                return SkillResult.fail(
                    VERIFY_FAIL,
                    f"순서 {task.get('order')} 칸 #{c_idx} 끼움 Z 오차 초과 (실측={mz:.2f}, 기대={ez:.2f}, Δ={mz - ez:+.2f} mm)",
                    measured_z=mz, expected_z=ez, delta_z=mz - ez,
                )
        else:
            for idx, p_pose in enumerate(press_poses):
                p_above = list(p_pose)
                p_above[2] += 15.0
                res_a = self._exec_move(p_above, vel=60.0, acc=80.0)
                if not res_a.ok:
                    return SkillResult.fail(ABORT, f'verify 칸 #{idx + 1} 접근 실패: {res_a.message}')

                z_err_fail = None
                try:
                    f_res = self._exec_force(True, fz_n=mcfg['force_place_fz_n'])
                    if not f_res.ok:
                        return SkillResult.fail(ABORT, f'verify 칸 #{idx + 1} 힘 제어 실패: {f_res.message}')
                    res_dn = self._exec_move(p_pose, vel=25.0, acc=40.0)
                    if not res_dn.ok:
                        return SkillResult.fail(ABORT, f'verify 칸 #{idx + 1} 하강 실패: {res_dn.message}')
                    self._wait_hold()
                    st = self._state()
                    if (
                        btype != 'slope'
                        and st.get('system') == 'real'
                        and st.get('posx_fresh') is True
                        and isinstance(st.get('posx'), (list, tuple))
                        and len(st['posx']) >= 3
                    ):
                        meas_z = float(st['posx'][2])
                        diff_z = meas_z - float(p_pose[2])
                        if diff_z > TOL_UP_MM or diff_z < -self.verify_z_tol_mm:
                            z_err_fail = (idx + 1, meas_z, float(p_pose[2]), diff_z)
                finally:
                    self._exec_force(False)

                up_res = self._exec_move(p_above, vel=60.0, acc=80.0)
                if not up_res.ok:
                    return SkillResult.fail(ABORT, f'verify 칸 #{idx + 1} 상승 실패: {up_res.message}')

                if z_err_fail is not None:
                    c_idx, mz, ez, dz = z_err_fail
                    return SkillResult.fail(
                        VERIFY_FAIL,
                        f"순서 {task.get('order')} 칸 #{c_idx} 끼움 Z 오차 초과 (실측={mz:.2f}, 기대={ez:.2f}, Δ={dz:+.2f} mm)",
                        measured_z=mz, expected_z=ez, delta_z=dz,
                    )

        final_above = list(press_poses[-1])
        final_above[2] += mcfg['approach_above_mm']
        res_fin = self._exec_move(final_above, vel=60.0, acc=80.0)
        if not res_fin.ok:
            return SkillResult.fail(ABORT, f'verify 최종 상승 실패: {res_fin.message}')

        if self.verify_hook is not None:
            vr = self.verify_hook(task)
            if isinstance(vr, SkillResult):
                return vr
            if vr is False:
                return SkillResult.fail(VERIFY_FAIL, f"순서 {task.get('order')} 끼움 높이 검증 실패")

        return SkillResult.success(
            f"순서 {task.get('order')} 눌러 끼우기·검증 완료 ({len(press_poses)}칸)",
            press_count=len(press_poses),
        )
