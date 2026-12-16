"""2.5D 직교 안전 높이 운반 계획기 (SafeZTransport).

핵심 불변식:
  1) 공급 레인 높이 역전 방지:
     safe_z_base = max(cur_pose_base[2] + margin, dst_pose_base[2] + margin, board_safe_z_base)
  2) 천장 한계(max_safe_z_base_mm=420.0) 검증
  3) 2계층 RG2 그리퍼 2.5D AABB 충돌 검사:
     - Tier 1 (손가락 11.5 x 22 mm + 블록 몸체): 기배치 블록과 간섭 검사
     - Tier 2 (160 mm RG2 하우징, housing_bottom_z = tcp_board_z + 25.0):
       base_mm + stud_total_mm > housing_bottom_z 인 기배치 블록이 목표 TCP XY ±80 mm와 교차 시 차단
  4) ZYZ 정규화된 3점 직교 경로 [lift_pose, transit_pose, approach_pose] 출력
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from robot_gateway.board_transform import BoardTransform
from .station_loader import StationLoader, normalize_zyz_pose


@dataclass
class TransportPlan:
    ok: bool
    waypoints_base: List[List[float]] = field(default_factory=list)
    safe_z_base_mm: float = 0.0
    reason: str = 'OK'
    collision_id: Optional[str] = None


class TransportPlanner(ABC):
    """운반 경로 계획기 인터페이스 (향후 MoveIt 플러그인 교체 가능)."""

    @abstractmethod
    def plan(
        self,
        cur_pose_base: Sequence[float],
        dst_pose_base: Sequence[float],
        dst_block: Dict[str, Any],
        placed_blocks: Sequence[Dict[str, Any]],
        *,
        board_transform: Optional[BoardTransform] = None,
        station: Optional[StationLoader] = None,
    ) -> TransportPlan:
        """현재 Base 자세에서 목표 Base 자세 위 접근점까지의 안전한 경유점을 계산한다."""


def _aabb_overlap(
    ax0: float, ay0: float, ax1: float, ay1: float,
    bx0: float, by0: float, bx1: float, by1: float,
    eps: float = 1e-6,
) -> bool:
    return (ax0 + eps < bx1) and (ax1 - eps > bx0) and (ay0 + eps < by1) and (ay1 - eps > by0)


class SafeZTransport(TransportPlanner):
    """2.5D 안전 높이 직교 운반 + 2계층 RG2 AABB 충돌 검사기."""

    def __init__(
        self,
        *,
        safe_z_margin_mm: float = 40.0,
        approach_above_mm: float = 30.0,
        max_safe_z_base_mm: float = 420.0,
        finger_thickness_mm: float = 11.5,
        finger_width_mm: float = 22.0,
        finger_length_mm: float = 25.0,
        housing_width_mm: float = 160.0,
        pitch_mm: float = 15.95,
        layer_mm: float = 19.0,
        origin_cell: Tuple[float, float] = (0.0, 22.0),
        flip_y: bool = True,
    ):
        self.safe_z_margin_mm = float(safe_z_margin_mm)
        self.approach_above_mm = float(approach_above_mm)
        self.max_safe_z_base_mm = float(max_safe_z_base_mm)
        self.finger_thickness_mm = float(finger_thickness_mm)
        self.finger_width_mm = float(finger_width_mm)
        self.finger_length_mm = float(finger_length_mm)
        self.housing_width_mm = float(housing_width_mm)
        self.pitch_mm = float(pitch_mm)
        self.layer_mm = float(layer_mm)
        self.origin_cell = (float(origin_cell[0]), float(origin_cell[1]))
        self.flip_y = bool(flip_y)

    def _block_geom_mm(
        self,
        blk: Dict[str, Any],
        station: Optional[StationLoader] = None,
    ) -> Dict[str, float]:
        pitch = station.pitch_mm if station is not None else self.pitch_mm
        btype = str(blk.get('type', '2x2'))
        default_body = 28.5 if btype == 'slope' else 19.1
        default_stud = 32.8 if btype == 'slope' else 23.7
        default_grasp = 23.0 if btype == 'slope' else 13.5

        if 'w_mm' in blk and 'd_mm' in blk:
            w_mm = float(blk['w_mm'])
            d_mm = float(blk['d_mm'])
            w_cells = w_mm / pitch
            d_cells = d_mm / pitch
        else:
            default_w = 3.0 if btype == '3x2' else 2.0
            default_d = 2.0
            if 'w' in blk or 'd' in blk:
                w_cells = float(blk.get('w', default_w))
                d_cells = float(blk.get('d', default_d))
            else:
                w_cells, d_cells = default_w, default_d
                rot = int(round(float(blk.get('rotation', 0)))) % 180
                if rot == 90:
                    w_cells, d_cells = d_cells, w_cells
            w_mm = w_cells * pitch
            d_mm = d_cells * pitch

        if 'bx_mm' in blk and 'by_mm' in blk:
            cx = float(blk['bx_mm'])
            cy = float(blk['by_mm'])
        elif station is not None:
            cx, cy = station.cell_to_board_mm(float(blk.get('x', 0.0)), float(blk.get('y', 0.0)), w_cells, d_cells)
        else:
            ocx, ocy = self.origin_cell
            cx = (float(blk.get('x', 0.0)) + w_cells / 2.0 - (ocx + 1.0)) * pitch
            cy_cell = float(blk.get('y', 0.0)) + d_cells / 2.0
            cy = ((ocy + 1.0) - cy_cell) * pitch if self.flip_y else (cy_cell - (ocy + 1.0)) * pitch

        base_mm = float(blk.get('base_mm', float(blk.get('layer', 0)) * self.layer_mm))
        body_mm = float(blk.get('body_height_mm', default_body))
        stud_total_mm = float(blk.get('stud_total_mm', default_stud))
        grasp_from_top_mm = float(blk.get('grasp_from_top_mm', default_grasp))
        tcp_board_z = float(blk.get('tcp_board_z_mm', base_mm + body_mm - grasp_from_top_mm))

        return {
            'cx': cx,
            'cy': cy,
            'x0': cx - w_mm / 2.0,
            'x1': cx + w_mm / 2.0,
            'y0': cy - d_mm / 2.0,
            'y1': cy + d_mm / 2.0,
            'w_mm': w_mm,
            'd_mm': d_mm,
            'base_mm': base_mm,
            'body_mm': body_mm,
            'stud_total_mm': stud_total_mm,
            'top_stud_mm': base_mm + stud_total_mm,
            'tcp_board_z': tcp_board_z,
        }

    def _check_2tier_collision(
        self,
        dst_block: Dict[str, Any],
        placed_blocks: Sequence[Dict[str, Any]],
        station: Optional[StationLoader] = None,
    ) -> Tuple[bool, str, Optional[str]]:
        dg = self._block_geom_mm(dst_block, station=station)
        dst_id = dst_block.get('id')
        tx, ty = dg['cx'], dg['cy']
        axis = str(dst_block.get('grasp_axis') or dst_block.get('grip') or 'x').lower()

        # Tier 1: 손가락 스트립 2개 AABB (11.5 x 22 mm)
        ft = self.finger_thickness_mm
        fw = self.finger_width_mm
        if axis == 'y':
            fingers = [
                (tx - fw / 2.0, dg['y0'] - ft, tx + fw / 2.0, dg['y0']),
                (tx - fw / 2.0, dg['y1'], tx + fw / 2.0, dg['y1'] + ft),
            ]
        else:
            fingers = [
                (dg['x0'] - ft, ty - fw / 2.0, dg['x0'], ty + fw / 2.0),
                (dg['x1'], ty - fw / 2.0, dg['x1'] + ft, ty + fw / 2.0),
            ]

        # Tier 2: 160 mm RG2 하우징 AABB (±80 mm), 하단 Z = tcp_board_z + 25.0 mm
        half_h = self.housing_width_mm / 2.0
        housing_box = (tx - half_h, ty - half_h, tx + half_h, ty + half_h)
        housing_bottom_z = dg['tcp_board_z'] + self.finger_length_mm

        for blk in placed_blocks:
            bid = blk.get('id')
            if dst_id is not None and bid == dst_id:
                continue
            bg = self._block_geom_mm(blk, station=station)

            # Tier 1a: 블록 몸체 3D 겹침
            if (
                _aabb_overlap(dg['x0'], dg['y0'], dg['x1'], dg['y1'], bg['x0'], bg['y0'], bg['x1'], bg['y1'], eps=0.1)
                and bg['top_stud_mm'] > dg['base_mm'] + 0.5
                and bg['base_mm'] < dg['base_mm'] + dg['body_mm'] - 0.5
            ):
                return False, f'Tier-1 블록 몸체 충돌 ({bid})', bid

            # Tier 1b: 손가락 스트립 충돌 (손가락 Z 하단 = tcp_board_z)
            if bg['top_stud_mm'] > dg['tcp_board_z'] + 0.5:
                for fx0, fy0, fx1, fy1 in fingers:
                    if _aabb_overlap(fx0, fy0, fx1, fy1, bg['x0'], bg['y0'], bg['x1'], bg['y1'], eps=0.1):
                        return False, f'Tier-1 그리퍼 손가락 충돌 ({bid})', bid

            # Tier 2: 160 mm RG2 하우징 충돌 (housing_bottom_z 초과 기배치 블록)
            if bg['top_stud_mm'] > housing_bottom_z:
                if _aabb_overlap(*housing_box, bg['x0'], bg['y0'], bg['x1'], bg['y1'], eps=0.1):
                    return (
                        False,
                        f'Tier-2 RG2 하우징(160mm) 충돌 ({bid}: top={bg["top_stud_mm"]:.1f} > housing_z={housing_bottom_z:.1f})',
                        bid,
                    )

        return True, 'OK', None

    def plan(
        self,
        cur_pose_base: Sequence[float],
        dst_pose_base: Sequence[float],
        dst_block: Dict[str, Any],
        placed_blocks: Sequence[Dict[str, Any]],
        *,
        board_transform: Optional[BoardTransform] = None,
        station: Optional[StationLoader] = None,
    ) -> TransportPlan:
        bt = board_transform or (station.board_transform if station is not None else None)

        dg = self._block_geom_mm(dst_block, station=station)
        max_board_top_mm = dg['top_stud_mm']
        for blk in placed_blocks:
            bg = self._block_geom_mm(blk, station=station)
            if bg['top_stud_mm'] > max_board_top_mm:
                max_board_top_mm = bg['top_stud_mm']

        if bt is not None:
            board_safe_z_base = bt.board_to_base_mm(dg['cx'], dg['cy'], max_board_top_mm + self.safe_z_margin_mm)[2]
        else:
            board_safe_z_base = float(dst_pose_base[2]) + self.safe_z_margin_mm

        # 공급 레인 높이 역전 방지: 현재 Z, 목표 Z, 보드 최고점 Z 중 최댓값 채택
        safe_z_base = max(
            float(cur_pose_base[2]) + self.safe_z_margin_mm,
            float(dst_pose_base[2]) + self.safe_z_margin_mm,
            float(board_safe_z_base),
        )

        if safe_z_base > self.max_safe_z_base_mm:
            return TransportPlan(
                ok=False,
                waypoints_base=[],
                safe_z_base_mm=safe_z_base,
                reason=f'안전 높이({safe_z_base:.1f} mm)가 천장 한계({self.max_safe_z_base_mm:.1f} mm)를 초과합니다',
                collision_id=None,
            )

        ok_col, reason_col, col_id = self._check_2tier_collision(dst_block, placed_blocks, station=station)
        if not ok_col:
            return TransportPlan(
                ok=False,
                waypoints_base=[],
                safe_z_base_mm=safe_z_base,
                reason=reason_col,
                collision_id=col_id,
            )

        cur_norm = normalize_zyz_pose(cur_pose_base)
        dst_norm = normalize_zyz_pose(dst_pose_base, ref_pose=cur_norm)

        lift_pose = [cur_norm[0], cur_norm[1], safe_z_base, cur_norm[3], cur_norm[4], cur_norm[5]]
        transit_pose = [dst_norm[0], dst_norm[1], safe_z_base, dst_norm[3], dst_norm[4], dst_norm[5]]
        approach_z = min(safe_z_base, dst_norm[2] + self.approach_above_mm)
        approach_pose = [dst_norm[0], dst_norm[1], approach_z, dst_norm[3], dst_norm[4], dst_norm[5]]

        return TransportPlan(
            ok=True,
            waypoints_base=[lift_pose, transit_pose, approach_pose],
            safe_z_base_mm=safe_z_base,
            reason='OK',
            collision_id=None,
        )


class AStarSceneTransport(TransportPlanner):
    """RG2 3단 도면 치수 · 구간 동적 안전 높이 · 격자 A* 우회 기반 운반 계획기 (`scene_plan.py`)."""

    def __init__(
        self,
        *,
        safe_min_u: float = 120.0,
        clear_mm: float = 30.0,
        z_max_u: float = 300.0,
        approach_above_mm: float = 30.0,
        max_safe_z_base_mm: float = 420.0,
        finger_tip_below_tcp_mm: float = 3.0,
    ):
        self.safe_min_u = float(safe_min_u)
        self.clear_mm = float(clear_mm)
        self.z_max_u = float(z_max_u)
        self.approach_above_mm = float(approach_above_mm)
        self.max_safe_z_base_mm = float(max_safe_z_base_mm)
        self.finger_tip_below_tcp_mm = float(finger_tip_below_tcp_mm)
        self._fallback = SafeZTransport(
            approach_above_mm=approach_above_mm,
            max_safe_z_base_mm=max_safe_z_base_mm,
        )

    def _build_scene(
        self,
        placed_blocks: Sequence[Dict[str, Any]],
        *,
        station: Optional[StationLoader] = None,
        exclude_id: Any = None,
    ):
        from .scene_plan import ScenePlanner

        pitch = station.pitch_mm if station is not None else 15.95
        plate_z = (
            float(station.board_transform.plate_top_z_mm)
            if (station is not None and getattr(station, 'board_transform', None) is not None)
            else -4.33
        )
        sc = ScenePlanner(
            pitch_mm=pitch,
            plate_top_z=plate_z,
            finger_tip_below_tcp_mm=self.finger_tip_below_tcp_mm,
            safe_min_u=self.safe_min_u,
            clear_mm=self.clear_mm,
            z_max_u=self.z_max_u,
            station=station,
        )
        sc.load_placed(placed_blocks, exclude_id=exclude_id)
        return sc

    def check_descent(
        self,
        dst_block: Dict[str, Any],
        board_x: float,
        board_y: float,
        tcp_board_z: float,
        placed_blocks: Sequence[Dict[str, Any]],
        *,
        station: Optional[StationLoader] = None,
    ) -> List[str]:
        sc = self._build_scene(placed_blocks, station=station, exclude_id=dst_block.get('id'))
        axis = str(dst_block.get('grasp_axis') or dst_block.get('grip') or 'y').lower()
        return sc.descent_hits(dst_block, board_x, board_y, tcp_board_z, grip_axis=axis)

    def plan(
        self,
        cur_pose_base: Sequence[float],
        dst_pose_base: Sequence[float],
        dst_block: Dict[str, Any],
        placed_blocks: Sequence[Dict[str, Any]],
        *,
        board_transform: Optional[BoardTransform] = None,
        station: Optional[StationLoader] = None,
    ) -> TransportPlan:
        bt = board_transform or (station.board_transform if station is not None else None)
        if bt is None:
            return self._fallback.plan(
                cur_pose_base, dst_pose_base, dst_block, placed_blocks,
                board_transform=None, station=station,
            )

        sc = self._build_scene(placed_blocks, station=station, exclude_id=dst_block.get('id'))
        cur_u = bt.base_to_user_mm(float(cur_pose_base[0]), float(cur_pose_base[1]), float(cur_pose_base[2]))
        dst_u = bt.base_to_user_mm(float(dst_pose_base[0]), float(dst_pose_base[1]), float(dst_pose_base[2]))

        z_u, xy_path, how = sc.route((cur_u[0], cur_u[1]), (dst_u[0], dst_u[1]), held=dst_block)
        if z_u is None:
            return TransportPlan(ok=False, waypoints_base=[], safe_z_base_mm=0.0, reason=f'경로 계획 실패: {how}')

        # 하강 간섭 사전 검사 (RG2 3단 도면 치수 — sc.boxes와 동일한 설계 격자 XY 기준)
        from .scene_plan import block_board_xy

        axis = str(dst_block.get('grasp_axis') or dst_block.get('grip') or 'y').lower()
        nom_x, nom_y = block_board_xy(dst_block, station=station, pitch_mm=sc.pitch_mm)
        hits = sc.descent_hits(dst_block, nom_x, nom_y, dst_u[2], grip_axis=axis)
        if hits:
            return TransportPlan(
                ok=False,
                waypoints_base=[],
                safe_z_base_mm=0.0,
                reason=f'하강 그리퍼 간섭: {"; ".join(hits)}',
                collision_id=str(hits[0]),
            )

        z_base_from_u = float(bt.user_to_base_mm(dst_u[0], dst_u[1], z_u)[2])
        safe_z_base = max(
            float(cur_pose_base[2]) + 30.0,
            float(dst_pose_base[2]) + self.approach_above_mm,
            z_base_from_u,
        )
        if safe_z_base > self.max_safe_z_base_mm:
            return TransportPlan(
                ok=False,
                waypoints_base=[],
                safe_z_base_mm=safe_z_base,
                reason=f'안전 높이({safe_z_base:.1f} mm)가 천장 한계({self.max_safe_z_base_mm:.1f} mm)를 초과합니다',
            )

        cur_norm = normalize_zyz_pose(cur_pose_base)
        dst_norm = normalize_zyz_pose(dst_pose_base, ref_pose=cur_norm)
        waypoints: List[List[float]] = [
            [cur_norm[0], cur_norm[1], safe_z_base, cur_norm[3], cur_norm[4], cur_norm[5]]
        ]
        prev_pose = waypoints[0]
        for bx, by in xy_path[:-1]:
            wx, wy, _ = bt.user_to_base_mm(bx, by, z_u)
            wp = normalize_zyz_pose([wx, wy, safe_z_base, dst_norm[3], dst_norm[4], dst_norm[5]], ref_pose=prev_pose)
            waypoints.append(wp)
            prev_pose = wp

        transit_pose = normalize_zyz_pose(
            [dst_norm[0], dst_norm[1], safe_z_base, dst_norm[3], dst_norm[4], dst_norm[5]],
            ref_pose=prev_pose,
        )
        waypoints.append(transit_pose)
        approach_z = min(safe_z_base, dst_norm[2] + self.approach_above_mm)
        approach_pose = [dst_norm[0], dst_norm[1], approach_z, dst_norm[3], dst_norm[4], dst_norm[5]]
        waypoints.append(approach_pose)

        return TransportPlan(
            ok=True,
            waypoints_base=waypoints,
            safe_z_base_mm=safe_z_base,
            reason=how,
            collision_id=None,
        )
