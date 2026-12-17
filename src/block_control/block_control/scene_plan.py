"""2.5D 장애물 회피 경로 · RG2 3단 도면 간섭 검사 · 인접 블록 판정기.

`block_world_game/robot/path_plan.py` 및 `build_run.py`의 실기 검증 기하 알고리즘을
`block_control`의 `BoardTransform` / `StationLoader` 규격에 맞춰 순수 Python 모듈로 정식화한다.
"""
from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

# ---- OnRobot RG2 도면 치수 (mm, 닫힌 손가락 끝 기준 위로) ---------------------
HOUSING_U, HOUSING_V = 65.0, 36.0
HOUSING_BOTTOM = 81.0          # 199.0 - 118.0 (손가락 끝 위 81 mm부터 몸통 하우징)
FINGER_T, FINGER_W = 7.0, 20.0
FINGER_LEN = 30.0              # 손가락 끝 패드 길이 (위로는 링크 팔)
LINK_OUT = 19.5                # (149.0 - 110.0) / 2
LINK_V = 20.0
EMPTY_OPEN = 60.0
FINGER_GAP = 0.5
STUD_H = 4.5
SHRINK = 0.5                   # 맞닿는 면은 충돌로 보지 않음

# ---- 이동·우회 기본 상수 (보드 좌표계 mm) ------------------------------------
SAFE_MIN_U = 120.0
CLEAR_MM = 30.0
Z_MAX_U = 300.0
GRID_MM = 15.95
GRID_PAD = 6
STEP_MM = 5.0

# ---- 이웃 블록 회피·밀어넣기 상수 --------------------------------------------
SIDE_SHIFT_MM = 1.5
SLIDE_SHIFT_MM = 6.0
SIDE_WIGGLE_MM = 1.5
NEIGHBOR_AMP = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def gripper_parts(opening: float) -> List[Tuple[str, float, float, float, float, float]]:
    """잡는 축 좌표 (u, v) 기준 그리퍼 3단 부품 상자: (이름, u0, u1, v0, v1, 손가락 끝 위 아래면 높이)."""
    h = float(opening) / 2.0
    parts = [
        ('손가락', s * h, s * (h + FINGER_T), -FINGER_W / 2.0, FINGER_W / 2.0, 0.0)
        for s in (1.0, -1.0)
    ]
    parts.append(('링크 팔', -(h + LINK_OUT), h + LINK_OUT, -LINK_V / 2.0, LINK_V / 2.0, FINGER_LEN))
    parts.append(('몸통', -HOUSING_U / 2.0, HOUSING_U / 2.0, -HOUSING_V / 2.0, HOUSING_V / 2.0, HOUSING_BOTTOM))
    return [(n, min(a, b), max(a, b), c, d, z) for n, a, b, c, d, z in parts]


def block_size_cells(blk: Dict[str, Any], pitch_mm: float = GRID_MM) -> Tuple[float, float]:
    """블록 (w_cells, d_cells) 반환 (assembly_planner 및 build_run 포맷 모두 호환)."""
    if isinstance(blk.get('size_cells'), (list, tuple)) and len(blk['size_cells']) >= 2:
        return float(blk['size_cells'][0]), float(blk['size_cells'][1])
    if 'w_mm' in blk and 'd_mm' in blk:
        return float(blk['w_mm']) / pitch_mm, float(blk['d_mm']) / pitch_mm
    btype = str(blk.get('type', '2x2'))
    default_w = 3.0 if btype == '3x2' else 2.0
    default_d = 2.0
    if 'w' in blk or 'd' in blk:
        return float(blk.get('w', default_w)), float(blk.get('d', default_d))
    rot = int(round(float(blk.get('rotation', 0)))) % 180
    if rot == 90:
        return default_d, default_w
    return default_w, default_d


def block_board_xy(blk: Dict[str, Any], station: Any = None, pitch_mm: float = GRID_MM) -> Tuple[float, float]:
    """블록 중심의 보드 XY(mm) 반환 (보정 전 설계 좌표 우선)."""
    if isinstance(blk.get('place_nom'), (list, tuple)) and len(blk['place_nom']) >= 2:
        return float(blk['place_nom'][0]), float(blk['place_nom'][1])
    if 'bx_mm' in blk and 'by_mm' in blk:
        return float(blk['bx_mm']), float(blk['by_mm'])
    if isinstance(blk.get('place'), (list, tuple)) and len(blk['place']) >= 2:
        return float(blk['place'][0]), float(blk['place'][1])
    w_c, d_c = block_size_cells(blk, pitch_mm=pitch_mm)
    if station is not None and hasattr(station, 'cell_to_board_mm'):
        return station.cell_to_board_mm(float(blk.get('x', 0.0)), float(blk.get('y', 0.0)), w_c, d_c)
    cx = (float(blk.get('x', 0.0)) + w_c / 2.0 - 1.0) * pitch_mm
    cy = (23.0 - (float(blk.get('y', 0.0)) + d_c / 2.0)) * pitch_mm
    return cx, cy


def block_heights(blk: Dict[str, Any], plate_top_z: float = -4.33, layer_mm: float = 19.0) -> Tuple[float, float, float]:
    """(base_mm, body_height_mm, top_with_stud_board_z) 반환."""
    btype = str(blk.get('type', '2x2'))
    default_body = 28.5 if btype == 'slope' else 19.0
    base_mm = float(blk.get('base_mm', float(blk.get('layer', 0)) * layer_mm))
    body_mm = float(blk.get('height_mm', blk.get('body_height_mm', default_body)))
    if 'block_top_z' in blk:
        top_z = float(blk['block_top_z'])
    else:
        top_z = float(plate_top_z) + base_mm + body_mm
    top_stud = top_z + (0.0 if btype == 'slope' else STUD_H)
    return base_mm, body_mm, top_stud


def opening_for(blk: Optional[Dict[str, Any]], pitch_mm: float = GRID_MM, grip_axis: str = 'y') -> float:
    """잡은 블록을 감싼 손가락 안쪽 너비 (mm)."""
    if blk is None:
        return EMPTY_OPEN
    w_c, d_c = block_size_cells(blk, pitch_mm=pitch_mm)
    axis = str(grip_axis or blk.get('grasp_axis') or blk.get('grip') or 'y').lower()
    return (d_c if axis == 'y' else w_c) * pitch_mm + 2.0 * FINGER_GAP


def held_below_tcp(
    blk: Optional[Dict[str, Any]],
    grasp_from_top_mm: float = 13.5,
    finger_tip_below_tcp_mm: float = 3.0,
) -> float:
    """TCP 아래로 가장 낮은 점까지의 거리 (잡은 블록 바닥 또는 손가락 끝)."""
    if blk is None:
        return float(finger_tip_below_tcp_mm)
    btype = str(blk.get('type', '2x2'))
    body_mm = float(blk.get('height_mm', blk.get('body_height_mm', 28.5 if btype == 'slope' else 19.0)))
    g = float(blk.get('grasp_from_top_mm', 23.0 if btype == 'slope' else grasp_from_top_mm))
    return max(body_mm - g, float(finger_tip_below_tcp_mm))


def held_half_radius(blk: Optional[Dict[str, Any]], pitch_mm: float = GRID_MM) -> float:
    """잡은 블록 + 손가락 XY 포락 반경 (대각선 반)."""
    if blk is None:
        return FINGER_W
    w_c, d_c = block_size_cells(blk, pitch_mm=pitch_mm)
    return math.hypot(w_c * pitch_mm / 2.0 + FINGER_T + FINGER_GAP, d_c * pitch_mm / 2.0 + FINGER_T + FINGER_GAP)


class Box:
    __slots__ = ('x0', 'x1', 'y0', 'y1', 'top', 'name', 'block_id')

    def __init__(self, x0: float, x1: float, y0: float, y1: float, top: float, name: str = '', block_id: Any = None):
        self.x0 = float(x0)
        self.x1 = float(x1)
        self.y0 = float(y0)
        self.y1 = float(y1)
        self.top = float(top)
        self.name = str(name)
        self.block_id = block_id

    def hit_rect(self, x0: float, x1: float, y0: float, y1: float) -> bool:
        return min(self.x1, x1) - max(self.x0, x0) > 0.0 and min(self.y1, y1) - max(self.y0, y0) > 0.0


class ScenePlanner:
    """놓인 블록 씬 기반 2.5D 동적 높이 · 격자 A* 우회 · 3단 그리퍼 하강 간섭 검사기."""

    def __init__(
        self,
        *,
        pitch_mm: float = GRID_MM,
        plate_top_z: float = -4.33,
        grasp_from_top_mm: float = 13.5,
        finger_tip_below_tcp_mm: float = 3.0,
        safe_min_u: float = SAFE_MIN_U,
        clear_mm: float = CLEAR_MM,
        z_max_u: float = Z_MAX_U,
        board_cells: int = 24,
        station: Any = None,
    ):
        self.pitch_mm = float(pitch_mm)
        self.plate_top_z = float(plate_top_z)
        self.grasp_from_top_mm = float(grasp_from_top_mm)
        self.finger_tip_below_tcp_mm = float(finger_tip_below_tcp_mm)
        self.safe_min_u = float(safe_min_u)
        self.clear_mm = float(clear_mm)
        self.z_max_u = float(z_max_u)
        self.board_cells = int(board_cells)
        self.station = station
        self.boxes: List[Box] = []

    def add_block(self, blk: Dict[str, Any]) -> Box:
        w_c, d_c = block_size_cells(blk, pitch_mm=self.pitch_mm)
        cx, cy = block_board_xy(blk, station=self.station, pitch_mm=self.pitch_mm)
        _, _, top_stud = block_heights(blk, plate_top_z=self.plate_top_z)
        bx = Box(
            cx - w_c * self.pitch_mm / 2.0 + SHRINK,
            cx + w_c * self.pitch_mm / 2.0 - SHRINK,
            cy - d_c * self.pitch_mm / 2.0 + SHRINK,
            cy + d_c * self.pitch_mm / 2.0 - SHRINK,
            top_stud,
            name=f"{blk.get('order', blk.get('id', '?'))} {blk.get('type', '2x2')}",
            block_id=blk.get('id'),
        )
        self.boxes.append(bx)
        return bx

    def load_placed(self, placed_blocks: Sequence[Dict[str, Any]], exclude_id: Any = None) -> None:
        self.boxes.clear()
        for blk in placed_blocks:
            if exclude_id is not None and blk.get('id') == exclude_id:
                continue
            self.add_block(blk)

    def need_z_at(
        self,
        x: float,
        y: float,
        held: Optional[Dict[str, Any]] = None,
        g: Optional[float] = None,
    ) -> float:
        grasp_d = self.grasp_from_top_mm if g is None else float(g)
        lo = held_below_tcp(held, grasp_from_top_mm=grasp_d, finger_tip_below_tcp_mm=self.finger_tip_below_tcp_mm)
        r = held_half_radius(held, pitch_mm=self.pitch_mm)
        tip = self.finger_tip_below_tcp_mm
        z = self.plate_top_z + STUD_H + self.clear_mm + lo
        op = max(
            opening_for(held, pitch_mm=self.pitch_mm, grip_axis='y'),
            opening_for(held, pitch_mm=self.pitch_mm, grip_axis='x'),
        )
        rings = [
            (math.hypot(u, v), zb)
            for _, u0, u1, v0, v1, zb in gripper_parts(op)
            if zb > 0.0
            for u, v in [(max(abs(u0), abs(u1)), max(abs(v0), abs(v1)))]
        ]
        for b in self.boxes:
            if b.hit_rect(x - r, x + r, y - r, y + r):
                z = max(z, b.top + self.clear_mm + lo)
            for rr, zb in rings:
                if b.hit_rect(x - rr, x + rr, y - rr, y + rr):
                    z = max(z, b.top + self.clear_mm + tip - zb)
        return z

    def need_z_line(
        self,
        a: Tuple[float, float],
        b: Tuple[float, float],
        held: Optional[Dict[str, Any]] = None,
        g: Optional[float] = None,
    ) -> float:
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / STEP_MM))
        return max(
            self.need_z_at(
                a[0] + (b[0] - a[0]) * i / n,
                a[1] + (b[1] - a[1]) * i / n,
                held=held,
                g=g,
            )
            for i in range(n + 1)
        )

    def route(
        self,
        a: Tuple[float, float],
        b: Tuple[float, float],
        held: Optional[Dict[str, Any]] = None,
        g: Optional[float] = None,
        floor: Optional[float] = None,
    ) -> Tuple[Optional[float], List[Tuple[float, float]], str]:
        fl = self.safe_min_u if floor is None else float(floor)
        z = max(fl, self.need_z_line(a, b, held=held, g=g))
        if z <= self.z_max_u:
            desc = (
                f'직선, 높이 {z:.0f} mm (최저 이동 높이)'
                if z <= fl
                else f'직선, 높이 {z:.0f} mm (구간 최고 블록 + {self.clear_mm:g} + 잡은 블록)'
            )
            return z, [b], desc
        path = self.astar(a, b, held=held, g=g)
        if path is None:
            return None, [], f'직선 {z:.0f} mm > 한계 {self.z_max_u:g} mm, 우회 경로 없음'
        zz = max(fl, max(self.need_z_line(p, q, held=held, g=g) for p, q in zip([a] + path[:-1], path)))
        if zz > self.z_max_u:
            return None, [], f'직선 {z:.0f} mm > 한계 {self.z_max_u:g} mm, 우회해도 {zz:.0f} mm'
        return zz, path, f'우회 {len(path) - 1}점, 높이 {zz:.0f} mm (직선 {z:.0f} mm > 한계 {self.z_max_u:g} mm)'

    def astar(
        self,
        a: Tuple[float, float],
        b: Tuple[float, float],
        held: Optional[Dict[str, Any]] = None,
        g: Optional[float] = None,
    ) -> Optional[List[Tuple[float, float]]]:
        P = self.pitch_mm
        lo, hi = -GRID_PAD, self.board_cells + GRID_PAD

        def cell(p: Tuple[float, float]) -> Tuple[int, int]:
            return (min(hi, max(lo, round(p[0] / P))), min(hi, max(lo, round(p[1] / P))))

        def xy(c: Tuple[int, int]) -> Tuple[float, float]:
            return (c[0] * P, c[1] * P)

        edge: Dict[Tuple[Tuple[int, int], Tuple[int, int]], bool] = {}

        def ok(c: Tuple[int, int], n: Tuple[int, int]) -> bool:
            k = (c, n) if c <= n else (n, c)
            if k not in edge:
                edge[k] = self.need_z_line(xy(c), xy(n), held=held, g=g) <= self.z_max_u
            return edge[k]

        s, e = cell(a), cell(b)
        if self.need_z_line(xy(e), b, held=held, g=g) > self.z_max_u:
            return None
        openq: List[Tuple[float, Tuple[int, int]]] = [(0.0, s)]
        came: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {s: None}
        cost: Dict[Tuple[int, int], float] = {s: 0.0}
        while openq:
            _, c = heapq.heappop(openq)
            if c == e:
                break
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if (dx or dy) and lo <= n[0] <= hi and lo <= n[1] <= hi and ok(c, n):
                        nc = cost[c] + math.hypot(dx, dy)
                        if nc < cost.get(n, 1e18):
                            cost[n] = nc
                            came[n] = c
                            heapq.heappush(openq, (nc + math.hypot(e[0] - n[0], e[1] - n[1]), n))
        if e not in came:
            return None
        cells: List[Tuple[int, int]] = []
        cur: Optional[Tuple[int, int]] = e
        while cur is not None:
            cells.append(cur)
            cur = came[cur]
        pts = [tuple(a)] + [xy(c) for c in reversed(cells)] + [tuple(b)]
        out: List[Tuple[float, float]] = []
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and self.need_z_line(pts[i], pts[j], held=held, g=g) > self.z_max_u:
                j -= 1
            out.append((float(pts[j][0]), float(pts[j][1])))
            i = j
        return out

    def descent_hits(
        self,
        blk: Dict[str, Any],
        x: float,
        y: float,
        z_tcp_board: float,
        grip_axis: str = 'y',
    ) -> List[str]:
        """TCP를 보드 좌표 (x, y, z_tcp_board)까지 내릴 때 손가락·링크 팔·몸통과 닿는 기배치 블록 목록."""
        axis = str(grip_axis or blk.get('grasp_axis') or blk.get('grip') or 'y').lower()
        tip_z = float(z_tcp_board) - self.finger_tip_below_tcp_mm
        rects: List[Tuple[str, float, float, float, float, float]] = []
        for name, u0, u1, v0, v1, zb in gripper_parts(opening_for(blk, pitch_mm=self.pitch_mm, grip_axis=axis)):
            if axis == 'y':
                rects.append((name, x + v0, x + v1, y + u0, y + u1, tip_z + zb))
            else:
                rects.append((name, x + u0, x + u1, y + v0, y + v1, tip_z + zb))
        hits: List[str] = []
        for bx in self.boxes:
            for name, a, b, c, d, bottom in rects:
                if bx.top > bottom and bx.hit_rect(a, b, c, d):
                    hits.append(f'{name} ↔ {bx.name} (윗면 {bx.top:.1f} > {name} 아래 {bottom:.1f})')
                    break
        return hits


def same_layer_neighbours(
    target_blk: Dict[str, Any],
    placed_blocks: Sequence[Dict[str, Any]],
    *,
    station: Any = None,
    pitch_mm: float = GRID_MM,
) -> Set[str]:
    """같은 층에서 target_blk 바로 옆에 붙어 있는 기배치 블록 방향 집합 {'+X','-X','+Y','-Y'} (보드 좌표)."""
    def _box(u: Dict[str, Any]) -> Tuple[float, float, float, float]:
        w_c, d_c = block_size_cells(u, pitch_mm=pitch_mm)
        cx, cy = block_board_xy(u, station=station, pitch_mm=pitch_mm)
        return (cx - w_c * pitch_mm / 2.0, cx + w_c * pitch_mm / 2.0,
                cy - d_c * pitch_mm / 2.0, cy + d_c * pitch_mm / 2.0)

    t_base, _, _ = block_heights(target_blk)
    x0, x1, y0, y1 = _box(target_blk)
    tid = target_blk.get('id')
    sides: Set[str] = set()
    for o in placed_blocks:
        if tid is not None and o.get('id') == tid:
            continue
        o_base, _, _ = block_heights(o)
        if abs(o_base - t_base) > 1.0:
            continue
        a0, a1, b0, b1 = _box(o)
        ov_y = min(y1, b1) - max(y0, b0) > 0.3 * pitch_mm
        ov_x = min(x1, a1) - max(x0, a0) > 0.3 * pitch_mm
        if ov_y and abs(a0 - x1) < 0.3 * pitch_mm:
            sides.add('+X')
        if ov_y and abs(a1 - x0) < 0.3 * pitch_mm:
            sides.add('-X')
        if ov_x and abs(b0 - y1) < 0.3 * pitch_mm:
            sides.add('+Y')
        if ov_x and abs(b1 - y0) < 0.3 * pitch_mm:
            sides.add('-Y')
    return sides


def side_shift_plan(
    target_blk: Dict[str, Any],
    placed_blocks: Sequence[Dict[str, Any]],
    *,
    shift_mm: float = SLIDE_SHIFT_MM,
    station: Any = None,
    pitch_mm: float = GRID_MM,
) -> Tuple[float, float, Optional[List[float]], str]:
    """이웃 블록 반대쪽 비킴 오프셋 (sx, sy), 보드 기준 자유축 진폭, 설명 반환."""
    nb = same_layer_neighbours(target_blk, placed_blocks, station=station, pitch_mm=pitch_mm)
    if not nb:
        return 0.0, 0.0, None, ''
    d = float(shift_mm)
    sx = (-d if '+X' in nb else d if '-X' in nb else 0.0) if not {'+X', '-X'} <= nb else 0.0
    sy = (-d if '+Y' in nb else d if '-Y' in nb else 0.0) if not {'+Y', '-Y'} <= nb else 0.0
    amp = list(NEIGHBOR_AMP)
    if not (nb & {'+X', '-X'}):
        amp[0] = SIDE_WIGGLE_MM
    if not (nb & {'+Y', '-Y'}):
        amp[1] = SIDE_WIGGLE_MM
    desc = f"이웃 {','.join(sorted(nb))} → 반대로 ({sx:+.1f}, {sy:+.1f}) mm 비켜 내려가 밀어 넣기"
    return sx, sy, amp, desc
