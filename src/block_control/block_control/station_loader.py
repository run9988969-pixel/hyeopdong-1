"""스테이션 설정 로더 · 게임 셀→보드 mm 변환 · ZYZ 오일러 정규화.

- config/station.yaml (v2 포인트 포맷)을 우선 로드하고, 없는 항목은
  block_world_game/tools/robot_config.json 및 config/assembly_rules.json에서 폴백·병합한다.
- 파일 mtime 변경 감지 시 자동 리로드한다.
- robot_gateway.board_transform.compute_board_transform으로 4x4 BoardTransform을 생성한다.
- normalize_zyz_pose()로 B ∈ [0, 180] 정규화 및 ref_pose 대비 최단 각도 래핑으로 180° 손목 뒤집힘을 방지한다.
"""
import copy
import json
import math
from pathlib import Path
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

from robot_gateway.board_transform import BoardTransform, compute_board_transform

def _find_repo_root() -> Path:
    """설치(install/) 환경과 소스(src/) 환경 모두에서 저장소 루트를 탐색한다."""
    seen = set()
    for start in (Path.cwd().resolve(), Path(__file__).resolve().parent):
        for parent in (start, *start.parents):
            if parent in seen:
                continue
            seen.add(parent)
            if (parent / 'config' / 'assembly_rules.json').is_file() or (
                parent / 'block_world_game' / 'tools' / 'robot_config.json'
            ).is_file():
                return parent
    return Path(__file__).resolve().parents[3]


REPO_ROOT = _find_repo_root()
DEFAULT_STATION_YAML = REPO_ROOT / 'config' / 'station.yaml'
DEFAULT_RULES_JSON = REPO_ROOT / 'config' / 'assembly_rules.json'
DEFAULT_ROBOT_CONFIG_JSON = REPO_ROOT / 'block_world_game' / 'tools' / 'robot_config.json'

# 임시 버리는 자리 (판 좌표 mm, 원점 = ③ 교시점 = 게임 칸 (0,22) 2×2 중심, +Y = ④ 쪽).
# 12/16 재파지 자리 왼쪽: 베이스 약 (360, 240), 로봇에서 433 mm, 재파지 자리와 약 100 mm.
# 판 +Y 끝 바깥 약 50 mm. 레인 1~6 예비 슬라이드(−Y 로 뻗음)·레인 7~9 슬라이드(+X 로 뻗음)와 겹치지 않음.
# 판 윗면 위 40 mm에서 그리퍼를 열어 떨어뜨림.
# (뺀 후보: 판 +Y 끝 오른쪽 (619, 239) 로봇에서 멂 / 레인 3 아래 (235, −340) 예비 블록 슬라이드 자리)
DISCARD_TEMP_BOARD_MM = (60.8, 419.1, 40.0)


def _wrap_deg(angle: float) -> float:
    """각도를 (-180, 180] 범위로 정규화한다."""
    w = ((float(angle) + 180.0) % 360.0) - 180.0
    if w <= -180.0:
        w = 180.0
    return w


def _shortest_near(angle: float, ref: float) -> float:
    """ref 기준으로 최단 각도 차이(|delta| <= 180°)가 되도록 angle을 조정한다."""
    return float(ref) + _wrap_deg(float(angle) - float(ref))


def normalize_zyz_pose(
    pose: Sequence[float],
    ref_pose: Optional[Sequence[float]] = None,
) -> List[float]:
    """두산 ZYZ [X, Y, Z, A, B, C] 자세를 등가 정규화한다.

    규칙:
      1) B ∈ [0, 180]으로 통일: B < 0 이면 (A+180, -B, C+180)을 (-180, 180]으로 래핑.
      2) ref_pose가 주어지면 ref_pose를 먼저 동일하게 정규화한 뒤,
         A, C를 ref_pose 대비 최단 회전 경로(|Δ| <= 180°)로 래핑하여
         B ≈ ±180° 경계에서의 180° 손목 플립을 방지한다.
    """
    x, y, z, a, b, c = (float(v) for v in pose[:6])
    b = _wrap_deg(b)
    if b < 0.0:
        a = _wrap_deg(a + 180.0)
        b = -b
        c = _wrap_deg(c + 180.0)
    else:
        a = _wrap_deg(a)
        c = _wrap_deg(c)

    if ref_pose is not None:
        ref_n = normalize_zyz_pose(ref_pose, ref_pose=None)
        a = _shortest_near(a, ref_n[3])
        c = _shortest_near(c, ref_n[5])

    return [x, y, z, a, b, c]


def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _extract_board_points(station: Dict[str, Any]) -> Dict[str, List[float]]:
    """station.yaml v2(points: list) 및 legacy(points: dict / board.points)에서 기준점을 추출한다."""
    out: Dict[str, List[float]] = {}
    board = station.get('board')
    if isinstance(board, dict) and isinstance(board.get('points'), dict):
        for k, v in board['points'].items():
            if isinstance(v, (list, tuple)) and len(v) >= 3:
                out[str(k)] = list(v)

    pts = station.get('points')
    if isinstance(pts, dict):
        for k, v in pts.items():
            if isinstance(v, (list, tuple)) and len(v) >= 3:
                out[str(k)] = list(v)
    elif isinstance(pts, list):
        for item in pts:
            if not isinstance(item, dict):
                continue
            pid = str(item.get('id') or '').strip()
            grp = str(item.get('group') or '').strip()
            pose = item.get('pose')
            if (grp == 'board_ref' or pid in ('p00', 'p_x', 'p_y', 'p_xy')) and isinstance(pose, (list, tuple)) and len(pose) >= 3:
                out[pid] = list(pose)
    return out


def _extract_lanes_map(station: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """station.yaml v2(points: list[feeder] / lanes: list) 및 legacy(lanes: dict)를 {type/color: dict}로 정규화한다."""
    out: Dict[str, Dict[str, Any]] = {}
    lanes = station.get('lanes')
    if isinstance(lanes, dict):
        for k, v in lanes.items():
            if isinstance(v, dict):
                out[str(k)] = copy.deepcopy(v)
    elif isinstance(lanes, list):
        for item in lanes:
            if not isinstance(item, dict):
                continue
            btype = str(item.get('block_type') or '').strip()
            color = str(item.get('color') or '').strip()
            if not btype or not color:
                continue
            key = f'{btype}/{color}'
            entry = copy.deepcopy(item)
            pose = item.get('pick') or item.get('pose')
            if isinstance(pose, (list, tuple)) and len(pose) >= 6:
                entry['pick'] = list(pose)
            out[key] = entry

    pts = station.get('points')
    if isinstance(pts, list):
        for item in pts:
            if not isinstance(item, dict) or item.get('group') != 'feeder':
                continue
            meta = item.get('meta') if isinstance(item.get('meta'), dict) else {}
            btype = str(meta.get('block_type') or '').strip()
            color = str(meta.get('color') or '').strip()
            if not btype or not color:
                continue
            key = f'{btype}/{color}'
            entry = copy.deepcopy(out.get(key) or {})
            entry.update(meta)
            pose = item.get('pose')
            if isinstance(pose, (list, tuple)) and len(pose) >= 6:
                entry['pick'] = list(pose)
            out[key] = entry
    return out


def _extract_regrasp_pose(station: Dict[str, Any]) -> Optional[List[float]]:
    """points(group=regrasp) 또는 regrasp_station.pose에서 재파지 좌표를 추출한다."""
    pts = station.get('points')
    if isinstance(pts, list):
        for item in pts:
            if not isinstance(item, dict) or item.get('group') != 'regrasp':
                continue
            pose = item.get('pose')
            if isinstance(pose, (list, tuple)) and len(pose) >= 6:
                return normalize_zyz_pose(pose)
    rs = station.get('regrasp_station') or {}
    if isinstance(rs, dict) and isinstance(rs.get('pose'), (list, tuple)) and len(rs['pose']) >= 6:
        return normalize_zyz_pose(rs['pose'])
    return None


class StationLoader:
    """station.yaml + robot_config.json + assembly_rules.json 자동 리로드 로더."""

    def __init__(
        self,
        station_path: Optional[str | Path] = None,
        rules_path: Optional[str | Path] = None,
        robot_config_path: Optional[str | Path] = None,
    ):
        self.station_path = Path(station_path) if station_path is not None else DEFAULT_STATION_YAML
        self.rules_path = Path(rules_path) if rules_path is not None else DEFAULT_RULES_JSON
        self.robot_config_path = (
            Path(robot_config_path) if robot_config_path is not None else DEFAULT_ROBOT_CONFIG_JSON
        )
        self._lock = threading.RLock()
        self._mtimes: Dict[str, Optional[float]] = {}
        self.station: Dict[str, Any] = {}
        self.rules: Dict[str, Any] = {}
        self.robot_config: Dict[str, Any] = {}
        self.board_transform: BoardTransform = None  # type: ignore[assignment]
        self.reload()

    def _file_mtime(self, p: Path) -> Optional[float]:
        try:
            return p.stat().st_mtime
        except OSError:
            return None

    def _current_mtimes(self) -> Dict[str, Optional[float]]:
        return {
            'station': self._file_mtime(self.station_path),
            'rules': self._file_mtime(self.rules_path),
            'robot_config': self._file_mtime(self.robot_config_path),
        }

    def reload_if_changed(self) -> bool:
        with self._lock:
            cur = self._current_mtimes()
            if cur != self._mtimes:
                self.reload()
                return True
            return False

    def reload(self) -> None:
        with self._lock:
            rules = {}
            if self.rules_path.exists():
                rules = json.loads(self.rules_path.read_text(encoding='utf-8'))

            rcfg = {}
            if self.robot_config_path.exists():
                rcfg = json.loads(self.robot_config_path.read_text(encoding='utf-8'))

            st_yaml: Dict[str, Any] = {}
            if self.station_path.exists() and yaml is not None:
                loaded = yaml.safe_load(self.station_path.read_text(encoding='utf-8'))
                if isinstance(loaded, dict):
                    st_yaml = loaded

            # 기본값을 robot_config + assembly_rules에서 구성하고 station.yaml로 덮어쓴다.
            board_rules = rules.get('board') or {}
            uf = board_rules.get('user_frame') or rcfg.get('user_frame') or {}
            tp = rcfg.get('teach_points_base') or {}
            rcfg_plate_z = rcfg.get('plate_top_z')
            default_plate_z = float(
                rcfg_plate_z
                if rcfg_plate_z is not None
                else board_rules.get('plate_top_z_mm', -4.33)
            )

            base_station: Dict[str, Any] = {
                'version': 2,
                'board': {
                    'cols': int(board_rules.get('cols', 24)),
                    'rows': int(board_rules.get('rows', 24)),
                    'pitch_mm': float(board_rules.get('pitch_mm', rcfg.get('pitch_mm', 15.95))),
                    'layer_mm': float(board_rules.get('layer_mm', rcfg.get('layer_mm', 19.0))),
                    'stud_height_mm': float(board_rules.get('stud_height_mm', 4.6)),
                    'plate_top_z_mm': default_plate_z,
                    'origin_cell': list(uf.get('origin_cell', [0, 22])),
                    'flip_y': bool(uf.get('flip_y', True)),
                    'user_frame_id': int(uf.get('id', 101)),
                },
                'board_frame': {
                    'p00': list(tp.get('P3', [301.78, -179.51, 45.08])),
                    'p_x': list(tp.get('P1', [652.73, -177.46, 46.81])),
                    'p_y': list(tp.get('P4', [299.18, 171.55, 44.94])),
                    'plate_top_z_mm': default_plate_z,
                },
                'lanes': copy.deepcopy(rcfg.get('lanes') or {}),
                'regrasp_station': copy.deepcopy(rcfg.get('regrasp_station') or {}),
                'place_offset': copy.deepcopy(rcfg.get('place_offset') or {'dx': 0.0, 'dy': 0.0}),
                'place_map': copy.deepcopy(rcfg.get('place_map') or {}),
                'gripper': copy.deepcopy(rules.get('gripper') or {}),
                'motion': copy.deepcopy(rules.get('motion') or {}),
                'blocks': copy.deepcopy(rules.get('blocks') or {}),
            }

            merged = _deep_merge(base_station, st_yaml)
            # v2 list 포맷의 lanes/points를 base_station의 dict lanes와 병합해 일관된 dict 뷰 유지
            merged_lanes = _extract_lanes_map(base_station)
            for k, v in _extract_lanes_map(st_yaml).items():
                if k in merged_lanes and isinstance(merged_lanes[k], dict):
                    merged_lanes[k] = _deep_merge(merged_lanes[k], v)
                else:
                    merged_lanes[k] = v
            merged['lanes'] = merged_lanes

            # station.yaml v2(points: list) 및 legacy(points: dict / board_frame: dict) 포맷 모두 지원
            bf = merged.get('board_frame') or {}
            pts = _extract_board_points(merged)
            p00 = pts.get('p00') or bf.get('p00') or tp.get('P3', [301.78, -179.51, 45.08])
            p_x = pts.get('p_x') or bf.get('p_x') or tp.get('P1', [652.73, -177.46, 46.81])
            p_y = pts.get('p_y') or bf.get('p_y') or tp.get('P4', [299.18, 171.55, 44.94])
            plate_top_z = float(
                bf.get('plate_top_z_mm', merged['board'].get('plate_top_z_mm', default_plate_z))
            )

            self.rules = rules
            self.robot_config = rcfg
            self.station = merged
            self.board_transform = compute_board_transform(
                p00, p_x, p_y, plate_top_z_mm=plate_top_z,
            )
            self._mtimes = self._current_mtimes()

    def apply_station_override(
        self,
        parsed: Dict[str, Any],
        *,
        plate_top_z_mm: Optional[float] = None,
    ) -> None:
        """외부(/cell/station/config 토픽 등)에서 수신한 station 설정을 안전하게 병합·반영한다."""
        if not isinstance(parsed, dict):
            return
        with self._lock:
            prev_lanes = _extract_lanes_map(self.station)
            merged = _deep_merge(self.station, parsed)
            for k, v in _extract_lanes_map(parsed).items():
                if k in prev_lanes and isinstance(prev_lanes[k], dict):
                    prev_lanes[k] = _deep_merge(prev_lanes[k], v)
                else:
                    prev_lanes[k] = v
            merged['lanes'] = prev_lanes
            self.station = merged

            bf = merged.get('board_frame') or {}
            pts = _extract_board_points(merged)
            p00 = pts.get('p00') or bf.get('p00')
            p_x = pts.get('p_x') or bf.get('p_x')
            p_y = pts.get('p_y') or bf.get('p_y')
            if p00 and p_x and p_y:
                plate_z = float(
                    plate_top_z_mm
                    if plate_top_z_mm is not None and plate_top_z_mm != 0.0
                    else bf.get(
                        'plate_top_z_mm',
                        (merged.get('board') or {}).get('plate_top_z_mm', -9.95),
                    )
                )
                self.board_transform = compute_board_transform(
                    p00, p_x, p_y, plate_top_z_mm=plate_z
                )

    # ---- 좌표 변환 헬퍼 -----------------------------------------------------
    @property
    def pitch_mm(self) -> float:
        return float(self.station['board'].get('pitch_mm', 15.95))

    @property
    def origin_cell(self) -> Tuple[float, float]:
        oc = self.station['board'].get('origin_cell', [0, 22])
        return (float(oc[0]), float(oc[1]))

    @property
    def flip_y(self) -> bool:
        return bool(self.station['board'].get('flip_y', True))

    def cell_to_board_mm(self, x: float, y: float, w: float = 2.0, d: float = 2.0) -> Tuple[float, float]:
        """게임 셀 (x, y, w, d) 중심을 보드 좌표계 (bx, by mm)로 변환한다.

        origin_cell ([0, 22])은 해당 위치에 놓인 2x2 블록의 중심 (1.0, 23.0)이 보드 (0, 0)이다.
        """
        ocx, ocy = self.origin_cell
        origin_center_x = ocx + 1.0
        origin_center_y = ocy + 1.0
        cx = float(x) + float(w) / 2.0
        cy = float(y) + float(d) / 2.0
        bx = (cx - origin_center_x) * self.pitch_mm
        if self.flip_y:
            by = (origin_center_y - cy) * self.pitch_mm
        else:
            by = (cy - origin_center_y) * self.pitch_mm
        return (bx, by)

    def block_spec(self, block_type: str) -> Dict[str, Any]:
        specs = self.station.get('blocks') or {}
        if block_type in specs:
            return specs[block_type]
        if block_type == 'slope':
            return {
                'footprint_cells': [2, 2],
                'body_height_mm': 28.5,
                'layer_step_mm': 28.5,
                'stud_total_mm': 32.8,
                'grasp_from_top_mm': 23.0,
            }
        return {
            'footprint_cells': [3, 2] if block_type == '3x2' else [2, 2],
            'body_height_mm': 19.1,
            'layer_step_mm': 19.0,
            'stud_total_mm': 23.7,
            'grasp_from_top_mm': 13.5,
        }

    def get_lane_pick_pose(self, block_type: str, color: str) -> Optional[List[float]]:
        self.reload_if_changed()
        lanes = _extract_lanes_map(self.station)
        key = f'{block_type}/{color}'
        entry = lanes.get(key)
        if isinstance(entry, dict) and entry.get('pick'):
            return normalize_zyz_pose(entry['pick'])
        return None

    def get_regrasp_pose(self) -> Optional[List[float]]:
        self.reload_if_changed()
        return _extract_regrasp_pose(self.station)

    def map_correction_mm(self, bx: float, by: float) -> Tuple[float, float]:
        """9점 보정 지도(place_map) 쌍선형 보간 (dx, dy mm). 교시점 불일치·이상치(>5mm) 시 (0, 0)."""
        m = self.station.get('place_map') or {}
        pts = m.get('points') or []
        frame = m.get('frame') or []
        if not pts or len(frame) < 3:
            return (0.0, 0.0)
        if any(abs(float(q.get('dx', 0.0))) > 5.0 or abs(float(q.get('dy', 0.0))) > 5.0 for q in pts):
            return (0.0, 0.0)
        bf = self.station.get('board_frame') or {}
        cur_frame = (bf.get('p00'), bf.get('p_x'), bf.get('p_y'))
        if any(cf is None or len(cf) < 3 for cf in cur_frame):
            return (0.0, 0.0)
        for f, cf in zip(frame[:3], cur_frame):
            if max(abs(float(a) - float(b)) for a, b in zip(f[:3], cf[:3])) > 0.5:
                return (0.0, 0.0)

        xs = sorted({round(float(q['X']), 1) for q in pts})
        ys = sorted({round(float(q['Y']), 1) for q in pts})
        grid = {(round(float(q['X']), 1), round(float(q['Y']), 1)): (float(q['dx']), float(q['dy'])) for q in pts}

        def at(x: float, y: float) -> Tuple[float, float]:
            if (x, y) in grid:
                return grid[(x, y)]
            q = min(pts, key=lambda p: (float(p['X']) - x) ** 2 + (float(p['Y']) - y) ** 2)
            return (float(q['dx']), float(q['dy']))

        def span(v: float, vs: List[float]) -> Tuple[float, float, float]:
            if len(vs) == 1:
                return vs[0], vs[0], 0.0
            v = min(max(v, vs[0]), vs[-1])
            for i in range(len(vs) - 1):
                if v <= vs[i + 1]:
                    denom = vs[i + 1] - vs[i]
                    return vs[i], vs[i + 1], ((v - vs[i]) / denom) if denom > 0 else 0.0
            return vs[-2], vs[-1], 1.0

        x0, x1, u = span(bx, xs)
        y0, y1, w = span(by, ys)
        a00, a10, a01, a11 = at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1)
        dx = (1 - u) * (1 - w) * a00[0] + u * (1 - w) * a10[0] + (1 - u) * w * a01[0] + u * w * a11[0]
        dy = (1 - u) * (1 - w) * a00[1] + u * (1 - w) * a10[1] + (1 - u) * w * a01[1] + u * w * a11[1]
        return (dx, dy)

    def get_discard_pose(self, ref_pose: Sequence[float]) -> Tuple[List[float], str]:
        """끼움 실패 블록을 버리는 자리 (Base TCP, 놓는 높이)와 출처 설명.

        우선순위
          1) station.yaml v2 points 에 id 'discard' 점 (HMI 좌표 티칭 탭, 그룹 custom, coord_ref base)
          2) discard_station.pose (Base posx 6개, regrasp_station 과 같은 형식)
          3) 임시 자리: 판 좌표 discard_station.board_mm (기본 DISCARD_TEMP_BOARD_MM) 를 Base 로 바꾸고,
             손목 자세는 지금 잡고 있는 자세(ref_pose) 그대로 둔다 (12/13 v2 --temp-reject 와 같은 방식).
        """
        self.reload_if_changed()
        pts = self.station.get('points')
        if isinstance(pts, list):
            for pt in pts:
                if (isinstance(pt, dict) and pt.get('id') == 'discard'
                        and str(pt.get('coord_ref', 'base')) == 'base'
                        and isinstance(pt.get('pose'), (list, tuple)) and len(pt['pose']) >= 6):
                    return normalize_zyz_pose(pt['pose'], ref_pose=ref_pose), '교시된 버리는 자리 (points: discard)'
        ds = self.station.get('discard_station') or {}
        if isinstance(ds, dict) and isinstance(ds.get('pose'), (list, tuple)) and len(ds['pose']) >= 6:
            return normalize_zyz_pose(ds['pose'], ref_pose=ref_pose), '교시된 버리는 자리'
        bm = ds.get('board_mm') if isinstance(ds, dict) else None
        bx, by, bz = (float(v) for v in (bm if isinstance(bm, (list, tuple)) and len(bm) >= 3
                                         else DISCARD_TEMP_BOARD_MM))
        x, y, z = self.board_transform.board_to_base_mm(bx, by, bz)
        ref = list(ref_pose)
        pose = normalize_zyz_pose([x, y, z, ref[3], ref[4], ref[5]], ref_pose=ref)
        return pose, f'임시 버리는 자리 (판 좌표 {bx:.0f}, {by:.0f}, 판 위 {bz:.0f} mm)'

    def lane_place_offset_mm(self, block_type: str, color: str, c_deg: float) -> Tuple[float, float]:
        """레인별 놓기 보정(place_off.tool)을 손목 C 각도에 맞춰 보드 XY(dx, dy mm)로 회전."""
        lane = _extract_lanes_map(self.station).get(f'{block_type}/{color}') or {}
        off = lane.get('place_off') or {}
        tool = off.get('tool')
        if not isinstance(tool, (list, tuple)) or len(tool) < 2:
            return (0.0, 0.0)
        tx, ty = float(tool[0]), float(tool[1])
        c, s = math.cos(math.radians(c_deg)), math.sin(math.radians(c_deg))
        return (-c * tx + s * ty, s * tx + c * ty)

    def block_target_base_pose(
        self,
        block: Dict[str, Any],
        *,
        grasp_axis: Optional[str] = None,
        ref_pose: Optional[Sequence[float]] = None,
    ) -> List[float]:
        """블록 계획 항목으로부터 로봇 Base 좌표계 목표 TCP 자세 [X, Y, Z, A, B, C]를 계산한다."""
        self.reload_if_changed()
        btype = str(block.get('type', '2x2'))
        bcolor = str(block.get('color', ''))
        spec = self.block_spec(btype)

        if 'bx_mm' in block and 'by_mm' in block:
            bx = float(block['bx_mm'])
            by = float(block['by_mm'])
        else:
            fp = spec.get('footprint_cells', [2, 2])
            if 'w' in block or 'd' in block:
                w = float(block.get('w', fp[0]))
                d = float(block.get('d', fp[1]))
            else:
                w, d = float(fp[0]), float(fp[1])
                rot = int(round(float(block.get('rotation', 0)))) % 180
                if rot == 90:
                    w, d = d, w
            bx, by = self.cell_to_board_mm(
                float(block.get('x', 0.0)),
                float(block.get('y', 0.0)),
                w=w,
                d=d,
            )

        axis = str(grasp_axis or block.get('grasp_axis') or block.get('grip') or 'x').lower()
        grip_c = (self.station.get('gripper') or {}).get('grip_c_deg') or {'x': 30.3, 'y': -59.7}
        c_deg = float(grip_c.get(axis, grip_c.get('x', 30.3)))

        # 전역 place_offset + 9점 실측 보정 지도(place_map) + 레인별 보정(place_off)
        off = self.station.get('place_offset') or {}
        mdx, mdy = self.map_correction_mm(bx, by)
        ldx, ldy = (0.0, 0.0)
        if bcolor and not bool(block.get('needs_regrasp', False)):
            ldx, ldy = self.lane_place_offset_mm(btype, bcolor, c_deg)
        bx += float(off.get('dx', 0.0)) + mdx + ldx
        by += float(off.get('dy', 0.0)) + mdy + ldy

        layer_mm = float(self.station['board'].get('layer_mm', 19.0))
        base_mm = float(block.get('base_mm', float(block.get('layer', 0)) * layer_mm))
        body_mm = float(block.get('body_height_mm', spec.get('body_height_mm', 19.1)))
        grasp_from_top = float(block.get('grasp_from_top_mm', spec.get('grasp_from_top_mm', 13.5)))
        tcp_bz = base_mm + body_mm - grasp_from_top

        X, Y, Z = self.board_transform.board_to_base_mm(bx, by, tcp_bz)

        # 보드 +X 축 기준 Base Yaw 각도 반영
        board_yaw = math.degrees(math.atan2(self.board_transform.x_axis[1], self.board_transform.x_axis[0]))
        return normalize_zyz_pose([X, Y, Z, board_yaw, 180.0, c_deg], ref_pose=ref_pose)
