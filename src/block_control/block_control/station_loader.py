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

            base_station: Dict[str, Any] = {
                'version': 2,
                'board': {
                    'cols': int(board_rules.get('cols', 24)),
                    'rows': int(board_rules.get('rows', 24)),
                    'pitch_mm': float(board_rules.get('pitch_mm', rcfg.get('pitch_mm', 15.95))),
                    'layer_mm': float(board_rules.get('layer_mm', rcfg.get('layer_mm', 19.0))),
                    'stud_height_mm': float(board_rules.get('stud_height_mm', 4.6)),
                    'plate_top_z_mm': float(board_rules.get('plate_top_z_mm', rcfg.get('plate_top_z', -9.95))),
                    'origin_cell': list(uf.get('origin_cell', [0, 22])),
                    'flip_y': bool(uf.get('flip_y', True)),
                    'user_frame_id': int(uf.get('id', 101)),
                },
                'board_frame': {
                    'p00': list(tp.get('P3', [301.1, -179.0, 50.7])),
                    'p_x': list(tp.get('P1', [652.5, -177.7, 52.1])),
                    'p_y': list(tp.get('P4', [299.0, 171.4, 51.0])),
                    'plate_top_z_mm': float(board_rules.get('plate_top_z_mm', rcfg.get('plate_top_z', -9.95))),
                },
                'lanes': copy.deepcopy(rcfg.get('lanes') or {}),
                'regrasp_station': copy.deepcopy(rcfg.get('regrasp_station') or {}),
                'place_offset': copy.deepcopy(rcfg.get('place_offset') or {'dx': 0.0, 'dy': 0.0}),
                'gripper': copy.deepcopy(rules.get('gripper') or {}),
                'motion': copy.deepcopy(rules.get('motion') or {}),
                'blocks': copy.deepcopy(rules.get('blocks') or {}),
            }

            merged = _deep_merge(base_station, st_yaml)

            # station.yaml v2 points 포맷 지원 (points: {p00, p_x, p_y} 또는 board_frame: {p00, p_x, p_y})
            bf = merged.get('board_frame') or {}
            pts = merged.get('points') or {}
            p00 = pts.get('p00') or bf.get('p00') or tp.get('P3', [301.1, -179.0, 50.7])
            p_x = pts.get('p_x') or bf.get('p_x') or tp.get('P1', [652.5, -177.7, 52.1])
            p_y = pts.get('p_y') or bf.get('p_y') or tp.get('P4', [299.0, 171.4, 51.0])
            plate_top_z = float(
                bf.get('plate_top_z_mm', merged['board'].get('plate_top_z_mm', -9.95))
            )

            self.rules = rules
            self.robot_config = rcfg
            self.station = merged
            self.board_transform = compute_board_transform(
                p00, p_x, p_y, plate_top_z_mm=plate_top_z,
            )
            self._mtimes = self._current_mtimes()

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
        lanes = self.station.get('lanes') or {}
        key = f'{block_type}/{color}'
        entry = lanes.get(key)
        if isinstance(entry, dict) and entry.get('pick'):
            return normalize_zyz_pose(entry['pick'])
        return None

    def get_regrasp_pose(self) -> Optional[List[float]]:
        self.reload_if_changed()
        rs = self.station.get('regrasp_station') or {}
        if isinstance(rs, dict) and rs.get('pose'):
            return normalize_zyz_pose(rs['pose'])
        return None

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
        spec = self.block_spec(btype)

        if 'bx_mm' in block and 'by_mm' in block:
            bx = float(block['bx_mm'])
            by = float(block['by_mm'])
        else:
            fp = spec.get('footprint_cells', [2, 2])
            w = float(block.get('w', fp[0]))
            d = float(block.get('d', fp[1]))
            bx, by = self.cell_to_board_mm(
                float(block.get('x', 0.0)),
                float(block.get('y', 0.0)),
                w=w,
                d=d,
            )

        off = self.station.get('place_offset') or {}
        bx += float(off.get('dx', 0.0))
        by += float(off.get('dy', 0.0))

        layer_mm = float(self.station['board'].get('layer_mm', 19.0))
        base_mm = float(block.get('base_mm', float(block.get('layer', 0)) * layer_mm))
        body_mm = float(block.get('body_height_mm', spec.get('body_height_mm', 19.1)))
        grasp_from_top = float(block.get('grasp_from_top_mm', spec.get('grasp_from_top_mm', 13.5)))
        tcp_bz = base_mm + body_mm - grasp_from_top

        X, Y, Z = self.board_transform.board_to_base_mm(bx, by, tcp_bz)

        axis = str(grasp_axis or block.get('grasp_axis', 'x')).lower()
        grip_c = (self.station.get('gripper') or {}).get('grip_c_deg') or {'x': 30.3, 'y': -59.7}
        c_deg = float(grip_c.get(axis, grip_c.get('x', 30.3)))

        # 보드 +X 축 기준 Base Yaw 각도 반영
        board_yaw = math.degrees(math.atan2(self.board_transform.x_axis[1], self.board_transform.x_axis[0]))
        return normalize_zyz_pose([X, Y, Z, board_yaw, 180.0, c_deg], ref_pose=ref_pose)
