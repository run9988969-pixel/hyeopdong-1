"""관전 화면(/watch) 3D용 좌표 계산: 블록 판과 블록을 로봇 Base 좌표(mm)로 바꾼다 (읽기 전용).

- block_control.StationLoader(station.yaml + robot_config.json + assembly_rules.json)가 있으면
  로봇이 실제로 쓰는 판 기준점(board_frame)을 그대로 쓴다. 메인 PC가 /cell/station/config 로
  보내는 설정이 오면 apply_station_json() 으로 덮어써 실제 셀과 맞춘다.
- StationLoader 를 못 쓰는 환경이면 robot_config.json 기본 기준점(P3/P1/P4)으로 대신 계산한다.
- 보정값(place_offset, place_map)은 넣지 않는다: 화면에는 '도면상 위치'를 그린다.
"""

from __future__ import annotations

import json
import math
import threading
from typing import Any

# robot_config.json 기본 교시점 (StationLoader 기본값과 같음)
_DEFAULT_P00 = (301.78, -179.51, 45.08)
_DEFAULT_PX = (652.73, -177.46, 46.81)
_DEFAULT_PY = (299.18, 171.55, 44.94)
_DEFAULT_SPECS = {
    '2x2': {'footprint_cells': [2, 2], 'body_height_mm': 19.1},
    '3x2': {'footprint_cells': [3, 2], 'body_height_mm': 19.1},
    'slope': {'footprint_cells': [2, 2], 'body_height_mm': 28.5, 'low_lip_height_mm': 9.4, 'stud_cells': 2},
}
# 경사 블록 스터드(높은 쪽)가 있는 게임 방향: rotation 0 → +Y, 90 → +X, 180 → −Y, 270 → −X
_SLOPE_HIGH_DIR = {0: (0.0, 1.0), 90: (1.0, 0.0), 180: (0.0, -1.0), 270: (-1.0, 0.0)}
PUBLIC_BLOCK_KEYS = ('id', 'type', 'color', 'x', 'y', 'layer', 'base_mm', 'rotation', 'grip')
_DEFAULT_TCP_MM = 208.4      # robot_config.json tcp_flange.xyz_mm[2] (펜던트 GripperDA_v2)
_DEFAULT_TCP_RZ_DEG = 30.0   # TCP 좌표계 = 플랜지를 z 축으로 30° 돌린 것
_DEFAULT_GRASP_MM = {'2x2': 13.5, '3x2': 13.5, 'slope': 23.0}


def _zyz_matrix(a_deg: float, b_deg: float, c_deg: float) -> list[list[float]]:
    """두산 posx A, B, C (Z-Y-Z, 도) → 3x3 회전행렬."""
    a, b, c = (math.radians(v) for v in (a_deg, b_deg, c_deg))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [
        [ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
        [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
        [-sb * cc, sb * sc, cb],
    ]


def _unit(v: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return (v[0] / n, v[1] / n, v[2] / n)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


class _SimpleBoard:
    """StationLoader 가 없을 때 쓰는 최소 판 좌표계 (compute_board_transform 과 같은 방식)."""

    def __init__(self, p00=_DEFAULT_P00, p_x=_DEFAULT_PX, p_y=_DEFAULT_PY, plate_top_z_mm=-4.33) -> None:
        o = tuple(float(c) for c in p00[:3])
        xh = _unit(tuple(float(p_x[i]) - o[i] for i in range(3)))
        vy = tuple(float(p_y[i]) - o[i] for i in range(3))
        zh = _unit(_cross(xh, vy))
        yh = _cross(zh, xh)
        self.origin_mm, self.x_axis, self.y_axis, self.z_axis = o, xh, yh, zh
        self.plate_top_z_mm = float(plate_top_z_mm)

    def board_to_base_mm(self, bx: float, by: float, bz: float = 0.0) -> tuple[float, float, float]:
        z = self.plate_top_z_mm + bz
        return tuple(  # type: ignore[return-value]
            self.origin_mm[i] + bx * self.x_axis[i] + by * self.y_axis[i] + z * self.z_axis[i] for i in range(3)
        )


def public_block(block: Any) -> dict[str, Any] | None:
    """블록 정보 중 화면에 필요한 공개 항목만 남긴다."""
    if not isinstance(block, dict):
        return None
    out: dict[str, Any] = {}
    for k in PUBLIC_BLOCK_KEYS:
        v = block.get(k)
        if v is None:
            continue
        if k == 'grip':
            if str(v) in ('x', 'y'):
                out[k] = str(v)
        elif k in ('type', 'color', 'id'):
            out[k] = str(v)[:32]
        else:
            try:
                out[k] = float(v)
            except (TypeError, ValueError):
                continue
    return out if 'x' in out and 'y' in out else None


class SceneGeometry:
    """판·블록 → 로봇 Base 좌표(mm). 스레드 안전."""

    def __init__(self, loader: Any = None, *, use_station_loader: bool = True) -> None:
        self._lock = threading.Lock()
        self._loader = loader
        self.source = 'station_loader' if loader is not None else 'default'
        if self._loader is None and use_station_loader:
            try:
                from block_control.station_loader import StationLoader

                self._loader = StationLoader()
                self.source = 'station_loader'
            except Exception:
                self._loader = None
        self._simple = _SimpleBoard()
        self.version = 0

    # ---- 설정 -------------------------------------------------------------
    def apply_station_json(self, station_yaml_json: str, plate_top_z_mm: float | None = None) -> bool:
        """/cell/station/config 로 받은 설정을 반영한다. 성공하면 True."""
        try:
            parsed = json.loads(station_yaml_json or '{}')
        except (TypeError, ValueError):
            return False
        if not isinstance(parsed, dict):
            return False
        with self._lock:
            if self._loader is not None:
                try:
                    self._loader.apply_station_override(parsed, plate_top_z_mm=plate_top_z_mm)
                    self.source = 'station_config'
                except Exception:
                    return False
            self.version += 1
        return True

    # ---- 내부 값 ----------------------------------------------------------
    def _board_cfg(self) -> dict[str, Any]:
        if self._loader is not None:
            return dict(self._loader.station.get('board') or {})
        return {'cols': 24, 'rows': 24, 'pitch_mm': 15.95, 'layer_mm': 19.0, 'origin_cell': [0, 22], 'flip_y': True}

    def _transform(self):
        if self._loader is not None and getattr(self._loader, 'board_transform', None) is not None:
            return self._loader.board_transform
        return self._simple

    def _spec(self, btype: str) -> dict[str, Any]:
        spec: dict[str, Any] = dict(_DEFAULT_SPECS.get(btype, _DEFAULT_SPECS['2x2']))
        if self._loader is not None:
            try:
                spec.update(self._loader.block_spec(btype) or {})
            except Exception:
                pass
        return spec

    def _cell_to_board(self, cfg: dict[str, Any], x: float, y: float, w: float, d: float) -> tuple[float, float]:
        pitch = float(cfg.get('pitch_mm', 15.95))
        oc = cfg.get('origin_cell', [0, 22])
        ocx, ocy = float(oc[0]) + 1.0, float(oc[1]) + 1.0
        cx, cy = x + w / 2.0, y + d / 2.0
        bx = (cx - ocx) * pitch
        by = (ocy - cy) * pitch if bool(cfg.get('flip_y', True)) else (cy - ocy) * pitch
        return bx, by

    def _game_dir_to_base(self, cfg: dict[str, Any], tf: Any, gx: float, gy: float) -> list[float]:
        by_sign = -1.0 if bool(cfg.get('flip_y', True)) else 1.0
        v = [gx * tf.x_axis[i] + by_sign * gy * tf.y_axis[i] for i in range(3)]
        return [round(c, 6) for c in v]

    # ---- 공개 API ---------------------------------------------------------
    def board(self) -> dict[str, Any]:
        """판 네 꼭짓점과 축 (Base mm). 화면은 이것으로 판과 격자를 그린다."""
        with self._lock:
            cfg = self._board_cfg()
            tf = self._transform()
            cols, rows = int(cfg.get('cols', 24)), int(cfg.get('rows', 24))
            corners = []
            for gx, gy in ((0, 0), (cols, 0), (cols, rows), (0, rows)):
                bx, by = self._cell_to_board(cfg, float(gx), float(gy), 0.0, 0.0)
                corners.append([round(c, 3) for c in tf.board_to_base_mm(bx, by, 0.0)])
            return {
                'cols': cols,
                'rows': rows,
                'pitch_mm': float(cfg.get('pitch_mm', 15.95)),
                'layer_mm': float(cfg.get('layer_mm', 19.0)),
                # 게임 (0,0)·(cols,0)·(cols,rows)·(0,rows) 꼭짓점 → 게임 +X, +Y 방향을 화면이 알 수 있다.
                'corners_mm': corners,
                'up': [round(c, 6) for c in tf.z_axis],
                'tcp_mm': self._tcp()[0],
                'tcp_rz_deg': self._tcp()[1],
                'lanes': self._lanes(tf),
                'source': self.source,
                'version': self.version,
            }

    def _tcp(self) -> tuple[float, float]:
        rc = getattr(self._loader, 'robot_config', None) or {}
        tf = rc.get('tcp_flange') or {}
        try:
            return float((tf.get('xyz_mm') or [0, 0, _DEFAULT_TCP_MM])[2]), float(tf.get('rz_deg', _DEFAULT_TCP_RZ_DEG))
        except (TypeError, ValueError, IndexError):
            return _DEFAULT_TCP_MM, _DEFAULT_TCP_RZ_DEG

    def _grasp_mm(self, btype: str, spec: dict[str, Any]) -> float:
        rc = getattr(self._loader, 'robot_config', None) or {}
        by_type = rc.get('grasp_from_top_mm_by_type') or {}
        if btype in by_type:
            return float(by_type[btype])
        return float(spec.get('grasp_from_top_mm', _DEFAULT_GRASP_MM.get(btype, 13.5)))

    def _lanes(self, tf: Any) -> list[dict[str, Any]]:
        """블록 공급대(레인): 로봇이 집는 자세(TCP posx)로 그 자리에 놓인 블록 상자를 만든다."""
        if self._loader is None:
            return []
        try:
            from block_control.station_loader import _extract_lanes_map

            lanes = _extract_lanes_map(self._loader.station)
        except Exception:
            return []
        _tcp_mm, rz = self._tcp()
        up = tf.z_axis
        out: list[dict[str, Any]] = []
        for key, entry in sorted(lanes.items()):
            if not isinstance(entry, dict) or '/' not in key:
                continue
            pick = entry.get('pick')
            if not isinstance(pick, (list, tuple)) or len(pick) < 6:
                continue
            btype, color = key.split('/', 1)
            spec = self._spec(btype)
            fp = spec.get('footprint_cells', [2, 2])
            pitch = float(self._board_cfg().get('pitch_mm', 15.95))
            h = float(spec.get('body_height_mm', 19.1))
            grasp = self._grasp_mm(btype, spec)
            # 플랜지 x 축(손가락이 닫히는 방향) = TCP 회전 · Rz(-rz)
            R = _zyz_matrix(float(pick[3]), float(pick[4]), float(pick[5]))
            cr, sr = math.cos(math.radians(-rz)), math.sin(math.radians(-rz))
            close = [R[i][0] * cr + R[i][1] * sr for i in range(3)]
            d = sum(close[i] * up[i] for i in range(3))
            close = list(_unit(tuple(close[i] - d * up[i] for i in range(3))))
            # 손가락은 블록의 2칸 폭을 잡는다 → 블록 y 축 = 닫힘 방향, x 축 = y × 위
            ay = close
            ax = list(_unit(_cross(ay, up)))
            center = [float(pick[i]) + (grasp - h / 2.0) * up[i] for i in range(3)]
            out.append({
                'key': key,
                'block': {'type': btype, 'color': color},
                'center_mm': [round(c, 3) for c in center],
                'axis_x': [round(c, 6) for c in ax],
                'axis_y': [round(c, 6) for c in ay],
                'axis_z': [round(c, 6) for c in up],
                'size_mm': [round(float(fp[0]) * pitch, 3), round(float(fp[1]) * pitch, 3), round(h, 3)],
                'grasp_from_top_mm': grasp,
                **({'slope': {'high_dir_game': [0.0, 1.0], 'low_lip_mm': float(spec.get('low_lip_height_mm', 9.4)),
                              'stud_cells': float(spec.get('stud_cells', 2)) / 2.0}} if btype == 'slope' else {}),
            })
        return out

    def block_box(self, block: dict[str, Any]) -> dict[str, Any] | None:
        """블록 → 상자(중심·축·크기, Base mm). 경사 블록은 높은 쪽 방향도 준다."""
        pb = public_block(block)
        if pb is None:
            return None
        with self._lock:
            cfg = self._board_cfg()
            tf = self._transform()
            btype = str(pb.get('type', '2x2'))
            spec = self._spec(btype)
            fp = spec.get('footprint_cells', [2, 2])
            w, d = float(fp[0]), float(fp[1])
            rot = int(round(float(pb.get('rotation', 0.0)))) % 360
            if rot % 180 == 90:
                w, d = d, w
            pitch = float(cfg.get('pitch_mm', 15.95))
            layer_mm = float(cfg.get('layer_mm', 19.0))
            if 'base_mm' in pb:
                base_mm = float(pb['base_mm'])
            else:
                base_mm = max(0.0, float(pb.get('layer', 1.0)) - 1.0) * layer_mm
            h = float(spec.get('body_height_mm', 19.1))
            bx, by = self._cell_to_board(cfg, float(pb['x']), float(pb['y']), w, d)
            center = tf.board_to_base_mm(bx, by, base_mm + h / 2.0)
            box: dict[str, Any] = {
                'block': pb,
                'center_mm': [round(c, 3) for c in center],
                # 상자 축: 게임 +X, 게임 +Y, 위쪽 (Base 좌표 단위벡터)
                'axis_x': self._game_dir_to_base(cfg, tf, 1.0, 0.0),
                'axis_y': self._game_dir_to_base(cfg, tf, 0.0, 1.0),
                'axis_z': [round(c, 6) for c in tf.z_axis],
                'size_mm': [round(w * pitch, 3), round(d * pitch, 3), round(h, 3)],
                'grasp_from_top_mm': self._grasp_mm(btype, spec),
            }
            if btype == 'slope':
                gx, gy = _SLOPE_HIGH_DIR.get(rot, (0.0, 1.0))
                box['slope'] = {
                    'high_dir_game': [gx, gy],
                    'low_lip_mm': float(spec.get('low_lip_height_mm', 9.4)),
                    'stud_cells': float(spec.get('stud_cells', 2)) / 2.0,
                }
            return box

    def boxes_for_steps(self, steps: list[dict[str, Any]]) -> list[dict[str, Any]]:
        """GetOrderSteps 단계 목록 → 화면용 [{step_order, status, box}]."""
        out: list[dict[str, Any]] = []
        for st in steps:
            if not isinstance(st, dict):
                continue
            box = self.block_box(st.get('block') or {})
            if box is None:
                continue
            out.append(
                {
                    'step_order': int(st.get('step_order', 0) or 0),
                    'status': str(st.get('status', 'PENDING'))[:24],
                    'substep': str(st.get('substep') or '')[:24],
                    **box,
                }
            )
        return out
