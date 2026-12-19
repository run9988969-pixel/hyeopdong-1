"""관전 화면(/watch) 3D 로봇 모델 제공 (읽기 전용, 로봇 통신 없음).

- 관절 구조(URDF joint chain)는 web_static/robot/m0609_chain.json 에 미리 뽑아 둔 것을 쓴다.
- 로봇 겉모양(메쉬)은 1) web_static/robot/m0609_meshes.* (export_robot_assets 로 미리 변환, 기본)
  2) 없으면 m0609_monitor(VTK + xacro + 두산 패키지)로 처음 요청 때 한 번 만든다.
  둘 다 안 되면 meshes=0 으로 알려 주고, 화면은 관절 구조만으로 단순한 모양을 그린다.

메쉬 바이너리 형식 (m0609_monitor /mesh/<i> 와 같음, little-endian):
  uint32 점 수, uint32 삼각형 수, float32[점×3] 위치, float32[점×3] 법선, uint32[삼각형×3] 번호
"""

from __future__ import annotations

import gzip
import json
import os
from pathlib import Path
import struct
import threading
from typing import Any

CHAIN_JSON = Path(__file__).resolve().parent / 'web_static' / 'robot' / 'm0609_chain.json'
STATIC_MESH_JSON = CHAIN_JSON.parent / 'm0609_meshes.json'
STATIC_MESH_BIN = CHAIN_JSON.parent / 'm0609_meshes.bin.gz'


def _mat_cols(M: Any) -> list[float]:
    import numpy as np

    return [round(float(v), 6) for v in np.asarray(M).T.ravel()]


class RobotModelProvider:
    """관절 구조 + (가능하면) 메쉬를 한 번만 만들어 돌려준다. 스레드 안전."""

    def __init__(
        self, chain_path: Path | None = None, *, build_meshes: bool = True, use_static: bool = True
    ) -> None:
        self._chain_path = chain_path or CHAIN_JSON
        self._build_meshes = build_meshes
        self._use_static = use_static
        self._lock = threading.Lock()
        self._model: dict[str, Any] | None = None
        self._meshes: list[bytes] = []
        self._gz: dict[int, bytes] = {}

    def _try_static_meshes(self) -> tuple[list[dict[str, Any]], list[bytes], str]:
        """미리 변환해 둔 정적 메쉬 파일을 읽는다. 없거나 깨졌으면 ([], [], 이유)."""
        try:
            meta = json.loads(STATIC_MESH_JSON.read_text(encoding='utf-8'))
            raw = gzip.decompress(STATIC_MESH_BIN.read_bytes())
            meshes = [raw[o:o + n] for o, n in meta['offsets']]
            if not meshes or any(len(m) < 8 for m in meshes):
                return [], [], 'static mesh file is empty'
            return list(meta['visuals']), meshes, ''
        except FileNotFoundError:
            return [], [], 'static mesh file not found'
        except Exception as exc:
            return [], [], f'static mesh load failed: {type(exc).__name__}: {exc}'

    def _load_chain(self) -> dict[str, Any]:
        try:
            return json.loads(self._chain_path.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return {'joints': [], 'roots': []}

    def _try_build_meshes(self) -> tuple[list[dict[str, Any]], list[bytes], str]:
        """m0609_monitor 로 메쉬를 만든다. 실패하면 ([], [], 이유)."""
        try:
            from m0609_monitor.core.robot import Robot
            from m0609_monitor.scene.primitives import load_mesh
            import vtk
            from vtk.util.numpy_support import vtk_to_numpy
        except Exception as exc:  # 패키지·환경이 없으면 단순 모양으로 대신 그린다.
            return [], [], f'mesh unavailable: {type(exc).__name__}: {exc}'
        try:
            robot = Robot()
            meshes: list[bytes] = []
            ids: dict[tuple[str, float], int] = {}
            visuals: list[dict[str, Any]] = []
            for link, origin, path, scale in robot.visuals:
                name = os.path.basename(path)
                key = (path, scale)
                if key not in ids:
                    tri = vtk.vtkTriangleFilter()
                    tri.SetInputData(load_mesh(path, scale))
                    tri.Update()
                    poly = tri.GetOutput()
                    pos = vtk_to_numpy(poly.GetPoints().GetData()).astype('<f4')
                    nor = vtk_to_numpy(poly.GetPointData().GetNormals()).astype('<f4')
                    idx = vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype('<u4')
                    ids[key] = len(meshes)
                    meshes.append(
                        struct.pack('<II', len(pos), len(idx)) + pos.tobytes() + nor.tobytes() + idx.tobytes()
                    )
                color = '#c9cdd0' if '_2_0' in name or '_2_2' in name else '#e9ebec'
                if link.startswith('rg2'):
                    color = '#3c4247' if 'finger' in link else '#aeb5ba'
                visuals.append(
                    {'link': link, 'mesh': ids[key], 'origin': _mat_cols(origin), 'color': color}
                )
            return visuals, meshes, ''
        except Exception as exc:
            return [], [], f'mesh build failed: {type(exc).__name__}: {exc}'

    def model(self) -> dict[str, Any]:
        with self._lock:
            if self._model is None:
                chain = self._load_chain()
                visuals: list[dict[str, Any]] = []
                note = 'mesh disabled'
                if self._use_static:
                    visuals, self._meshes, note = self._try_static_meshes()
                    if self._meshes:
                        note = 'static'
                if not self._meshes and self._build_meshes:
                    visuals, self._meshes, note = self._try_build_meshes()
                self._model = {
                    'roots': chain.get('roots', []),
                    'joints': chain.get('joints', []),
                    'limits_deg': chain.get('limits_deg', []),
                    'rg2': chain.get('rg2', {}),
                    'visuals': visuals,
                    'meshes': len(self._meshes),
                    'note': note or 'ok',
                }
            return self._model

    def mesh(self, index: int) -> bytes | None:
        self.model()
        with self._lock:
            if 0 <= index < len(self._meshes):
                return self._meshes[index]
        return None

    def mesh_gzip(self, index: int) -> bytes | None:
        """브라우저로 보낼 gzip 압축본 (한 번 만들어 보관)."""
        data = self.mesh(index)
        if data is None:
            return None
        with self._lock:
            if index not in self._gz:
                self._gz[index] = gzip.compress(data, compresslevel=6, mtime=0)
            return self._gz[index]
