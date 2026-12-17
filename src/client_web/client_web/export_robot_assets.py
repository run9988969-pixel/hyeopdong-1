"""로봇 3D 모델(메쉬)을 client_web 정적 파일로 한 번 변환해 둔다.

관전 화면은 이 파일만 읽으므로, 실행하는 PC 에 m0609_monitor·두산 ws_dsr·VTK·xacro 가 없어도
실제 로봇 모양이 보인다. URDF·메쉬가 바뀌었을 때만 다시 실행하면 된다.

실행 (ROS + 두산 ws_dsr source 후, 저장소 루트에서):
  PYTHONPATH=src/client_web:src/m0609_monitor:src/robot_gateway python3 -m client_web.export_robot_assets

만드는 파일 (web_static/robot/):
  m0609_meshes.json   : 링크별 모양 목록(visuals) + 메쉬마다 바이트 위치
  m0609_meshes.bin.gz : 메쉬 바이너리를 이어 붙여 gzip 압축 (형식은 robot_model.py 설명 참고)
"""

from __future__ import annotations

import gzip
import json
from pathlib import Path
import sys

from .robot_model import CHAIN_JSON, RobotModelProvider

OUT_DIR = CHAIN_JSON.parent
MESH_JSON = OUT_DIR / 'm0609_meshes.json'
MESH_BIN = OUT_DIR / 'm0609_meshes.bin.gz'


def main() -> int:
    provider = RobotModelProvider(use_static=False)
    model = provider.model()
    if not model['meshes']:
        print(f'메쉬를 만들 수 없어요: {model["note"]}', file=sys.stderr)
        print('ROS 와 ~/ws_cobot_pjt/ws_dsr/install/setup.bash 를 source 하고 PYTHONPATH 에 '
              'src/m0609_monitor 를 넣었는지 확인하세요.', file=sys.stderr)
        return 1
    offsets, pos = [], 0
    blobs = [provider.mesh(i) or b'' for i in range(model['meshes'])]
    for b in blobs:
        offsets.append([pos, len(b)])
        pos += len(b)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    MESH_BIN.write_bytes(gzip.compress(b''.join(blobs), compresslevel=9, mtime=0))
    MESH_JSON.write_text(
        json.dumps(
            {
                'source': 'm0609_rg2_bringup/xacro/my_m0609_rg2.urdf.xacro (m0609_monitor build_model 와 같은 방식)',
                'format': 'uint32 점 수, uint32 삼각형 수, float32 위치·법선, uint32 삼각형 번호 (little-endian)',
                'visuals': model['visuals'],
                'offsets': offsets,
            },
            ensure_ascii=False,
            indent=1,
        )
        + '\n',
        encoding='utf-8',
    )
    print(f'{MESH_JSON.name}: visuals {len(model["visuals"])}개')
    print(f'{MESH_BIN.name}: 메쉬 {len(blobs)}개, 압축 {MESH_BIN.stat().st_size / 1e6:.2f} MB (원본 {pos / 1e6:.2f} MB)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
