"""도면 지문(content_hash): 같은 모양이면 같은 64글자 문자열.

'같은 모양' = 판 위 같은 자리에, 같은 종류·색·회전의 블록이, 같은 높이에 놓여 있음.
- 비교하는 값 (사용자가 정한 값): type, color, x, y, rotation, base_mm
- 무시하는 값: id(놓은 순서), order(조립 순서), grip, press, layer, robot_ready, 블록 나열 순서, 공백
  → 순서 알고리즘이나 규칙이 바뀌어도 모양이 같으면 같은 지문
기준을 바꾸려면 FIELDS / normalize_blocks 만 고치면 된다 (기존 DB 의 지문은 다시 계산해야 함).
"""

from __future__ import annotations

import hashlib
import json
from typing import Any, Iterable

FIELDS = ('type', 'color', 'x', 'y', 'rotation', 'base_mm')
HASH_VERSION = 1   # 기준을 바꾸면 올린다


def normalize_blocks(blocks: Iterable[dict[str, Any]]) -> list[dict[str, Any]]:
    """지문에 쓰는 값만 뽑아 (높이, x, y, 종류, 회전, 색) 순으로 정렬."""
    out = []
    for b in blocks:
        out.append({
            'type': str(b['type']),
            'color': str(b['color']),
            'x': int(b['x']),
            'y': int(b['y']),
            'rotation': int(b.get('rotation', 0)),
            'base_mm': round(float(b['base_mm']), 2),
        })
    out.sort(key=lambda k: (k['base_mm'], k['x'], k['y'], k['type'], k['rotation'], k['color']))
    return out


def design_hash(blocks: Iterable[dict[str, Any]]) -> str:
    """SHA-256 16진수 64자."""
    text = json.dumps({'v': HASH_VERSION, 'blocks': normalize_blocks(blocks)},
                      sort_keys=True, separators=(',', ':'), ensure_ascii=False)
    return hashlib.sha256(text.encode('utf-8')).hexdigest()
