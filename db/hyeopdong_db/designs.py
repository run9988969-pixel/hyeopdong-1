"""도면(designs) 저장·조회.

저장 흐름 (save_design):
  1) validate_game_json: 게임 JSON 형식 검사. 잘못된 값을 조용히 고치지 않고 오류로 돌려준다
  2) hashing.design_hash: 같은 모양 지문 → 이미 있으면 저장하지 않고 기존 design_id 를 돌려준다
  3) designs + design_blocks + design_violations 를 한 트랜잭션으로 저장 (전부 되거나 전부 안 됨)
도면 줄은 고치지 않는다. 수정본은 parent_design_id 를 달아 새로 저장한다.
"""

from __future__ import annotations

import json
import sqlite3
from dataclasses import dataclass
from typing import Any

from .hashing import design_hash
from .ids import new_id, utc_now

# 게임 index.html 의 TYPES 와 같은 값
TYPES = {
    '2x2': {'w': 2, 'd': 2, 'h': 2, 'hs': 1, 'rots': (0,)},
    '3x2': {'w': 3, 'd': 2, 'h': 2, 'hs': 1, 'rots': (0, 90)},
    'slope': {'w': 2, 'd': 2, 'h': 3, 'hs': 2, 'rots': (0, 90, 180, 270)},
}
COLORS = ('red', 'blue', 'yellow')
HALF_LAYER_MM = 9.5


class DesignError(ValueError):
    """게임 JSON 이 잘못됨. .errors 에 문제 목록."""

    def __init__(self, errors: list[str]):
        super().__init__('; '.join(errors))
        self.errors = errors


@dataclass
class SaveResult:
    design_id: str
    created: bool          # False 면 같은 모양이 이미 있어서 저장하지 않음
    content_hash: str


def _dims(t: str, rot: int) -> tuple[int, int]:
    s = TYPES[t]
    return (s['d'], s['w']) if rot % 180 == 90 else (s['w'], s['d'])


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def validate_game_json(data: Any) -> list[str]:
    """문제 목록 (빈 목록이면 통과)."""
    if not isinstance(data, dict):
        return ['JSON 최상위가 객체({...})가 아니에요']
    blocks = data.get('blocks')
    if not isinstance(blocks, list) or not blocks:
        return ['blocks 가 없거나 비어 있어요']
    board = data.get('board') or {}
    cols, rows = int(board.get('cols', 24)), int(board.get('rows', 24))
    errs: list[str] = []
    ids: dict[int, int] = {}
    vox: dict[tuple[int, int, int], int] = {}
    orders = []

    for i, b in enumerate(blocks, start=1):
        tag = f'{i}번째 블록(id {b.get("id") if isinstance(b, dict) else "?"})'
        if not isinstance(b, dict):
            errs.append(f'{i}번째 블록이 객체가 아니에요')
            continue
        miss = [k for k in ('id', 'type', 'color', 'x', 'y', 'layer', 'base_mm', 'rotation') if k not in b]
        if miss:
            errs.append(f'{tag}: {", ".join(miss)} 값이 없어요')
            continue
        if 'order' in b:   # 다른 검사에서 건너뛰어도 order 개수는 맞게 셈
            orders.append(b['order'])
        if _is_int(b['id']):
            if b['id'] in ids:
                errs.append(f'{tag}: id {b["id"]} 가 {ids[b["id"]]}번째 블록과 겹쳐요')
            ids.setdefault(b['id'], i)
        t, rot = b['type'], b['rotation']
        if t not in TYPES:
            errs.append(f'{tag}: 알 수 없는 종류 {t!r}')
            continue
        if rot not in TYPES[t]['rots']:
            errs.append(f'{tag}: {t} 는 회전 {list(TYPES[t]["rots"])} 만 가능한데 {rot!r}')
            continue
        if b['color'] not in COLORS:
            errs.append(f'{tag}: 알 수 없는 색 {b["color"]!r}')
        if not all(_is_int(b[k]) for k in ('id', 'x', 'y', 'layer')):
            errs.append(f'{tag}: id, x, y, layer 는 정수여야 해요')
            continue
        w, d = _dims(t, rot)
        if b['x'] < 0 or b['y'] < 0 or b['x'] + w > cols or b['y'] + d > rows:
            errs.append(f'{tag}: 판({cols}x{rows}) 밖으로 나가요')
        if b['layer'] < 1:
            errs.append(f'{tag}: layer 는 1 이상이어야 해요')
        try:
            base = float(b['base_mm'])
        except (TypeError, ValueError):
            errs.append(f'{tag}: base_mm 이 숫자가 아니에요')
            continue
        z = round(base / HALF_LAYER_MM)
        if base < 0 or abs(base - z * HALF_LAYER_MM) > 0.05:
            errs.append(f'{tag}: base_mm {base} 가 {HALF_LAYER_MM} mm 단위가 아니에요')
            continue
        if b.get('grip') not in (None, 'x', 'y'):
            errs.append(f'{tag}: grip 은 x, y, null 중 하나여야 해요')
        press = b.get('press')
        if press is not None and not (isinstance(press, list) and all(
                isinstance(c, list) and len(c) == 2 and all(_is_int(v) for v in c) for c in press)):
            errs.append(f'{tag}: press 는 [[x,y], ...] 형식이어야 해요')
        hit = None
        for a in range(b['x'], b['x'] + w):
            for c in range(b['y'], b['y'] + d):
                for h in range(z, z + TYPES[t]['h']):
                    if (a, c, h) in vox and hit is None:
                        hit = vox[(a, c, h)]
                    vox[(a, c, h)] = i
        if hit is not None:
            errs.append(f'{tag}: {hit}번째 블록과 공간이 겹쳐요')

    if orders:
        if len(orders) != len(blocks) or sorted(orders) != list(range(1, len(blocks) + 1)):
            errs.append('order 가 모든 블록에 1부터 빠짐없이 있어야 해요')
    if 'robot_ready' in data and not isinstance(data['robot_ready'], bool):
        errs.append('robot_ready 는 true/false 여야 해요')
    return errs


def _max_layer(blocks: list[dict[str, Any]]) -> int:
    return max(b['layer'] + TYPES[b['type']]['hs'] - 1 for b in blocks)


def save_design(
    conn: sqlite3.Connection,
    game_json: str | dict[str, Any],
    name: str,
    *,
    author: str | None = None,
    parent_design_id: str | None = None,
    order_algo: str | None = None,
) -> SaveResult:
    """게임 JSON(문자열 또는 dict)을 저장. 잘못되면 DesignError."""
    if isinstance(game_json, str):
        text = game_json
        try:
            data = json.loads(text)
        except json.JSONDecodeError as e:
            raise DesignError([f'JSON 문법 오류: {e}']) from e
    else:
        data = game_json
        text = json.dumps(data, ensure_ascii=False)
    if not name or not name.strip():
        raise DesignError(['도면 이름(name)이 비어 있어요'])
    errs = validate_game_json(data)
    if errs:
        raise DesignError(errs)

    blocks = data['blocks']
    h = design_hash(blocks)
    row = conn.execute('SELECT design_id FROM designs WHERE content_hash = ?', (h,)).fetchone()
    if row:
        return SaveResult(row['design_id'], False, h)
    if parent_design_id and not conn.execute(
            'SELECT 1 FROM designs WHERE design_id = ?', (parent_design_id,)).fetchone():
        raise DesignError([f'원래 도면 {parent_design_id} 가 DB 에 없어요'])

    did = new_id('DSN')
    robot_ready = bool(data.get('robot_ready', False))
    try:
        with conn:   # 한 트랜잭션: 중간에 실패하면 모두 취소
            conn.execute(
                'INSERT INTO designs (design_id, name, author, parent_design_id, game_json, content_hash,'
                ' format_version, order_algo, block_count, max_layer, robot_ready, created_at)'
                ' VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                (did, name.strip(), author, parent_design_id, text, h, int(data.get('version', 1)),
                 order_algo or data.get('order_algo'), len(blocks), _max_layer(blocks),
                 int(robot_ready), utc_now()))
            conn.executemany(
                'INSERT INTO design_blocks (design_id, block_id, type, color, x, y, rotation, layer,'
                ' base_mm, game_order, grip, press_json) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                [(did, b['id'], b['type'], b['color'], b['x'], b['y'], b['rotation'], b['layer'],
                  round(float(b['base_mm']), 2), b.get('order'), b.get('grip'),
                  None if b.get('press') is None else json.dumps(b['press'])) for b in blocks])
            for v in data.get('violations') or []:
                for msg in v.get('why') or ['(이유 없음)']:
                    conn.execute(
                        'INSERT INTO design_violations (design_id, block_id, rule_id, message)'
                        ' VALUES (?, ?, ?, ?)', (did, int(v['id']), v.get('rule_id'), str(msg)))
    except sqlite3.IntegrityError:
        # 동시에 같은 모양을 저장한 경우: 먼저 저장된 것을 돌려줌
        row = conn.execute('SELECT design_id FROM designs WHERE content_hash = ?', (h,)).fetchone()
        if row:
            return SaveResult(row['design_id'], False, h)
        raise
    return SaveResult(did, True, h)


_SUMMARY = ('design_id, name, author, parent_design_id, content_hash, format_version, order_algo,'
            ' block_count, max_layer, robot_ready, created_at')


def list_designs(conn: sqlite3.Connection, *, name: str | None = None,
                 robot_ready: bool | None = None, limit: int = 50) -> list[dict[str, Any]]:
    """도면 목록 (최근 저장 순). name 은 부분 일치."""
    sql, args = f'SELECT {_SUMMARY} FROM designs WHERE 1=1', []
    if name:
        sql += ' AND name LIKE ?'
        args.append(f'%{name}%')
    if robot_ready is not None:
        sql += ' AND robot_ready = ?'
        args.append(int(robot_ready))
    sql += ' ORDER BY created_at DESC, rowid DESC LIMIT ?'
    args.append(int(limit))
    return [dict(r) for r in conn.execute(sql, args)]


def get_design(conn: sqlite3.Connection, design_id: str) -> dict[str, Any] | None:
    """도면 요약 + 블록 목록(조립 순서) + 위반 목록."""
    row = conn.execute(f'SELECT {_SUMMARY} FROM designs WHERE design_id = ?', (design_id,)).fetchone()
    if row is None:
        return None
    out = dict(row)
    blocks = []
    for r in conn.execute('SELECT * FROM design_blocks WHERE design_id = ?'
                          ' ORDER BY game_order IS NULL, game_order, block_id', (design_id,)):
        b = dict(r)
        b['press'] = json.loads(b.pop('press_json')) if b['press_json'] is not None else None
        blocks.append(b)
    out['blocks'] = blocks
    out['violations'] = [dict(r) for r in conn.execute(
        'SELECT block_id, rule_id, message FROM design_violations WHERE design_id = ? ORDER BY violation_id',
        (design_id,))]
    return out


def find_by_hash(conn: sqlite3.Connection, game_json: str | dict[str, Any]) -> str | None:
    """이 JSON 과 같은 모양의 도면 id (없으면 None)."""
    data = json.loads(game_json) if isinstance(game_json, str) else game_json
    row = conn.execute('SELECT design_id FROM designs WHERE content_hash = ?',
                       (design_hash(data['blocks']),)).fetchone()
    return row['design_id'] if row else None


def export_game_json(conn: sqlite3.Connection, design_id: str) -> str | None:
    """저장했던 게임 JSON 원문 (게임에서 다시 불러오기용)."""
    row = conn.execute('SELECT game_json FROM designs WHERE design_id = ?', (design_id,)).fetchone()
    return None if row is None else row['game_json']
