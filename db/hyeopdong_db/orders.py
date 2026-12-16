"""조립 작업(orders)과 도면 연결, 블록 진행 이력(step_events).

작업을 만들고 상태를 바꾸는 본체는 아직 main 브랜치의 src/block_control/block_control/state_db.py 에 있다.
여기에는 state_db.py 에 없는 것만 둔다 (2단계에서 state_db.py 를 이 파일로 옮길 예정).
  - link_order_to_design : 작업이 어떤 도면을 조립했는지 연결
  - orders_for_design    : 도면별 조립 이력
  - add_step_event       : 블록 상태가 바뀔 때 이력 한 줄 추가 (brick_steps 는 마지막 상태만 남음)
  - step_events          : 이력 조회
"""

from __future__ import annotations

import sqlite3
from typing import Any

from .ids import utc_now

STEP_STATUSES = ('PENDING', 'IN_PROGRESS', 'COMPLETED', 'UNKNOWN_INTERRUPTED', 'SKIPPED')


def link_order_to_design(conn: sqlite3.Connection, order_id: str, design_id: str,
                         planner_version: str | None = None) -> bool:
    """orders.design_id(·planner_version) 채우기. 작업이 없으면 False."""
    if not conn.execute('SELECT 1 FROM designs WHERE design_id = ?', (design_id,)).fetchone():
        raise ValueError(f'도면 {design_id} 가 DB 에 없어요')
    with conn:
        cur = conn.execute(
            'UPDATE orders SET design_id = ?, planner_version = COALESCE(?, planner_version),'
            ' updated_at = ? WHERE order_id = ?',
            (design_id, planner_version, utc_now(), order_id))
    return cur.rowcount > 0


def orders_for_design(conn: sqlite3.Connection, design_id: str) -> list[dict[str, Any]]:
    """이 도면으로 만든 작업 목록 + 블록 상태별 개수. (작업 테이블이 없는 도면 전용 DB 면 빈 목록)"""
    if not conn.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='orders'").fetchone():
        return []
    out = []
    for r in conn.execute(
            'SELECT order_id, status, total_steps, planner_version, created_at, updated_at, last_error'
            ' FROM orders WHERE design_id = ? ORDER BY created_at', (design_id,)):
        o = dict(r)
        o['counts'] = {s['status']: s['c'] for s in conn.execute(
            'SELECT status, COUNT(*) AS c FROM brick_steps WHERE order_id = ? GROUP BY status',
            (o['order_id'],))}
        out.append(o)
    return out


def add_step_event(conn: sqlite3.Connection, order_id: str, step_order: int, to_status: str, *,
                   from_status: str | None = None, substep: str | None = None,
                   reason: str | None = None) -> int:
    """블록 상태 변화 한 줄 추가 (수정·삭제 없음). event_id 를 돌려준다."""
    if to_status not in STEP_STATUSES:
        raise ValueError(f'잘못된 상태: {to_status}')
    with conn:
        cur = conn.execute(
            'INSERT INTO step_events (order_id, step_order, from_status, to_status, substep, reason, created_at)'
            ' VALUES (?, ?, ?, ?, ?, ?, ?)',
            (order_id, int(step_order), from_status, to_status, substep, reason, utc_now()))
    return int(cur.lastrowid)


def step_events(conn: sqlite3.Connection, order_id: str, step_order: int | None = None) -> list[dict[str, Any]]:
    sql, args = 'SELECT * FROM step_events WHERE order_id = ?', [order_id]
    if step_order is not None:
        sql += ' AND step_order = ?'
        args.append(int(step_order))
    return [dict(r) for r in conn.execute(sql + ' ORDER BY event_id', args)]
