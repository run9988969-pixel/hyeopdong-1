"""작업(orders) 연결·이력 테스트, state_db.py 호환 테스트."""

import json
import sqlite3
import sys
from pathlib import Path

import pytest

DB_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DB_DIR))

from hyeopdong_db import add_step_event, connect, link_order_to_design, orders_for_design, save_design, step_events  # noqa: E402
from hyeopdong_db.ids import utc_now  # noqa: E402

HOUSE = json.loads((DB_DIR.parent / 'block_world' / 'examples' / 'l-shape.json').read_text(encoding='utf-8'))

# main 브랜치 state_db.py 의 테이블 정의 그대로 (design_id 칸 없음)
STATE_DB_DDL = """
CREATE TABLE IF NOT EXISTS orders (
    order_id TEXT PRIMARY KEY,
    status TEXT NOT NULL CHECK(status IN ('QUEUED','RUNNING','PAUSED','WAITING_PICKUP','DONE','CANCELLED','ABORTED')),
    map_json TEXT NOT NULL, plan_json TEXT NOT NULL, total_steps INTEGER NOT NULL DEFAULT 0,
    created_at TEXT NOT NULL, updated_at TEXT NOT NULL, last_error TEXT);
CREATE TABLE IF NOT EXISTS brick_steps (
    order_id TEXT NOT NULL REFERENCES orders(order_id) ON DELETE CASCADE, step_order INTEGER NOT NULL,
    block_id TEXT NOT NULL, block_json TEXT NOT NULL,
    status TEXT NOT NULL CHECK(status IN ('PENDING','IN_PROGRESS','COMPLETED','UNKNOWN_INTERRUPTED','SKIPPED')),
    substep TEXT NOT NULL DEFAULT 'IDLE' CHECK(substep IN ('IDLE','PICKING','REGRASPING','TRANSPORT','PLACING','VERIFYING')),
    attempts INTEGER NOT NULL DEFAULT 0, reason TEXT, updated_at TEXT NOT NULL, PRIMARY KEY (order_id, step_order));
"""


def _state_db_style_order(conn, oid='ORD-1'):
    """state_db.create_order 와 같은 INSERT (design_id 를 모름)"""
    now = utc_now()
    conn.execute("INSERT INTO orders (order_id, status, map_json, plan_json, total_steps, created_at, updated_at)"
                 " VALUES (?, 'QUEUED', ?, '{}', ?, ?, ?)", (oid, json.dumps(HOUSE), len(HOUSE['blocks']), now, now))
    for b in HOUSE['blocks']:
        conn.execute("INSERT INTO brick_steps (order_id, step_order, block_id, block_json, status, updated_at)"
                     " VALUES (?, ?, ?, ?, 'PENDING', ?)", (oid, b['order'], str(b['id']), json.dumps(b), now))
    conn.commit()


def test_state_db_made_first_gets_columns(tmp_path):
    """state_db.py 가 먼저 만든 DB 를 열어도 design_id·planner_version 칸이 추가된다"""
    p = tmp_path / 'old.db'
    raw = sqlite3.connect(p)
    raw.executescript(STATE_DB_DDL)
    raw.close()
    conn = connect(p)
    cols = {r[1] for r in conn.execute('PRAGMA table_info(orders)')}
    assert {'design_id', 'planner_version'} <= cols
    _state_db_style_order(conn)   # 기존 방식 INSERT 도 그대로 됨


def test_link_and_history(tmp_path):
    conn = connect(tmp_path / 't.db')
    d = save_design(conn, HOUSE, 'L')
    _state_db_style_order(conn, 'ORD-A')
    assert link_order_to_design(conn, 'ORD-A', d.design_id, planner_version='assembly_planner@2aabec6')
    assert not link_order_to_design(conn, 'ORD-없음', d.design_id)
    with pytest.raises(ValueError):
        link_order_to_design(conn, 'ORD-A', 'DSN-없음')
    hist = orders_for_design(conn, d.design_id)
    assert [o['order_id'] for o in hist] == ['ORD-A'] and hist[0]['counts'] == {'PENDING': len(HOUSE['blocks'])}

    add_step_event(conn, 'ORD-A', 1, 'IN_PROGRESS', from_status='PENDING', substep='PICKING')
    add_step_event(conn, 'ORD-A', 1, 'UNKNOWN_INTERRUPTED', from_status='IN_PROGRESS', substep='PLACING', reason='E-stop')
    ev = step_events(conn, 'ORD-A', 1)
    assert [e['to_status'] for e in ev] == ['IN_PROGRESS', 'UNKNOWN_INTERRUPTED']
    with pytest.raises(ValueError):
        add_step_event(conn, 'ORD-A', 1, 'WRONG')
    with pytest.raises(sqlite3.IntegrityError):   # 없는 작업의 이력은 외래키로 막힘
        add_step_event(conn, 'ORD-없음', 1, 'PENDING')


def test_design_with_orders_cannot_vanish(tmp_path):
    """작업이 가리키는 도면은 지울 수 없음 (외래키)"""
    conn = connect(tmp_path / 't.db')
    d = save_design(conn, HOUSE, 'L')
    _state_db_style_order(conn, 'ORD-B')
    link_order_to_design(conn, 'ORD-B', d.design_id)
    with pytest.raises(sqlite3.IntegrityError):
        with conn:
            conn.execute('DELETE FROM designs WHERE design_id = ?', (d.design_id,))
