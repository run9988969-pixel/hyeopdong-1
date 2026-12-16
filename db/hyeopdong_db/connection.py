"""DB 파일 열기 + 설정 + 스키마(schema/*.sql) 자동 적용.

- 경로 우선순위: connect(path) 인자 > 환경변수 HYEOPDONG_DB > 기본 경로
- 기본 경로는 state_db.py 와 같은 파일: 도면(designs)과 작업(orders)을 한 파일에 두어야 외래키로 연결된다
- schema/NNN_*.sql 을 번호 순으로, 아직 적용 안 된 것만 적용하고 schema_version 에 기록한다
- connect(path, designs_only=True): 도면 테이블(001)만 만든다 → 게임 저장 폴더 DB 용
  (로봇 작업 테이블 orders·brick_steps·step_events 는 로봇 작업 DB 에만 둔다)
"""

from __future__ import annotations

import os
import re
import sqlite3
from pathlib import Path

from .ids import utc_now

DEFAULT_DB_PATH = Path.home() / '.local' / 'share' / 'hyeopdong1' / 'assembly_state.db'
SCHEMA_DIR = Path(__file__).resolve().parent.parent / 'schema'
DESIGN_SCHEMA_MAX = 1   # 001_designs.sql 까지가 도면 테이블

# state_db.py 가 먼저 만든 orders 에는 없는 칸 → 있으면 건너뛰고 없으면 추가
_EXTRA_COLUMNS = {
    'orders': {
        'design_id': 'TEXT REFERENCES designs(design_id)',
        'planner_version': 'TEXT',
    },
}


def db_path(path: str | Path | None = None) -> str:
    if path is not None:
        p = str(path)
    else:
        p = os.environ.get('HYEOPDONG_DB') or str(DEFAULT_DB_PATH)
    if p != ':memory:':
        p = str(Path(p).expanduser())
        Path(p).parent.mkdir(parents=True, exist_ok=True)
    return p


def schema_files() -> list[tuple[int, Path]]:
    out = []
    for f in sorted(SCHEMA_DIR.glob('*.sql')):
        m = re.match(r'(\d+)_', f.name)
        if m:
            out.append((int(m.group(1)), f))
    return out


def migrate(conn: sqlite3.Connection, max_version: int | None = None) -> list[int]:
    """아직 적용 안 된 schema/*.sql 적용 (max_version 이하만). 적용한 번호 목록을 돌려준다."""
    conn.execute(
        'CREATE TABLE IF NOT EXISTS schema_version ('
        ' version INTEGER PRIMARY KEY, name TEXT NOT NULL, applied_at TEXT NOT NULL)'
    )
    done = {r[0] for r in conn.execute('SELECT version FROM schema_version')}
    applied = []
    for ver, f in schema_files():
        if ver in done or (max_version is not None and ver > max_version):
            continue
        conn.executescript(f.read_text(encoding='utf-8'))
        conn.execute('INSERT INTO schema_version (version, name, applied_at) VALUES (?, ?, ?)',
                     (ver, f.name, utc_now()))
        conn.commit()
        applied.append(ver)
    _ensure_columns(conn)
    return applied


def _ensure_columns(conn: sqlite3.Connection) -> None:
    for table, cols in _EXTRA_COLUMNS.items():
        have = {r[1] for r in conn.execute(f'PRAGMA table_info({table})')}
        if not have:
            continue
        for name, decl in cols.items():
            if name not in have:
                conn.execute(f'ALTER TABLE {table} ADD COLUMN {name} {decl}')
    conn.commit()


def connect(path: str | Path | None = None, *, auto_migrate: bool = True,
            designs_only: bool = False) -> sqlite3.Connection:
    """설정까지 마친 연결을 돌려준다. 결과 행은 sqlite3.Row (이름으로 접근).

    designs_only=True: 새 DB 에 도면 테이블만 만든다 (게임 저장 폴더 DB).
    """
    conn = sqlite3.connect(db_path(path), check_same_thread=False)
    conn.row_factory = sqlite3.Row
    conn.execute('PRAGMA journal_mode=WAL;')     # 게임 저장과 로봇 실행이 동시에 써도 됨
    conn.execute('PRAGMA synchronous=NORMAL;')
    conn.execute('PRAGMA foreign_keys=ON;')      # 외래키 검사 (SQLite 는 기본 꺼짐)
    conn.execute('PRAGMA busy_timeout=5000;')    # 다른 쪽이 쓰는 중이면 5초까지 기다림
    if auto_migrate:
        migrate(conn, DESIGN_SCHEMA_MAX if designs_only else None)
    return conn
