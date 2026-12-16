"""SQLite WAL 영구 상태 저장소 (주문 큐 · 브릭 단계 · 크래시/중단 복구 결정).

스레드 안전(RLock)하며 프로세스 크래시 후 재기동 시 recover_on_startup()으로
IN_PROGRESS -> UNKNOWN_INTERRUPTED, RUNNING -> ABORTED 전이를 보장한다.
"""
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
import threading
from typing import Any, Dict, List, Optional, Tuple
import uuid

DEFAULT_DB_PATH = Path.home() / '.local' / 'share' / 'hyeopdong1' / 'assembly_state.db'

ORDER_STATUSES = frozenset({
    'QUEUED', 'RUNNING', 'PAUSED', 'WAITING_PICKUP', 'DONE', 'CANCELLED', 'ABORTED',
})
STEP_STATUSES = frozenset({
    'PENDING', 'IN_PROGRESS', 'COMPLETED', 'UNKNOWN_INTERRUPTED', 'SKIPPED',
})
SUBSTEPS = frozenset({
    'IDLE', 'PICKING', 'REGRASPING', 'TRANSPORT', 'PLACING', 'VERIFYING',
})


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ')


class StateDB:
    """조립 주문 및 브릭별 진행 상태의 SQLite WAL 영속 저장소."""

    def __init__(self, db_path: Optional[str | Path] = None):
        if db_path is None:
            self.path = str(DEFAULT_DB_PATH)
        else:
            self.path = str(db_path)

        if self.path != ':memory:':
            Path(self.path).expanduser().parent.mkdir(parents=True, exist_ok=True)
            self.path = str(Path(self.path).expanduser())

        self._lock = threading.RLock()
        self._conn = sqlite3.connect(self.path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._init_schema()

    def _init_schema(self) -> None:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute('PRAGMA journal_mode=WAL;')
            cur.execute('PRAGMA synchronous=NORMAL;')
            cur.execute('PRAGMA foreign_keys=ON;')
            cur.executescript(
                """
                CREATE TABLE IF NOT EXISTS orders (
                    order_id TEXT PRIMARY KEY,
                    status TEXT NOT NULL CHECK(status IN (
                        'QUEUED','RUNNING','PAUSED','WAITING_PICKUP','DONE','CANCELLED','ABORTED'
                    )),
                    map_json TEXT NOT NULL,
                    plan_json TEXT NOT NULL,
                    total_steps INTEGER NOT NULL DEFAULT 0,
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL,
                    last_error TEXT
                );

                CREATE TABLE IF NOT EXISTS brick_steps (
                    order_id TEXT NOT NULL REFERENCES orders(order_id) ON DELETE CASCADE,
                    step_order INTEGER NOT NULL,
                    block_id TEXT NOT NULL,
                    block_json TEXT NOT NULL,
                    status TEXT NOT NULL CHECK(status IN (
                        'PENDING','IN_PROGRESS','COMPLETED','UNKNOWN_INTERRUPTED','SKIPPED'
                    )),
                    substep TEXT NOT NULL DEFAULT 'IDLE' CHECK(substep IN (
                        'IDLE','PICKING','REGRASPING','TRANSPORT','PLACING','VERIFYING'
                    )),
                    attempts INTEGER NOT NULL DEFAULT 0,
                    reason TEXT,
                    updated_at TEXT NOT NULL,
                    PRIMARY KEY (order_id, step_order)
                );

                CREATE INDEX IF NOT EXISTS idx_orders_status ON orders(status);
                CREATE INDEX IF NOT EXISTS idx_steps_status ON brick_steps(order_id, status);
                """
            )
            self._conn.commit()

    def close(self) -> None:
        with self._lock:
            try:
                self._conn.close()
            except Exception:
                pass

    # ---- 크래시 복구 --------------------------------------------------------
    def recover_on_startup(self) -> Dict[str, int]:
        """기동 시 비정상 종료 흔적을 UNKNOWN_INTERRUPTED / ABORTED로 안전 전환한다."""
        now = _utc_now()
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                UPDATE brick_steps
                SET status = 'UNKNOWN_INTERRUPTED',
                    reason = COALESCE(reason, 'process_crash_recovery'),
                    updated_at = ?
                WHERE status = 'IN_PROGRESS'
                """,
                (now,),
            )
            interrupted_steps = cur.rowcount

            cur.execute(
                """
                UPDATE orders
                SET status = 'ABORTED',
                    last_error = COALESCE(last_error, 'process_crash_recovery'),
                    updated_at = ?
                WHERE status = 'RUNNING'
                """,
                (now,),
            )
            aborted_orders = cur.rowcount
            self._conn.commit()
            return {
                'interrupted_steps': int(interrupted_steps),
                'aborted_orders': int(aborted_orders),
            }

    # ---- 주문 CRUD ----------------------------------------------------------
    def create_order(
        self,
        map_design: Dict[str, Any],
        plan: Dict[str, Any],
        order_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        oid = str(order_id or f"ORD-{datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S')}-{uuid.uuid4().hex[:6]}")
        blocks = list(plan.get('blocks') or [])
        now = _utc_now()
        map_str = json.dumps(map_design, ensure_ascii=False)
        plan_str = json.dumps(plan, ensure_ascii=False)

        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                INSERT INTO orders (order_id, status, map_json, plan_json, total_steps, created_at, updated_at, last_error)
                VALUES (?, 'QUEUED', ?, ?, ?, ?, ?, NULL)
                """,
                (oid, map_str, plan_str, len(blocks), now, now),
            )
            for idx, blk in enumerate(blocks):
                step_order = int(blk.get('order', idx + 1))
                block_id = str(blk.get('id', f'blk_{step_order}'))
                cur.execute(
                    """
                    INSERT INTO brick_steps
                        (order_id, step_order, block_id, block_json, status, substep, attempts, reason, updated_at)
                    VALUES (?, ?, ?, ?, 'PENDING', 'IDLE', 0, NULL, ?)
                    """,
                    (oid, step_order, block_id, json.dumps(blk, ensure_ascii=False), now),
                )
            self._conn.commit()
        return self.get_order(oid)  # type: ignore[return-value]

    def _row_to_step(self, row: sqlite3.Row) -> Dict[str, Any]:
        return {
            'order_id': row['order_id'],
            'step_order': int(row['step_order']),
            'block_id': row['block_id'],
            'block': json.loads(row['block_json']),
            'status': row['status'],
            'substep': row['substep'],
            'attempts': int(row['attempts']),
            'reason': row['reason'],
            'updated_at': row['updated_at'],
        }

    def _row_to_order(self, row: sqlite3.Row, include_details: bool = True) -> Dict[str, Any]:
        oid = row['order_id']
        cur = self._conn.cursor()
        counts_rows = cur.execute(
            'SELECT status, COUNT(*) AS c FROM brick_steps WHERE order_id = ? GROUP BY status',
            (oid,),
        ).fetchall()
        counts = {r['status']: int(r['c']) for r in counts_rows}
        out: Dict[str, Any] = {
            'order_id': oid,
            'status': row['status'],
            'total_steps': int(row['total_steps']),
            'completed_count': counts.get('COMPLETED', 0),
            'skipped_count': counts.get('SKIPPED', 0),
            'interrupted_count': counts.get('UNKNOWN_INTERRUPTED', 0),
            'pending_count': counts.get('PENDING', 0),
            'in_progress_count': counts.get('IN_PROGRESS', 0),
            'created_at': row['created_at'],
            'updated_at': row['updated_at'],
            'last_error': row['last_error'],
        }
        if include_details:
            out['map_design'] = json.loads(row['map_json'])
            out['plan'] = json.loads(row['plan_json'])
            step_rows = cur.execute(
                'SELECT * FROM brick_steps WHERE order_id = ? ORDER BY step_order ASC',
                (oid,),
            ).fetchall()
            out['steps'] = [self._row_to_step(r) for r in step_rows]
        return out

    def get_order(self, order_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            row = self._conn.execute(
                'SELECT * FROM orders WHERE order_id = ?',
                (order_id,),
            ).fetchone()
            if row is None:
                return None
            return self._row_to_order(row, include_details=True)

    def list_orders(self, status: Optional[str] = None, limit: int = 100) -> List[Dict[str, Any]]:
        with self._lock:
            if status is not None:
                rows = self._conn.execute(
                    'SELECT * FROM orders WHERE status = ? ORDER BY created_at ASC, rowid ASC LIMIT ?',
                    (status, int(limit)),
                ).fetchall()
            else:
                rows = self._conn.execute(
                    'SELECT * FROM orders ORDER BY created_at ASC, rowid ASC LIMIT ?',
                    (int(limit),),
                ).fetchall()
            return [self._row_to_order(r, include_details=False) for r in rows]

    def set_order_status(self, order_id: str, status: str, last_error: Optional[str] = None) -> bool:
        if status not in ORDER_STATUSES:
            raise ValueError(f'잘못된 주문 상태: {status}')
        now = _utc_now()
        with self._lock:
            if last_error is not None:
                cur = self._conn.execute(
                    'UPDATE orders SET status = ?, last_error = ?, updated_at = ? WHERE order_id = ?',
                    (status, str(last_error), now, order_id),
                )
            else:
                cur = self._conn.execute(
                    'UPDATE orders SET status = ?, updated_at = ? WHERE order_id = ?',
                    (status, now, order_id),
                )
            if status == 'CANCELLED':
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'SKIPPED', reason = 'order_cancelled', updated_at = ?
                    WHERE order_id = ? AND status IN ('UNKNOWN_INTERRUPTED', 'IN_PROGRESS')
                    """,
                    (now, order_id),
                )
            self._conn.commit()
            return cur.rowcount > 0

    def queued_count(self) -> int:
        with self._lock:
            row = self._conn.execute(
                "SELECT COUNT(*) AS c FROM orders WHERE status = 'QUEUED'"
            ).fetchone()
            return int(row['c']) if row is not None else 0

    # ---- 브릭 단계 상태 관리 ------------------------------------------------
    def unresolved_interrupted_count(self, order_id: Optional[str] = None) -> int:
        with self._lock:
            if order_id is not None:
                row = self._conn.execute(
                    "SELECT COUNT(*) AS c FROM brick_steps WHERE order_id = ? AND status = 'UNKNOWN_INTERRUPTED'",
                    (order_id,),
                ).fetchone()
            else:
                row = self._conn.execute(
                    """
                    SELECT COUNT(*) AS c
                    FROM brick_steps s
                    JOIN orders o ON o.order_id = s.order_id
                    WHERE s.status = 'UNKNOWN_INTERRUPTED' AND o.status != 'CANCELLED'
                    """
                ).fetchone()
            return int(row['c']) if row is not None else 0

    def get_interrupted_steps(self, order_id: Optional[str] = None) -> List[Dict[str, Any]]:
        with self._lock:
            if order_id is not None:
                rows = self._conn.execute(
                    """
                    SELECT * FROM brick_steps
                    WHERE order_id = ? AND status = 'UNKNOWN_INTERRUPTED'
                    ORDER BY step_order ASC
                    """,
                    (order_id,),
                ).fetchall()
            else:
                rows = self._conn.execute(
                    """
                    SELECT s.*
                    FROM brick_steps s
                    JOIN orders o ON o.order_id = s.order_id
                    WHERE s.status = 'UNKNOWN_INTERRUPTED' AND o.status != 'CANCELLED'
                    ORDER BY s.updated_at ASC, s.step_order ASC
                    """
                ).fetchall()
            return [self._row_to_step(r) for r in rows]

    def get_step(self, order_id: str, step_order: int) -> Optional[Dict[str, Any]]:
        with self._lock:
            row = self._conn.execute(
                'SELECT * FROM brick_steps WHERE order_id = ? AND step_order = ?',
                (order_id, int(step_order)),
            ).fetchone()
            return None if row is None else self._row_to_step(row)

    def get_next_pending_step(self, order_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            row = self._conn.execute(
                """
                SELECT * FROM brick_steps
                WHERE order_id = ? AND status = 'PENDING'
                ORDER BY step_order ASC
                LIMIT 1
                """,
                (order_id,),
            ).fetchone()
            return None if row is None else self._row_to_step(row)

    def get_placed_blocks(self, order_id: str) -> List[Dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                """
                SELECT block_json FROM brick_steps
                WHERE order_id = ? AND status = 'COMPLETED'
                ORDER BY step_order ASC
                """,
                (order_id,),
            ).fetchall()
            return [json.loads(r['block_json']) for r in rows]

    def delete_order(self, order_id: str) -> bool:
        """주문을 삭제한다(ON DELETE CASCADE로 brick_steps 함께 삭제). 삭제 시 True."""
        with self._lock:
            cur = self._conn.execute(
                "DELETE FROM orders WHERE order_id = ? AND status != 'RUNNING'",
                (order_id,),
            )
            self._conn.commit()
            return cur.rowcount > 0

    def prune_orders(self, statuses=('CANCELLED', 'DONE')) -> int:
        """지정 상태(기본: CANCELLED, DONE)의 주문 내역을 일괄 삭제한다."""
        valid = [s for s in statuses if s in ORDER_STATUSES and s != 'RUNNING']
        if not valid:
            return 0
        placeholders = ','.join('?' for _ in valid)
        with self._lock:
            cur = self._conn.execute(
                f"DELETE FROM orders WHERE status IN ({placeholders})",
                tuple(valid),
            )
            self._conn.commit()
            return int(cur.rowcount)

    def mark_step_in_progress(self, order_id: str, step_order: int, substep: str) -> None:
        if substep not in SUBSTEPS:
            raise ValueError(f'잘못된 substep: {substep}')
        now = _utc_now()
        with self._lock:
            self._conn.execute(
                """
                UPDATE brick_steps
                SET status = 'IN_PROGRESS', substep = ?, updated_at = ?
                WHERE order_id = ? AND step_order = ?
                """,
                (substep, now, order_id, int(step_order)),
            )
            self._conn.commit()

    def mark_step_completed(self, order_id: str, step_order: int) -> None:
        now = _utc_now()
        with self._lock:
            self._conn.execute(
                """
                UPDATE brick_steps
                SET status = 'COMPLETED', substep = 'IDLE', reason = NULL, updated_at = ?
                WHERE order_id = ? AND step_order = ?
                """,
                (now, order_id, int(step_order)),
            )
            self._conn.commit()

    def retry_step_after_discard(self, order_id: str, step_order: int, reason: Optional[str] = None) -> None:
        """끼움 실패 블록을 버린 뒤 같은 단계를 처음(집기)부터 다시: PENDING · IDLE · attempts + 1."""
        now = _utc_now()
        with self._lock:
            self._conn.execute(
                """
                UPDATE brick_steps
                SET status = 'PENDING', substep = 'IDLE', attempts = attempts + 1, reason = ?, updated_at = ?
                WHERE order_id = ? AND step_order = ?
                """,
                (reason, now, order_id, int(step_order)),
            )
            self._conn.commit()

    def reset_step_for_pause(
        self,
        order_id: str,
        step_order: int,
        *,
        substep: str = 'IDLE',
        reason: Optional[str] = None,
    ) -> None:
        """PAUSED_REFILL / PAUSED_VERIFY 진입 시 현재 단계를 PENDING으로 되돌리고 주문을 PAUSED로 마킹."""
        if substep not in SUBSTEPS:
            raise ValueError(f'잘못된 substep: {substep}')
        now = _utc_now()
        with self._lock:
            self._conn.execute(
                """
                UPDATE brick_steps
                SET status = 'PENDING', substep = ?, reason = ?, updated_at = ?
                WHERE order_id = ? AND step_order = ?
                """,
                (substep, reason, now, order_id, int(step_order)),
            )
            self._conn.execute(
                """
                UPDATE orders
                SET status = 'PAUSED', last_error = ?, updated_at = ?
                WHERE order_id = ?
                """,
                (reason, now, order_id),
            )
            self._conn.commit()

    def mark_active_interrupted(
        self,
        order_id: Optional[str] = None,
        reason: Optional[str] = None,
    ) -> List[Dict[str, Any]]:
        """실행 중이던 단계를 UNKNOWN_INTERRUPTED, 주문을 ABORTED로 전환한다."""
        now = _utc_now()
        msg = reason or 'interrupted'
        with self._lock:
            if order_id is not None:
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'UNKNOWN_INTERRUPTED', reason = ?, updated_at = ?
                    WHERE order_id = ? AND status = 'IN_PROGRESS'
                    """,
                    (msg, now, order_id),
                )
                self._conn.execute(
                    """
                    UPDATE orders
                    SET status = 'ABORTED', last_error = ?, updated_at = ?
                    WHERE order_id = ? AND status = 'RUNNING'
                    """,
                    (msg, now, order_id),
                )
            else:
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'UNKNOWN_INTERRUPTED', reason = ?, updated_at = ?
                    WHERE status = 'IN_PROGRESS'
                    """,
                    (msg, now),
                )
                self._conn.execute(
                    """
                    UPDATE orders
                    SET status = 'ABORTED', last_error = ?, updated_at = ?
                    WHERE status = 'RUNNING'
                    """,
                    (msg, now),
                )
            self._conn.commit()
            return self.get_interrupted_steps(order_id=order_id)

    # ---- 작업자 복구/보충/검증 결정 -----------------------------------------
    def apply_decision(
        self,
        order_id: str,
        step_order: int,
        action: str,
        *,
        gripper_cleared: bool = False,
        regrasp_station_cleared: bool = False,
        gripper_open_verified: bool = False,
    ) -> Tuple[bool, int, str]:
        act = str(action or '').strip().upper()
        now = _utc_now()
        with self._lock:
            order_row = self._conn.execute(
                'SELECT * FROM orders WHERE order_id = ?',
                (order_id,),
            ).fetchone()
            if order_row is None:
                return False, 404, f'주문을 찾을 수 없습니다: {order_id}'

            step_row = self._conn.execute(
                'SELECT * FROM brick_steps WHERE order_id = ? AND step_order = ?',
                (order_id, int(step_order)),
            ).fetchone()
            if step_row is None:
                return False, 404, f'단계를 찾을 수 없습니다: {order_id}#{step_order}'

            order_status = order_row['status']
            step_status = step_row['status']
            step_substep = step_row['substep']

            if act == 'RETRY':
                if step_status != 'UNKNOWN_INTERRUPTED':
                    return False, 409, f'RETRY는 UNKNOWN_INTERRUPTED 단계에서만 허용됩니다 (현재: {step_status})'
                if not (gripper_open_verified or gripper_cleared):
                    return False, 409, 'RETRY 전 그리퍼 열림 확인(gripper_open_verified) 또는 비움 확인(gripper_cleared)이 필요합니다'
                if step_substep == 'REGRASPING' and not regrasp_station_cleared:
                    return False, 409, 'REGRASPING 중단 복구에는 regrasp_station_cleared=True 확인이 필요합니다'

                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'PENDING', substep = 'IDLE', attempts = attempts + 1,
                        reason = NULL, updated_at = ?
                    WHERE order_id = ? AND step_order = ?
                    """,
                    (now, order_id, int(step_order)),
                )
                self._maybe_transition_aborted_to_paused(order_id, now)
                self._conn.commit()
                return True, 200, f'단계 #{step_order} RETRY 적용됨'

            if act == 'SKIP':
                if step_status != 'UNKNOWN_INTERRUPTED':
                    return False, 409, f'SKIP은 UNKNOWN_INTERRUPTED 단계에서만 허용됩니다 (현재: {step_status})'
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'SKIPPED', substep = 'IDLE', reason = 'operator_skip', updated_at = ?
                    WHERE order_id = ? AND step_order = ?
                    """,
                    (now, order_id, int(step_order)),
                )
                self._maybe_transition_aborted_to_paused(order_id, now)
                self._conn.commit()
                return True, 200, f'단계 #{step_order} SKIP 적용됨'

            if act == 'REFILL_DONE':
                if order_status != 'PAUSED':
                    return False, 409, f'REFILL_DONE은 PAUSED 주문에서만 허용됩니다 (현재: {order_status})'
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'PENDING', substep = 'IDLE', reason = NULL, updated_at = ?
                    WHERE order_id = ? AND step_order = ?
                    """,
                    (now, order_id, int(step_order)),
                )
                self._conn.commit()
                return True, 200, f'단계 #{step_order} REFILL_DONE 적용됨'

            if act == 'VERIFY_RETRY':
                if order_status != 'PAUSED':
                    return False, 409, f'VERIFY_RETRY는 PAUSED 주문에서만 허용됩니다 (현재: {order_status})'
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'PENDING', substep = 'VERIFYING', reason = NULL, updated_at = ?
                    WHERE order_id = ? AND step_order = ?
                    """,
                    (now, order_id, int(step_order)),
                )
                self._conn.commit()
                return True, 200, f'단계 #{step_order} VERIFY_RETRY 적용됨'

            if act == 'VERIFY_SKIP':
                if order_status != 'PAUSED':
                    return False, 409, f'VERIFY_SKIP은 PAUSED 주문에서만 허용됩니다 (현재: {order_status})'
                self._conn.execute(
                    """
                    UPDATE brick_steps
                    SET status = 'SKIPPED', substep = 'IDLE', reason = 'operator_verify_skip', updated_at = ?
                    WHERE order_id = ? AND step_order = ?
                    """,
                    (now, order_id, int(step_order)),
                )
                self._conn.commit()
                return True, 200, f'단계 #{step_order} VERIFY_SKIP 적용됨'

            return False, 400, f'지원하지 않는 결정 액션: {action}'

    def _maybe_transition_aborted_to_paused(self, order_id: str, now: str) -> None:
        rem = self._conn.execute(
            "SELECT COUNT(*) AS c FROM brick_steps WHERE order_id = ? AND status = 'UNKNOWN_INTERRUPTED'",
            (order_id,),
        ).fetchone()
        if rem is not None and int(rem['c']) == 0:
            self._conn.execute(
                """
                UPDATE orders
                SET status = 'PAUSED', updated_at = ?
                WHERE order_id = ? AND status = 'ABORTED'
                """,
                (now, order_id),
            )
