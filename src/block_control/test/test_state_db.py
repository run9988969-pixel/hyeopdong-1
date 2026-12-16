"""StateDB SQLite WAL · 크래시 복구 · apply_decision 불변식 단위 테스트."""
import sqlite3
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in (REPO / 'src' / 'block_control', REPO / 'src' / 'robot_gateway'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from block_control.state_db import StateDB  # noqa: E402


def _sample_plan(n=3):
    return {
        'version': 1,
        'robot_ready': True,
        'ungrippable': [],
        'violations': [],
        'board': {'cols': 24, 'rows': 24},
        'blocks': [
            {
                'order': i + 1,
                'id': f'blk_{i + 1}',
                'type': '2x2',
                'color': 'red',
                'x': i * 2,
                'y': 20,
                'w': 2,
                'd': 2,
                'layer': 0,
            }
            for i in range(n)
        ],
    }


def test_wal_mode_and_crash_recovery(tmp_path):
    db_file = tmp_path / 'state.db'
    db = StateDB(db_file)
    # WAL 모드 확인
    conn = sqlite3.connect(str(db_file))
    mode = conn.execute('PRAGMA journal_mode;').fetchone()[0]
    conn.close()
    assert mode.lower() == 'wal'

    order = db.create_order({'blocks': []}, _sample_plan(3), order_id='ORD-1')
    oid = order['order_id']
    assert order['status'] == 'QUEUED'
    assert db.queued_count() == 1

    db.set_order_status(oid, 'RUNNING')
    db.mark_step_completed(oid, 1)
    db.mark_step_in_progress(oid, 2, 'PLACING')
    db.close()

    # 프로세스 재기동 시뮬레이션
    db2 = StateDB(db_file)
    rec = db2.recover_on_startup()
    assert rec == {'interrupted_steps': 1, 'aborted_orders': 1}
    assert db2.unresolved_interrupted_count() == 1
    assert db2.get_order(oid)['status'] == 'ABORTED'
    s2 = db2.get_step(oid, 2)
    assert s2['status'] == 'UNKNOWN_INTERRUPTED'
    assert s2['substep'] == 'PLACING'
    assert [b['id'] for b in db2.get_placed_blocks(oid)] == ['blk_1']
    db2.close()


def test_retry_guards_and_regrasp_station_cleared():
    db = StateDB(':memory:')
    oid = db.create_order({'blocks': []}, _sample_plan(2), order_id='ORD-2')['order_id']
    db.set_order_status(oid, 'RUNNING')
    db.mark_step_in_progress(oid, 1, 'REGRASPING')
    db.mark_active_interrupted(oid, reason='estop')

    # 그리퍼 확인 없이 RETRY 거부
    ok, code, _ = db.apply_decision(oid, 1, 'RETRY')
    assert not ok and code == 409

    # REGRASPING 중단은 regrasp_station_cleared 없이 거부
    ok, code, msg = db.apply_decision(oid, 1, 'RETRY', gripper_cleared=True, regrasp_station_cleared=False)
    assert not ok and code == 409 and 'regrasp_station_cleared' in msg

    # 둘 다 확인되면 성공 + attempts+=1 + order ABORTED -> PAUSED
    ok, code, _ = db.apply_decision(oid, 1, 'RETRY', gripper_open_verified=True, regrasp_station_cleared=True)
    assert ok and code == 200
    s1 = db.get_step(oid, 1)
    assert s1['status'] == 'PENDING' and s1['substep'] == 'IDLE' and s1['attempts'] == 1
    assert db.unresolved_interrupted_count(oid) == 0
    assert db.get_order(oid)['status'] == 'PAUSED'
    db.close()


def test_skip_and_paused_decisions():
    db = StateDB(':memory:')
    oid = db.create_order({'blocks': []}, _sample_plan(3), order_id='ORD-3')['order_id']
    db.set_order_status(oid, 'RUNNING')
    db.mark_step_in_progress(oid, 1, 'PICKING')
    db.mark_active_interrupted(oid, reason='fault')

    # SKIP → SKIPPED + ABORTED → PAUSED
    ok, code, _ = db.apply_decision(oid, 1, 'SKIP')
    assert ok and code == 200
    assert db.get_step(oid, 1)['status'] == 'SKIPPED'
    assert db.get_order(oid)['status'] == 'PAUSED'

    # REFILL_DONE on PAUSED order
    ok, code, _ = db.apply_decision(oid, 2, 'REFILL_DONE')
    assert ok and code == 200
    assert db.get_step(oid, 2)['status'] == 'PENDING'
    assert db.get_step(oid, 2)['substep'] == 'IDLE'

    # VERIFY_RETRY sets substep='VERIFYING'
    ok, code, _ = db.apply_decision(oid, 2, 'VERIFY_RETRY')
    assert ok and code == 200
    assert db.get_step(oid, 2)['status'] == 'PENDING'
    assert db.get_step(oid, 2)['substep'] == 'VERIFYING'

    # VERIFY_SKIP sets status='SKIPPED'
    ok, code, _ = db.apply_decision(oid, 2, 'VERIFY_SKIP')
    assert ok and code == 200
    assert db.get_step(oid, 2)['status'] == 'SKIPPED'
    assert db.get_next_pending_step(oid)['step_order'] == 3
    db.close()
