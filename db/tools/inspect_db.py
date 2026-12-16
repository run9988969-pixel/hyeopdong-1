#!/usr/bin/env python3
"""DB 내용 보기.

사용:
  python3 db/tools/inspect_db.py                       # 도면 목록 (최근 50개)
  python3 db/tools/inspect_db.py --name 집              # 이름에 '집' 이 들어간 도면
  python3 db/tools/inspect_db.py --show DSN-...         # 도면 하나: 블록(조립 순서)·위반·조립 이력
  python3 db/tools/inspect_db.py --stats                # 테이블별 줄 수, 스키마 버전
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hyeopdong_db import connect, db_path, get_design, list_designs, orders_for_design  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description='DB 내용 보기')
    ap.add_argument('--db', help='DB 파일 경로')
    ap.add_argument('--name', help='이름 부분 일치')
    ap.add_argument('--ready', choices=['yes', 'no'], help='robot_ready 로 거르기')
    ap.add_argument('--limit', type=int, default=50)
    ap.add_argument('--show', metavar='DESIGN_ID', help='도면 하나 자세히')
    ap.add_argument('--stats', action='store_true', help='테이블별 줄 수')
    a = ap.parse_args()
    conn = connect(a.db, auto_migrate=not Path(db_path(a.db)).exists())   # 보기 전용: 있는 DB 의 구조는 안 바꿈
    print(f'DB: {db_path(a.db)}')

    if a.stats:
        ver = [f"{r['version']}({r['name']})" for r in conn.execute('SELECT * FROM schema_version ORDER BY version')]
        print('스키마:', ', '.join(ver))
        for (t,) in conn.execute("SELECT name FROM sqlite_master WHERE type='table'"
                                 " AND name NOT LIKE 'sqlite_%' ORDER BY rowid"):
            print(f'  {t:18} {conn.execute(f"SELECT COUNT(*) FROM {t}").fetchone()[0]:>6} 줄')
        return 0

    if a.show:
        d = get_design(conn, a.show)
        if d is None:
            print(f'✗ 도면 {a.show} 가 없어요')
            return 1
        print(f"{d['design_id']}  {d['name']}  (만든 사람 {d['author'] or '-'}, 원래 도면 {d['parent_design_id'] or '-'})")
        print(f"  블록 {d['block_count']}개 · 최고 {d['max_layer']}층 · robot_ready {bool(d['robot_ready'])}"
              f" · 순서 알고리즘 {d['order_algo'] or '-'} · 저장 {d['created_at']}")
        print(f"  지문 {d['content_hash']}")
        print('  순서  id  종류   색      x   y  층  높이mm 회전 잡기 누를칸')
        for b in d['blocks']:
            print(f"  {b['game_order'] if b['game_order'] is not None else '-':>4} {b['block_id']:>3}  {b['type']:5} {b['color']:6} "
                  f"{b['x']:>3} {b['y']:>3} {b['layer']:>3} {b['base_mm']:>6.1f} {b['rotation']:>4} {b['grip'] or '-':>4}"
                  f" {len(b['press']) if b['press'] is not None else '-':>4}")
        for v in d['violations']:
            print(f"  ⚠ 블록 {v['block_id']}: {v['message']}")
        hist = orders_for_design(conn, a.show)
        print(f'  조립 이력 {len(hist)}건' + ''.join(
            f"\n    {o['order_id']} {o['status']} {o['counts']} ({o['created_at']})" for o in hist))
        return 0

    rows = list_designs(conn, name=a.name, limit=a.limit,
                        robot_ready=None if a.ready is None else a.ready == 'yes')
    if not rows:
        print('(도면 없음)')
    for r in rows:
        print(f"{r['design_id']}  {r['name'][:24]:24}  블록 {r['block_count']:>3}  {r['max_layer']}층"
              f"  {'로봇가능' if r['robot_ready'] else '로봇불가'}  {r['created_at'][:19]}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
