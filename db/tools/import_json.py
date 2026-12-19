#!/usr/bin/env python3
"""게임 JSON 파일 → DB 저장.

사용:
  python3 db/tools/import_json.py ~/Downloads/block-world-20261216-1430.json --name "예시 집"
  python3 db/tools/import_json.py a.json b.json            # 여러 개 (이름 = 파일 이름)
  python3 db/tools/import_json.py a.json --check            # 저장하지 않고 검사만

종료 코드: 0 = 모두 저장(또는 이미 있음), 1 = 하나라도 형식 오류, 2 = 파일 없음
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # db/ 폴더 (hyeopdong_db 패키지)

from hyeopdong_db import DesignError, connect, db_path, find_by_hash, save_design, validate_game_json  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description='게임 JSON 파일을 DB 에 저장')
    ap.add_argument('files', nargs='+', help='게임에서 저장한 JSON 파일')
    ap.add_argument('--name', help='도면 이름 (생략하면 파일 이름). 파일이 여러 개면 모두 같은 이름')
    ap.add_argument('--author', help='만든 사람')
    ap.add_argument('--parent', help='수정본이면 원래 도면 id (DSN-...)')
    ap.add_argument('--order-algo', default='game-js', help="조립 순서 알고리즘 기록 (기본 'game-js')")
    ap.add_argument('--db', help='DB 파일 경로 (기본: 환경변수 HYEOPDONG_DB 또는 ~/.local/share/hyeopdong1/assembly_state.db)')
    ap.add_argument('--check', action='store_true', help='저장하지 않고 형식 검사만')
    a = ap.parse_args()

    import json
    conn = None if a.check else connect(a.db)
    if conn is not None:
        print(f'DB: {db_path(a.db)}')
    bad = False
    for f in a.files:
        p = Path(f).expanduser()
        if not p.exists():
            print(f'✗ {p}: 파일이 없어요')
            return 2
        text = p.read_text(encoding='utf-8')
        if a.check:
            try:
                errs = validate_game_json(json.loads(text))
            except json.JSONDecodeError as e:
                errs = [f'JSON 문법 오류: {e}']
            print(f'{"✓" if not errs else "✗"} {p.name}' + ''.join(f'\n    - {e}' for e in errs))
            bad |= bool(errs)
            continue
        try:
            r = save_design(conn, text, a.name or p.stem, author=a.author,
                            parent_design_id=a.parent, order_algo=a.order_algo)
        except DesignError as e:
            print(f'✗ {p.name}: 저장 안 함 (형식 오류 {len(e.errors)}개)' + ''.join(f'\n    - {m}' for m in e.errors))
            bad = True
            continue
        if r.created:
            print(f'✓ {p.name} → 저장 {r.design_id}')
        else:
            print(f'= {p.name} → 같은 모양이 이미 있어 저장 안 함 (기존 {r.design_id})')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
