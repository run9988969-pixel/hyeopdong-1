#!/usr/bin/env python3
"""DB → 게임 JSON 파일 (게임의 'JSON 불러오기' 나 로봇 실행기에 다시 쓸 때).

사용:
  python3 db/tools/export_json.py DSN-20261216-034512-ab12cd -o ~/Downloads/예시집.json
  python3 db/tools/export_json.py DSN-20261216-034512-ab12cd          # 화면에 출력
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hyeopdong_db import connect, db_path, export_game_json  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description='DB 에 저장된 도면을 게임 JSON 으로 꺼내기')
    ap.add_argument('design_id', help='도면 id (DSN-...)')
    ap.add_argument('-o', '--output', help='저장할 파일 (생략하면 화면 출력)')
    ap.add_argument('--db', help='DB 파일 경로')
    a = ap.parse_args()

    conn = connect(a.db, auto_migrate=not Path(db_path(a.db)).exists())   # 보기 전용: 있는 DB 의 구조는 안 바꿈
    text = export_game_json(conn, a.design_id)
    if text is None:
        print(f'✗ 도면 {a.design_id} 가 없어요', file=sys.stderr)
        return 1
    if a.output:
        out = Path(a.output).expanduser()
        out.write_text(text if text.endswith('\n') else text + '\n', encoding='utf-8')
        print(f'✓ {out}')
    else:
        print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
