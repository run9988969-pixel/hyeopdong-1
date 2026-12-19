#!/usr/bin/env python3
"""게임 'JSON·DB 저장' 버튼을 받는 작은 저장 서버 (내 PC 127.0.0.1 에서만).

게임(block_world/game/index.html)은 브라우저라 PC 파일에 직접 못 쓴다. 버튼을 누르면 게임이
JSON 을 이 서버로 보내고, 서버가 저장 시각 폴더를 만들어 JSON 파일과 DB 를 함께 저장한다.

  db/data/<YYYYMMDD-HHMMSS>/
      ├── block-world-YYYYMMDD-HHMM.json   # 게임이 보낸 JSON 원문 그대로
      └── block_world.db                   # 그 도면 1개가 들어 있는 SQLite DB
                                           #   테이블: designs, design_blocks, design_violations, schema_version

사용:
  python3 db/tools/design_server.py                 # 127.0.0.1:8613 에서 대기 (Ctrl+C 로 종료)
  python3 db/tools/design_server.py --port 8700 --root /다른/폴더

엔드포인트:
  GET  /health        → {"ok": true}
  POST /api/designs   ← {"filename": "...json", "name": "도면 이름(선택)", "game_json": "JSON 문자열"}
                      → 201 {"ok": true, "folder", "json_path", "db_path", "design_id", "content_hash"}
                        422 {"ok": false, "errors": [...]}   형식 오류 (폴더를 만들지 않음)
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

DB_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DB_DIR))

from hyeopdong_db import connect, save_design, validate_game_json  # noqa: E402

DEFAULT_ROOT = DB_DIR / 'data'             # ★ 저장 위치: db/data/<날짜시간>/  (실행할 때 --root 로 바꿀 수 있음)
DEFAULT_PORT = 8613
DB_FILENAME = 'block_world.db'
MAX_BODY = 512 * 1024


def _safe_filename(name: str | None, stamp: str) -> str:
    base = Path(str(name or '')).name                      # 경로(../ 등) 제거
    base = re.sub(r'[^\w.\-가-힣]', '_', base)
    if not base.lower().endswith('.json') or base in ('.json', ''):
        base = f'block-world-{stamp}.json'
    return base


def _new_folder(root: Path, when: datetime | None = None) -> Path:
    """저장 시각 폴더 (같은 초에 또 저장하면 -2, -3 ...)."""
    stamp = (when or datetime.now()).strftime('%Y%m%d-%H%M%S')   # PC 시간 (게임 파일 이름과 같은 기준)
    folder = root / stamp
    n = 2
    while folder.exists():
        folder = root / f'{stamp}-{n}'
        n += 1
    folder.mkdir(parents=True)
    return folder


def save_to_folder(root: Path, game_json: str, filename: str | None = None, name: str | None = None,
                   when: datetime | None = None) -> dict:
    """형식 검사 → 폴더 생성 → JSON 파일 + DB 저장. 형식 오류면 폴더를 만들지 않는다."""
    try:
        data = json.loads(game_json)
    except json.JSONDecodeError as e:
        return {'ok': False, 'errors': [f'JSON 문법 오류: {e}']}
    errs = validate_game_json(data)
    if errs:
        return {'ok': False, 'errors': errs}

    folder = _new_folder(root, when)
    fname = _safe_filename(filename, folder.name)
    json_path = folder / fname
    json_path.write_text(game_json, encoding='utf-8')
    db_file = folder / DB_FILENAME
    conn = connect(db_file, designs_only=True)              # 도면 테이블 4개만 (로봇 작업 테이블 없음)
    try:
        r = save_design(conn, game_json, (name or '').strip() or Path(fname).stem, order_algo='game-js')
        conn.execute('PRAGMA journal_mode=DELETE')           # 보관용: -wal/-shm 없이 .db 파일 하나만 남김
    finally:
        conn.close()
    return {'ok': True, 'folder': str(folder), 'json_path': str(json_path), 'db_path': str(db_file),
            'design_id': r.design_id, 'content_hash': r.content_hash}


def make_handler(root: Path):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'hyeopdong-design-server/1'

        def _send(self, code: int, body: dict) -> None:
            raw = json.dumps(body, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self._cors()
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _cors(self) -> None:
            # 게임을 파일(file://)로 열면 Origin 이 'null' → 모두 허용. 서버는 127.0.0.1 에만 열려 있음
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type')
            self.send_header('Access-Control-Allow-Private-Network', 'true')   # Chrome 사설망 접근 허용

        def do_OPTIONS(self) -> None:   # 브라우저 사전 확인 요청
            self.send_response(204)
            self._cors()
            self.send_header('Content-Length', '0')
            self.end_headers()

        def do_GET(self) -> None:
            if self.path.split('?')[0] == '/health':
                self._send(200, {'ok': True, 'root': str(root)})
            else:
                self._send(404, {'ok': False, 'error': 'not found'})

        def do_POST(self) -> None:
            if self.path.split('?')[0] != '/api/designs':
                return self._send(404, {'ok': False, 'error': 'not found'})
            n = int(self.headers.get('Content-Length') or 0)
            if n <= 0 or n > MAX_BODY:
                return self._send(413, {'ok': False, 'error': f'본문 크기 {n} bytes (최대 {MAX_BODY})'})
            try:
                req = json.loads(self.rfile.read(n).decode('utf-8'))
                gj = req['game_json']
                if not isinstance(gj, str):
                    gj = json.dumps(gj, ensure_ascii=False)
            except (ValueError, KeyError, TypeError) as e:
                return self._send(400, {'ok': False, 'error': f'요청 형식 오류: {e}'})
            try:
                res = save_to_folder(root, gj, req.get('filename'), req.get('name'))
            except Exception as e:   # noqa: BLE001 - 저장 실패 이유를 게임에 돌려줌
                return self._send(500, {'ok': False, 'error': f'저장 실패: {e}'})
            if res['ok']:
                print(f"✓ 저장 {res['folder']}  ({res['design_id']})", flush=True)
                self._send(201, res)
            else:
                print(f"✗ 형식 오류 {len(res['errors'])}개: {res['errors'][0]}", flush=True)
                self._send(422, res)

        def log_message(self, fmt, *args):   # 기본 접속 로그는 숨김
            pass

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description='게임 JSON·DB 저장 서버')
    ap.add_argument('--port', type=int, default=DEFAULT_PORT)
    ap.add_argument('--root', default=str(DEFAULT_ROOT), help='저장 폴더 (기본: db/data)')
    a = ap.parse_args()
    root = Path(a.root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), make_handler(root))
    print(f'저장 서버 http://127.0.0.1:{a.port}  →  {root}/<날짜시간>/   (Ctrl+C 종료)', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
