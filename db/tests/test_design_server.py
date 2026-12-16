"""저장 서버 테스트: 버튼 한 번 → 날짜시간 폴더에 JSON + DB."""

import json
import sys
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

DB_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DB_DIR))
sys.path.insert(0, str(DB_DIR / 'tools'))

from design_server import DB_FILENAME, make_handler, save_to_folder  # noqa: E402
from hyeopdong_db import connect, get_design  # noqa: E402

EX = DB_DIR.parent / 'block_world' / 'examples' / 'l-shape.json'


def test_folder_has_json_and_db(tmp_path):
    text = EX.read_text(encoding='utf-8')
    r = save_to_folder(tmp_path, text, 'block-world-20261216-1430.json')
    folder = Path(r['folder'])
    assert folder.parent == tmp_path and len(folder.name) >= 15          # YYYYMMDD-HHMMSS
    assert (folder / 'block-world-20261216-1430.json').read_text(encoding='utf-8') == text
    d = get_design(connect(folder / DB_FILENAME), r['design_id'])
    assert d['name'] == 'block-world-20261216-1430' and d['block_count'] == 6


def test_same_second_gets_new_folder_and_bad_path_cleaned(tmp_path):
    text = EX.read_text(encoding='utf-8')
    a = save_to_folder(tmp_path, text, '../../evil.json')
    b = save_to_folder(tmp_path, text, None)
    assert a['folder'] != b['folder']
    assert Path(a['json_path']).parent == Path(a['folder'])              # 폴더 밖으로 못 나감
    assert Path(b['json_path']).name.startswith('block-world-')


def test_invalid_makes_no_folder(tmp_path):
    d = json.loads(EX.read_text(encoding='utf-8'))
    d['blocks'][0]['rotation'] = 270
    r = save_to_folder(tmp_path, json.dumps(d))
    assert not r['ok'] and r['errors'] and list(tmp_path.iterdir()) == []


@pytest.fixture
def server(tmp_path):
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(tmp_path))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f'http://127.0.0.1:{srv.server_address[1]}', tmp_path
    srv.shutdown()
    srv.server_close()


def _post(url, body):
    req = urllib.request.Request(url, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req) as r:
            return r.status, json.loads(r.read()), r.headers
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read()), e.headers


def test_http(server):
    url, root = server
    code, body, headers = _post(url + '/api/designs', {'filename': 'a.json', 'game_json': EX.read_text(encoding='utf-8')})
    assert code == 201 and body['ok'] and headers['Access-Control-Allow-Origin'] == '*'
    assert sorted(p.name for p in Path(body['folder']).iterdir()) == ['a.json', DB_FILENAME]
    code, body, _ = _post(url + '/api/designs', {'game_json': '{"blocks": []}'})
    assert code == 422 and not body['ok']
    code, _, _ = _post(url + '/api/designs', {'nope': 1})
    assert code == 400


def _tables(db):
    import sqlite3
    c = sqlite3.connect(db)
    try:
        return sorted(r[0] for r in c.execute("SELECT name FROM sqlite_master WHERE type='table'"))
    finally:
        c.close()


def test_folder_db_has_only_design_tables(tmp_path):
    """폴더 DB 에는 도면 테이블 4개만, -wal/-shm 없이 .db 파일 하나"""
    import subprocess
    r = save_to_folder(tmp_path, EX.read_text(encoding='utf-8'), 'a.json')
    db = Path(r['db_path'])
    want = ['design_blocks', 'design_violations', 'designs', 'schema_version']
    assert _tables(db) == want
    assert sorted(p.name for p in db.parent.iterdir()) == ['a.json', DB_FILENAME]
    # 보기 도구로 열어도 로봇 작업 테이블이 생기지 않음
    for cmd in (['inspect_db.py', '--stats'], ['inspect_db.py', '--show', r['design_id']],
                ['export_json.py', r['design_id']]):
        out = subprocess.run([sys.executable, str(DB_DIR / 'tools' / cmd[0]), '--db', str(db), *cmd[1:]],
                             capture_output=True, text=True)
        assert out.returncode == 0, out.stderr
    assert _tables(db) == want
