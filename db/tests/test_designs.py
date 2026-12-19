"""도면 저장 테스트.  실행: python3 -m pytest db/tests -q"""

import copy
import json
import sqlite3
import sys
from pathlib import Path

import pytest

DB_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DB_DIR))

from hyeopdong_db import (  # noqa: E402
    DesignError, connect, design_hash, export_game_json, find_by_hash, get_design, list_designs,
    save_design, validate_game_json,
)

EXAMPLES = DB_DIR.parent / 'block_world' / 'examples'
HOUSE = json.loads((EXAMPLES / 'sample-house.json').read_text(encoding='utf-8'))


@pytest.fixture
def conn(tmp_path):
    c = connect(tmp_path / 'test.db')
    yield c
    c.close()


def test_schema_created_once(tmp_path):
    p = tmp_path / 'a.db'
    c = connect(p)
    vers = [r[0] for r in c.execute('SELECT version FROM schema_version ORDER BY version')]
    assert vers == [1, 2]
    c.close()
    c = connect(p)   # 다시 열어도 중복 적용 안 됨
    assert [r[0] for r in c.execute('SELECT version FROM schema_version')] == [1, 2]


@pytest.mark.parametrize('f', sorted(EXAMPLES.glob('*.json')), ids=lambda p: p.name)
def test_examples_valid_and_saved(conn, f):
    text = f.read_text(encoding='utf-8')
    assert validate_game_json(json.loads(text)) == []
    r = save_design(conn, text, f.stem)
    assert r.created and r.design_id.startswith('DSN-')
    d = get_design(conn, r.design_id)
    assert d['block_count'] == len(json.loads(text)['blocks'])
    assert [b['game_order'] for b in d['blocks']] == list(range(1, d['block_count'] + 1))


def test_duplicate_not_saved(conn):
    a = save_design(conn, HOUSE, '예시 집')
    b = save_design(conn, HOUSE, '예시 집 두 번째')
    assert a.created and not b.created and a.design_id == b.design_id
    assert conn.execute('SELECT COUNT(*) FROM designs').fetchone()[0] == 1


def test_same_shape_different_order_and_ids(conn):
    """놓은 순서(id)·조립 순서(order)·나열 순서가 달라도 같은 모양 → 같은 지문"""
    other = copy.deepcopy(HOUSE)
    other['blocks'].reverse()
    n = len(other['blocks'])
    for i, b in enumerate(other['blocks']):
        b['id'] = 1000 + i
        b['order'] = n - i
        b['grip'] = None
    assert design_hash(other['blocks']) == design_hash(HOUSE['blocks'])
    a = save_design(conn, HOUSE, 'a')
    assert find_by_hash(conn, other) == a.design_id


def test_color_change_is_new_design(conn):
    other = copy.deepcopy(HOUSE)
    other['blocks'][0]['color'] = 'blue' if other['blocks'][0]['color'] != 'blue' else 'red'
    a, b = save_design(conn, HOUSE, 'a'), save_design(conn, other, 'b')
    assert a.created and b.created and a.design_id != b.design_id


def test_parent_design(conn):
    a = save_design(conn, HOUSE, '원본')
    other = copy.deepcopy(HOUSE)
    other['blocks'] = other['blocks'][:-1]
    for b in other['blocks']:
        b.pop('order')
    b = save_design(conn, other, '수정본', parent_design_id=a.design_id)
    assert get_design(conn, b.design_id)['parent_design_id'] == a.design_id
    with pytest.raises(DesignError):
        save_design(conn, HOUSE | {'blocks': other['blocks'][:3]}, 'x', parent_design_id='DSN-없음')


@pytest.mark.parametrize('mutate, expect', [
    (lambda d: d['blocks'][0].update(type='4x2'), '알 수 없는 종류'),
    (lambda d: d['blocks'].__setitem__(0, {**d['blocks'][0], 'type': '3x2', 'rotation': 270}), '회전'),
    (lambda d: d['blocks'][1].update(id=d['blocks'][0]['id']), 'id'),
    (lambda d: d['blocks'][0].update(x=23), '판'),
    (lambda d: d['blocks'][0].update(base_mm=5), '9.5 mm 단위'),
    (lambda d: d['blocks'][0].pop('color'), '없어요'),
    (lambda d: d['blocks'].append({**d['blocks'][0], 'id': 999, 'order': len(d['blocks']) + 1}), '겹쳐요'),
    (lambda d: d['blocks'][0].update(order=99), 'order'),
    (lambda d: d.update(blocks=[]), 'blocks'),
])
def test_invalid_json_rejected(conn, mutate, expect):
    bad = copy.deepcopy(HOUSE)
    mutate(bad)
    with pytest.raises(DesignError) as e:
        save_design(conn, bad, 'bad')
    assert any(expect in m for m in e.value.errors), e.value.errors
    assert conn.execute('SELECT COUNT(*) FROM designs').fetchone()[0] == 0


def test_robot_not_ready_saved_with_violations(conn):
    d = copy.deepcopy(HOUSE)
    d['robot_ready'] = False
    d['violations'] = [{'id': d['blocks'][0]['id'], 'why': ['그리퍼가 들어갈 공간이 없어요']}]
    r = save_design(conn, d, '불가 도면')
    got = get_design(conn, r.design_id)
    assert got['robot_ready'] == 0
    assert got['violations'] == [{'block_id': d['blocks'][0]['id'], 'rule_id': None,
                                  'message': '그리퍼가 들어갈 공간이 없어요'}]
    assert [x['design_id'] for x in list_designs(conn, robot_ready=False)] == [r.design_id]


def test_export_returns_original_text(conn):
    text = (EXAMPLES / 'l-shape.json').read_text(encoding='utf-8')
    r = save_design(conn, text, 'L')
    assert export_game_json(conn, r.design_id) == text


def test_transaction_rolls_back(conn):
    """블록 저장 중간에 실패하면 designs 줄도 남지 않는다 (한 트랜잭션)"""
    last_id = HOUSE['blocks'][-1]['id']
    conn.execute(f"CREATE TEMP TRIGGER boom BEFORE INSERT ON design_blocks WHEN NEW.block_id = {last_id}"
                 " BEGIN SELECT RAISE(ABORT, '강제 실패'); END")
    with pytest.raises(sqlite3.IntegrityError):
        save_design(conn, HOUSE, 'x')
    assert conn.execute('SELECT COUNT(*) FROM designs').fetchone()[0] == 0
    assert conn.execute('SELECT COUNT(*) FROM design_blocks').fetchone()[0] == 0
