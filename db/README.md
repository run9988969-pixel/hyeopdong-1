서버 켜기 python3 
db/tools/design_server.py

json파일 db저장 
python3 db/tools/import_json.py ~/Downloads/block-world-20261216-1251.json --name "예시 집" --db db/data/모음.db

# db — 블록 월드 도면·조립 기록 DB (SQLite)

게임(`block_world/game/index.html`)에서 만든 **도면(JSON)** 을 보관하고,
로봇 **조립 작업 기록**과 연결하는 DB 입니다. 파이썬 표준 라이브러리(`sqlite3`)만 씁니다.

```
게임 [JSON·DB 저장] 버튼 한 번
  ├─▶ ~/Downloads/block-world-….json                       (브라우저 다운로드, 예전과 같음)
  └─▶ db/tools/design_server.py (켜 둔 저장 서버)
        └─▶ db/data/<YYYYMMDD-HHMMSS>/
               ├── block-world-….json   (같은 JSON 원문)
               └── block_world.db       (그 도면이 들어 있는 SQLite DB, 도면 테이블 4개만)

예전 JSON 파일을 넣을 때:  python3 db/tools/import_json.py <파일>  ─┐
                                                                    ▼
                 designs ◀── design_blocks / design_violations      (1단계: 지금 구현)
                    │ design_id
                    ▼
                 orders ──▶ brick_steps ──▶ step_events             (작업 테이블: 구조만, 본체는 state_db.py)
```

---

## 1. 폴더 구조

```
db/
├── README.md              # 이 문서
├── COLCON_IGNORE          # ROS colcon 빌드에서 제외 (block_world 와 같은 방식)
├── .gitignore             # DB 파일(*.db, *.db-wal, *.db-shm)은 커밋하지 않음
├── schema/                # 테이블 정의 (SQL)
│   ├── 001_designs.sql    #   도면: designs, design_blocks, design_violations
│   └── 002_orders.sql     #   작업: orders, brick_steps (state_db.py 와 같은 구조 + 2칸), step_events
├── hyeopdong_db/          # 파이썬 패키지 (다른 코드는 이것만 import)
│   ├── __init__.py        #   공개 함수 모음
│   ├── connection.py      #   DB 열기, 설정, schema 자동 적용
│   ├── ids.py             #   id·시각 문자열 만들기
│   ├── hashing.py         #   도면 지문(같은 모양 판별)
│   ├── designs.py         #   도면 검사·저장·조회·내보내기
│   └── orders.py          #   작업↔도면 연결, 블록 진행 이력
├── tools/                 # 터미널에서 실행하는 도구
│   ├── design_server.py   #   게임 저장 버튼을 받는 저장 서버 (JSON + DB 를 날짜시간 폴더에)
│   ├── import_json.py     #   게임 JSON 파일 → DB
│   ├── export_json.py     #   DB → 게임 JSON 파일
│   └── inspect_db.py      #   목록·자세히·통계 보기
├── tests/                 # pytest 테스트 (임시 DB 사용, 실제 DB 안 건드림)
│   ├── test_designs.py
│   ├── test_orders.py
│   └── test_design_server.py
└── data/                  # 저장 데이터 (git 제외)
    ├── 20261216-143012/   #   게임 저장 버튼을 누를 때마다 생기는 날짜시간 폴더 (서버가 자동 생성)
    │   ├── block-world-20261216-1430.json
    │   └── block_world.db
    └── dev.db             #   (선택) 연습용 DB
```

---

## 2. 터미널 실행 방법

모든 명령은 **저장소 맨 위 폴더**(`hyeopdong-1/`)에서 실행합니다. 설치할 것은 없습니다 (Python 3.10+, SQLite 3.38+).

### DB 파일 위치
| 우선순위 | 방법 | 예 |
|---|---|---|
| 1 | 명령마다 `--db 경로` | `--db db/data/dev.db` |
| 2 | 환경변수 `HYEOPDONG_DB` | `export HYEOPDONG_DB=db/data/dev.db` |
| 3 | 기본 경로 | `~/.local/share/hyeopdong1/assembly_state.db` (로봇 `state_db.py` 와 같은 파일) |

> 연습할 때는 `export HYEOPDONG_DB=db/data/dev.db` 로 시험용 파일을 쓰세요. 기본 경로는 로봇 작업 기록과 같은 파일입니다.
> DB 파일이 없으면 처음 실행할 때 자동으로 만들어집니다.

### 게임에서 버튼 한 번으로 JSON + DB 저장 (주로 쓰는 방법)

> **통합 실행(`cell_bringup.launch.py`, `:8610`) 사용 시**: `client_web(:8610)`에 `POST /api/designs`가 통합되어 있으므로 별도로 `design_server.py(:8613)`를 띄우지 않아도 `http://localhost:8610`에서 바로 `db/data/`에 저장됩니다. 아래 `:8613` 서버는 게임 HTML을 로컬 파일(`file://`)로 직접 열었을 때의 단독/폴백 용도입니다.

1) (`file://` 단독 실행 시) 저장 서버를 켜 둡니다 (터미널 하나를 이 용도로 둠, 끝낼 때 Ctrl+C):
```bash
python3 db/tools/design_server.py
```
2) 게임(`block_world/game/index.html`)을 브라우저로 열고 **JSON 보기 → [JSON·DB 저장]** 을 누릅니다.
3) 화면 아래 알림을 확인합니다.
   - `JSON 파일 저장 · DB 저장: db/data/20261216-143012/` → 둘 다 저장됨
   - `DB 서버가 꺼져 있어요` → JSON 파일만 저장됨 (1번을 켜고 다시 누르세요)
   - `DB 저장 안 됨 (형식 오류 …)` → 폴더를 만들지 않음

- 저장 위치: `db/data/<저장 날짜시간>/` 안에 **JSON 파일**과 **`block_world.db`**. 누를 때마다 새 폴더가 생깁니다 (같은 초에 두 번 누르면 `-2`).
- 저장 서버는 내 PC(`127.0.0.1:8613`)에서만 접속됩니다. 다른 폴더나 포트: `--root 폴더`, `--port 번호`
- 폴더 DB 에는 **도면 테이블 4개만** 있습니다: `designs`, `design_blocks`, `design_violations`, `schema_version`.
  로봇 작업 테이블(`orders`, `brick_steps`, `step_events`)은 넣지 않습니다 — 로봇 작업 DB(기본 경로)에만 둡니다.
  `.db` 파일 하나만 남도록 저장합니다 (`-wal`, `-shm` 파일 없음).
- 폴더 안 DB 보기: `python3 db/tools/inspect_db.py --db db/data/20261216-143012/block_world.db --show DSN-…`
- 게임을 Claude 화면(아티팩트)에서 열면 브라우저 보안 때문에 내 PC 서버에 못 보낼 수 있습니다 → 파일로 연 게임에서 쓰세요.

### 도면 저장 (게임 JSON 파일 → DB, 예전 파일을 넣을 때)
```bash
python3 db/tools/import_json.py ~/Downloads/block-world-20261216-1430.json --name "예시 집" --author 홍길동
```
```bash
python3 db/tools/import_json.py block_world/examples/*.json
```
```bash
python3 db/tools/import_json.py 작품.json --check
```
- 이름(`--name`)을 생략하면 파일 이름을 씁니다.
- 수정본이면 `--parent DSN-…` 로 원래 도면을 적습니다.
- `--check` 는 저장하지 않고 형식 검사만 합니다.
- 출력: `✓ 저장 DSN-…` / `= 같은 모양이 이미 있어 저장 안 함 (기존 DSN-…)` / `✗ 저장 안 함 (형식 오류)`
- 종료 코드: 0 성공 · 1 형식 오류 · 2 파일 없음

### 보기
```bash
python3 db/tools/inspect_db.py
```
```bash
python3 db/tools/inspect_db.py --name 집 --ready yes
```
```bash
python3 db/tools/inspect_db.py --show DSN-20261216-033206-c6cf60
```
```bash
python3 db/tools/inspect_db.py --stats
```
- 기본: 최근 도면 50개 목록 / `--show`: 블록(조립 순서)·위반·조립 이력 / `--stats`: 테이블별 줄 수와 스키마 버전

### 꺼내기 (DB → 게임 JSON 파일)
```bash
python3 db/tools/export_json.py DSN-20261216-033206-c6cf60 -o ~/Downloads/예시집.json
```
- 저장했던 **원문 그대로** 나옵니다. 게임의 'JSON 불러오기'나 `block_world/robot/build_run.py` 에 다시 쓸 수 있습니다.

### 테스트
```bash
python3 -m pytest db/tests -q
```

### 파이썬 코드에서 쓰기
```python
import sys; sys.path.insert(0, 'db')
from hyeopdong_db import connect, save_design, get_design

conn = connect()                                   # 또는 connect('db/data/dev.db')
r = save_design(conn, open('작품.json').read(), '예시 집')
print(r.design_id, r.created)                      # created=False 면 같은 모양이 이미 있음
print(get_design(conn, r.design_id)['blocks'][0])
```

---

## 3. 파일별 기능과 이유

| 파일 | 하는 일 | 왜 이렇게 했나 |
|---|---|---|
| `schema/001_designs.sql` | 도면 테이블 3개 정의 | 테이블 구조를 파이썬 코드와 분리해 **한눈에** 보고 고치기 쉽게. `CHECK` 로 잘못된 값(종류·색·회전 등)을 DB 가 직접 막음 |
| `schema/002_orders.sql` | 작업 테이블 정의 | main 브랜치 `state_db.py` 와 **같은 구조**에 `design_id`, `planner_version` 만 추가 → `state_db.py` 가 같은 파일을 써도 그대로 동작. 진행 이력 `step_events` 추가 |
| `connection.py` | DB 열기, WAL·외래키·대기시간 설정, `schema/NNN_*.sql` 을 번호 순으로 **아직 안 한 것만** 적용하고 `schema_version` 에 기록 | 팀원마다 DB 상태가 달라도 같은 구조로 맞춰짐. 나중에 `003_….sql` 만 추가하면 자동 반영. `state_db.py` 가 먼저 만든 DB 면 빠진 칸을 `ALTER TABLE` 로 추가. `designs_only=True` 면 도면 테이블(001)만 만듦 (게임 저장 폴더 DB) |
| `ids.py` | `DSN-20261216-034512-ab12cd` 형식 id, UTC 시각 문자열 | `state_db.py` 의 `ORD-…` 와 같은 형식이라 사람이 읽기 쉽고 시간 순 정렬됨. UTC 로 통일해 PC 시간대 차이 없음 |
| `hashing.py` | 도면 **지문**(SHA-256 64자) 계산 | 같은 도면이 여러 번 저장되는 것을 막기 위해. JSON 원문 비교는 id·순서·공백만 달라도 다르다고 판단하고, 블록 하나씩 비교는 느림. '같은 모양' 기준을 이 파일 한 곳에서 정함 (아래 5장) |
| `designs.py` | ① 게임 JSON 형식 검사 ② 지문으로 중복 확인 ③ 3개 테이블을 **한 트랜잭션**으로 저장 ④ 목록·조회·지문 찾기·원문 꺼내기 | 게임은 불러올 때 잘못된 값을 조용히 바꾸지만(모르는 종류→2x2, 회전→0°) DB 는 **오류로 알려 줌**. 한 트랜잭션이라 중간 실패 시 반쪽 저장이 남지 않음. 도면 줄은 고치지 않아 예전 작업이 가리키는 도면이 바뀌지 않음 |
| `orders.py` | 작업↔도면 연결, 도면별 조립 이력, 블록 진행 이력 추가·조회 | 작업 생성·상태 변경 본체는 아직 `state_db.py`(main)에 있어 **겹치지 않는 것만** 둠. 2단계에서 `state_db.py` 를 이리로 옮길 예정 |
| `__init__.py` | 공개 함수 모음 | 다른 코드는 `from hyeopdong_db import …` 한 줄로 사용 |
| `tools/design_server.py` | 게임 버튼이 보낸 JSON 을 받아 `db/data/<날짜시간>/` 에 JSON 파일과 `block_world.db` 를 함께 저장 (`POST /api/designs`, `GET /health`) | 게임은 브라우저라 PC 파일·SQLite 에 직접 못 씀 → 내 PC 에서만 열리는 작은 서버가 대신 저장. 저장 전에 형식 검사를 하고 틀리면 폴더를 만들지 않음. 저장 로직은 `save_design` 그대로 사용. 저장마다 폴더를 나눠 언제 무엇을 저장했는지 한눈에 보이게 함 |
| `tools/import_json.py` | 게임 JSON 파일 → DB | 서버 없이 저장했던 예전 JSON 파일을 넣을 때. `design_server.py` 와 같은 `save_design` 사용 |
| `tools/export_json.py` | DB → 게임 JSON 파일 | 저장한 도면을 게임·로봇 실행기에 다시 쓰기 위해. 원문을 그대로 보관하므로 똑같이 복원됨 |
| `tools/inspect_db.py` | 목록·자세히·통계 출력 | SQL 을 몰라도 내용을 확인할 수 있게. 이미 있는 DB 는 구조를 바꾸지 않고 읽기만 함 (`export_json.py` 도 같음) |
| `tests/test_designs.py` | 예제 5개 저장, 중복 방지, 같은 모양 판별, 형식 오류 9종, 위반 저장, 원문 복원, 트랜잭션 취소 | 기준(같은 모양·검사 규칙)을 바꿀 때 무엇이 달라지는지 바로 알 수 있게 |
| `tests/test_design_server.py` | 폴더에 JSON+DB 생성, 같은 초 저장 시 새 폴더, `../` 파일 이름 막기, 형식 오류면 폴더 안 만듦, HTTP 응답 코드 | 게임 버튼 저장이 망가지지 않았는지 확인 |
| `tests/test_orders.py` | `state_db.py` 가 먼저 만든 DB 호환, 작업 연결·이력, 외래키 | 로봇 쪽 코드와 같은 파일을 써도 깨지지 않는지 확인 |
| `COLCON_IGNORE` | colcon 빌드 제외 | ROS 패키지가 아니므로 워크스페이스 빌드에 섞이지 않게 |
| `.gitignore` | DB 파일 커밋 금지 | DB 파일은 PC 마다 다르고 크며, 실행 중 생기는 `-wal`/`-shm` 파일이 있음 |

---

## 4. 테이블 — 언제 저장하고, 어떤 타입·형식인가

### 공통 형식
| 종류 | SQLite 타입 | 형식 | 예 |
|---|---|---|---|
| id | TEXT | 접두어-UTC시각-16진수 6자리 | `DSN-20261216-034512-ab12cd`, `ORD-…` |
| 시각 | TEXT | ISO 8601 UTC 마이크로초 | `2026-12-16T03:45:12.123456Z` |
| 참/거짓 | INTEGER | 0 / 1 | `robot_ready = 1` |
| 상태값 | TEXT | 대문자, `CHECK` 로 허용값 제한 | `QUEUED`, `PENDING` |
| JSON | TEXT | UTF-8 원문, `json_valid` 검사 | `[[9,9],[9,10]]` |
| 길이(mm) | REAL | 소수 2자리 | `95.0` |
| 칸·층·순서 | INTEGER | 칸 0부터, 층·순서 1부터 | `x=9`, `layer=6` |
| 지문 | TEXT | SHA-256 16진수 64자 | `0951…322f` |

DB 설정: `journal_mode=WAL`(동시에 읽고 쓰기), `foreign_keys=ON`(외래키 검사), `busy_timeout=5000`(다른 쪽이 쓰는 중이면 5초 대기)

### 저장 시점 한눈에
| 언제 | 테이블 | 방식 |
|---|---|---|
| DB 를 처음 열 때 | `schema_version` (+ 모든 테이블 생성) | 안 한 schema 만 자동 적용 |
| 게임 [JSON·DB 저장] 버튼 (`design_server.py`) | `db/data/<날짜시간>/block_world.db` 의 `designs` + `design_blocks` + `design_violations` | 새 폴더·새 DB 에 한 트랜잭션으로 추가 |
| 게임 JSON 파일을 넣을 때 (`import_json.py`) | `designs` + `design_blocks` + `design_violations` | **한 트랜잭션**으로 추가. 같은 지문이면 저장 안 하고 기존 id 반환 |
| 도면을 고쳐 다시 넣을 때 | 새 `designs` 줄 (`parent_design_id`) | 추가만 (기존 줄 안 고침) |
| 조립 요청 (`POST /api/orders`, state_db.py) | `orders` + `brick_steps` | 추가. `link_order_to_design` 으로 도면 연결 |
| 로봇 동작 중 | `brick_steps` 수정, `step_events` 추가 | 상태가 바뀔 때마다 |
| 작업 상태 변경 / 재시작 | `orders.status` | 수정 (크래시 복구는 state_db.py) |

### designs — 도면 1개 (저장 후 수정 안 함)
| 칸 | 타입 | 설명 |
|---|---|---|
| `design_id` | TEXT PK | `DSN-…` |
| `name` | TEXT NOT NULL | 도면 이름 (JSON 에 없어서 저장할 때 입력) |
| `author` | TEXT | 만든 사람 |
| `parent_design_id` | TEXT → designs | 수정본이면 원래 도면 |
| `game_json` | TEXT(JSON) | 게임 JSON **원문 그대로** |
| `content_hash` | TEXT UNIQUE | 같은 모양 지문 |
| `format_version` | INTEGER | JSON 의 `version` |
| `order_algo` | TEXT | 조립 순서 알고리즘 기록 (기본 `game-js`) |
| `block_count`, `max_layer` | INTEGER | 목록·검색용 |
| `robot_ready` | INTEGER 0/1 | 게임 판정 (0 이어도 저장) |
| `created_at` | TEXT | 저장 시각 |

### design_blocks — 도면 안의 블록 (designs 와 같이 저장)
| 칸 | 타입 | 설명 |
|---|---|---|
| `design_id` + `block_id` | PK | `block_id` = 게임 `id` (도면 안에서만 고유) |
| `type` | TEXT | `2x2` / `3x2` / `slope` |
| `color` | TEXT | `red` / `blue` / `yellow` |
| `x`, `y` | INTEGER | 블록이 차지하는 칸 중 가장 작은 칸 |
| `rotation` | INTEGER | 0 / 90 / 180 / 270 |
| `layer`, `base_mm` | INTEGER, REAL | 계산값 (층, 판 윗면 기준 바닥 높이) |
| `game_order` | INTEGER | 게임이 정한 조립 순서 |
| `grip` | TEXT | `x` / `y` / NULL |
| `press_json` | TEXT(JSON) | 누를 칸 `[[x,y],...]` |

### design_violations — 규칙 위반 (robot_ready = 0 일 때)
| 칸 | 타입 | 설명 |
|---|---|---|
| `violation_id` | INTEGER PK 자동 | (AUTOINCREMENT 안 씀 → `sqlite_sequence` 표 안 생김) |
| `design_id`, `block_id` | | 어느 도면의 어느 블록 |
| `rule_id` | TEXT | 규칙 이름 — **게임 JSON 에 아직 없어 NULL** |
| `message` | TEXT | 게임의 `why` 문장 |

### orders / brick_steps — 조립 작업 (state_db.py 구조 + 추가 칸)
- `orders`: `order_id`, `status`(QUEUED·RUNNING·PAUSED·WAITING_PICKUP·DONE·CANCELLED·ABORTED), `map_json`, `plan_json`, `total_steps`, `created_at`, `updated_at`, `last_error`, **`design_id`**, **`planner_version`**
- `brick_steps`: (`order_id`, `step_order`) PK, `block_id`, `block_json`, `status`(PENDING·IN_PROGRESS·COMPLETED·UNKNOWN_INTERRUPTED·SKIPPED), `substep`(IDLE·PICKING·REGRASPING·TRANSPORT·PLACING·VERIFYING), `attempts`, `reason`, `updated_at`

### step_events — 블록 진행 이력 (추가만)
| 칸 | 타입 | 설명 |
|---|---|---|
| `event_id` | INTEGER PK 자동 | |
| `order_id`, `step_order` | | 어느 작업의 몇 번째 블록 |
| `from_status`, `to_status` | TEXT | 바뀌기 전·후 상태 |
| `substep`, `reason` | TEXT | 어느 동작이었나, 이유 |
| `created_at` | TEXT | 시각 |

`brick_steps` 는 마지막 상태만 남기 때문에, "어느 블록에서 몇 번 멈췄나"를 보려면 이 이력이 필요합니다.

---

## 5. 같은 모양 판별 (hashing.py)

**같은 모양** = 판 위 같은 자리에, 같은 종류·색·회전의 블록이, 같은 높이에 놓여 있음 (로봇이 똑같이 조립하는 결과물).

| 비교함 (지문에 들어감) | 무시함 |
|---|---|
| `type`, `color`, `x`, `y`, `rotation`, `base_mm` | `id`(놓은 순서), `order`(조립 순서), `grip`, `press`, `layer`, `robot_ready`, 블록 나열 순서, 공백, 파일 이름 |

- 순서 알고리즘이 바뀌어 `order` 가 달라져도 같은 도면으로 봅니다.
- 색·위치·회전이 하나라도 다르거나, 도면 전체를 한 칸 옮기거나 돌리면 다른 도면입니다 (로봇 동작이 달라지므로).
- 기준을 바꾸려면 `hashing.py` 의 `normalize_blocks` 를 고치고 `HASH_VERSION` 을 올립니다 (기존 지문은 다시 계산 필요).

---

## 6. 형식 검사 (designs.validate_game_json)

저장하기 전에 아래를 검사하고, 하나라도 걸리면 **저장하지 않고** 이유를 모두 보여 줍니다.

- `blocks` 가 비어 있지 않음, 필수 값(`id`, `type`, `color`, `x`, `y`, `layer`, `base_mm`, `rotation`) 있음
- 종류 `2x2`/`3x2`/`slope`, 색 `red`/`blue`/`yellow`
- 회전: 2x2 는 0, 3x2 는 0/90, 지붕은 0/90/180/270
- `id` 중복 없음, 판(`board.cols`×`rows`) 안, `layer` ≥ 1, `base_mm` 이 9.5 mm 단위
- 블록끼리 공간이 겹치지 않음
- `order` 가 있으면 모든 블록에 1~N 빠짐없이, `grip` 은 x/y/null, `press` 는 `[[x,y],…]`

---

## 7. 앞으로 할 일

0. **DB 를 하나로 모을지 정하기**: 지금은 버튼을 누를 때마다 날짜시간 폴더에 DB 가 따로 생겨서, 폴더끼리는 '같은 모양' 중복 확인이 안 됩니다. 전체 목록이 필요하면 `import_json.py --db 모음.db db/data/2*/*.json` 으로 한 DB 에 모을 수 있습니다.

1. **조립 순서 기준 정하기**: 게임 `order` 와 Python 계획기(`assembly_planner`) 순서가 다름 → 어느 쪽을 로봇이 따를지
2. **2단계**: main 브랜치를 받은 뒤 `src/block_control/block_control/state_db.py` 를 `db/hyeopdong_db/orders.py` 로 옮기고, 작업을 만들 때 `design_id` 를 함께 저장
3. 게임 JSON 의 `violations` 에 규칙 이름(`rule_id`)을 내보내도록 게임 수정 → `design_violations.rule_id` 채우기
