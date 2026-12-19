-- 001: 도면(설계도) 테이블
-- 게임(block_world/game/index.html)에서 내보낸 JSON 을 보관한다.
-- 도면 줄은 한 번 저장하면 고치지 않는다(수정본은 새 줄 + parent_design_id).
-- 시각: ISO 8601 UTC 문자열 'YYYY-MM-DDTHH:MM:SS.ffffffZ'
-- 참/거짓: INTEGER 0/1, JSON: TEXT(UTF-8 원문, json_valid 검사)

CREATE TABLE IF NOT EXISTS designs (
    design_id        TEXT PRIMARY KEY,                          -- 'DSN-20261216-034512-ab12cd'
    name             TEXT NOT NULL CHECK (length(name) > 0),    -- 도면 이름 (JSON 에는 없어서 저장할 때 입력)
    author           TEXT,                                      -- 만든 사람 (선택)
    parent_design_id TEXT REFERENCES designs(design_id),        -- 수정본이면 원래 도면
    game_json        TEXT NOT NULL CHECK (json_valid(game_json)),   -- 게임 JSON 원문 그대로
    content_hash     TEXT NOT NULL UNIQUE CHECK (length(content_hash) = 64),  -- 같은 모양 판별 지문 (hashing.py)
    format_version   INTEGER NOT NULL,                          -- JSON 의 version
    order_algo       TEXT,                                      -- 조립 순서를 계산한 알고리즘 (예: 'game-js:mrv_guard')
    block_count      INTEGER NOT NULL CHECK (block_count >= 1),
    max_layer        INTEGER NOT NULL CHECK (max_layer >= 1),
    robot_ready      INTEGER NOT NULL CHECK (robot_ready IN (0, 1)),  -- 게임 판정. false 여도 저장
    created_at       TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_designs_name ON designs(name);
CREATE INDEX IF NOT EXISTS idx_designs_created ON designs(created_at);

-- 도면 안의 블록 (검색·통계용). designs 와 같은 트랜잭션으로 저장
CREATE TABLE IF NOT EXISTS design_blocks (
    design_id   TEXT NOT NULL REFERENCES designs(design_id) ON DELETE CASCADE,
    block_id    INTEGER NOT NULL,                               -- 게임 id (도면 안에서만 고유)
    type        TEXT NOT NULL CHECK (type IN ('2x2', '3x2', 'slope')),
    color       TEXT NOT NULL CHECK (color IN ('red', 'blue', 'yellow')),
    x           INTEGER NOT NULL CHECK (x >= 0),                -- 블록이 차지하는 칸 중 가장 작은 칸
    y           INTEGER NOT NULL CHECK (y >= 0),
    rotation    INTEGER NOT NULL CHECK (rotation IN (0, 90, 180, 270)),
    layer       INTEGER NOT NULL CHECK (layer >= 1),            -- 계산값
    base_mm     REAL NOT NULL CHECK (base_mm >= 0),             -- 계산값: 판 윗면 기준 블록 바닥 높이
    game_order  INTEGER,                                        -- 게임이 정한 조립 순서 (없을 수 있음)
    grip        TEXT CHECK (grip IS NULL OR grip IN ('x', 'y')),
    press_json  TEXT CHECK (press_json IS NULL OR json_valid(press_json)),  -- [[x,y],...]
    PRIMARY KEY (design_id, block_id)
);
CREATE INDEX IF NOT EXISTS idx_design_blocks_kind ON design_blocks(type, color);

-- 규칙 위반 (robot_ready = 0 인 도면만). designs 와 같은 트랜잭션
CREATE TABLE IF NOT EXISTS design_violations (
    violation_id INTEGER PRIMARY KEY,   -- 자동 번호 (AUTOINCREMENT 를 안 써서 sqlite_sequence 표가 안 생김)
    design_id    TEXT NOT NULL REFERENCES designs(design_id) ON DELETE CASCADE,
    block_id     INTEGER NOT NULL,
    rule_id      TEXT,                                          -- 게임 JSON 에 아직 없음 → NULL
    message      TEXT NOT NULL                                  -- 게임의 why 문장
);
CREATE INDEX IF NOT EXISTS idx_design_violations_design ON design_violations(design_id);
