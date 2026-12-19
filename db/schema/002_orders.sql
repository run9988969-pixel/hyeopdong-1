-- 002: 조립 작업 테이블
-- orders / brick_steps 는 main 브랜치 src/block_control/block_control/state_db.py 와 **같은 구조**에
-- design_id, planner_version 두 칸만 더했다. state_db.py 가 같은 DB 파일을 써도 그대로 동작한다
-- (추가 칸은 NULL 허용, state_db.py 의 CREATE TABLE IF NOT EXISTS 는 이미 있으면 건너뜀).
-- state_db.py 가 먼저 만든 DB 라면 두 칸이 없으므로 connection.py 가 ALTER TABLE 로 추가한다.

CREATE TABLE IF NOT EXISTS orders (
    order_id        TEXT PRIMARY KEY,                           -- 'ORD-20261216-034512-ab12cd'
    status          TEXT NOT NULL CHECK (status IN (
                        'QUEUED','RUNNING','PAUSED','WAITING_PICKUP','DONE','CANCELLED','ABORTED')),
    map_json        TEXT NOT NULL,                              -- 조립 요청 당시 도면 JSON (스냅샷)
    plan_json       TEXT NOT NULL,                              -- 계획기 결과
    total_steps     INTEGER NOT NULL DEFAULT 0,
    created_at      TEXT NOT NULL,
    updated_at      TEXT NOT NULL,
    last_error      TEXT,
    design_id       TEXT REFERENCES designs(design_id),         -- [추가] 어떤 도면을 조립했는지
    planner_version TEXT                                        -- [추가] plan_json 을 만든 계획기 버전
);

CREATE TABLE IF NOT EXISTS brick_steps (
    order_id    TEXT NOT NULL REFERENCES orders(order_id) ON DELETE CASCADE,
    step_order  INTEGER NOT NULL,
    block_id    TEXT NOT NULL,
    block_json  TEXT NOT NULL,
    status      TEXT NOT NULL CHECK (status IN (
                    'PENDING','IN_PROGRESS','COMPLETED','UNKNOWN_INTERRUPTED','SKIPPED')),
    substep     TEXT NOT NULL DEFAULT 'IDLE' CHECK (substep IN (
                    'IDLE','PICKING','REGRASPING','TRANSPORT','PLACING','VERIFYING')),
    attempts    INTEGER NOT NULL DEFAULT 0,
    reason      TEXT,
    updated_at  TEXT NOT NULL,
    PRIMARY KEY (order_id, step_order)
);

CREATE INDEX IF NOT EXISTS idx_orders_status ON orders(status);
CREATE INDEX IF NOT EXISTS idx_steps_status ON brick_steps(order_id, status);

-- [추가] 블록 진행 이력. brick_steps 는 마지막 상태만 남으므로 바뀔 때마다 한 줄씩 추가만 한다
CREATE TABLE IF NOT EXISTS step_events (
    event_id    INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id    TEXT NOT NULL REFERENCES orders(order_id) ON DELETE CASCADE,
    step_order  INTEGER NOT NULL,
    from_status TEXT,
    to_status   TEXT NOT NULL,
    substep     TEXT,
    reason      TEXT,
    created_at  TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_step_events_order ON step_events(order_id, step_order);
