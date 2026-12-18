# E2E 실패 DB 스냅샷 (2026-12-17)

> 확보: 2026-12-18 · 원본: `~/.local/share/hyeopdong1/assembly_state.db` (SQLite WAL)
> 용도: 중간 발표 "실행 이력" 근거 — 공정 실패형 정지의 실제 기록

## orders (전체)
```
order_id                    status   total_steps  created_at                   updated_at                   last_error                                       
--------------------------  -------  -----------  ---------------------------  ---------------------------  -------------------------------------------------
ORD-20261217-051932-6a5b4e  QUEUED   36           2026-12-17T05:19:32.269365Z  2026-12-17T05:19:32.269365Z                                                   
ORD-20261217-170808-af0bfe  ABORTED  3            2026-12-17T17:08:08.570885Z  2026-12-17T17:09:24.387431Z  pick 접촉 측정 실패: force_down 접촉 타임아웃 (8.0 N, 30.0 s)
```

## brick_steps 상태 분포
```
status               n 
-------------------  --
PENDING              38
UNKNOWN_INTERRUPTED  1 
```

## ABORTED 주문의 brick_steps 상세
```
step_order  block_id  status               substep  attempts  reason                                             updated_at                 
----------  --------  -------------------  -------  --------  -------------------------------------------------  ---------------------------
1           1         UNKNOWN_INTERRUPTED  PICKING  0         pick 접촉 측정 실패: force_down 접촉 타임아웃 (8.0 N, 30.0 s)  2026-12-17T17:09:24.387431Z
2           2         PENDING              IDLE     0                                                            2026-12-17T17:08:08.570885Z
3           3         PENDING              IDLE     0                                                            2026-12-17T17:08:08.570885Z
```

## 스키마 (CREATE TABLE)
```sql
CREATE TABLE orders (
                    order_id TEXT PRIMARY KEY,
                    status TEXT NOT NULL CHECK(status IN (
                        'QUEUED','RUNNING','PAUSED','WAITING_PICKUP','DONE','CANCELLED','ABORTED'
                    )),
                    map_json TEXT NOT NULL,
                    plan_json TEXT NOT NULL,
                    total_steps INTEGER NOT NULL DEFAULT 0,
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL,
                    last_error TEXT
                );
CREATE INDEX idx_orders_status ON orders(status);
CREATE TABLE brick_steps (
                    order_id TEXT NOT NULL REFERENCES orders(order_id) ON DELETE CASCADE,
                    step_order INTEGER NOT NULL,
                    block_id TEXT NOT NULL,
                    block_json TEXT NOT NULL,
                    status TEXT NOT NULL CHECK(status IN (
                        'PENDING','IN_PROGRESS','COMPLETED','UNKNOWN_INTERRUPTED','SKIPPED'
                    )),
                    substep TEXT NOT NULL DEFAULT 'IDLE' CHECK(substep IN (
                        'IDLE','PICKING','REGRASPING','TRANSPORT','PLACING','VERIFYING'
                    )),
                    attempts INTEGER NOT NULL DEFAULT 0,
                    reason TEXT,
                    updated_at TEXT NOT NULL,
                    PRIMARY KEY (order_id, step_order)
                );
CREATE INDEX idx_steps_status ON brick_steps(order_id, status);
```
