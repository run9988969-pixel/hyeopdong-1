# [현재 구조] 03. 상태 전이 다이어그램

현재 시스템의 상태 관리는 **3개 계층이 서로 책임을 분리해 맞물려 동작**합니다:
1. **Arbiter PackML 상태 머신** (`packml.py`) — 로봇 하드웨어 안전 및 운전 모드
2. **Arbiter 단일 Lease 상태** (`lease.py`) — 배타적 제어권 소유자
3. **BlockFSM 11-상태 머신** (`block_fsm.py`) — 주문 및 블록 조립 시나리오

---

## 1. Arbiter PackML 상태 전이 (`src/robot_gateway/robot_gateway/packml.py`)

```mermaid
stateDiagram-v2
    [*] --> IDLE

    IDLE --> EXECUTE : "START_AUTO (AUTO Lease + STANDBY + safe_home/db/scene_synced)"
    IDLE --> MANUAL_RECOVERY : "ENTER_MANUAL (정지 상태)"

    EXECUTE --> HELD : "HOLD (일시정지 / REFILL / VERIFY_FAIL)"
    EXECUTE --> IDLE : "FINISH / STOP_AUTO (정지 상태)"

    HELD --> EXECUTE : "RESUME (AUTO Lease + STANDBY)"
    HELD --> MANUAL_RECOVERY : "ENTER_MANUAL (수동 개입)"
    HELD --> IDLE : "STOP_AUTO (주문 취소)"

    MANUAL_RECOVERY --> IDLE : "EXIT_RECOVERY (중단 복구 시 3대 가드 충족 필수)"

    IDLE --> ABORTING : "SOFT_STOP / SERVO_OFF / DsrState 안전정지"
    EXECUTE --> ABORTING : "E-STOP / SAFE_STOP (3대 가드 False 전환)"
    HELD --> ABORTING : "E-STOP / SAFE_STOP"
    MANUAL_RECOVERY --> ABORTING : "E-STOP / SAFE_STOP"

    ABORTING --> ABORTED : "즉시 전이 (모션 차단 423)"

    ABORTED --> IDLE : "clear_soft_latch (SW 래치만 + 드라이버 정상)"
    ABORTED --> CLEARING : "CLEAR_FAULT (물리 E-STOP 해제 후)"

    CLEARING --> MANUAL_RECOVERY : "리셋·서보 복구 성공"
    CLEARING --> ABORTED : "복구 실패"
```

---

## 2. 단일 Lease 제어권 전이 (`src/robot_gateway/robot_gateway/lease.py`)

```mermaid
stateDiagram-v2
    [*] --> UNLOCKED

    UNLOCKED --> HMI_MANUAL : "acquire(HMI_MANUAL, operator/admin)"
    UNLOCKED --> AUTO : "acquire(AUTO, block_fsm)"
    UNLOCKED --> DEV : "acquire(DEV, dev_enabled=true)"

    HMI_MANUAL --> UNLOCKED : "release / TTL 만료"
    HMI_MANUAL --> AUTO : "HMI Lease Handoff (release -> acquire AUTO)"
    HMI_MANUAL --> HMI_MANUAL : "renew / preempt(admin)"

    AUTO --> UNLOCKED : "FINISH / HOLD / ABORTED 시 즉시 release"
    AUTO --> HMI_MANUAL : "preempt(admin 강제 회수)"

    DEV --> UNLOCKED : "dev_session 종료 release / TTL 만료"
    DEV --> HMI_MANUAL : "preempt(operator/admin)"
```

> **비상정지(`E-STOP`) 예외 규칙**: E-STOP은 Lease 소유 여부와 무관하게 모든 인증 사용자 및 내부 엔진이 언제든 즉시 발동할 수 있습니다.

---

## 3. BlockFSM 11-상태 공정 전이 (`src/block_control/block_control/block_fsm.py`)

```mermaid
stateDiagram-v2
    [*] --> IDLE

    IDLE --> PLANNING : "start_order (QUEUED 또는 PAUSED 주문)"
    PLANNING --> PICKING : "AUTO Lease + START_AUTO 성공"
    PLANNING --> IDLE : "가드 실패 (즉시 AUTO Lease 반납)"

    PICKING --> REGRASPING : "pick OK & task.regrasp == true"
    PICKING --> PLACING : "pick OK & task.regrasp == false"
    PICKING --> PAUSED_REFILL : "pick -> REFILL (빈 파지 감지 / HOLD + Lease 반납)"

    REGRASPING --> PLACING : "regrasp OK"

    PLACING --> VERIFYING : "transport + place OK"

    VERIFYING --> PICKING : "verify OK & 다음 PENDING 블록 존재"
    VERIFYING --> DONE : "verify OK & 모든 블록 완료"
    VERIFYING --> PAUSED_VERIFY : "verify -> VERIFY_FAIL (Z오차 초과 / HOLD + Lease 반납)"

    PAUSED_REFILL --> PICKING : "REFILL_DONE + resume (AUTO Lease 재획득)"
    PAUSED_VERIFY --> PLACING : "VERIFY_RETRY + resume"
    PAUSED_VERIFY --> PICKING : "VERIFY_SKIP + 다음 블록"
    PAUSED_VERIFY --> DONE : "VERIFY_SKIP + 마지막 블록"

    PAUSED_REFILL --> IDLE : "cancel"
    PAUSED_VERIFY --> IDLE : "cancel"

    DONE --> WAITING_PICKUP : "FINISH + AUTO Lease 반납 (placed_blocks 유지)"
    WAITING_PICKUP --> IDLE : "confirm_pickup (운영자 판 비움 확인 -> placed_blocks 초기화)"

    PLANNING --> ABORTED : "Arbiter ABORTED 감지 / 스킬 ABORT"
    PICKING --> ABORTED : "E-STOP / SAFE_STOP (DB UNKNOWN_INTERRUPTED 마킹)"
    REGRASPING --> ABORTED : "E-STOP / SAFE_STOP (regrasp_station_cleared 요구)"
    PLACING --> ABORTED : "E-STOP / SAFE_STOP"
    VERIFYING --> ABORTED : "E-STOP / SAFE_STOP"
    PAUSED_REFILL --> ABORTED : "대기 중 물리 E-STOP 감지 (5Hz 감시)"
    PAUSED_VERIFY --> ABORTED : "대기 중 물리 E-STOP 감지 (5Hz 감시)"

    ABORTED --> IDLE : "미해결 중단 건 모두 RETRY/SKIP 결정 완료 -> 주문 상태 PAUSED 전환"
```

---

## 4. 주문(`orders.status`) 및 블록 스텝(`order_steps.status`) DB 상태

| 계층 | 상태 목록 | 핵심 전이 규칙 |
|---|---|---|
| `orders.status` | `QUEUED` → `RUNNING` ↔ `PAUSED` → `DONE` / `CANCELLED` / `ABORTED` | `ABORTED` 상태에서 미해결 `UNKNOWN_INTERRUPTED` 스텝이 0건이 되면 `PAUSED`로 전환되어 `start_order()`로 이어서 재개 가능 |
| `order_steps.status` | `PENDING` → `IN_PROGRESS` → `COMPLETED` / `SKIPPED` / `UNKNOWN_INTERRUPTED` | 프로세스 비정상 종료 후 재기동 시 남아있던 `IN_PROGRESS`는 자동 `UNKNOWN_INTERRUPTED`로 승격(안전 복구 강제) |
