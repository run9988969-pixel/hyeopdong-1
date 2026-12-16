# [ROS 2 전환 구조] 03. 상태 전이 다이어그램

ROS 2 네이티브 구조에서는 기존 3계층(PackML · Lease · BlockFSM)에 더해 **ROS 2 표준 상태 머신 2계층**이 추가로 맞물려 동작합니다:
1. **ROS 2 `LifecycleNode` 상태 머신** — 노드 초기화·활성화·안전 종료 수명주기 (`m0609_arbiter_node`, `block_fsm_node`)
2. **ROS 2 `Action` Goal 상태 머신** — 장기 모션(`ExecuteMotion`)·주문(`RunOrder`)의 실행·취소·중단
3. **도메인 상태 머신 (PackML · Lease · BlockFSM)** — 기존과 동일한 안전 불변식 유지

---

## 1. ROS 2 `LifecycleNode` 수명주기 상태 전이 (`arbiter_node` / `block_fsm_node`)

```mermaid
stateDiagram-v2
    [*] --> Unconfigured : "노드 프로세스 기동"

    Unconfigured --> Configuring : "configure()"
    Configuring --> Inactive : "성공 (YAML/DB 로드, ROS 인터페이스 생성, 드라이버 연결)"
    Configuring --> Unconfigured : "실패"

    Inactive --> Activating : "activate()"
    Activating --> Active : "성공 (워치독·토픽 퍼블리셔 활성화, PackML=IDLE / FSM=IDLE)"
    Activating --> Inactive : "실패"

    Active --> Deactivating : "deactivate() (점검·재설정 요청)"
    Deactivating --> Inactive : "진행 중 Action 취소 · AUTO Lease 반납 · 모션 차단"

    Inactive --> CleaningUp : "cleanup()"
    CleaningUp --> Unconfigured : "DB 커넥션·파라미터 정리"

    Unconfigured --> ShuttingDown : "shutdown()"
    Inactive --> ShuttingDown : "shutdown()"
    Active --> ShuttingDown : "shutdown() (즉시 정지 + Lease 해제)"
    ShuttingDown --> Finalized : "종료 완료"
    Finalized --> [*]

    Active --> ErrorProcessing : "치명 내부 예외 (드라이버 영구 단절 등)"
    ErrorProcessing --> Unconfigured : "복구 성공"
    ErrorProcessing --> Finalized : "복구 불가"
```

- **현재 HTTP 구조와의 차이**: 현재는 OS 프로세스가 켜지면 바로 요청을 받지만, `LifecycleNode`를 쓰면 **`arbiter_node`가 `Active`가 된 것을 확인한 뒤 `block_fsm_node`를 `Active`로 올리는** 순차 기동(`cell_lifecycle_manager`)과 무중단 `deactivate → reconfigure → activate`가 표준화됩니다.
- **데드락 방지 전제**: `Deactivating`/`ShuttingDown` 중 실행 중인 하위 `ExecuteMotion` Action을 취소·대기해야 하므로, 두 노드 모두 `MultiThreadedExecutor(>=4)` + Lifecycle(`MutuallyExclusive`) / Action·Service(`Reentrant`) 콜백 그룹 분리가 필수입니다.

---

## 2. ROS 2 `Action` Goal 상태 전이 (`ExecuteMotion` / `RunOrder`)

```mermaid
stateDiagram-v2
    [*] --> ACCEPTED : "SendGoal 수신 (Lease 토큰 + PackML 가드 통과)"

    ACCEPTED --> EXECUTING : "execute_callback 진입 (로봇 모션 / 스텝 시작)"
    ACCEPTED --> CANCELING : "CancelGoal 수신 (실행 전 취소)"

    EXECUTING --> SUCCEEDED : "모션 도달 / 주문 완료(WAITING_PICKUP) 또는 정상 일시정지 종료(PAUSED_REFILL / PAUSED_VERIFY)"
    EXECUTING --> ABORTED : "E-STOP / SAFE_STOP / 충돌 가드 / 스킬 ABORT"
    EXECUTING --> CANCELING : "CancelGoal 수신 (운영자 일시정지·취소 / Lease 선점)"

    CANCELING --> CANCELED : "로봇 안전 감속 정지 + Lease 정리 완료"
    CANCELING --> ABORTED : "취소 처리 중 물리 안전정지 발생"

    SUCCEEDED --> [*]
    CANCELED --> [*]
    ABORTED --> [*]
```

- **현재 HTTP 구조와의 차이**:
  - 현재 HTTP는 `move_line` 요청을 보낸 뒤 완료될 때까지 소켓이 블로킹(최대 60초)되며, 도중 중단은 별도 `/command/estop` 호출로 처리합니다.
  - ROS 2 Action은 `EXECUTING` 중에 10Hz `Feedback`을 자동 스트리밍하고, 운영자 일시정지나 Admin Lease 선점 시 `CancelGoal` → `CANCELING` → `CANCELED`로 깔끔한 정상 감속 중단 경로를 제공합니다.

---

## 3. 도메인 상태 머신: PackML + BlockFSM 연계 (ROS 2 이벤트 매핑)

도메인 안전 불변식(3대 가드 `safe_home_ok`, `db_synced`, `scene_synced`, 11상태 `BlockFSM`, `WAITING_PICKUP` 수거 게이트, `UNKNOWN_INTERRUPTED` 복구)은 **ROS 2로 전환해도 동일하게 유지**되며, 전이 트리거만 HTTP 요청에서 ROS 2 Service/Action/Topic 이벤트로 바뀝니다.

```mermaid
stateDiagram-v2
    state "m0609_arbiter_node (Active)" as ARB {
        [*] --> A_IDLE
        A_IDLE --> A_EXECUTE : "Srv /transition(START_AUTO)"
        A_EXECUTE --> A_HELD : "Srv /transition(HOLD)"
        A_HELD --> A_EXECUTE : "Srv /transition(RESUME)"
        A_EXECUTE --> A_IDLE : "Srv /transition(FINISH)"
        A_IDLE --> A_MANUAL : "Srv /transition(ENTER_MANUAL)"
        A_HELD --> A_MANUAL : "Srv /transition(ENTER_MANUAL)"
        A_MANUAL --> A_IDLE : "Srv /transition(EXIT_RECOVERY)"

        A_EXECUTE --> A_ABORTED : "DsrState SAFE_STOP / Srv /estop\n(진행 중 ExecuteMotion Action abort)"
        A_IDLE --> A_ABORTED : "Srv /estop / DsrState 안전정지"
        A_HELD --> A_ABORTED : "Srv /estop / DsrState 안전정지"
        A_MANUAL --> A_ABORTED : "Srv /estop / DsrState 안전정지"

        A_ABORTED --> A_CLEARING : "Srv /transition(CLEAR_FAULT)"
        A_CLEARING --> A_MANUAL : "리셋 성공"
        A_ABORTED --> A_IDLE : "SW 래치 해제 (드라이버 정상)"
    }

    state "block_fsm_node (Active)" as FSM {
        [*] --> F_IDLE
        F_IDLE --> F_PLANNING : "Action /run_order Goal Accepted (QUEUED 또는 PAUSED 주문)"
        F_PLANNING --> F_PICKING : "AUTO Lease + START_AUTO 성공"
        F_PICKING --> F_REGRASPING : "task.regrasp == true"
        F_PICKING --> F_PLACING : "task.regrasp == false"
        F_REGRASPING --> F_PLACING : "regrasp 완료"
        F_PLACING --> F_VERIFYING : "transport + place 완료"
        F_VERIFYING --> F_PICKING : "다음 PENDING 스텝 존재"
        F_VERIFYING --> F_DONE : "마지막 스텝 완료"

        F_PICKING --> F_PAUSED_REFILL : "빈 파지 -> HOLD + Lease 반납 + RunOrder Action 종료"
        F_VERIFYING --> F_PAUSED_VERIFY : "Z오차 초과 -> HOLD + Lease 반납 + RunOrder Action 종료"
        F_PAUSED_REFILL --> F_IDLE : "Srv /brick_decision(REFILL_DONE) -> 주문 PAUSED (RunOrder 재전송 대기)"
        F_PAUSED_VERIFY --> F_IDLE : "Srv /brick_decision(VERIFY_RETRY/SKIP) -> 주문 PAUSED (RunOrder 재전송 대기)"

        F_DONE --> F_WAITING_PICKUP : "FINISH + Lease 반납 + RunOrder Action 종료 (placed_blocks 유지)"
        F_WAITING_PICKUP --> F_IDLE : "Srv /confirm_pickup (판 비움 확인)"

        F_PICKING --> F_ABORTED : "Topic /arbiter/status(ABORTED) 수신"
        F_REGRASPING --> F_ABORTED : "Topic /arbiter/status(ABORTED) 수신"
        F_PLACING --> F_ABORTED : "Topic /arbiter/status(ABORTED) 수신"
        F_VERIFYING --> F_ABORTED : "Topic /arbiter/status(ABORTED) 수신"
        F_PAUSED_REFILL --> F_ABORTED : "대기 중 Topic /arbiter/status(ABORTED) 수신"
        F_PAUSED_VERIFY --> F_ABORTED : "대기 중 Topic /arbiter/status(ABORTED) 수신"

        F_ABORTED --> F_IDLE : "Srv /brick_decision(RETRY/SKIP) 모두 해결 -> 주문 PAUSED (RunOrder 재전송 대기)"
    }
```

---

## 4. 상태 관리 관점의 두 아키텍처 요약 비교

| 항목 | 현재 HTTP 구조 | ROS 2 네이티브 전환 구조 |
|---|---|---|
| **상태 변화 전파 방식** | `BlockFSM`이 Arbiter를 **5 Hz HTTP 폴링** | `/cell/arbiter/status` **DDS 토픽 푸시** (즉시 콜백) |
| **장기 작업 중단 경로** | 블로킹 HTTP + 별도 `/command/estop` | Action `CancelGoal` (`CANCELING → CANCELED`) 표준 경로 |
| **기동/재시작 제어** | 프로세스 개별 실행 + `/health` 확인 | `LifecycleNode` + `cell_lifecycle_manager`로 순차 활성화 |
| **핵심 안전 상태(PackML/Lease/DB)** | **동일** (`packml.py`, `lease.py`, `state_db.py`) | **동일** (DDS가 대체하지 않으므로 그대로 이식 필수) |
