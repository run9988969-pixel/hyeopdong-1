# 4계층 상태 경계 · 세션 재기동 · 실사용 시나리오 정합화 수정 계획서

> **작성일**: 2026-12-20 · **기준 커밋**: `main@e023e8a`  
> **상태**: 설계 및 작업 계획 확정 대기 (제출 정리 이후 단계별 착수)  
> **발단**: 메인 PC 실기 테스트 중 `공정 시작 → E-STOP → RETRY → 비상정지 해제 → 안전 홈 복귀` 후 주문이 `PAUSED`임에도 `[▶ 이어하기]` 버튼이 영구 비활성화되는 결함을 계기로, 4개 레이어(`PackML` · `BlockFSM` · `StateDB` · `HMI cell_state/process.js`) 전체의 상태 침범 및 프로세스 종료·재기동 시나리오를 전수 점검함.

---

## 1. 근본 구조 진단 — 레이어 경계 침범 3가지

현재 각 상태머신은 단독 단위 테스트에서는 정상 전이하지만, 아래 3곳에서 **다른 레이어의 상태 수명(디스크 영속 vs 메모리 세션)을 혼동하거나 조건을 이중 구현**하고 있다.

| # | 침범 지점 | 각 레이어의 본래 책임 | 현재 코드의 잘못된 결합 (코드 근거) |
|---|---|---|---|
| **R1** | **디스크 영속 상태 ↔ 메모리 세션 상태 등치** | • `StateDB` (L4, 디스크): 주문 진행 이력 (`orders.status = PAUSED`)<br>• `PackML` (L2, 메모리): 현 프로세스 세션의 아비터 일시정지 여부 (`HELD`) | `cell_state.py:435`가 **`PAUSED` 주문 재개 가능 조건을 `packml == 'HELD'`로만 한정**함. E-STOP 복구, 수동 조그 개입, 프로세스 재기동을 거치면 `PackML`은 `IDLE`이 되므로 모든 복구를 마쳐도 재개 버튼이 잠김 |
| **R2** | **UI 버튼 게이트 ↔ 서버 Pre-flight 이중 구현** | • 프론트 버튼 활성화(`gates.process`)와 서버 사전 검사(`check_start_preflight`)는 동일한 시작/재개 규칙을 공유해야 함 | `cell_state.py:434-436`(`_gates`)과 `cell_state.py:510-576`(`check_start_preflight`)이 별도 조건식으로 작성됨. 서버는 `PackML=IDLE + safe_home_ok=True + order=PAUSED`를 허용하지만 UI 게이트가 차단 |
| **R3** | **프로세스 종료(`on_shutdown`)를 작업자 일시정지로 위장** | • 프로세스 종료/크래시 = 세션 단절 (`UNKNOWN_INTERRUPTED` / 재기동 시 작업자 확인 필수)<br>• 작업자 일시정지 = 현 세션 내 블록 경계 안전 정지 (`PAUSED`) | `block_fsm_node.py:331` `_safe_halt_for_lifecycle()`이 `Ctrl+C`/종료 시 `pause_order(cooperative=False)`를 호출해, 이동 중 강제 종료된 블록까지 `PENDING + order=PAUSED`로 덮어써 다음 기동의 `recover_on_startup()`을 무력화함 |

---

## 2. 레이어별 상태 소유권 원칙 (To-Be 기준)

| 계층 | 모듈 | 수명 | 소유해야 할 상태 및 판단 범위 | 침범 금지 규칙 |
|---|---|---|---|---|
| **L1. 드라이버** | `dsr_controller2` (`DsrState`) | 실시간 물리 | 서보 ON/OFF, 물리 E-STOP(6), 안전정지(5/9/10), 복구모드(8), 직접교시(`robot_mode=0`) | 공정 주문/스텝 상태를 알지 못함 |
| **L2. 아비터** | `PackMLMachine` + `LeaseManager` | 프로세스 세션 (메모리) | 로봇 모션 허가/잠금(`IDLE`/`EXECUTE`/`HELD`/`ABORTED`/`MANUAL_RECOVERY`), `safe_home_ok`, `db_synced`, 실행 독점권(`Lease`), **`held_pose_clean`**(`HELD` 진입 후 수동/직접교시 변위 발생 여부) | 주문 ID나 주문이 신규인지 재개인지 판단하지 않음 (`START_AUTO`는 홈+동기화 요구, `RESUME`은 `HELD`+변위 없음만 검증) |
| **L3. 공정 FSM** | `BlockFSM` (`block_fsm_node`) | **프로세스 세션 (메모리)** | **현재 실행 세션**의 활성 주문·스텝 루프(`IDLE`/`PICKING`…/`PAUSED_REFILL`/`PAUSED_VERIFY`/`WAITING_PICKUP`/`ABORTED`), **`session_resumable_orders`**(이번 세션에서 정상 일시정지/복구 확인된 주문 집합) | 디스크에 이전 세션 `PAUSED`가 있다고 해서 작업자 확인 없이 현 세션 재개 가능 상태로 자동 승격하지 않음 |
| **L4. 영속 DB** | `StateDB` (`assembly_state.db`) | **영구 (디스크)** | 주문(`QUEUED`/`RUNNING`/`PAUSED`/`WAITING_PICKUP`/`DONE`/`CANCELLED`/`ABORTED`) 및 블록 스텝(`PENDING`/`IN_PROGRESS`/`COMPLETED`/`UNKNOWN_INTERRUPTED`/`SKIPPED`) 이력 | 현재 로봇이 홈인지, 현 세션에서 보드가 유지되었는지 보장하지 않음 |
| **L5. HMI 해석** | `core/cell_state.py` → `process.js` / `safety.js` | 무상태 투영 | L1~L4 스냅샷으로부터 **단일 판정 함수**로 `check_start_preflight`와 `gates.process`를 동시에 산출 | 프론트 JS에 별도 상태 전이 조건식을 중복 작성하지 않음 |

---

## 3. 실사용 시나리오별 단계 추적 및 결함 목록 (9건)

### 시나리오 A — 공정 중 비상정지(E-STOP / 충돌) 후 복구하여 이어하기
- **사용자 흐름**: 공정 실행 → `[■ E-STOP]` → 공정 탭 체크박스 확인 후 `[재시도(RETRY)]`/`[건너뛰기(SKIP)]` → 수동 탭 `[비상정지 해제]` → `[⌂ 안전 홈 복귀]` → 공정 탭 `[▶ 이어하기]`
- **결함**:
  - **[A-1] (P0) E-STOP 복구 후 `[▶ 이어하기]` 영구 잠금**: `RETRY/SKIP` 후 `order=PAUSED, FSM=IDLE`이 되고 안전 홈 복귀 후 `PackML=IDLE, safe_home_ok=True`가 되지만, `cell_state.py:435`가 `packml == 'HELD'`만 요구해 버튼이 열리지 않음.
  - **[A-2] (P2) 마지막 블록을 `SKIP` 했을 때 `PAUSED (N/N)` 정체**: `state_db.py:591` `_maybe_transition_aborted_to_paused`가 남은 `PENDING` 스텝이 0개여도 무조건 `PAUSED`로만 전환해 바로 `WAITING_PICKUP`으로 넘어가지 않음.

### 시나리오 B — 레인 고갈(`PAUSED_REFILL`) · 끼움 실패(`PAUSED_VERIFY`) 조치 후 재개
- **사용자 흐름**: 레인 고갈/검증 실패로 정지(`PackML=HELD`, `FSM=PAUSED_*`, `order=PAUSED`) → 블록 보충 또는 수동 조그로 끼인 블록 제거 → 개입 카드 버튼 클릭 → 재개
- **결함**:
  - **[B-1] (P1) 개입 카드 버튼 라벨과 실제 동작 불일치 (2회 클릭 혼선)**: 버튼 문구는 `[보충 완료 후 재개]`이나 `block_fsm_node.py:617`은 `auto_resume=False`로 호출해 카드만 닫고 `FSM=IDLE, order=PAUSED`로 전환함(아래 주문 표의 `[▶ 이어하기]`를 한 번 더 눌러야 동작).
  - **[B-2] (P0) 수동 조그 개입 후 재개 불능**: 끼인 블록을 빼려고 수동 탭에서 `[수동 개입]`(`ENTER_MANUAL`) → 조그 → `[복구 종료]`(`EXIT_RECOVERY` → `PackML=IDLE`)를 수행한 뒤 돌아오면 `PackML=IDLE`이 되어 **[A-1]과 동일하게 `[▶ 이어하기]`가 영구 잠김**.
  - **[B-3] (P1) `HELD` 중 직접교시(손 조작) 이동 시 홈 미복귀 우회**: `PackML=HELD`인 채로 로봇 손목 직접교시 버튼을 눌러 로봇을 밀어놓고 PC 모드로 복귀하면 `safe_home_ok=False`인데도 `HELD + PAUSED` 홈 면제 규칙(`cell_state.py:567`) 때문에 임의 위치에서 바로 `RESUME`이 허용됨.

### 시나리오 C — 공정 중 작업자 `[⏸ 일시정지]` 클릭 → `[▶ 이어하기]`
- **사용자 흐름**: 조립 중 `[⏸ 일시정지]` 클릭 → 블록 배치 완료 후 정지 → `[▶ 이어하기]`
- **결함**:
  - **[C-1] (P0, 실기 위험) `skills:=script` 모드에서 일시정지 시 중도 강제종료 + 재개 시 블록 누락**:
    - `script_skills.py:306`은 `===== 순서 N` 로그 직후 `pick/transport/place`를 즉시 통과하고, 실제 물리 파지·이동·배치 시간 내내 `FSM.state == VERIFYING`에 머묾.
    - `block_fsm.py:451` `pause_order()`는 `(PICKING, REGRASPING, PLACING)`만 협조 정지 대상으로 보고 `VERIFYING`은 즉시 정지(`_stop_worker.set()` + `substep='VERIFYING'` 저장)를 수행함.
    - 결과: 스크립트가 블록 파지/이동 도중 강제 종료되고, 이후 `[▶ 이어하기]` 시 `resume_verify_only=True`를 타며 `script_skills.py:322`가 로봇 구동 없이 `SkillResult.success`를 반환해 **놓이지 않은 블록을 `COMPLETED`로 마킹하고 다음 블록으로 넘어감**.

### 시나리오 D — 프로세스 종료(`Ctrl+C` / 크래시 / 재부팅) 후 재기동
- **사용자 흐름**: 실행 중·일시정지 중·수거 대기 중 셀 프로세스 종료 → 재기동 → HMI 접속
- **결함**:
  - **[D-1] (P0) 실행 중 `Ctrl+C` 종료 시 중단 은폐 + 유령 `PAUSED` 발생**: `block_fsm_node.py:331` `on_shutdown`이 `pause_order(cooperative=False)`를 호출해 `IN_PROGRESS` 스텝을 `PENDING + order=PAUSED`로 덮어씀 → 재기동 시 `recover_on_startup()`이 감지하지 못해 중단 복구 카드도 안 뜨고, `PackML=IDLE`이라 `[▶ 이어하기]`도 비활성화됨.
  - **[D-2] (P1) 이전 세션 `PAUSED` 주문의 세션 확인 절차 부재**: 프로세스가 종료됐다가 재시작되었는데도 어제 일시정지된 주문과 현 세션 일시정지 주문이 구분되지 않음(보드가 이미 치워졌을 수 있는데 확인 알림 없이 주문 표에 노출).
  - **[D-3] (P0, 충돌 위험) `WAITING_PICKUP` 중 재기동 시 수거 가드 증발**: `BlockFSM.__init__`(`block_fsm.py:136-141`)이 기동 시 `WAITING_PICKUP` 주문을 복원하지 않아 `FSM=IDLE`로 시작함 → 수거 카드가 안 뜨고 `confirm_pickup`은 409로 거부되며, 보드 위에 완성품이 남아 있는데 신규 주문 `[▶ 시작]`이 열림.
  - **[D-4] (P1) 블록 경계 크래시 시 복구 불능 `ABORTED` 주문 고착**: `order=RUNNING`이되 두 스텝 사이(`IN_PROGRESS` 스텝 0개)에서 크래시하면 `recover_on_startup()`이 `order=ABORTED, interrupted_steps=0`을 만들어 복구 카드도 안 뜨고 `PAUSED`로 전환할 경로가 없음.

---

## 4. 단계별 수정 계획 (제출 정리 이후 착수 순서)

### Phase 1 — 즉시 치명 결함 차단 (P0 5건: A-1, B-2, C-1, D-1, D-3)
1. **시작·재개 게이트 단일화 (`cell_state.py`, `process.js`) — [A-1, B-2 해결]**
   - 주문별 시작 가능 여부를 판정하는 단일 순수 함수 `can_start_or_resume_order(cell_raw, proc_st, order_id)`를 두고 `check_start_preflight`와 `_gates()`(`can_start_new`, `can_resume_paused` 또는 주문별 허용 목록)가 동일 로직을 호출하도록 통합.
   - `order.status == 'PAUSED'`일 때:
     - `PackML == 'HELD'`이고 변위가 없으면 홈 면제 재개(`RESUME`) 허용,
     - `PackML == 'IDLE'`(E-STOP 복구 완료 또는 수동 개입 복구 완료)이면 **`safe_home_ok == True`일 때 재개(`START_AUTO`) 허용**.
2. **프로세스 종료 시 중단 상태 보존 (`block_fsm_node.py`) — [D-1 해결]**
   - `_safe_halt_for_lifecycle()`에서 `pause_order(cooperative=False)` 호출을 제거하고, 활성 실행 중 종료 시 모션 취소 후 `mark_active_interrupted(reason='process_shutdown')` + AUTO Lease 반납만 수행해 다음 기동 시 반드시 중단 복구 확인을 거치게 함.
3. **기동 시 `WAITING_PICKUP` 및 스텝 없는 `ABORTED` 복원 (`state_db.py`, `block_fsm.py`) — [D-3, D-4 해결]**
   - `BlockFSM.__init__`: 미해결 중단 단계가 없을 때 DB에 `WAITING_PICKUP` 주문이 존재하면 `self.active_order_id`와 `self.state = WAITING_PICKUP`을 복원해 수거 확인 카드를 띄우고 신규 주문 시작을 차단.
   - `recover_on_startup()`: `RUNNING → ABORTED`로 전환된 주문에 `IN_PROGRESS` 스텝이 하나도 없었다면 첫 `PENDING` 스텝(없으면 주문 완료 대기)을 `UNKNOWN_INTERRUPTED(reason='process_crash_boundary')`로 마킹해 복구 카드에서 `RETRY/SKIP/취소`를 선택할 수 있게 보장.
4. **`skills:=script` 일시정지 안전화 (`block_fsm.py`, `script_skills.py`) — [C-1 해결]**
   - `skills.name == 'script'`일 때는 `VERIFYING` 구간에서도 즉시 kill(`substep='VERIFYING'`)을 금지하고 현재 블록(`순서 N 완료`) 경계까지 협조 일시정지(`_pause_requested`)로 대기. (즉시 정지는 상단 E-STOP → `UNKNOWN_INTERRUPTED` 경로만 사용)

### Phase 2 — 세션 경계 알림 및 UX 정합화 (P1/P2 4건: D-2, B-1, B-3, A-2)
1. **이전 세션 `PAUSED` 주문 확인 게이트 (`BlockFSM` 메모리 세션 플래그 + HMI 알림 카드) — [D-2 해결]**
   - `BlockFSM` 메모리에 `session_confirmed_orders: set[str]`를 유지. 현 세션에서 생성·일시정지·`RETRY/SKIP` 복구된 주문은 자동 등록.
   - 프로세스 기동 시 DB에 이미 `PAUSED`로 남아 있던 이전 세션 주문은 미확인 상태로 분류 → HMI 공정 탭 상단에 **"이전 실행에서 중단/일시정지된 작업 확인"** 알림(`[보드 유지 확인 · 이어하기 활성화]` / `[주문 취소]`)을 표시하고, 확인 전에는 `[▶ 이어하기]`를 잠금.
2. **`HELD` 중 수동/직접교시 변위 감지 (`packml.py`, `gateway.py`) — [B-3 해결]**
   - `HOLD` 진입 시점의 관절각 스냅샷(또는 `robot_mode == 0` 진입 이력)을 기록해, `HELD` 도중 직접교시나 조그로 자세가 허용 오차(`> 2.0°`) 이상 바뀌었으면 `RESUME` 전 안전 홈 복귀(`STOP_AUTO → 홈 → START_AUTO`)를 요구.
3. **개입 카드 버튼 동작·문구 일치 및 마지막 블록 `SKIP` 완료 처리 — [B-1, A-2 해결]**
   - `REFILL_DONE` / `VERIFY_RETRY` / `VERIFY_SKIP` 버튼 문구를 `[보충 확인 완료]` 등으로 명확히 하거나 조건 충족 시 원클릭 재개 연결.
   - `RETRY/SKIP` 결과 남은 `PENDING` 및 `UNKNOWN_INTERRUPTED` 스텝이 모두 0개이고 완료된 블록이 1개 이상이면 `PAUSED` 대신 `WAITING_PICKUP`(전부 스킵이면 `CANCELLED`)으로 전환.

### Phase 3 — 시나리오 매트릭스 통합 테스트 (`test_scenario_state_matrix.py` 신설)
단일 레이어 단위 테스트가 아니라 `RobotGateway(PackML+Lease) + BlockFSM + StateDB + derive_cell_state/check_start_preflight`를 한 파이프라인으로 묶어 아래 6대 사용자 시나리오를 E2E로 검증한다:
1. `시작 → E-STOP → RETRY → 비상정지 해제 → 홈 복귀 → can_resume_paused == True → 이어하기 완료`
2. `시작 → PAUSED_VERIFY → 수동 개입(조그) → 복구 종료 → 홈 복귀 → 이어하기 완료`
3. `시작 → PAUSED_REFILL → 보충 확인 → 이어하기 완료`
4. `skills:=script 시작 → 블록 이동 중 일시정지 → 현재 블록 완료 후 정지 → 이어하기 시 누락 없이 다음 블록 진행`
5. `실행 중 on_shutdown(Ctrl+C) → 재기동 → ABORTED 복구 카드 노출 확인`
6. `WAITING_PICKUP 및 PAUSED 상태에서 재기동 → 수거 확인 가드 복원 및 이전 세션 작업 확인 후 재개 검증`

---

## 5. 영향 파일 요약 (착수 시)

- `src/m0609_monitor/m0609_monitor/core/cell_state.py`
- `src/m0609_monitor/m0609_monitor/web_static/panels/process.js`
- `src/block_control/block_control/state_db.py`
- `src/block_control/block_control/block_fsm.py`
- `src/block_control/block_control/block_fsm_node.py`
- `src/block_control/block_control/script_skills.py`
- `src/robot_gateway/robot_gateway/packml.py`, `gateway.py`
- `src/block_control/test/test_scenario_state_matrix.py` (신규)
