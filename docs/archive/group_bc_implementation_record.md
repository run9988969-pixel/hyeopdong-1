# Group B/C 상태·제어권 통합 — 구현 기록 (Implementation Record)

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-17
> **목적**: 구현 **과정 중** 내린 결정·계획서 대비 편차·미검증 항목을 기록한다.
> "무엇을 하려 했나"는 [수정 실행 계획서](./group_bc_revised_execution_plan.md)(부록 B 포함)가,
> "구현 중 무엇을 결정하고 무엇을 남겼나"는 이 문서가 담당한다.
> **기준 상태**: 브랜치 `feat/group-bc-state-authority` (base `main@17760c8`, 9커밋, **미push**), 워킹트리 clean, **160 passed**

---

## 0. 먼저 읽을 핵심 3줄

1. 계획서 §6 커밋 순서(S3→S1→cell_state→S2→S4→S5→docs)의 **7커밋이 모두 완료**되었다 — 실제로는 9커밋(문서 2건 포함, 커밋 5가 2개로 분리). 상세는 §1.
2. 구현 중 **사용자 확인으로 확정된 결정 3건**이 있었다 — parity 스냅샷 방식, CancelGoal 협조화(옵션 A), 커밋 5 분리. 상세는 §2.
3. 미확정 검증 항목이 §4에 통합 목록으로 정리되어 있다 — **단언이 아니라 "구현 시/E2E에서 확인" 항목**이며, 각 항목의 출처 커밋이 표기되어 있다.

---

## 1. 최종 상태

### 1.1 커밋 체인 (`main@17760c8` 기준, 최신순)

| 커밋 | 계획서 §6 | 내용 한 줄 | 시점 스위트 |
|---|---|---|---|
| `573e326` | ⑦ docs | architecture.md lease 회수 범위 + cell_state 구조 반영 | 160 |
| `6d7c8f5` | ⑥ S5/B7 | 협조적 일시정지 + PIN 편의 (**CancelGoal 협조화 포함 — §2.2**) | 160 |
| `ab02b89` | ⑤ S4/B4 | 프론트 cell_state 얇은 렌더러 전환 + HELD 탈출 버튼 | 156 |
| `c326bdb` | ⑤' (분리) | parity 스냅샷 동결 (`old_output` 임베드, 순수 pytest) | 156 |
| `ecb894b` | ④ S2/B8 | pre-flight + TOCTOU lease 복구 | 156 |
| `ed2b077` | ③ S4 기반 | `core/cell_state` 단일 해석기 + Hub SSE 투영 | 153 |
| `f84088c` | ② S1 | E-STOP lease 분리 (ISO 13850) | 148 |
| `9bad76d` | ① S3/B6 | RECOVERY clear_soft_latch, HELD 데드락 가드, lease 일관성 | 146 |
| `737b27f` | — docs | 설계서 + 수정 실행 계획 + 인계 문서 | (baseline 84) |

- **테스트 baseline 진행**: main 84 → 146 → 148 → 153 → 156 → **160** (목표 ≥89 초과 달성).
- **미push**: 브랜치는 로컬에만 존재. push 여부는 사용자 판단.

### 1.2 검증 명령 (재현)

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 -m pytest src/robot_gateway/test/ src/m0609_monitor/test/ src/block_control/test/ -q
# JS 문법: .js는 CJS 충돌 → .mjs 사본으로 node --check (app/control/status_model/safety/process)
```

계획서 §7의 **MockBackend E2E 4건**(무인증 E-STOP, TOCTOU 복구, 복구 데드엔드 dsr=8, HELD 탈출)은 **실행하지 않았다** — 단위/통합 테스트로만 검증.

---

## 2. 구현 중 내린 결정 (사용자 확인 완료)

계획 단계 결정(어댑터 옵션 A / parity 정규화 / 의존성 기반 커밋 순서)은 계획서 **부록 B**에 있으므로 여기서는 구현 중 발생한 결정만 기록한다.

### 2.1 parity 스냅샷 방식 (`c326bdb`)

- **배경**: 계획서 커밋 5는 `status_model.js`를 ~15줄 어댑터(`getCellState`)로 축소하지만, 기존 parity 테스트는 node로 `deriveStatusModel`을 **실시간 실행**한다 → 축소 시 parity가 깨진다.
- **결정**: 원본 분류기 전체 flat 출력(`old_output`)을 픽스처에 **동결 스냅샷으로 임베드** → parity 테스트를 스냅샷 비교(순수 pytest, node 불필요)로 전환. `parity_runner.mjs`는 **스냅샷 재생성 전용** 유틸로 강등(재생성 시엔 축소 이전 원본 필요 — git revert로 복원).
- **검증**: 비교 상세_level은 실시간 실행과 동일(정규화 후 필드별 1:1). 스냅샷은 원본 동결이므로 사본 아님.

### 2.2 CancelGoal 협조화 — 옵션 A (`6d7c8f5`)

- **배경**: 프로덕션 HMI 일시정지 버튼 = `/api/process/pause` → fsm_bridge **action 모드**(`FsmRosBridge(source.node)`, backend 없음) → RunOrder **CancelGoal** → node cancel 콜백(`_stop_worker.set()` + 즉시 finalize). 기존 scenario3 테스트가 **즉시 취소 시맨틱을 코딩**하고 있었고, B7 첫 구현이 이를 깨뜨렸다(블록 중간에 goal finalize → state PICKING, 주문 RUNNING/lease 보유 불일치).
- **결정(옵션 A)**: **CancelGoal을 협조화**한다 — B7이 프로덕션 HMI에서 실제로 활성화됨. repo 내 RunOrder 클라이언트는 HMI 브리지뿐이며, 외부 `ros2 action cancel` 호출도 협조화됨(goal이 블록 완료까지 CANCELING 유지).
- **합의된 구현 방식 6항목**:
  1. `pause_order(*, cooperative=True)` + 불변식: `_stop_worker` 이미 설정됨(abort/cancel/shutdown) → 협조 무시·즉시 정지(안전 우선).
  2. node cancel 콜백에서 `_stop_worker.set()` **제거** — 콜백은 executor 스레드에서 수락 handshake만 담당(블록 완료 대기는 루프 폴링에서 — executor 기아 방지).
  3. RunOrder 루프 cancel 분기: `cancel_pending` 플래그 — 첫 반복에서 `pause_order()`; 협조면 `cancel_active_motion` 없이 폴링 폴스루, `(워커 종료 또는 IDLE)` 도달 시 `goal_handle.canceled()` + finalize(메시지 'Order canceled by client (paused at block boundary)'); 즉시/409 → 기존 동작.
  4. `_safe_halt_for_lifecycle`(shutdown) → `pause_order(cooperative=False)` (종료 = 즉시 정지).
  5. process.js: 파지 구간(SSE FSM 상태) 중 일시정지 클릭 → postJson 성공 후 B7 안내 표시(action 모드 브리지의 일반 메시지 대체).
  6. scenario3 테스트 갱신: `completed_blocks` 1→2(2번 블록이 완료된 채 경계 정지), 나머지 단언(IDLE/PAUSED/lease 반납/resume→WAITING_PICKUP) 유지.
- **콜백 내 분기를 하지 않은 이유**: 콜백은 executor 스레드에서 `CancelResponse`를 빠르게 반환해야 함(블로킹 시 executor 기아) + goal finalize는 RunOrder 루프의 책임 + `pause_order`가 이미 동일한 상태 조건으로 분기하므로 콜백 분기는 중복. 결과적으로 node 변경 = 콜백 1줄 제거 + 루프 대기/finalize.
- **fsm_bridge.py는 변경 없음** — action 모드 브리지는 cancel 수락(ACCEPT)만 기다리고 200 일반 메시지를 반환하며, B7 안내는 process.js 클라이언트 측에서 보강.

### 2.3 커밋 5를 2개로 분리 (`c326bdb` + `ab02b89`)

- **배경**: §2.1의 스냅샷 작업이 커밋 5(어댑터 축소)보다 **반드시 선행**되어야 함(순서 의존).
- **결정**: 계획서 커밋 5를 `c326bdb`(parity 스냅샷 동결) → `ab02b89`(S4 프론트 전환) 2커밋으로 분리. 의존성 방향은 계획서 결정 3(의존성 기반 순서)과 일치.

---

## 3. 계획서 대비 편차

| 항목 | 계획서 | 실제 | 근거 |
|---|---|---|---|
| 커밋 5 구성 | 단일 커밋(어댑터 축소) | **2커밋 분리**(`c326bdb`+`ab02b89`) | §2.3 — 스냅샷 선행 의존 |
| 커밋 6 파일 범위 | `block_fsm.py`/`process.js`/`routes_station.py`/`control.js`/`app.js` | **+ `block_fsm_node.py` + `test_block_fsm_node.py`(scenario3)** | §2.2 — CancelGoal 협조화는 node 수정 불가피(사용자 확인 옵션 A) |
| scenario3 시맨틱 | (계획서에 없음) | 즉시 취소 → **협조 취소**(`completed_blocks` 1→2) | §2.2 — 옵션 A의 귀결. 기존 테스트가 즉시 취소 시맨틱을 코딩하고 있었음 |
| B7 안내 메시지 위치 | (스펙: 서버 반환) | action 모드에서는 **process.js 클라이언트 측 안내** | §2.2 항목 5 — 브리지가 일반 메시지 반환 한계 |

그 외 구현(check_start_preflight 시그니처·에러 코드, parity 정규화, 어댑터 export 이름 등)은 계획서/v3 대로 준수 — 편차 아님.

---

## 4. 검증 항목 통합 목록 (미확정 — 단언 아님)

각 커밋 메시지에 분산되어 있던 "검증 항목(미확정, 단언 아님)"을 통합한다. **모두 "구현 시/E2E에서 확인" 대상이며 사실로 확정되지 않았다.**

| # | 항목 | 출처 | 비고 |
|---|---|---|---|
| 1 | parity **의도적 변경 1·3·4번**의 v3 스펙 대조 | `ed2b077` / 계획서 §2 | 픽스처 `_comment`에 명시 |
| 2 | "4 또는 5 배지 확정 필요" 컨텍스트 확인 | `ecb894b` | 계획서 커밋 4 유래 |
| 3 | **wip의 추가 검사 3건 미이관**(설계 문서 누락 아님 — v3 계약에 미정의): `E_HW_SAFE_STOP`/`E_GW_CONFLICT`/`E_GW_DB_UNSYNCED` | wip `2343b67` 대조 | **PackML 권위 가드가 3조건 모두 커버 확인** — 잔여는 UX 수준뿐, 상세 §4.1 |
| 4 | **HELD 중 제어권(writable) 획득 가능 여부**: gateway op_mode는 HELD+AUTO lease 보유 시 'auto' 주장 → AUTO lease가 HELD 동안 유지되면 HMI 제어권 불가·HELD 탈출 버튼 영구 비활성 가능 | `ab02b89` | HELD lease 해제 경로/E2E 'HELD 탈출' 검증 필요(계획서 §7) |
| 5 | **`gates.manual_motion.allowed`=True in auto EXECUTE**: 게이트가 packml EXECUTE를 미검사 → `safety.js`의 `opMode !== 'auto'` + writable 프론트 가드로 완화됨 | `ab02b89` | 서버 측 게이트 보강은 후속 과제 후보 |
| 6 | **RECOVERY(8) 비-armed 그리퍼 열기 완화**: `allow_grip_open_override`가 dsr==8 허용(구 로직은 armed 필요) | `ab02b89` | 게이트 의도(끼임 해소) 부합 — E2E 확인 |
| 7 | **badge_class 통일**: PLANNING 등 → running. process.js leftFsmBadge/headFsm은 별도 색 스케일(dim/stop/warn/ok/info)이라 `fsm.badge_class` 미적용(로컬 유지) | `ab02b89` | 표시 전용, 기능 무관 |
| 8 | **process.js 안내 경합**: 클릭 시점 SSE 상태 기준(≤1초 stale) — 드물게 안내와 실제 서버 판정이 엇갈림 가능(클릭 직후 단계 전이 등) | `6d7c8f5` | 한계로 수용 — 정밀 판정은 서버 권위 |
| 9 | **마지막 블록 파지 중 일시정지** → 블록 경계에서 주문 PAUSED(DONE 경로 건너뜀) → 재개 시 즉시 완주(DONE→FINISH→WAITING_PICKUP) | `6d7c8f5` | 분석상 무해 — 수용 |
| 10 | **외부 `ros2 action cancel`도 협조화됨**(goal이 블록 완료까지 CANCELING 유지) | `6d7c8f5` | repo 내 RunOrder 클라이언트는 HMI 브리지뿐, 기타 클라이언트 미확인 |
| 11 | **`routes_station.py`가 `gate._check_pin`(비공개) 사용** | `6d7c8f5` | routes_process.py 기존 패턴 답습 — 공개 메서드 추출은 후속 과제 |
| 12 | **PIN sessionStorage 캐시 트레이드오프**(탭 단위·닫으면 소거) | `6d7c8f5` | 스펙이 명시한 트레이드오프. SessionManager 이중 토큰 분리는 Step 2 보류 |

### 4.1 항목 #3 상세 대조 (2026-12-17 추가 검증)

- **성격**: 설계 문서 누락이 **아님**. v3 §3.3은 pre-flight 계약을 에러 코드 7개로 정의하며, 현 구현(`ecb894b`)은 이를 정확히 준수. wip 브랜치(`2343b67`)의 구 구현은 계약보다 **인라인 검사 3건이 더 많았는데**, v3 재적용 시 이관되지 않았다.
- **권위 커버 확인** — PackML `START_AUTO` 전이 가드(`packml.py:177-193`)가 3조건을 모두 차단:

| wip 검사(미이관) | 조건 | 권위 커버 |
|---|---|---|
| `E_HW_SAFE_STOP` | `dsr_state != STANDBY(1)` | ✅ `if not self._dsr_is(DsrState.STANDBY): 409` |
| `E_GW_CONFLICT` | `packml == MANUAL_RECOVERY` | ✅ `START_AUTO는 IDLE 상태에서만 허용`(MANUAL_RECOVERY 거부). 우회 없음 — block_fsm의 `STOP_AUTO` 선행은 `HELD`에서만 호출(block_fsm.py:198) |
| `E_GW_DB_UNSYNCED` | `db_synced/scene_synced == False` | ✅ `missing` 목록에 `db_synced` + `scene_synced` 모두 포함 → 409 |

  경로: `start_order` → `_acquire_and_start_arbiter`(block_fsm.py:400) → gateway `START_AUTO` 전이(:212) → PackML 검증 → 409.
- **결론**: 안전 문제 **아님** — 아비터가 정확히 해당 상태에서 권위 거절. 잔여 영향은 **UX 수준**: 해당 상태에서 시작 클릭 → pre-flight 통과 → HMI_MANUAL lease 반납 → PackML 409 → TOCTOU lease 복구 사이클 + pre-flight 409보다 부실한 오류 메시지.
- **잔여 오픈 질문**: 위 lease 사이클/메시지 열화를 수용할지, `check_start_preflight`에 3건을 추가해 fail-fast 할지(v3 계약 확장 — 명세서 개정 필요).
- **누락 아님**: `E_FSM_WAITING_PICKUP`(wip 별도 코드) → `E_FSM_INVALID_STATE` 통합은 v3 179행("fsm_state가 IDLE/PAUSED 아님 또는 WAITING_PICKUP")에 명시.

---

## 5. 후속 과제 후보 (미착수)

- §4 #3 pre-flight fail-fast 3건 추가(§4.1 — v3 계약 확장, 명세서 개정 필요; 현 상태는 UX 열화 수용 후보).
- §4 #5 서버 측 manual_motion 게이트 보강, #11 `_check_pin` 공개 메서드 추출.
- 계획서 §7 MockBackend E2E 4건 실행(§1.2 참조 — 이번 체인에서 미실행).
- v3 스펙 Step 2(PIN SessionManager 이중 토큰 분리) — Step 1 한정 구현으로 보류 확정.

---

## 6. 관련 문서

| 문서 | 관계 |
|---|---|
| [group_bc_revised_execution_plan.md](./group_bc_revised_execution_plan.md) | 수정 실행 계획(무엇을 하려 했나) — 부록 B에 계획 단계 결정 |
| [group_bc_state_and_authority_plan.md](./group_bc_state_and_authority_plan.md) | 원본 v3 설계 명세서(보존) |
| [./2026-12-17_hmi_safety_lease.md](./2026-12-17_hmi_safety_lease.md) | 구현 전 조사·wip 인계 문서 |
| [../architecture.md](../architecture.md) | 아키텍처 기준서(`573e326`에서 v3 구조 반영) |
| 커밋 메시지 9건 | 커밋별 상세 변경·검증 기록(사실상의 1차 기록) |