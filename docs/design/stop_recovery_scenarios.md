# 정지/복구 시나리오 카탈로그 (요약판)

> 작성: 2026-12-18 · **중간 발표용** · 상태: **요약판** (합의 후 상세 확장)
> 목적: "어떤 원인으로 정지되고, 시스템이 어떻게 응답하며, 작업자가 어떻게 해결하는가"를 발표 자료와 후속 설계(N5)의 근거로 정리한다.
> 관련: `pending_work_notes.md` N1·N5 · `manual_jog_estop_recovery_design.md` · `interface_spec.md` · 노션 「정지/복구 시나리오」(발표판, 미작성)

---

## 0. 공통 골격 · 상태 계층

모든 시나리오는 다음 순서로 정리한다:

> **트리거 → 감지 경로 → 자동 응답(FSM/PackML/Lease/DB) → 작업자 조치 → 복구 절차 → 현재 UI/로그 표시 → gap**

상태는 **3계층**으로 분리해 본다 (발표자료 "계층별 상태"와 연결):

| 계층 | 상태 머신 | 주요 상태 |
|---|---|---|
| 드라이버·제어기 | `DsrState` | STANDBY / SAFE_OFF(3) / SAFE_STOP(5) / EMERGENCY_STOP(6) / SAFE_STOP2(9) / SAFE_OFF2(10) |
| 아비터 | `PackML` + `Lease` | IDLE / EXECUTE / HELD / ABORTING / ABORTED |
| 공정 | `block_fsm` (11상태) | IDLE / PLANNING / PICKING / REGRASPING / PLACING / VERIFYING / PAUSED_REFILL / PAUSED_VERIFY / WAITING_PICKUP / DONE / ABORTED |

---

## 1. 유형 1 — 공정 실패형 (파지·조립이 잘 안 됨)

| 시나리오 | 트리거 | 자동 응답 (코드 근거) | 작업자 조치 | 복구 |
|---|---|---|---|---|
| **REFILL (재보급)** | 파지 실패 / 블록 소진 | Arbiter HOLD + AUTO Lease 임시 반납 + `PAUSED_REFILL` (`block_fsm.py:11,777`) | 블록 보급 | `resume` → 재개 |
| **VERIFY_FAIL (검증 실패)** | 배치 검증 실패 | HOLD + `PAUSED_VERIFY` (`:785`) | `brick_decision`으로 해결 | `resume` (verify만 재실행, `:466-468`) |
| **힘 타임아웃 (파지 접촉/압입)** | 힘 한계 미달성·접촉 미감지 | `force_down` 접촉 타임아웃 → 활성 스텝 `UNKNOWN_INTERRUPTED` + 주문 ABORTED | `brick_decision` | 재개/스킵 |
| **Arbiter ABORTED 감지** | 게이트웨이 abort (안전정지 등) | 5Hz 감시 스레드가 즉시 `UNKNOWN_INTERRUPTED` + `sync_reporter(False,False,interrupted)` (`:13`) | `brick_decision` → `apply_decision` (`:626,638`) | 미해결 0이 되어야 재개 |
| **미해결 중단 재기동** | 재부팅 시 `unresolved>0` | `recover_on_startup` → `ABORTED` ("재기동 복구 필요", `:141`) | 수동 복구 | `brick_decision` 후 재시작 |

**불변식**: 미해결 중단 단계(`UNKNOWN_INTERRUPTED`)가 남아 있으면 `db_synced=True` 절대 보고 금지 (`:169`), `start_order`는 409 거부 (`:373`).

### 실제 실행 이력 (DB 근거 — 발표용)
`~/.local/share/hyeopdong1/assembly_state.db` (SQLite, WAL) 스냅샷:

- **주문** `ORD-20261217-170808-af0bfe` — status **ABORTED**, 3스텝, 생성 17:08:08 → 갱신 17:09:24 (약 76초 실행)
- **last_error**: `pick 접촉 측정 실패: force_down 접촉 타임아웃 (8.0 N, 30.0 s)`
- **스텝 1** (block 1): status **UNKNOWN_INTERRUPTED**, substep **PICKING**, attempts 0, reason: 위 last_error와 동일 — **파지 단계에서 하강(force_down) 접촉 힘이 8.0 N에 도달하지 않아 30초 타임아웃**
- 스텝 2·3: PENDING / IDLE (미실행)
- 지도: 파랑 2x2 3개 (id 1,2,3 @ (16,4)L1 · (14,4)L1 · (15,4)L2), grip "y", strategy `default_wiggle`

> **해석**: 좌표 데이터 불일치(확인된 E2E 실패 근본 원인) → 그리퍼가 블록 위 아닌 곳으로 하강 → 접촉 힘 미달 → 타임아웃 → ABORTED. **상태 전이 로직 자체는 정상** 동작 (UNKNOWN_INTERRUPTED correctly marking). 이는 N2의 "칸 #1 힘 타임아웃 → ABORTED/UNKNOWN_INTERRUPTED"와 일치.
> **메커니즘 코드**: `mock_backend.py:451-454` (`force_down_timeout` → `force_down 접촉 타임아웃 ({push_n} N, {timeout_sec} s)`), `ExecuteMotion.Goal.TYPE_FORCE_DOWN` (`ros2_proxy.py:879`).

---

## 2. 유형 2 — 안전 정지형

| 시나리오 | 트리거 | 감지 경로 | 자동 응답 | 작업자 조치 | 복구 |
|---|---|---|---|---|---|
| **물리 E-STOP** | 하드웨어 버튼 | `GetRobotState` 폴링 → DsrState=6 ∈ `ABORT_TRIGGER_STATES` (`packml.py:22`) | `trigger_abort` → ABORTING→ABORTED, Lease 회수, force 해제 (`gateway.py:210-231`) | 버튼 해제 | CLEAR_FAULT → safe_home → 재개 판단 |
| **안전 회로** (세이프도어·라이트커튼 등) | 안전 회로 차단 | 동일 폴링 → DsrState=3/5/9/10 | 동일 | 회로 해제 | 동일 |
| **안전 알람** | 안전제어기 알람 | `/dsr01/error` (group=5 또는 level≥3) → `on_safety_alarm` | abort | 알람 해소 | 해소 후 복구 |
| **드라이버 연결 끊김** | 드라이버 무응답 | `/dsr01/robot_disconnection` → `on_disconnected`; 폴링 타임아웃 → `mark_driver_unresponsive` (`packml.py:100`) | abort, dsr_state 캐시 무효화 | 브링업 재시작 (실기 사례) | 재연결 후 복구 |
| **SW 정지** (HMI) | 웹 estop/servo_off 명령 | 명령 직접 호출 (`gateway.estop/servo_off`) | 정지 전송 → abort | 수동 | 복구 |

**핵심 구분** (발표자료 "계층별 상태"에서 다룸):
- **물리 E-STOP** = 안전회로가 상태를 바꿔 걸리면 **폴링으로 감지** (lease 무관, 하드웨어 안전).
- **HMI E-STOP** = 소프트웨어가 **정지 명령을 보냄**.
- 도착지(ABORTED→복구)는 같되 **트리거 경로가 다름**.

**E-STOP 복구 불변식**: DsrState가 아직 EMERGENCY_STOP(6)이면 `CLEAR_FAULT` 거부 → 버튼 해제가 선행 조건. 안전 알람·연결 끊김은 버튼과 무관하게 해소 가능.

---

## 3. 유형 3 — 운영 정지형

| 시나리오 | 트리거 | 자동 응답 | 작업자 조치 | 복구 |
|---|---|---|---|---|
| **일시정지/재개** | `pause_order` (B7 협조/즉시 HOLD) | PackML HELD, 협조 정지 (워커 블록 경계에서 정지) | 재개/취소 선택 | `resume` (HELD→재개) |
| **CancelGoal** | `CancelOrder` (`CancelOrder.srv`) | 주문 취소, `placed_blocks` 유지, ABORTED→IDLE (`:566-568`) | — | 새 주문 |
| **Pre-flight 실패** | safe_home 미달 등 | `E_GW_SAFE_HOME_REQ`로 차단 | 홈 복귀 후 재시도 | safe_home → 재시작 |
| **Lease 충돌** | 다른 owner가 lease 보유 | `E_GW_LEASE_CONFLICT` / `E_GW_LEASE_LOCKED` 거부 | lease 회수 대기/회수 | 재시도 |
| **드라이버 무응답** | 폴링 타임아웃 | `E_DRV_UNRESPONSIVE`, `driver_unresponsive` (`packml.py:100`) | 재연결 | 복구 |

---

## 4. 공통 복구 플로우 (요약)

```
[안전 정지]  버튼/회로/알람 해제 → CLEAR_FAULT (DsrState≠6 확인) → safe_home 이동 → 재개 판단
[공정 실패]  brick_decision (재개/스킵) → unresolved_interrupted == 0 → resume → 다음 스텝
[미해결 잔존] start_order 409 거부 → brick_decision으로 먼저 해결
```

---

## 5. Gap 분석 (→ N5 설계 입력)

| 영역 | 현재 | gap |
|---|---|---|
| 정지 원인 식별 | `abort_reason` **문자열**에 뭉뚱그림 | 구조화(cause code + detail + timestamp) 필요 |
| UI 표시 | ABORTED/HELD 상태·일부 메시지 | "왜 정지했나 / 지금 뭐 해야 하나"가 명확하지 않음, 이력 타임라인 없음 |
| 로그 | `_record` (clock/owner/action/ok/message) | 원인·파라미터 상세 부족 (N1 L1~L4와 통합) |
| 트리거 구분 | 물리/안전회로/알람/끊김/SW가 같은 복구 플로우 | 트리거별 복구 절차 차이 미표시 |

---

## 6. 발표판 (노션) 작성 계획

- **소스 유실**: 기존 플로우차트 8개 mermaid 소스는 `/tmp` 삭제됨 (노션 PNG만). 수정·재렌더링 시 소스 재생성 필요.
- **새 시나리오 차트**: 유형별 평어 플로우차트 (트리거→응답→해결) + 🔧 구현 메모, 기존 mmdc 파이프라인 재사용.
- **근거 이미지**: 위 DB 실행 이력(§1), FSM 11상태 전이도, E-STOP 전파 시퀀스, HMI 정지 화면 캡처.
- 문서 안 mermaid(상태도·토폴로지·아키텍처)는 재사용 가능.

---

## 부록: 확인된 코드 근거 인덱스

| 사실 | 파일:줄 |
|---|---|
| FSM 11상태 | `block_fsm.py:27-43` |
| REFILL/VERIFY_FAIL → PAUSED_* | `block_fsm.py:11,777,785` |
| 5Hz 폴링 → UNKNOWN_INTERRUPTED | `block_fsm.py:13` |
| brick_decision → apply_decision | `block_fsm.py:626,638` |
| 재기동 ABORTED (unresolved) | `block_fsm.py:141` |
| ABORT_TRIGGER_STATES {3,5,6,9,10} | `packml.py:22-27` |
| trigger_abort / on_dsr_state | `packml.py:83,106` |
| on_robot_state_sample (폴링 abort) | `gateway.py:210-231` |
| mark_driver_unresponsive | `packml.py:100` |
| force_down 타임아웃 메시지 | `mock_backend.py:451-454` |
| DB 스키마 (orders/brick_steps) | `state_db.py:49-90` |
| DB 기본 경로 | `state_db.py:14` |
