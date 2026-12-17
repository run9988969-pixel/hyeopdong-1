# Group B/C 결함 조치 및 후속 작업 목록 (Defect Follow-up Plan)

> **작성일**: 2026-12-17
> **목적**: 외부 검토(결함 7건)의 코드 대조 검증 결과 + 기존 후속 항목을 통합해 **작업이 필요한 내용**을 정리한다.
> **기준 상태**: 브랜치 `feat/group-bc-state-authority` (base `main@17760c8`, 10커밋, **미push**), 워킹트리 clean, **160 passed**
> **관련 문서**: [구현 기록](./group_bc_implementation_record.md)(§4 검증 항목·§5 후속 후보) · [수정 실행 계획](./group_bc_revised_execution_plan.md)
> **성격**: 수정 **방향 제안** 문서 — 코드는 합의 후 수정한다 (P2 항목은 설계 결정 선행 필수).

---

## 0. 먼저 읽을 핵심 3줄

1. 외부 검토 결함 7건을 실제 코드와 대조 검증했다 — **5건 사실 확인(1·3·4·6·7), 2건 부분 확인(2는 메커니즘 실재하나 기존 코드, 5는 일부 근거 미확인)**.
2. 결함 중 **3건(2-b·4·7)은 v3 작업이 도입한 회귀/공백**이고, 나머지(1·2-a·3·6)는 **기존 코드**다. 기인 구분으로 수정 책임과 우선순위를 결정한다.
3. **P0(내 회귀 2건)은 즉시 수정 가능**, P1(일관성 2건)은 명확한 수정안 있음, **P2(2-a·5·7)는 설계 합의 선행 필수**(합의된 B7·게이트 설계와 충돌 또는 설계 철학 질문).

---

## 1. 검증 결과 요약

| # | 클레임 (외부 검토) | 판정 | 기인 | 심각도 (재평가) |
|---|---|---|---|---|
| 1 | ROS 2 경로 B6(HELD 보호) 무력화 | ✅ 사실 (두 파일) | 기존 (v3 스펙 사각지대) | 중요 — 치명 아님 (재개는 기능) |
| 2-a | VERIFYING 즉시정지 리셋 → 2중 배치 | ✅ 메커니즘 실재 | 기존 (`main:406`) | 중요 엣지 케이스 — 치명 아님 |
| 2-b | node 즉시정지 순서 → ~2초 모션 지연 | ✅ 사실 | **내 B7 회귀** | 중요 (지연) |
| 3 | 좌측 로그 CMD 키 불일치 | ✅ 사실 (시간 세부 과장) | 기존 | 중요 (UI 표시) |
| 4 | TOCTOU 복구 시 관리자 오표시 | ✅ 사실 | **내 S2 도입** | 경~중 (표시 전용) |
| 5 | `_gates` 인터락 누락·고정 사유 | ⚠️ 부분 (7060 근거 미확인) | 내 S4 설계 | 누락은 사실, 7060 전제는 코드 근거 없음 |
| 6 | 프론트 구 판정 로직 잔존 | ✅ 사실 | 기존 + S4 미전환 | 중요 (UX) |
| 7 | Pre-flight Fail-Open | ✅ 사실 | **내 S2 도입** | 경미 (안전 무해, UX) |

**상대 분석 정정**: ① 클레임 5 "7060 의도 안내"는 코드 근거 없음(7060은 v3 스펙 §5.3 테스트 체크리스트 유래). ② 클레임 3 "시각이 전부 'cmd'"는 과장 — 이름 'cmd' 폴백은 사실, 시각은 `started_at` 폴백(유효 시각). ③ 클레임 1·2 "치명"은 재평가 시 **중요**(안전 참사 아님). ④ 기인 구분 — 2-b·4·7은 v3 작업 도입(기존 코드로 오인 여지).

---

## 2. 수정 작업 목록 (우선순위)

### P0 — 내 회귀 (즉시 수정, 설계 합의 불요)

#### W1 · node 즉시정지 순서 회귀 (클레임 2-b)
- **문제**: B7이 cancel 분기를 재배열 — 현재 `pause_order()` 먼저(즉시 분기가 `_stop_worker.set()` + `join(2.0)`), 그다음 `cancel_active_motion`. 원본(`main:706-709`)은 `cancel_active_motion` **먼저**. worker는 모션 phase 중 `_stop_worker`를 검사하지 않음(`block_fsm.py:683` 루프 상단만) → join이 모션 길이만큼(최대 2초) 블로킹 → **즉시 취소 경로에 최대 ~2초 모션 지연 도입**.
- **증거**: `block_fsm_node.py:720-728`(현재) vs `main:706-709`(원본), `block_fsm.py:683`.
- **수정 방향 (제안)**: 즉시 경로에 대해 cancel-first 복원. 단 협조/즉시 판정에 상태가 필요하므로 — (a) `pause_order` 호출 전 상태 peek로 판정, (b) `pause_order`를 decide/execute로 분리, (c) 즉시 상태일 때만 `cancel_active_motion` 선행. **판정 로직 중복을 피하는 방식 선택 필요.**
- **검증**: 즉시 취소(VERIFYING/PLANNING) 시 모션 즉시 취소 확인 + 협조 경로(scenario3) 불변.
- **기인**: 내 B7 회귀.

#### W2 · TOCTOU 복구 역할 오표시 (클레임 4)
- **문제**: `routes_process.py:175`가 `payload['role'] = re_rec.role`(lease role `'HMI_MANUAL'`) 전송 → `control.js:299` setToken이 `me.role='HMI_MANUAL'` → 렌더링 `:71` `me.role === 'admin' ? '관리자' : '작업자'` → **관리자가 시작 실패 복구 후 '작업자'로 표시**. 정상 acquire는 auth_role('admin'/'operator') 전송이므로 TOCTOU 복구 시만 불일치.
- **증거**: `routes_process.py:175`, `control.js:299`, `:71`.
- **수정 방향 (제안)**: `re_rec.auth_role` 전달(role 필드 또는 별도 필드). 정상 acquire 응답의 role 필드와 일치시키는지 확인 후 적용.
- **검증**: 관리자 TOCTOU 복구 → UI '관리자' 표시 테스트.
- **기인**: 내 S2(`ecb894b`) 도입.

### P1 — 일관성 수정 (명확한 수정안)

#### W3 · ROS 2 경로 B6(HELD 보호) 통일 (클레임 1)
- **문제**: ROS 2 네이티브 경로가 레거시 경로와 다른 HELD 처리 —
  - `arbiter_node.py:771-772` OP_RELEASE: `if packml.state in (EXECUTE, HELD): packml.state = IDLE` (HELD 리셋)
  - `ros2_proxy.py:655-656` release_auto_lease: `if packml_state in ('EXECUTE','HELD'): transition(STOP_AUTO)` (STOP_AUTO는 HELD→IDLE, `packml.py:293-295`)
  - 레거시 `gateway.py:508-511`은 **EXECUTE만 IDLE, HELD 보존**(B6-1 옳은 계약).
- **영향**: ROS 2 네이티브 일시정지 후 HELD→IDLE → cell_state가 idle 표시, `can_resume_paused=False`, HELD 탈출 카드 미노출. **재개는 기능함**(IDLE에서 START_AUTO) → 상태 표현 불일치.
- **수정 방향 (제안)**: ROS 2 경로를 레거시 계약과 통일 — OP_RELEASE는 EXECUTE만 IDLE(HELD 보존), ros2_proxy release_auto_lease는 EXECUTE에서만 STOP_AUTO. HELD 보존 후 재개 경로(RESUME from HELD) 동작 확인.
- **검증**: ROS 2 네이티브 일시정지 → HELD 보존 → `can_resume_paused=True` → 재개 동작.
- **기인**: 기존 공백 (v3 스펙 §S3이 gateway.py/routes_arbiter.py만 지목 — ROS 2 경로 파일 미포함).

#### W4 · 프론트 구 판정 로직 cell_state 전환 (클레임 6)
- **문제**: S4 전환 누락 잔존 —
  - `process.js:282` canStart = `connected && !waitingPickup && (QUEUED||PAUSED)` (`main:277`과 동일) — `gates.process` 미사용 → 다른 주문 실행/ABORTED 중에도 시작 버튼 활성화(서버 preflight check5가 거절 = 자문 불일치).
  - `safety.js:103-106` isMotionReady = `estopLatched || opMode === 'auto'` (`main:100-103`과 동일) — `gates.manual_motion.allowed` 미사용, export되어 외부 사용(:619). `motionBlockReason`(:108-116)에 driverUnresponsive 분기 없음.
- **수정 방향 (제안)**: canStart를 `gates.process`(can_start_new/can_resume_paused) 소비로 전환, isMotionReady를 `gates.manual_motion.allowed` 소비로 전환, motionBlockReason에 driverUnresponsive 분기 추가. **게이트는 자문(advisory) — 서버 권위 불변, UI 일관성 목적.**
- **검증**: 다른 주문 실행 중 시작 버튼 비활성, 조그 가드가 서버 인터락 반영.
- **기인**: 기존 + 내 S4 미전환.

### P2 — 설계 결정 필요 (합의 선행 필수)

#### W5 · VERIFYING 리셋 세만틱 (클레임 2-a) — **합의 필요**
- **문제**: VERIFYING = 블록 이미 배치됨(phases `PLACING/place` → `VERIFYING/press_and_verify`, `block_fsm.py:712-714`). 즉시 정지 시 `reset_step_for_pause(substep='IDLE')`(:453) → 재개 시 `resume_verify_only=(substep=='VERIFYING')`=False(:699) → pick→transport→place 전체 재실행 → **이미 놓인 블록 위에 재배치 위험**.
- **기인**: 기존 코드(`main:406` 동일) — B7 회귀 아님. B7은 합의된 스펙(v3 §S5/B7 "VERIFYING/PLANNING=즉시")대로 즉시 분기 유지.
- **결정 필요 (상호 배타 아님)**:
  - (a) 즉시 정지 시 **현재 substep 유지**(`substep='VERIFYING'`) → `resume_verify_only` 설계와 정합, 재개 시 verify만 재실행. **타당.**
  - (b) VERIFYING을 **협조적 경계 정지에 포함** → 합의된 B7 설계(VERIFYING=즉시)와 **충돌** — 스펙 개정 필요.
  - (c) (a)+(b) 혼합 또는 기타.
- **검증**: VERIFYING 중 일시정지 → 재개 → verify만 재실행(2중 배치 없음).
- **참고**: 외부 검토의 "VERIFYING도 협조적 포함" 제안은 (b) — 합의된 B7 설계와 충돌하므로 별도 스펙 결정 필요.

#### W6 · `_gates` 보강 (클레임 5) — **합의 필요**
- **문제 (사실 확인분)**:
  - `can_start_new`(`cell_state.py:430`) = `proc_connected and fsm_state=='IDLE' and unresolved==0 and safe_home_ok` — estop/packml/driver 미검사.
  - `can_resume_paused`(:431) — unresolved 미검사(estop는 packml==HELD면 실질 무의미).
  - `manual_motion.allowed`(:407) — driver_waiting/op_mode auto/packml EXECUTE·HELD 미차단 (§4 #5와 동일 항목).
  - `reason`(:414-415) — 단일 고정 문자열.
- **확인 안 된 부분**: "code=7060 의도 안내" 전제 — 코드베이스에 7060 전용 사유 메시지 없음(`web_static`/fixture 0건). 7060은 v3 스펙 §5.3 테스트 체크리스트 유래.
- **결정 필요 (설계 철학)**: gates는 **자문(thin) 설계**(서버 `check_start_preflight`가 권위) — gates를 서버 검사처럼 미러링할지, 얇게 유지할지. `manual_motion.allowed`의 auto EXECUTE 미차단은 실제 일관성 문제(§4 #5). 7060 사유는 근거 확인 전 미확정.
- **기인**: 내 S4 설계.

#### W7 · Pre-flight Fail-Open (클레임 7) — **합의 필요**
- **문제**: `routes_process.py`에서 `hub.cmd.gateway.status()` 예외/`hub.cmd is None` → `gw_st={}` → preflight 기본값(estop_latched=False, safe_home_ok=True)으로 통과. 게이트웨이 장애 시 preflight가 낙관적으로 통과.
- **안전 영향**: 없음 — 게이트웨이 다운 시 start_order 자체가 실패(게이트웨이 불가) → TOCTOU 복구. 로봇은 시작되지 않음. 피해는 lease 사이클 + 혼란 오류(UX).
- **결정 필요**: 게이트웨이 상태 조회 실패를 **fail-closed**(시작 차단)로 할지, 현행 fail-open 유지할지. **demo 모드에선 `gw_st={}`가 예상됨**(demo=True가 check7 면제) — demo/실기 구분 처리 필요.
- **기인**: 내 S2(`ecb894b`) 도입.

---

## 3. 기타 미완 작업 (결함 외)

### 3.1 문서 갱신 (결함 검증 부산물)
- **D1**: 구현 기록 §4 갱신 — 클레임 검증 결과 반영(#4 정상 경로 lease 반납 확인 + op_mode 세부 정정, #5 제안 평가).
- **D2**: `node_topology.md` — 구현된 ROS 2 네이티브 스택 미반영(`cell_bringup`/`/cell/*`/`arbiter_node`/`block_fsm_node`/`hyeopdong_interfaces`/`RunOrder` 언급 0건).
- **D3**: `ros2_migration_plan.md:58` — 일시정지 서술이 B7 이전 세만틱(즉시 CancelGoal) — v3 B7 협조 일시정지로 대체됨, 주석 필요.
- **D4**: `architecture.md §8` — `hyeopdong_interfaces` 패키지 미기재.
- **D5**: `node_topology.md` — "외부 0.0.0.0:8609" vs 실제 기본 127.0.0.1(`--host` 옵트인) 기재 보정.

### 3.2 검증 공백
- **E1**: MockBackend E2E 4건 실행(무인증 E-STOP / TOCTOU 복구 / 복구 데드엔드 dsr=8 / HELD 탈출) — 계획서 §7, 현재 단위/통합 테스트로만 대체.

### 3.3 미해결 검증 항목 (구현 기록 §4 — "구현 시/E2E에서 확인")
- **C1**: parity 의도적 변경 1·3·4번 v3 스펙 대조.
- **C2**: "4 또는 5 배지 확정 필요" 컨텍스트 확인.
- **C3**: RECOVERY(8) 비-armed 그리퍼 열기 완화 — E2E 확인.
- **C4**: badge_class 통일(PLANNING 등) — 표시 전용.

### 3.4 보류 확정
- **D-보류**: v3 Step 2(PIN SessionManager 이중 토큰 분리) — Step 1 한정 구현으로 보류 확정.

---

## 4. 권장 실행 순서

1. **P0 (W1·W2)** — 내 회귀, 즉시 수정. 설계 합의 불요(원작동 복원/필드 정정).
2. **P1 (W3·W4)** — 일관성 수정, 명확한 수정안. W3는 ROS 2 경로 레거시 통일, W4는 S4 미전환분 완료.
3. **P2 (W5·W6·W7)** — **설계 합의 선행**. W5는 B7 스펙 결정(substep 유지 vs 협조 포함), W6는 gates 철학(자문 vs 미러링), W7은 fail-closed 여부.
4. **문서 (D1~D5)** — 결함 수정과 독립, 병행 가능.
5. **E1 (E2E)** — P0/P1 수정 후 회귀 방지 차원 권장.
6. **C1~C4** — E2E와 함께 또는 별도.

> **합의 원칙**: P0/P1도 수정 전 수정 방향 확인을 권장한다. P2는 설계 결정이 명시적으로 합의되어야 착수한다.

---

## 5. 작업 추적 체크리스트

- [ ] W1 node 즉시정지 순서 회귀 (P0, 내 B7)
- [ ] W2 TOCTOU 역할 오표시 (P0, 내 S2)
- [ ] W3 ROS 2 경로 B6 통일 (P1, 기존)
- [ ] W4 프론트 구 로직 전환 (P1, 기존+S4 미전환)
- [ ] W5 VERIFYING 리셋 세만틱 (P2, **합의 필요**, 기존)
- [ ] W6 gates 보강 (P2, **합의 필요**, 내 S4)
- [ ] W7 Pre-flight fail-closed (P2, **합의 필요**, 내 S2)
- [ ] D1~D5 문서 갱신
- [ ] E1 MockBackend E2E 4건
- [ ] C1~C4 미해결 검증 항목