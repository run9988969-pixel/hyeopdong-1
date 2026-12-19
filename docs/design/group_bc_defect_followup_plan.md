# Group B/C 결함 조치 및 후속 작업 목록 (Defect Follow-up Plan)

> **작성일**: 2026-12-17 · **rev.3** (P0·P1·P2-명확 수정 반영)
> **목적**: 외부 검토의 코드 대조 검증 결과 + 기존 후속 항목을 통합해 **작업이 필요한 내용**을 정리한다.
> **기준 상태**: 브랜치 `feat/group-bc-state-authority` (base `main@17760c8`, **15커밋**, **미push**), 워킹트리 clean, **163 passed**
> **관련 문서**: [구현 기록](../archive/group_bc_implementation_record.md)(§4 검증 항목·§5 후속 후보) · [수정 실행 계획](../archive/group_bc_revised_execution_plan.md)
> **성격**: 수정 **방향 제안** 문서 — 코드는 합의 후 수정한다.
> **rev.3 완료 현황**: **P0(W3·W5 `b5bee96`) · P1(W1·W2·W4·W8 `6612e39`) · P2-명확(W9·W10·W6문구 `b7436f2`) 수정 완료.**
> 잔여: W6 gates 철학·W7 fail-closed(**합의 필요**) · W11(**실측 대기**) · 문서 D1~D10 · E2E E1 · 검증 C1~C4.

---

## 0. 먼저 읽을 핵심 3줄

1. 외부 검토 2건(결함 7건 + 10건)을 코드 대조 검증했다 — 10건 중 **7건은 1차 검토와 중복**, 순수 신규 3건(#8 auth_role·#9 테스트 누락·#10 그리퍼 임계값). 전건 사실 확인.
2. **결함 1(ROS 2 B6 무력화)은 치명으로 격상** — HELD→IDLE 초기화가 preflight safe_home 면제(`packml=='HELD'` 조건)를 깨뜨려 **ROS 2 네이티브 경로에서 PAUSED 주문 재개가 `E_GW_SAFE_HOME_REQ`로 차단**됨. 1차 평가("재개는 기능함")는 불완전했음.
3. 우선순위는 **심각도 기준**으로 재편성 — P0 치명(충돌·차단) 2건 / P1 중요(지연·표시·일관성) 4건 / P2 견고성·설계합의·실측 5건. 기인 구분(내 회귀 vs 기존)은 부차 정보.

---

## 1. 검증 결과 요약 (결함 10건)

| # | 클레임 (외부 검토) | 판정 | 기인 | 심각도 | 비고 |
|---|---|---|---|---|---|
| 1 | ROS 2 경로 B6(HELD 보호) 무력화 | ✅ 사실 (두 파일) | 기존 (v3 스펙 사각지대) | **치명 (격상)** | safe_home 면제 파괴 → 재개 차단 |
| 2-a | VERIFYING 즉시정지 리셋 → 2중 배치 | ✅ 메커니즘 실재 | 기존 (`main:406`) | **치명** | 충돌 위험 |
| 2-b | node 즉시정지 순서 → ~2초 모션 지연 | ✅ 사실 | **내 B7 회귀** | 중요 (지연) | |
| 3 | `_gates` 인터락 누락·고정 사유·문구 | ✅ 사실 (신규 세부 포함) | 내 S4 설계 | 중요 | allow_arm·reason·dsr 문구 버그 |
| 4 | TOCTOU 복구 시 admin 강등 + 테스트 고착 | ✅ 사실 | **내 S2 도입** | 경~중 (표시) | 테스트가 버그 고정 |
| 5 | Pre-flight Fail-Open | ✅ 사실 | **내 S2 도입** | 경미 (안전 무해) | |
| 6 | 좌측 로그 CMD 키 불일치 | ✅ 사실 (시간 세부 과장) | 기존 | 중요 (UI 표시) | **1차 문서에 W 누락 → W8 보강** |
| 7 | 프론트 구 판정 로직 잔존 | ✅ 사실 | 기존 + S4 미전환 | 중요 (UX) | |
| 8 | `ros2_adapter` auth_role='AUTO' 불일치 | ✅ 사실 (신규) | 기존 | 경미 (잠재) | 규약 'system' |
| 9 | 테스트 누락·주석 잔재 | ✅ 사실 (신규) | 기존 | 경미 | process.js·rec 주석 |
| 10 | 그리퍼 임계값 이원화 | ✅ 사실 (신규) | 기존 | 경미 (실측 대기) | -0.35 vs 0.25 |

**신규 세부 주장 검증** (1차에서 미확인했던 부분):
- **결함1 safe_home 면제 파괴**: `cell_state.py:563-565` 면제 조건 = `packml=='HELD' and order PAUSED`. ROS 2 버그로 HELD→IDLE면 `resume_paused=False` → safe_home 강제 → 비홈 위치에서 `E_GW_SAFE_HOME_REQ`로 재개 차단. **재개가 실제로 막힘** → 치명 격상 근거.
- **결함3 allow_arm**: `cell_state.py:405` `allow_arm = ctrl_enabled and not stopped_or_latched` — dsr 미검사 → driver_waiting/dsr_not_ready에서 True.
- **결함3 reason 빈칸**: `driver_waiting ∉ stopped_or_latched`(:402), `dsr=None ∉ _DSR_NOT_READY=(0,15)`(:28) → mm.allowed=True, reason은 `not allow_motion`일 때만 채움(:415) → 빈칸.
- **결함3 dsr_recovery_latched 문구 버그**: 버튼 `['grip_open','clear_estop']`(:225) vs 배너·1단계 문구 `[안전정지·서보 리셋]`(:216,221). 순서도 배너 "탈출 조그 후 해제" vs 스텝 "해제→조그→복구종료"(:221-223)로 상충.
- **결함4 테스트 고착**: `test_safety_lease_fixes.py:145` `assert res.get('role')=='HMI_MANUAL'` — 버그를 단언으로 고정. acquire 계약은 `auth_role`/`lease_role` 분리(`routes_arbiter.py:36-37`).
- **결함8**: `ros2_adapter.py:251,284` `req.auth_role='AUTO'` vs `ros2_proxy.py:645` 규약 `auth_role='system'`.
- **결함9**: `test_web_hmi.py:226-227` 정적 파일 목록에 `/panels/process.js` 없음. `test_web_hmi_v2.py:85` 주석 "rec 비노출" vs `:102` `assert sse_viewer['rec'] is not None` 상충.
- **결함10**: `gateway_skills.py:339` `empty_close_threshold_rad=-0.35` vs `routes_process.py:235`·`process.js:343` `0.25`.

**1차 검토 정정 사항** (유지): ① 결함5 "7060 의도 안내"는 코드 근거 없음(스펙 §5.3 테스트 체크리스트 유래). ② 결함6 "시각이 전부 'cmd'"은 과장 — 이름 'cmd' 폴백은 사실, 시각은 `started_at` 폴백. ③ **결함1 심각도 1차 과소평가 → 치명 격상**(safe_home 파괴 확인).

---

## 2. 수정 작업 목록 (심각도 기준 우선순위)

### P0 — 치명 (충돌·차단 위험, 즉시 수정)

#### W3 · ROS 2 경로 B6(HELD 보호) 통일 (결함 1) — **격상: 치명**
- **문제**: ROS 2 네이티브 경로가 레거시와 다른 HELD 처리 —
  - `arbiter_node.py:771-772` OP_RELEASE: `if packml.state in (EXECUTE, HELD): packml.state = IDLE` (HELD 리셋)
  - `ros2_proxy.py:655-656` release_auto_lease: `if packml_state in ('EXECUTE','HELD'): transition(STOP_AUTO)` (STOP_AUTO는 HELD→IDLE, `packml.py:293-295`)
  - 레거시 `gateway.py:508-511`은 **EXECUTE만 IDLE, HELD 보존**(B6-1 옳은 계약).
- **치명 근거 (격상)**: HELD→IDLE 초기화 시 preflight check7의 safe_home 면제(`cell_state.py:563` `resume_paused = packml=='HELD' and order PAUSED`)가 무력화 → ROS 2 네이티브 일시정지 후 **PAUSED 주문 재개가 비홈 위치에서 `E_GW_SAFE_HOME_REQ`로 차단**. 상태 표시 불일치를 넘어 **재개 기능 자체를 막음**.
- **수정 방향 (확정)**: ROS 2 경로를 레거시 계약과 통일 — OP_RELEASE는 EXECUTE만 IDLE(HELD 보존), ros2_proxy release_auto_lease는 EXECUTE에서만 STOP_AUTO. 명확 수정, 합의 불요.
- **검증**: ROS 2 네이티브 일시정지 → HELD 보존 → `can_resume_paused=True` → safe_home 면제 동작 → 재개 성공.
- **기인**: 기존 공백 (v3 스펙 §S3이 gateway.py/routes_arbiter.py만 지목 — ROS 2 경로 파일 미포함).

#### W5 · VERIFYING 리셋 세만틱 (결함 2-a) — **수정안 확정: (a)**
- **문제**: VERIFYING = 블록 이미 배치됨(phases `PLACING/place` → `VERIFYING/press_and_verify`, `block_fsm.py:712-714`). 즉시 정지 시 `reset_step_for_pause(substep='IDLE')`(:453) → 재개 시 `resume_verify_only=(substep=='VERIFYING')`=False(:699) → pick→transport→place 전체 재실행 → **이미 놓인 블록 위에 재배치 충돌**.
- **기인**: 기존 코드(`main:406` 동일) — B7 회귀 아님.
- **수정 방향 (확정 = (a))**: 즉시 정지 시 **현재 substep 유지**(`substep='VERIFYING'`) → `resume_verify_only` 설계와 정합, 재개 시 verify만 재실행. **이건 B7의 협조/즉시 분류를 건드리지 않는 순수 버그 수정**(즉시 정지 자체는 유지, 리셋 세만틱만 교정) → 합의 불요.
  - (b) VERIFYING을 협조적 경계 정지에 포함 — 합의된 B7 설계(VERIFYING=즉시)와 충돌, 스펙 개정 필요 → **비권장**.
- **검증**: VERIFYING 중 일시정지 → 재개 → verify만 재실행(2중 배치 없음).
- **참고**: 외부 검토의 "VERIFYING도 협조적 포함" 제안은 (b) — 비권장.

### P1 — 중요 (지연·표시·일관성, 명확 수정)

#### W1 · node 즉시정지 순서 회귀 (결함 2-b)
- **문제**: B7이 cancel 분기를 재배열 — 현재 `pause_order()` 먼저(즉시 분기가 `_stop_worker.set()` + `join(2.0)`), 그다음 `cancel_active_motion`. 원본(`main:706-709`)은 `cancel_active_motion` **먼저**. worker는 모션 phase 중 `_stop_worker`를 검사하지 않음(`block_fsm.py:683` 루프 상단만) → join이 모션 길이만큼(최대 2초) 블로킹 → **즉시 취소 경로에 최대 ~2초 모션 지연 도입**.
- **증거**: `block_fsm_node.py:720-728`(현재) vs `main:706-709`(원본), `block_fsm.py:683`.
- **수정 방향 (제안)**: 즉시 경로에 대해 cancel-first 복원. 협조/즉시 판정에 상태가 필요하므로 판정 로직 중복을 피하는 방식 선택 — (a) `pause_order` 호출 전 상태 peek, (b) decide/execute 분리, (c) 즉시 상태일 때만 cancel 선행.
- **검증**: 즉시 취소(VERIFYING/PLANNING) 시 모션 즉시 취소 + 협조 경로(scenario3) 불변.
- **기인**: 내 B7 회귀.

#### W2 · TOCTOU 복구 역할 오표시 + 테스트 고착 (결함 4)
- **문제**: `routes_process.py:175` `payload['role'] = re_rec.role`(lease role `'HMI_MANUAL'`) → `control.js:299` setToken `me.role='HMI_MANUAL'` → 렌더링 `:71` `me.role==='admin'?'관리자':'작업자'` → **관리자가 복구 후 '작업자' 표시**. 정상 acquire는 `auth_role`/`lease_role` 분리 전송(`routes_arbiter.py:36-37`)이므로 TOCTOU 복구 시만 불일치.
- **테스트 고착**: `test_safety_lease_fixes.py:145` `assert res.get('role')=='HMI_MANUAL'` — 현행 버그를 단언으로 고정, operator만 검증해 admin 강등 놓침.
- **수정 방향 (제안)**: 복구 응답을 acquire 계약과 통일 — `role`→`re_rec.auth_role`(또는 `auth_role`/`lease_role` 필드 분리). **`test_safety_lease_fixes.py:145` 단언 동시 갱신**(admin 케이스 추가). control.js setToken이 `data.auth_role`을 소비하도록 보강 확인.
- **검증**: 관리자 TOCTOU 복구 → UI '관리자' 표시 + 테스트 통과.
- **기인**: 내 S2(`ecb894b`) 도입.

#### W4 · 프론트 구 판정 로직 cell_state 전환 (결함 7)
- **문제**: S4 전환 누락 잔존 —
  - `process.js:282` canStart = `connected && !waitingPickup && (QUEUED||PAUSED)` (`main:277`과 동일) — `gates.process` 미사용 → 다른 주문 실행/ABORTED 중에도 시작 버튼 활성화(서버 preflight check5가 거절 = 자문 불일치).
  - `safety.js:103-106` isMotionReady = `estopLatched || opMode === 'auto'` (`main:100-103`과 동일) — `gates.manual_motion.allowed` 미사용, export되어 외부 사용(:619). `motionBlockReason`(:108-116)에 driverUnresponsive 분기 없음.
- **수정 방향 (제안)**: canStart를 `gates.process`(can_start_new/can_resume_paused) 소비로 전환, isMotionReady를 `gates.manual_motion.allowed` 소비로 전환, motionBlockReason에 driverUnresponsive 분기 추가. **게이트는 자문(advisory) — 서버 권위 불변, UI 일관성 목적.**
- **검증**: 다른 주문 실행 중 시작 버튼 비활성, 조그 가드가 서버 인터락 반영.
- **기인**: 기존 + 내 S4 미전환.

#### W8 · 좌측 로그 CMD 키 정합 (결함 6) — **1차 문서 누락 보강**
- **문제**: `gateway.py` recent_cmds 저장 키 = `cmd`/`ended_at`/`started_at`/`duration_s`/`target`/`vel`/`message`(`:586-591`, `:611-612`). `app.js` refreshLiveLog는 `c.action`/`c.finished_at`/`c.summary`를 읽어(:457-461) 이름이 `'cmd'` 폴백, 시각은 `started_at` 폴백(종료 시각 아님). hub 재매핑 없음.
- **수정 방향 (제안)**: `app.js`가 gateway 키(`cmd`/`ended_at`/`target`)를 읽도록 정합 — 또는 gateway가 `action`/`finished_at` 별칭 제공. **한쪽만 고쳐 키 스키마 통일.**
- **검증**: 명령 로그에 실제 액션 이름·종료 시각 표시.
- **기인**: 기존.

### P2 — 견고성·설계합의·실측 대기

#### W6 · `_gates` 보강 + dsr_recovery_latched 문구 (결함 3) — **합의 필요**
- **문제 (사실 확인분)**:
  - `can_start_new`(`cell_state.py:430`) = `proc_connected and fsm_state=='IDLE' and unresolved==0 and safe_home_ok` — estop/packml/driver 미검사.
  - `can_resume_paused`(:431) — unresolved 미검사.
  - `manual_motion.allowed`(:407) — driver_waiting/op_mode auto/packml EXECUTE·HELD 미차단(§4 #5 동일).
  - `allow_arm`(:405) — driver_waiting/dsr_not_ready에서 True.
  - `reason`(:415) — 단일 고정 문자열, driver_waiting 시 빈칸.
  - **dsr_recovery_latched 문구 버그**(:216,221,225) — 버튼 `clear_estop`([비상정지 해제]) vs 문구 `[안전정지·서보 리셋]`, 배너·스텝 순서 상충.
- **확인 안 된 부분**: "code=7060 의도 안내" 전제 — 코드베이스에 7060 전용 사유 메시지 없음. 7060은 v3 스펙 §5.3 테스트 체크리스트 유래.
- **결정 필요 (설계 철학)**: gates는 **자문(thin) 설계**(서버 `check_start_preflight`가 권위) — 서버 검사처럼 미러링할지, 얇게 유지할지. 단 **dsr_recovery_latched 문구 버그는 설계와 무관한 명백한 표기 오류**라 문구 정정은 별도 합의 불요로 분리 가능.
- **기인**: 내 S4 설계.

#### W7 · Pre-flight Fail-Open (결함 5) — **합의 필요**
- **문제**: `routes_process.py`에서 `hub.cmd.gateway.status()` 예외/`hub.cmd is None` → `gw_st={}` → preflight 기본값(estop_latched=False, safe_home_ok=True)으로 통과. 게이트웨이 장애 시 preflight가 낙관적으로 통과.
- **안전 영향**: 없음 — 게이트웨이 다운 시 start_order 자체가 실패 → TOCTOU 복구. 로봇은 시작되지 않음. 피해는 lease 사이클 + 혼란 오류(UX).
- **결정 필요**: 게이트웨이 상태 조회 실패를 **fail-closed**(시작 차단)로 할지, 현행 fail-open 유지할지. **demo 모드에선 `gw_st={}`가 예상됨**(demo=True가 check7 면제) — demo/실기 구분 처리 필요.
- **기인**: 내 S2(`ecb894b`) 도입.

#### W9 · `ros2_adapter` auth_role 규약 통일 (결함 8)
- **문제**: `ros2_adapter.py:251,284` `req.auth_role='AUTO'` vs `ros2_proxy.py:645` 규약 `auth_role='system'`(허용 집합에 'system'). 현재는 `allowed_auth_roles` 미전달로 통과하나 검증 강화 시 차단 가능(잠재).
- **수정 방향 (제안)**: `'AUTO'` → `'system'` 통일. 명확 수정.
- **기인**: 기존.

#### W10 · 테스트 보강 (결함 9 + 테스트 공백)
- **문제**:
  - `test_web_hmi.py:226-227` 정적 파일 200 검사에 `/panels/process.js` 누락.
  - `test_web_hmi_v2.py:85` 주석 "rec 비노출" vs `:102` `assert sse_viewer['rec'] is not None` 상충 — 주석 정정 또는 단언 의도 재확인.
  - `test_cell_state.py`가 status·recovery만 검증, **gates·fsm 실제 불리언 값 미단언**(키 존재만).
- **수정 방향 (제안)**: process.js 추가, rec 주석 정정, `_gates()`/`_fsm()` 값 단언 추가.
- **기인**: 기존.

#### W11 · 그리퍼 임계값 이원화 (결함 10) — **실기 실측 대기**
- **문제**: `gateway_skills.py:339` `empty_close_threshold_rad=-0.35` vs HMI(`routes_process.py:235`, `process.js:343`) `< 0.25` 열림 기준.
- **수정 방향**: 실기 3종(빈 열림·빈 닫힘·파지) 실측 후 하나로 통일. **실측 전에는 코드 변경 보류.**
- **기인**: 기존.

---

## 3. 기타 미완 작업 (결함 외)

### 3.1 문서 갱신 (검증 부산물 + 문서 불일치 6건)
- **D1**: 구현 기록 §4 갱신 — 클레임 검증 결과 반영(#4 정상 경로 lease 반납 + op_mode 세부 정정, #5 제안 평가, chg2 문구 버그).
- **D2**: `node_topology.md` — 구현된 ROS 2 네이티브 스택 미반영(`cell_bringup`/`/cell/*`/`arbiter_node`/`block_fsm_node`/`hyeopdong_interfaces`/`RunOrder` 언급 0건).
- **D3**: `ros2_migration_plan.md:58` — 일시정지 서술이 B7 이전 세만틱(즉시 CancelGoal) — v3 B7 협조 일시정지로 대체됨, 주석 필요.
- **D4**: `architecture.md §8` — `hyeopdong_interfaces` 패키지 미기재.
- **D5**: `node_topology.md` — "외부 0.0.0.0:8609" vs 실제 기본 127.0.0.1(`--host` 옵트인) 기재 보정.
- **D6 (신규)**: `docs/guides/skill_unit_testing_guide.md` — `from robot_gateway.client`(:86, 실재 `http_client.py`만)·`owner=`/`ttl=`/`ref=`/`mod=` vs 실제 `operator=`/`ttl_sec=`/`coord_ref=`/`mode=` → 팀원 실행 시 ImportError/TypeError. API 시그니처 수정 필요.
- **D7 (신규)**: `architecture_comparison/ros2_native/03_state_diagrams.md:166` — "HELD → OP_RELEASE 시 IDLE 복귀"를 구 버그처럼 스펙 기술 → `architecture.md §3.2`(B6 HELD 보호)와 모순. W3 수정 후 문서 정합화.
- **D8 (신규)**: `interface_spec.md`·`architecture.md` 수치 불일치 — `plate_top_z_mm -9.95`(:75) vs 코드 `-4.33`(`scene_plan.py:84`), step_jog `±50mm/±30°` vs 코드 `MAX_LINEAR_STEP_MM=100`/`MAX_ROT_STEP_DEG=45`(`gateway.py:15-16`), RG2 치수(코드 `HOUSING 65×36`/`FINGER_T=7`/`W=20`, `scene_plan.py:13,15`).
- **D9 (신규)**: `web_plan.md`·`handoff/2026-12-17_hmi_safety_lease.md` — client_web "구현 예정"(:56) 구식 기재(실제 구현), handoff는 `main@12a3e4a` 기준(:5)·CellEvent 언급 → 최신 상태와 불일치.
- **D10 (신규)**: 레거시 `arbiter_server.py`(HTTP)는 Group A TCP 폴러(`GetCurrentPosx`)·`system_kind` 재조회 미반영(arbiter_node에만: `GetCurrentPosx` 0vs3, `system_kind` 0vs4) — **정본이 Path B(arbiter_node.py)임을 문서에 명시**해 혼선 완화.

### 3.2 검증 공백
- **E1**: MockBackend E2E 4건 실행(무인증 E-STOP / TOCTOU 복구 / 복구 데드엔드 dsr=8 / HELD 탈출) — 계획서 §7, 현재 단위/통합 테스트로만 대체.

### 3.3 미해결 검증 항목 (구현 기록 §4 — "구현 시/E2E에서 확인")
- **C1**: parity 의도적 변경 1·3·4번 v3 스펙 대조 — 2차 검토 판정 "일치(단 chg2 문구 버그)" → W6 문구 정정에 흡수.
- **C2**: "4 또는 5 배지 확정 필요" — 2차 검토 판정 "해소됨"(control.js setToken + process.js lease_restored 연동 완료).
- **C3**: RECOVERY(8) 비-armed 그리퍼 열기 완화 — E2E 확인.
- **C4**: badge_class 통일(PLANNING 등) — 표시 전용.

### 3.4 보류 확정
- **D-보류**: v3 Step 2(PIN SessionManager 이중 토큰 분리) — Step 1 한정 구현으로 보류 확정.

---

## 4. 권장 실행 순서 (심각도 기준)

1. **P0 (W3·W5)** — 치명(재개 차단·2중 배치). W3는 레거시 계약 통일(명확), W5는 substep 유지(명확·합의 불요). **최우선.**
2. **P1 (W1·W2·W4·W8)** — 중요(지연·표시·일관성). 명확 수정안, 기인 무관 일괄 처리.
3. **P2 (W6·W7·W9·W10·W11)** — W9·W10은 명확 수정(잠재·보강), W6·W7은 **설계 합의 선행**(단 W6 dsr 문구 버그는 합의 불요 분리 가능), W11은 **실측 대기**.
4. **문서 (D1~D10)** — 결함 수정과 독립, 병행 가능. D7은 W3 수정 후 정합화.
5. **E1 (E2E)** — P0/P1 수정 후 회귀 방지 차원 권장.
6. **C1~C4** — E2E와 함께 또는 별도.

> **합의 원칙**: P0·P1·W9·W10은 명확 수정이라 즉시 진행 가능. W6(gates 철학)·W7(fail-closed)는 설계 결정 합의 필요. W11은 실기 실측 선행.

---

## 5. 작업 추적 체크리스트

- [x] W3 ROS 2 경로 B6 통일 (P0, 치명 격상, 기존) — `b5bee96`
- [x] W5 VERIFYING 리셋 substep 유지 (P0, 치명, 기존, 수정안 (a)) — `b5bee96`
- [x] W1 node 즉시정지 순서 회귀 (P1, 내 B7) — `6612e39`
- [x] W2 TOCTOU 역할 오표시 + 테스트 고착 (P1, 내 S2) — `6612e39`
- [x] W4 프론트 구 로직 전환 (P1, 기존+S4 미전환) — `6612e39`
- [x] W8 로그 CMD 키 정합 (P1, 기존) — `6612e39`
- [~] W6 gates 보강 + dsr 문구 (P2, 내 S4) — **문구 완료** `b7436f2` / gates 철학 **합의 필요(보류)**
- [ ] W7 Pre-flight fail-closed (P2, **합의 필요**, 내 S2)
- [x] W9 auth_role='system' 통일 (P2, 명확, 기존) — `b7436f2`
- [x] W10 테스트 보강 (P2, 명확, 기존) — `b7436f2`
- [ ] W11 그리퍼 임계값 실측 (P2, **실측 대기**, 기존)
- [ ] D1~D10 문서 갱신
- [ ] E1 MockBackend E2E 4건
- [ ] C1~C4 미해결 검증 항목