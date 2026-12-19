# Group B/C 수정 실행 계획서 (Revised Execution Plan)

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-17
> **기준 브랜치**: `main` (`17760c8`, Group A 완료 후)
> **원본 명세서와의 관계**: 본 문서는 `docs/design/group_bc_state_and_authority_plan.md`(v3 구현 명세서)를 **검토 정정 반영한 실행 계획**이다. 원본 명세서는 아키텍처·인터페이스 계약의 참조 원본으로 그대로 둔다.
> **원본 설계서**: `~/Documents/group-b-c-상태-제어권-통합-설계서-및-인터페이스-명세서.md` (v3)
> **성격**: 실행 계획(문서). **코드 구현은 별도 합의 후 진행.**
> **검토 반영**: 2026-12-17 외부 검토 5건(옵션 A 모순 / parity 6건 / wip 통째 추출 / 커밋 파일 누락 / 검증 명령·스키마 표기) 반영 — §2·§3·§5·§6·§7·§8·부록 A 참조.

---

## 0. 원본 명세서 대비 변경 요약 (합의된 정정)

| # | 원본 명세서 | 수정안 (본 문서) | 근거 (실증) |
|---|---|---|---|
| 1 | S4 프론트 정리가 `status_model`/`safety`/`process`만 언급 (명세서 73~76행) | **`app.js`도 전환 대상에 포함** | `app.js:5`가 `deriveStatusModel` import, `:231` 호출, `:244`/`:250`에서 `.level`/`.icon`/`.pill` 소비. v3 설계서 208행도 `app.js` 포함 |
| 2 | "250줄" (명세서 20행) | **실제 385줄** | `wc -l status_model.js` = 385 |
| 3 | S4 big-bang (100% 삭제, fallback 없음) | **단계적 마이그레이션: 병행 → parity → 전환 → 검증** (삭제 제거, 어댑터 최종) | 385줄 분류 로직 회귀 위험 관리 |
| 4 | S1/S2/S3을 fresh 구현으로 간주 | **`wip/safety-lease-hmi` 백엔드 로직 + 테스트 재활용** | 89 테스트 통과, S1/S2/S3 방향과 부합 |
| 5 | (롤백 메커니즘 미언급) | **런타임 fallback/플래그 없음. 단계적 마이그레이션 + git revert가 안전망** | 단일 프로세스 + `no-store` → 버전 불일치 구조적 불가 (설계서 주장 성립) |
| 6 | pre-flight 위치 | **방식 A 확정: `cell_state.check_start_preflight` 단일 구현** | v3 설계서 34·49·171행 (SSOT) |

---

## 1. 확정 아키텍처 (변경 없음)

- **3계층 소유(Write) + 단일 해석기(Read/Gating)**: `dsr_controller2`(DsrState) · `robot_gateway`(PackML·Lease) · `block_control`(BlockFSM) 소유권 독립 유지. 해석·허용 판정만 `m0609_monitor/core/cell_state.py`(순수·무상태) 한 곳.
- **아비터 독립성 불변**: `robot_gateway`는 `BlockFSM`/`cell_state` 비참조.
- **`cell_state` 스키마**: §3.2 계약 (부록 A 참조).
- **프론트**: `s.cell_state` + 브라우저 로컬 4변수(`writable`, `armed`, `busy`, `hazardAck`)만 소비하는 얇은 렌더러.
- **Pre-flight**: `check_start_preflight(cell_state, process, order_id) -> (ok, error_code, msg)`, 위반 시 lease 건드리지 않고 `409`.

---

## 2. wip 재활용 추출 가이드 (S1/S2/S3 백엔드)

`wip/safety-lease-hmi`(`2343b67`, base `12a3e4a`)의 검증된 백엔드 로직을 `main@17760c8` 위에 재적용.

| 파일 | wip diff | 추출 방식 | 비고 |
|---|---|---|---|
| `robot_gateway/packml.py` | 11줄 | **통째** | `clear_soft_latch` dsr=8 → MANUAL_RECOVERY (S3 복구 데드엔드) |
| `web/routes_manual.py` | 8줄 | **참고 후 v3 재적용** | E-STOP ↔ lease 분리 (S1). wip는 v3 사전 작성 → `remote:<ip>` 스푸핑 방지(v3 44·190행) 보강 + 읽기차단 블록 확인 |
| `web/routes_process.py` | 136줄 | **참고 후 v3 재적용** | TOCTOU/`lease_restored` 롤백 **구조만** 차용. wip는 `check_start_preflight` 미호출 → §4대로 교체 + owner/role 응답 필드 보강 + `preempt` 확인 |
| `robot_gateway/gateway.py` | 193줄 | **외과수술적 (hunk 단위)** | lease 생명주기 hunk만 (`upgrade_role`/`release_by_owner`, CLEAR_FAULT/EXIT_RECOVERY lease). **관측성 WIP(`_emit_event`/`set_event_callback`/`infer_error_code`) 제외** |
| `test/test_safety_lease_fixes.py` | 231줄 (신규) | **통째** | E-STOP 무인증 + TOCTOU 복구 검증 |
| `robot_gateway/test/test_packml_lease.py` | 35줄 (신규) | **통째** | 복구 데드엔드 검증 |

**충돌 위험 평가**:
- Group A(`12a3e4a..17760c8`)는 `gateway.py`에 **1줄만 추가** → wip 추출 충돌 위험 **낮음**.
- 단, wip `gateway.py`에는 main에 없는 **관측성 WIP가 섞여 있음** → 통째 merge 금지, **hunk 단위 추출 필수**.

**프론트엔드**: wip의 `control.js`/`app.js`/`process.js`/`status_model.js` 수정분은 **버리고** 새 기준(`17760c8`) 위에서 §3·§4대로 새로 작성.

**⚠ wip는 v3 사전 작성**(`core/cell_state.py`·v2/v3 검토 이전) → **"통째 복사" 금지, 핵심 로직만 참고 + v3 계약에 맞춰 재적용**.

**v3 재적용 시 보강**:
- `routes_process.py`: ① Pre-flight를 `check_start_preflight()`로 교체(wip 미호출), ② 10Hz SSE 방어용 **owner/role 응답 필드** 보강(wip는 `token`/`lease_restored`/`message`뿐), ③ lease 재획득 `preempt` 확인(타인 선점 방지), ④ 출력 형태를 §3.2 `cell_state` 계약에 정렬.
- `routes_manual.py`: ① **`remote:<ip>` 스푸핑 방지** 보강(v3 44·190행: 무인증/무효 토큰 시 `local:<ip>`/`remote:<ip>` 감사 기록 — wip는 `'hmi'`뿐), ② 읽기차단 블록 확인(wip `hub.cmd is None` vs v3 `gate.enabled`).

**검증 항목 (구현 시 확인 — 기정 아님)**: wip `leases.acquire` `preempt` 기본값 · `hub.cmd is None` vs `gate.enabled` 등가성 · parity 변경 1·3·4번 v3 스펙 대조.

---

## 3. S4 단계적 마이그레이션 (parity → 전환 → 검증)

### Stage 1 — 병행 구축
- `core/cell_state.py` 신규 작성(순수·무상태): `derive_cell_state()` + `check_start_preflight()`.
- 프론트는 아직 `status_model.js` 사용 (**전환 안 함**).

### Stage 2 — parity 테스트
- **입력 스냅샷**: 14단계 분류 전수 + 경계값 커버. 필드: `connected`, `demo`, `dsrState`, `robotMode`, `estopLatched`, `estopReason`, `driverUnresponsive`, `opMode`, `packmlState`, `safeHomeOk`, `moving`. (**`writable` 제외** — v3에서 브라우저 로컬 변수로 분리, `derive_cell_state()` 입력 아님).
- **구 분류기 출력**: `status_model.js`의 `deriveStatusModel`을 node(ES module)로 실행해 스냅샷별 기록 → `(key, level, icon, title, subtitle, banner, pill, recovery)`.
- **신 분류기 출력**: 동일 스냅샷으로 `cell_state.derive_cell_state` 실행.
- **단언(parity) — 정규화 후 비교** (결정 2 확정):

  | 필드 | 옛 (`status_model.js`) | 새 (§3.2) | parity 처리 |
  |---|---|---|---|
  | `status.key/level/icon/title/subtitle/banner/pill` | 평면 | `status.*` | **`status` 래퍼 제거** 후 비교 |
  | `recovery.kind/heading/buttons` | ✓ | ✓ | **직접 1:1** |
  | `recovery.steps` | `{state, text}` | `{state, text}` | **형태 동일 → 직접 비교** |
  | `recovery.primaryBtn` → `primary_btn` | camelCase | snake_case | **이름 정규화** 후 비교 |
  | 옛 `recovery.needControlNote` | ✓ (옛 전용) | — | **제외** (신규는 gates/writable로 대체) |
  | 새 `recovery.need_hazard_ack` | — (옛은 로컬 `recHazardChk`) | ✓ (신규 전용) | **제외** |
  | 새 `status.can_jump_manual`, `gates`, `fsm` | — | ✓ (신규 전용) | **제외** (구 대응물 없음) |

- **픽스처 분리 (의도적 변경 6건 예외)**: 전수 1:1 parity는 아래 **의도적 변경 6건**에서 필연 불일치 → 픽스처를 두 부류로 분리:
  - **불변 티어 (1:1 parity)**: 위 정규화 표대로 구·신 동등 검증 (회귀 방지).
  - **변경 6건 (신규 스펙 검증)**: 아래 표대로 신 분류기 출력 검증 (옛 출력과 1:1 비교 **아님**).

  | # | 조건 | 옛 (`status_model.js`) | 신 (S4) | 옛 코드 근거 |
  |---|---|---|---|---|
  | 1 | alarm_unresponsive | buttons `['reset']` | `['grip_open', 'reset']` | `:190` |
  | 2 | dsr=8 && estopLatched | `sw_estop` (우선) | `dsr_recovery_latched` | `:197` > `:228` |
  | 3 | driverUnresponsive && dsr=1 | `idle_ready` | `driver_waiting` | `:35` (dsr===null만) |
  | 4 | dsr=0 \|\| 15 | `idle_ready` | `dsr_not_ready` | `:374` fallback |
  | 5 | packmlState HELD | buttons `[]` | `['enter_manual','stop_auto']` | `:305` |
  | 6 | opMode auto && packml≠EXECUTE | `execute` | 비-execute | `:312` |

  > 2·5·6번은 wip 수정/v3spec(HELD 탈출)으로 **확정**. 1·3·4번은 옛 동작 실재하나 **v3 스펙 대조는 구현 시 확인**(검증 항목).
- **산출물**: JSON 픽스처(불변 + 변경 6건, 스냅샷 + 기대 출력) + 이를 기준으로 `cell_state.py`를 검증하는 pytest.

### Stage 3 — 프론트 전환 (`status_model.js` 보존)
- `Hub.tick(send=True)`에서 `derive_cell_state()` 호출 후 `d['cell_state']` 탑재.
- `app.js`: `deriveStatusModel({...})` 소비를 `s.cell_state.status.{level,icon,pill}`로 변경 (§5 참조).
- `safety.js`: 43행 `render()` `ReferenceError` → `renderButtons()` 수정, 내부 상태 분기 제거 후 `cell_state.recovery`/`gates.manual_motion` 소비.
- `process.js`: `cell_state.gates.process`/`fsm` 소비.
- `status_model.js`: ~15줄 `OFFLINE_CELL_STATE` 어댑터로 축소 — **이것이 최종 상태** (옵션 A: `getCellState` export, `app.js`/`safety.js`가 import하므로 삭제 불가).

### Stage 4 — 검증 (삭제 없음)
- 전체 회귀(pytest) + E2E(MockBackend) 검증.
- **`status_model.js` 삭제 없음** — Stage 3의 15줄 어댑터가 최종 상태 (옵션 A: `app.js`/`safety.js`/`test_web_hmi.py:134`가 의존).
- 환원은 git revert(Stage 3 커밋 되돌리기 = 385줄 구 분류기 복원).

---

## 4. Pre-flight (방식 A 확정)

- **단일 구현**: `cell_state.check_start_preflight(cell_state, process, order_id) -> (ok, error_code, msg)`.
- `routes_process.py`가 **lease 반납 전**에 호출, 위반 시 lease 건드리지 않고 `409 Conflict`.
- **공통 필수 조건**(v3 49~50행): FSM 연결됨, 드라이버 응답 정상, `estop_latched == False`, `unresolved_count == 0`, `fsm_state in ('IDLE','PAUSED')`, 대상 주문 상태 `QUEUED` 또는 `PAUSED`.
- **SSOT**(v3 34행): 주문 시작 버튼 UI 활성화 조건과 서버 `/api/process/start`의 409 거절 조건이 **동일 판정** 사용.
- **권위 재검증**: 프론트 표시는 자문(advisory)일 뿐, 서버는 클릭 시점에 `check_start_preflight`를 **서버 측에서 재실행**(클라이언트 결과 신뢰 안 함) → TOCTOU 방어.

---

## 5. app.js 수정 상세 (핵심 정정 지점)

**현상 (실증)**:
- `app.js:5` — `import {deriveStatusModel} from '/panels/status_model.js';`
- `app.js:231` — `const stModel = deriveStatusModel({...})` 호출.
- `app.js:244` — `setSceneStatus(stModel.level, \`${stModel.icon} ${stModel.pill}\`)`.
- `app.js:250` — `stModel.level === 'stop'` 소비.
- `app.js:266~274` — `stModel.banner`(`:266`), `stModel.level`(`:267`), `stModel.key === 'disconnected'`(`:271`), `setBanner(..., Boolean(stModel.recovery))`(`:274`) 소비.

**신 스키마와의 차이**: 옛 `deriveStatusModel` 반환은 `{key, level, icon, title, subtitle, banner, pill, recovery}` (평면). 새 `cell_state`는 `status.{key, level, icon, title, subtitle, banner, pill, can_jump_manual}` + 별도 `recovery`/`gates`/`fsm`. → `app.js`의 `.level`/`.icon`/`.pill`은 **`cell_state.status.{level,icon,pill}`**로 이동.

**수정 방식 (결정 1 확정: 옵션 A)**:
- **옵션 A 채택**: `status_model.js` 어댑터가 `getCellState(s) => s?.cell_state || OFFLINE_CELL_STATE`를 export하고, `app.js`/`safety.js`가 `getCellState(s).status.{level,icon,pill}` / `.recovery`를 직접 소비.
- **옵션 B 미채택 이유**: `cell_state`는 서버 계산이라 wrapper가 raw 필드로 derive 불가 → `s`를 받아야 해 호출부 수정이 불가피하고, `deriveStatusModel`(이제 derive 안 함)이라는 오도성 이름만 남음.
- **일관성 요건**: `app.js:5`·`safety.js:2`의 import를 `deriveStatusModel` → `getCellState`로 변경.
- **소비부 수정 지점**: `app.js:231` 호출, `:244`/`:250` 소비(`stModel.level`→`cs.status.level` 등), **`:266~274` 소비**(`stModel.banner`→`cs.status.banner`, `stModel.key`→`cs.status.key`, `stModel.recovery`→`cs.recovery`, 신규 `cs.status.can_jump_manual`), `safety.js:218` 호출, `renderRecoveryCard`(`cs.recovery`/`cs.status` 소비).

**호환성 체크**:
- `test_web_hmi.py:134`가 `/panels/status_model.js` 정적 파일 존재를 검사 → **어댑터는 최종 보존(Stage 4 삭제 없음)** 이므로 이 테스트 수정 불필요. (만일 추후 파일을 삭제하게 되면 이 테스트도 함께 수정해야 함.)

---

## 6. 커밋 순서 (수정안)

의존성 기준 제안 (adjustable):

1. `feat(gateway): packml clear_soft_latch dsr=8 복구 + lease 생명주기 (S3, B6)`
   — wip `packml.py` + `gateway.py` lease hunk + `test_packml_lease.py` + **`routes_arbiter.py:59`**(/api/lease/release HELD 시 STOP_AUTO 제거) + **`block_fsm.py`**(cancel/delete STOP_AUTO 동기화·타 주문 시작 분기, v3 204행) + **`test_web_hmi_v2.py`**(CLEAR_FAULT lease 보존 기대값 갱신). (기반 상태머신, **독립·선행**)
2. `fix(hmi): decouple E-STOP from lease (S1)`
   — wip `routes_manual.py`(v3 재적용) + **`control.js:75~76`**(`estopBtn.disabled` lease 게이팅 → `!me.control_enabled`; **이게 없으면 원격 E-STOP 버튼 계속 잠김**). (**독립·소규모**, cell_state 불필요)
3. `feat(hmi): add core/cell_state single interpreter + SSE cell_state projection (S4)`
   — `cell_state.py` + `hub.py` + parity 픽스처/`test_cell_state.py`. (해석기 기반 — **S2/S4 프론트의 선행**)
4. `fix(hmi): add cell_state pre-flight + TOCTOU restore (S2, B8)`
   — wip `routes_process.py`(v3 재적용) + `test_safety_lease_fixes.py` + **프론트 연결**: `control.js`(setToken 원자 복원)·`process.js`(`lease_restored` 수신 시 setToken 호출) — **4 또는 5 배지 확정 필요**. (3번의 cell_state 사용)
5. `refactor(hmi): switch panels to cell_state thin renderer + HELD escape (S4, B4)`
   — `app.js`(`:231`/`:244`/`:250`/**`:266~274**)/`safety.js`/`process.js`/`status_model.js` 어댑터 + **`index.html` HELD 탈출 버튼 2개**(`#manual-enter-manual`/`#manual-stop-auto`, 현재 `:121`/`:124`만 존재).
6. `refactor(hmi): cooperative pause + PIN (S5, B7)`
   — `block_fsm.py`(B7 협조적 일시정지)/`process.js`/`routes_station.py`(X-Pin) + **`control.js`**(PIN sessionStorage 캐시 + 기록 중 `#rec` 노출 유지) + **`app.js`**(`postRec()` X-Pin 헤더 첨부).
7. `docs: architecture.md lease 회수 범위 + cell_state 구조 반영`

> **결정 3 확정(의존성 기반)**: 독립 백엔드 수정(S3 ①, S1 ②)을 최전방, 그다음 cell_state 기반(③), 이후 의존 항목(S2 ④, S4 프론트 ⑤) → S5 ⑥ → docs ⑦. **핵심 제약: cell_state(③)가 S2(④)·S4 프론트(⑤)보다 먼저.** 원본 명세서 87~89행 순서(2·3·4)는 이 제약만 지키면 동작하나, 위 순서가 의존성을 더 명확히 함.

---

## 7. 검증 체크리스트

- **pytest**: `test_cell_state.py`(신규 — 14단계 전수 + Pre-flight + parity 픽스처), `test_packml_lease.py`, `test_safety_lease_fixes.py`, 기존 전체 스위트.
  - 기준: main baseline **84 passed** → 목표 **≥89 passed** (wip 통과분 포함).
  - 실행: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -m pytest src/robot_gateway/test/ src/m0609_monitor/test/ src/block_control/test/ -q`
  - **`src/block_control/test/` 포함 이유**: 커밋 1·6이 `block_fsm.py`(block_control)를 수정 → 미포함 시 S3/S5 변경 미검증.
- **node syntax**: `node --input-type=module --check` for `app.js`, `control.js`, `status_model.js`, `safety.js`, `process.js`.
- **parity**: `cell_state.py` vs `status_model.js` 스냅샷 비교 전수 통과.
- **E2E (MockBackend)**: E-STOP 무인증, TOCTOU 복구, 복구 데드엔드(dsr=8), HELD 탈출.

---

## 8. 리스크와 롤백

- **롤백 = git revert**: 단일 프로세스 + `no-store`라 커밋 되돌리기 + 재시작이면 캐시/버전 문제 없이 깔끔한 환원. **런타임 fallback/피처플래그 없음**(설계서 SSOT 주장 존중).
- **안전망 = 단계적 마이그레이션 + git revert**: Stage 1~2에선 385줄 구 분류기가 활성 경로로 공존(parity 검증). **Stage 3에서 어댑터로 축소되며 구 분류 경로는 사라짐** → Stage 3 이후 환원은 git revert(Stage 3 커밋 되돌리기 = 구 분류기 복원). Stage 4는 검증만(삭제 없음).
- **주요 리스크와 완화**:
  | 리스크 | 완화 |
  |---|---|
  | S4 전환 회귀 | parity 테스트(Stage 2) + git revert(Stage 3 환원) |
  | `gateway.py` 추출 오염(관측성 WIP 혼입) | hunk 단위 외과수술적 추출(§2) |
  | `app.js`/`safety.js` export 이름 불일치 | §5 옵션 A 확정 — `getCellState`로 일관 적용 |
  | wip 출력 형태 ↔ §3.2 계약 불일치 | 재적용 시 필드 정렬(§2) |

---

## 부록 A. `cell_state` 출력 스키마 (v3 §3.2)

```json
{
  "status": {
    "key": "string (14단계 분류 키)",
    "level": "ok | info | warn | stop | lost",
    "icon": "● | ▲ | ■ | ⚡ | ✋ | ○",
    "title": "string",
    "subtitle": "string",
    "banner": "string (정상 시 빈 문자열)",
    "pill": "string (3D 뷰어 좌상단 배지)",
    "can_jump_manual": "boolean"
  },
  "recovery": null | {
    "kind": "string (복구 유형 키)",
    "heading": "string",
    "need_hazard_ack": "boolean (alarm_unresponsive일 때만 true)",
    "steps": [{ "state": "done | now | next", "text": "string" }],
    "buttons": ["grip_open | clear_estop | reset | exit_recovery | enter_manual | stop_auto"],
    "primary_btn": "string | null"
  },
  "gates": {
    "estop": { "allowed": "boolean (control.enabled)" },
    "manual_motion": {
      "allowed": "boolean",
      "allow_arm": "boolean",
      "allow_home": "boolean (dsr_state==8 시 false)",
      "allow_grip_open_override": "boolean",
      "allow_direct_teach": "boolean",
      "allow_pc_mode": "boolean",
      "reason": "string"
    },
    "process": {
      "can_start_new": "boolean",
      "can_resume_paused": "boolean",
      "can_pause": "boolean",
      "reason": "string"
    }
  },
  "fsm": {
    "connected": "boolean",
    "state": "string (IDLE | PLANNING | ... | OFFLINE)",
    "is_active": "boolean",
    "badge_class": "idle | running | warn | pickup | stop | offline",
    "show_home_warn": "boolean",
    "show_pickup_card": "boolean",
    "intervention": "none | refill | verify | interrupted"
  }
}
```

> **`recovery` nullable**: 복구 카드가 불필요하면 `recovery` 객체 자체가 `null` (옛 `status_model.js` `recovery: null` 분기 + `safety.js` `if(!cs.recovery)` 대응). 카드가 있으면 `kind`은 non-null string.

**입력 계약 (`derive_cell_state`)**: `process` 입력 = `connected`, `fsm_state`, `active_order_id`, `unresolved_count`, `orders` (기본값 `False`/`"OFFLINE"`/`""`/`0`/`[]`). **`writable`은 입력 아님** (브라우저 로컬 변수).

---

## 부록 B. 확정된 결정 사항 (2026-12-17)

1. **§5 export 이름 → 옵션 A 확정**: `status_model.js` 어댑터는 `getCellState(s)`를 export. `app.js`/`safety.js`의 import + 소비부를 `getCellState(s).status.*` / `.recovery`로 변경. (근거: `cell_state`는 서버 계산이라 wrapper가 derive 불가 → 호출부 수정 불가피; "얇은 렌더러" 목표 + 명세서 21행 의도 부합.)
2. **parity `recovery` 매핑 → 정규화 비교 확정**: `kind`/`heading`/`steps`(`{state,text}`)/`buttons`는 직접 1:1; `primaryBtn`↔`primary_btn`은 이름 정규화 후 비교; `needControlNote`(옛 전용)·`need_hazard_ack`(신규 전용)·`can_jump_manual`/`gates`/`fsm`(신규 전용)은 parity 제외. `status` 분류 필드는 `status` 래퍼 제거 후 비교. (상세 표는 §3 Stage 2 참조.)
3. **커밋 순서 → 의존성 기반 확정**: 독립 백엔드(S3, S1) 최전방 → cell_state 기반(③) → 의존 항목(S2 ④, S4 프론트 ⑤) → S5 ⑥ → docs ⑦. 핵심 제약: cell_state가 S2/S4 프론트보다 먼저. (상세는 §6 참조.)