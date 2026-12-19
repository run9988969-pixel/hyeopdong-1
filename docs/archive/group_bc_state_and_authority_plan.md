# Group B/C 구현 명세서 (v3 확정) — 3계층 상태 · 제어권 통합 개편 및 `core/cell_state`

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-17  
> **기준 브랜치**: `main` (`17760c8`, Group A 완료 후)  
> **원본 설계서**: `~/Documents/group-b-c-상태-제어권-통합-설계서-및-인터페이스-명세서.md` (v3 + `status_model.js` 안 A 확정 반영)

---

## 1. 아키텍처 원칙: 3계층 소유(Write) + 단일 해석기(Read/Gating)

- **상태 소유권은 3계층 독립 유지**:
  1. `dsr_controller2` (`DsrState`)
  2. `robot_gateway` (`PackML` · `Lease`) — `BlockFSM` / `cell_state` 비참조 (아비터 독립성 불변)
  3. `block_control` (`BlockFSM`)
- **상태 해석·허용 판정(Permissives) 단일화**:
  - `m0609_monitor/core/cell_state.py` *(신규, 순수·무상태)* 1곳에서 14단계 분류, 복구 스텝, `gates` 인터락, Pre-flight 검증을 모두 계산.
  - `Hub.tick(send=True)`가 `d['cell_state']`를 SSE로 브로드캐스트.
  - 프론트엔드는 `s.cell_state` + 브라우저 로컬 4변수(`writable`, `armed`, `busy`, `hazardAck`)만 소비하는 **얇은 렌더러**.
- **`status_model.js` 처리 (안 A 확정)**:
  - 기존 250줄 JS 분류 로직은 **100% 삭제** (로직 fallback 없음).
  - 첫 SSE 도착 전(~100ms) `undefined` 참조 에러만 막는 정적 상수 `OFFLINE_CELL_STATE` (`level: 'lost'`, `recovery: null`, 모든 `gates.*.allowed = false`) + `getCellState(s) => s?.cell_state || OFFLINE_CELL_STATE` (~15줄)만 유지해 `import` 및 `test_web_hmi.py` 호환성 보존.

---

## 2. 영역별 구현 명세 (S1 ~ S5)

### S1. E-STOP ↔ Lease 분리 (🔴 안전)
- **`routes_manual.py` (`POST /api/estop`)**:
  - `if not hub.gate.enabled or hub.cmd is None: return 403` (읽기 전용 모드 차단 유지).
  - `X-Control-Token` 필수 제거 (`X-Monitor: 1` CSRF 검증 유지).
  - 감사 로그 `who` spoofing 방지: `gate.verify_role(token, touch=False)` 유효 시 `rec.owner_id`, 아니면 `f"{'local' if is_local else 'remote'}:{handler.client_address[0]}"`.
  - `/api/estop/clear`, `/api/manual/servo_off`는 기존 제어권(`HMI_MANUAL`) 필수 유지.
- **`control.js`**: `estopBtn.disabled = !me.control_enabled`.

### S2. `/api/process/start` Pre-flight(B8) + TOCTOU Lease 복구
- **`core/cell_state.py` (`check_start_preflight(cell_state, process, order_id) -> (ok, error_code, msg)`)**:
  - lease 반납 전 선행 검증, 위반 시 `409 Conflict` (`E_FSM_OFFLINE`, `E_DRV_UNRESPONSIVE`, `E_GW_ESTOP_LATCHED`, `E_FSM_UNRESOLVED_STEPS`, `E_FSM_INVALID_STATE`, `E_ORDER_NOT_STARTABLE`, `E_GW_SAFE_HOME_REQ`).
  - `packml_state == 'HELD'` + 대상 주문 `PAUSED`(이어하기)만 `safe_home_ok` 면제; 신규 시작(`IDLE`)은 `safe_home_ok == True` 강제.
- **`routes_process.py` + `control.js` + `process.js`**:
  - `bridge.start_order()` 실패(`>= 400`) 시 `hub.gate.leases.acquire(owner_id, role='HMI_MANUAL', auth_role, preempt=False)`로 복구.
  - 타인이 그 사이 선점해 실패하면 강제 선점 금지 → `lease_restored: false`.
  - 복구 성공 시 `{lease_restored: true, token, seq, owner, role}` 반환 → 프론트 `controlPanel.setToken(...)`이 `me.has_control`, `me.owner`, `me.role`, `serverOwner`, `serverRole`, `lastSeq`, `sessionStorage`, `onTokenChange`, `render()` 원자 복원 (10 Hz SSE 틱 소실 방어).

### S3. PackML × Lease 생명주기 정합화 (B6 · 복구 데드엔드 · 데드락 4종 방지)
- **`packml.py:235` (`clear_soft_latch`)**: `dsr_state == 8 (RECOVERY)`이면 `IDLE` 대신 `MANUAL_RECOVERY`로 전이.
- **`gateway.py` (`CLEAR_FAULT`, `EXIT_RECOVERY`)**:
  - `CLEAR_FAULT`: 호출자가 이미 유효한 `HMI_MANUAL` lease 보유 시 덮어쓰기 금지.
  - `EXIT_RECOVERY`: `HMI_MANUAL` lease 반납하지 않고 유지.
- **B6 (`HELD` 보호) + 데드락 방지 4종 세트**:
  1. `gateway.py` + `routes_arbiter.py:59`: `AUTO` lease 해제 시 `EXECUTE`만 `STOP_AUTO`, `HELD` 유지.
  2. `block_fsm.py` (`cancel_order` / `delete_order`): `PAUSED` 주문 제거 후 남은 일시정지 주문이 없으면 아비터에 `STOP_AUTO` 전송.
  3. `block_fsm.py` (타 주문 시작 분기): `PackML == HELD`에서 동일 일시정지 주문 재개 시 `RESUME`, 다른 주문 시작 시 `STOP_AUTO → IDLE → START_AUTO`(홈 확인 포함).
  4. `cell_state.py` + `index.html` + `safety.js`: `held` 복구 카드에 `[수동 개입]`(`ENTER_MANUAL`)과 `[자동 종료 (IDLE)]`(`STOP_AUTO`) 버튼 노출.
- **`docs/architecture.md:148`**: lease 회수 범위(`AUTO/DEV`만 회수, `HMI_MANUAL` 유지) 및 `core/cell_state` 구조 반영.

### S4. `core/cell_state` 14단계 분류 · 복구 UI · 공정 UI (B4)
- **14단계 우선순위**:
  1. `disconnected` (`!connected && !demo`)
  2. 물리 안전정지: `hw_estop(6)` → `limit_stop(9,10)` → `servo_off(3)` → `safe_stop(5)`
  3. `clearing` (`packml_state == 'CLEARING'`)
  4. `alarm_unresponsive` (`(estop_latched || ABORTED/ABORTING) && (driver_unresponsive || (dsr_state is None && !demo))`) — 버튼 `['grip_open', 'reset']`, `need_hazard_ack: true`
  5. `dsr_recovery_latched` (`(estop_latched || ABORTED/ABORTING) && dsr_state == 8`) — 버튼 `['grip_open', 'clear_estop']`, `primary_btn: 'clear_estop'`
  6. `sw_estop` (`(estop_latched || ABORTED/ABORTING) && dsr_state != 8`) — 버튼 `['grip_open', 'clear_estop']`
  7. `driver_waiting` (`(driver_unresponsive || dsr_state is None) && !demo`) — `warn`
  8. `dsr_not_ready` (`dsr_state in (0, 15)`) — `warn`
  9. `dsr_recovery` (`dsr_state == 8`) — 버튼 `['exit_recovery']`
  10. `manual_recovery` (`packml_state == 'MANUAL_RECOVERY'`) — 버튼 `['exit_recovery']`
  11. `held` (`packml_state == 'HELD'`) — 버튼 `['enter_manual', 'stop_auto']`
  12. `execute` (`packml_state == 'EXECUTE'` 단독)
  13. `direct_teach` (`robot_mode == 0`)
  14. `idle_not_home` (`!safe_home_ok`) / `idle_ready` (`safe_home_ok`)
- **`d['cell_state']` 출력 스키마**: `{ status, recovery, gates: { estop, manual_motion, process }, fsm }` (v3 설계서 §3.2 준수).
- **프론트 정리**:
  - `status_model.js`: 15줄 `OFFLINE_CELL_STATE` 어댑터로 축소.
  - `safety.js`: 43행 `render()` `ReferenceError` → `renderButtons()` 수정, 내부 상태 분기 제거 후 `cell_state.recovery` / `cell_state.gates.manual_motion` 소비.
  - `process.js`: `ACTIVE_FSM = {PLANNING, PICKING, REGRASPING, PLACING, VERIFYING, RUNNING}` 및 `cell_state.gates.process` / `cell_state.fsm` 소비.

### S5. 파지 중 일시정지(B7) & Step 1 한정 + 경량 PIN/기록 보완
- **B7 (`block_fsm.py` + `process.js`)**: 파지·배치 구간(`PICKING`/`REGRASPING`/`PLACING`)에서 `pause_order()` 시 `pause_requested` 플래그 설정 → 현재 블록 완료(빈 그리퍼 + `safe_z`) 후 `PAUSED` 진입 + 안내 문구 표시.
- **Step 1 한정**: `SessionManager` 이중 토큰 보류. 대신 제어권 획득 모달 PIN을 `sessionStorage`에 캐시해 `#proc-pin` 자동 채움 + `routes_station.py` `/api/record/*`에 `X-Pin` 헤더 허용 + 기록 중 `#rec` 버튼 상시 노출.

---

## 3. 원자적 커밋 순서 및 검증 체크리스트

1. `fix(gateway,block_control): fix RECOVERY clear_soft_latch, HELD deadlock guards, and recovery lease consistency (S3, B6)`
2. `feat(hmi): add core/cell_state single state interpreter and SSE cell_state projection`
3. `fix(hmi): decouple E-STOP from lease and add cell_state pre-flight + TOCTOU restore (S1, S2, B8)`
4. `refactor(hmi): switch web UI panels to cell_state thin renderer with OFFLINE_CELL_STATE and HELD escape (S4, B4)`
5. `fix(block_control,hmi): add cooperative block-boundary pause, lightweight PIN/record support, and update architecture.md (S5, B7)`

- **검증**:
  - `pytest`: `test_cell_state.py` (신규, 14단계 전수 + Pre-flight), `test_packml_lease.py`, `test_safety_lease_fixes.py` (신규), 기존 전체 스위트
  - `node --input-type=module --check`: `app.js`, `control.js`, `status_model.js`, `safety.js`, `process.js`
