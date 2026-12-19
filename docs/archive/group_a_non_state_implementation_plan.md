# Group A 구현 계획서 (확정안) — 상태·제어권 비충돌 선행 수정 및 경량 관측성

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-17  
> **기준 브랜치**: `main` (`12a3e4a`)  
> **목적**: 후행될 **로봇(DsrState · PackML) + FSM + 제어권(Lease) 통합 상태 개편**과 겹치지 않는 작업(Group A)을 항목별 최적 방식으로 구현한다.

---

## 1. 최종 확정 범위 (항목별 선택 방식)

| 항목 | 확정 방식 | 핵심 구현 내용 |
|---|---|---|
| **B1 (TCP 폴링)** | **방식 2** | `ArbiterStatus.msg`에 `bool tcp_pose_valid` 1줄 추가 + 아비터 `GetCurrentPosx` 저주기 폴러(**모션 `busy` 중 일시정지**, 유휴 시 1~2 Hz) + `Hub.tick()`에서 `operation.busy` 시 `source.set_poll_throttle(busy)` 연동 + 스킬 1.5s 재시도(`_wait_current_pose_base`) |
| **B3 (`system_mode`)** | **방식 2** | 기존 `string system_mode`에 `real` / `virtual` / `mock` / `unknown` 명시(`unknown`은 fail-safe strict) + 아비터 선기동 대비 `unknown` 동안 `_poll_state`에서 5초 주기 `get_robot_system` 재조회 |
| **B5 (진행률 0/0)** | **그대로** | `orders_summary_json`에 `completed_blocks`·`total_blocks`·`skipped_blocks`·`last_error` 정규화 + `style.css`에 `.proc-st-pill.done` 추가 |
| **B9 (`sync_status`)** | **그대로** | `cancel_order`/`delete_order`의 `sync_status` 오호출을 `_report_sync(True, True, None)`로 교체(기존 DB `remaining == 0` 가드 유지) |
| **B10①②** | **그대로** | `driver_connected = (int(msg.dsr_state) >= 0) and (not bool(msg.driver_unresponsive))` 파생 + `needs_regrasp or regrasp` 폴백 |
| **B2 (표시·RBAC)** | **그대로** | `rbac.py`의 viewer `rec` 마스킹 제거(`test_web_hmi_v2.py` 기대값 갱신) + `#rec-note`와 `#toast-note` 분리 |
| **관측성** | **방식 1 (경량)** | `CellEvent.msg` · `/cell/events` 생략. 이미 수신 중인 `operation.recent_cmds` + `process.fsm_state/alert`를 좌측 통합 로그(**4채널 필터**: 전체 / 로봇·안전 / 명령 / 공정·스킬)에 합류 |
| **저장소 위생** | **적용** | `.gitignore`에 `merged.txt`, `src/merged.txt`, `review_bundles/`, `merging.py`, `node_modules/`, `package-lock.json` 추가 |

### 명시적 제외 범위 (후행 상태·제어권 개편에서 별도 처리)
- **B2 기록 시작 권한/인증**, **B4**, **B6**, **B7**, **B8**, **B10③**(실기 3종 실측 대기)
- **안전·제어권 5건** (`packml.py`, `status_model.js`, `routes_manual.py`, `routes_process.py`, `control.js`) 및 **복구 UI 2건** (`status_model.js:190`, `safety.js:107,316`)

### 인터페이스 점검 및 향후 단순화 후보 (현재 미변경)
- `hyeopdong_interfaces` 18종(msg 4, srv 12, action 2) 전수 조사 결과 미사용(0건) 없음.
- 이번에는 `ArbiterStatus.msg`에 `bool tcp_pose_valid` 1줄만 추가하고 `CellEvent.msg`는 신설하지 않음.
- 향후 리팩토링 후보: `SubmitOrder`/`CancelOrder`/`ConfirmPickup`/`BrickDecision` 통합, `SyncStatus` 축소, `SystemCommand` vs `Transition` 경계 정리.

---

## 2. 원자적 커밋 계획
1. `chore: ignore local bundles and node artifacts in .gitignore`
2. `feat(interfaces): add tcp_pose_valid to ArbiterStatus.msg`
3. `fix(robot_gateway,block_control): add idle TCP polling, system_mode re-query, progress/sync fixes (B1, B3, B5, B9, B10)`
4. `fix(hmi): wire busy poll throttle, viewer rec/toast split, DONE badge, and 4-ch unified log (B1, B2, B5, Obs-lite)`
