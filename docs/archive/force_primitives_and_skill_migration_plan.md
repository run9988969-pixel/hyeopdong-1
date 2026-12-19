# 원자적 힘 제어 프리미티브 확장 및 실기 조립 스킬 이식 구현 계획서

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-16  
> **기준 브랜치**: `main` @ `c6e6fd0` (ROS 2 네이티브 셀 아키텍처 전환 및 3계층 복구 로직 반영 완료)  
> **연계 문서**: [ROS 2 전환 계획서](ros2_migration_plan.md) · [ROS 2 런타임·인터페이스](../architecture_detail/02_runtime_and_interfaces.md) · [ROS 2 상태 전이·복구 매트릭스](../architecture_detail/03_state_diagrams.md) · [스킬 단위테스트 가이드](../guides/skill_unit_testing_guide.md)  
> **원본 실기 검증 레퍼런스**: [build_run.py](../../block_world_game/robot/build_run.py) · [path_plan.py](../../block_world_game/robot/path_plan.py)

---

## 1. 배경 및 목적

### 1.1 현재 상태와 해결하려는 격차
현재 `main` 브랜치는 **게임(`:8610`) → `block_fsm_node` → `m0609_arbiter_node` → 두산 M0609 실기**까지 전 구간 ROS 2 네이티브 파이프라인과 안전·권한·복구 체계가 구축되어 있습니다. 그러나 공정 실행 계층인 `GatewaySkills`는 파이프라인 연동 검증용 1차 단순 동작만 담고 있어, 팀원이 실기에서 검증한 고정밀 조립 알고리즘(`build_run.py`, `path_plan.py`)과 아래 격차가 존재합니다.

| 공정 단계 | 현재 `GatewaySkills` (1차 연동본) | 실기 검증 알고리즘 (`build_run.py` / `path_plan.py`) |
|---|---|---|
| **판 기준점 보정** | 설정값(`plate_top_z=-4.33 mm`) 고정 사용 | 첫 블록 전 닫은 손가락 `force_down(15 N)`으로 스터드 윗면 실측(`contact0`) 자동 보정 |
| **`pick` (집기)** | 티칭 Z로 바로 하강 → `gripper('close')` (그리퍼 각도로만 빈 집기 추정) | 닫은 손가락 `force_down(8 N)` 접촉 Z 실측 → **빈 레인(`-8 mm`) 즉시 감지** + 실측 `top_z` 기준 `grip_z` 자동 보정 |
| **`regrasp` (재파지)** | 단순 90° 회전 및 고정 상승 | `vertical_abc` 수직 정렬 + 180°(또는 목표 회전) 재파지 + 구간 동적 안전 높이 상승 |
| **`transport` (운반)** | 전체 최고층 기준 단일 직선 `safe_z` + 2단 단순 AABB | 구간 경로 상의 블록만 반영하는 동적 높이 + RG2 3단 도면 치수(손가락·링크팔·몸통) + 천장 초과 시 **격자 A\* 우회** |
| **`place` (꽂기)** | 단순 힘 하강 + 위치 `movel` 4점 흔들기 | 이웃 블록 유무 판정 → **[단독]** `amove_periodic` 힘-위글(`wiggle_place`) / **[인접]** 반대쪽 비켜 하강 후 측면 외력 감시 밀착(`slide_to`) + 자유축 위글 + 부분 지지/지붕 `hold_press(25→30→35 N)` |
| **`press_and_verify`** | 단순 힘 하강 + Z 확인 | 지지 중심 선압입(`30 N`) → 대각 귀퉁이 단계 압입(`20~35 N`) → 미달 칸 전체/집중 재압입(`35~45 N`) → Z 공차(`[-4, +1] mm`) 판정 |

### 1.2 레거시 스크립트(`build_run.py`) 직접 실행의 한계와 아비터 통합 근거
실기 로그 분석(2026-12-16 11:46~11:47)에서 확인되었듯, `DSR_ROBOT2`를 직접 호출하는 독립 스크립트는 다음 3가지 구조적 위험을 가집니다:
1. **`dsr_controller2` 단일 서비스 큐 포화**: `D.wait(0.01)`(100 Hz)로 `check_force_condition` / `get_tool_force`를 폴링하면 모니터링 폴러와 겹쳐 서비스 RTT가 `9.9 s`까지 치솟고 상태가 `STALE`에 빠짐.
2. **`TASK_MOTION` 중 힘 해제 충돌(`index=1903`) 및 모션 중첩(`CRC 1017`)**: `amove_periodic` / `amovel` 비동기 모션이 완전히 멈추기(`check_motion == 0`) 전에 `release_force`나 후속 `amovel`을 호출해 드라이버 에러 및 안전정지를 유발함.
3. **아비터 권한·E-STOP 우회**: HMI에서 `[■ E-STOP]`을 눌러도 외부 스크립트 루프가 즉시 끊기지 않거나 힘 제어가 켜진 채 남을 수 있음.

따라서 **제어기 조건 감시와 정리(`finally`)가 필요한 하드웨어 단위 동작 3종(`force_down`, `wiggle_place`, `slide_to`)만 아비터의 원자적 프리미티브로 승격**하고, **상위 조립 전략과 경로 계획은 `block_control`(`GatewaySkills` · `TransportPlanner`)의 순수 Python 계층에 이식**합니다.

---

## 2. 착수 전 고정하는 5대 핵심 기술 불변식 (Invariants)

### 2.1 불변식 ①: `dsr_controller2` 큐 보호용 25 Hz 스로틀링 및 안전 종료 시퀀스
- 아비터 `DoosanBackend` 내부의 조건 폴링(`check_force_condition`, `check_position_condition`, `get_tool_force`, `check_motion`) 주기는 **`40 ms (25 Hz)`**로 고정합니다. (기존 100 Hz 대비 서비스 호출량 75% 감소, `25 mm/s` 이하 저속 힘 제어에서 위치 분해능 `≤ 1.0 mm`로 충분)
- **비동기 모션 + 힘 제어 복합 프리미티브(`wiggle_place`, `slide_to`)의 종료 순서 강제 (`finally` 블록)**:
  1. 활성 비동기 모션(`amove_periodic` / `amovel`)이 있으면 **`MoveStop(DR_SSTOP)`** 먼저 전송
  2. **`CheckMotion() == 0`** (완전 정지) 확인 대기 (40 ms 간격, 최대 1.5 s; 초과 시 `DR_QSTOP` 폴백)
  3. 정지 확인 후 **`ReleaseForce(time=0.0)` → `ReleaseComplianceCtrl(time=0.0)`** 순차 호출
  - 이를 통해 `TASK_MOTION` 중 힘 해제 거부(`index=1903`)와 후속 모션 중첩을 원천 차단합니다.

### 2.2 불변식 ②: `dsr_msgs2` 원시 서비스 호출 시 `DR_COND_NONE = -10000.0` 규약 준수
`DSR_ROBOT2.py` 래퍼와 달리 `dsr_msgs2/srv/CheckForceCondition` 및 `CheckPositionCondition` 원시 ROS 2 서비스를 직접 호출할 때는 아래 두 규칙을 반드시 지켜야 합니다 (`ws_dsr` `DSR_ROBOT2.py:287, 5473` 및 `dsr_controller2.cpp:1550, 1566` 교차 검증 완료):
- **미사용 경계값은 `0.0`이 아니라 `DR_COND_NONE = -10000.0`**:
  - `CheckForceCondition(axis=DR_AXIS_Z, min=th, max=-10000.0, ref=DR_BASE)` — `max=0.0`으로 보내면 `th <= |Fz| <= 0.0`이 되어 영구 `False`가 반환됨.
  - `CheckPositionCondition(axis=DR_AXIS_Z, min=-10000.0, max=z_max_base, ref=DR_BASE, mode=DR_MV_MOD_ABS, pos=[0]*6)` — 상한(`z <= z_max_base`)만 검사할 때 `min=-10000.0` 필수.
- **반환값 해석**: 원시 서비스 응답 `res.success == True`가 **"조건 만족"**을 의미함 (`DSR_ROBOT2`의 `0` 반환과 대응).

### 2.3 불변식 ③: 제어기 User Coordinate 슬롯(`101..200`) 무사용 — `BoardTransform` 기반 `DR_BASE` / `DR_TOOL` 단일화
- 두산 제어기의 `set_user_cart_coord`는 호출할 때마다 `101..200` 슬롯을 소모하여 장기 운전 시 슬롯 고갈 오류를 일으킵니다.
- 본 이식에서는 제어기에 사용자 좌표계를 등록하지 않고, 이미 검증된 `StationLoader.board_transform` (`T_base←board` 4×4 강체 변환)을 사용해 모든 판 좌표 `(X_u, Y_u, Z_u, 0, 180, C_u)` ↔ 베이스 좌표 `[x, y, z, a, b, c]` 변환을 Python에서 수행합니다.
- 이웃 블록 인접 시 사용하는 **판 축 제한 진동(`amp_board = [ax, ay, 0, 0, 0, az]`)**은:
  - 그리퍼 ZYZ 자세 `(A, 180°, C)`에서 툴 XY 축 방향을 판 XY 축과 매핑해 `DR_TOOL` 진폭 `[amp_tx, amp_ty, 0, 0, 0, amp_rz]`로 회전 변환하여 `MovePeriodic(ref=DR_TOOL)`에 전달합니다 (`MovePeriodic.srv`는 `DR_BASE(0)`/`DR_TOOL(1)`만 정식 지원하므로 제어기 호환성도 완벽히 확보됨).

### 2.4 불변식 ④: ROS 2 내부 어댑터와 원격 HTTP 클라이언트(`:8609`) 100% 대칭 제공
- `block_fsm_node`가 사용하는 `Ros2GatewayAdapter` (`ExecuteMotion` Action 경유)뿐 아니라,
- 원격 개발자 PC에서 `skill_test` 및 커스텀 스킬 단위테스트에 사용하는 `GatewayClient` (`:8609/api/gateway/*` → `Ros2GatewayProxy` → `ExecuteMotion` Action 경유)에도 **동일한 3개 메서드(`force_down`, `wiggle_place`, `slide_to`)와 반환 데이터 구조**를 노출합니다.

### 2.5 불변식 ⑤: `BlockFSM` 표준 복구 상태(`PAUSED_REFILL` · `PAUSED_VERIFY` · `ABORTED`)와의 정합 매핑
`build_run.py`에서는 모든 실패가 `raise Abort(...)` 단일 예외로 끝났으나, 이식 후에는 `BlockFSM` 11상태 복구 흐름에 맞춰 아래처럼 정밀 분기합니다:
- 레인 접촉 Z가 기대치보다 `LANE_EMPTY_MM (8.0 mm)` 이상 낮음 → **`SkillResult.fail(REFILL, ...)`** → `BlockFSM`이 `PAUSED_REFILL`로 일시정지 후 작업자 블록 보충(`REFILL_DONE`) 시 즉시 재개
- 압입 후 블록 높이가 공차(`[-4.0, +1.0] mm`)를 벗어남 → **`SkillResult.fail(VERIFY_FAIL, ...)`** → `BlockFSM`이 `PAUSED_VERIFY`로 일시정지 후 작업자 `재검증(VERIFY_RETRY)` 또는 `건너뛰기(VERIFY_SKIP)` 선택 가능
- 힘 센서 바이어스 이상(`|Fz0| > 10 N`), 티칭 Z 과오차(`> 10 mm`), 하강 시 그리퍼 간섭(`descent_hits`), E-STOP/안전정지 → **`SkillResult.fail(ABORT, ...)`** → `ABORTED` 안전 정지

---

## 3. 아비터 신규 원자적 힘 프리미티브 3종 상세 설계

### 3.1 `ExecuteMotion.action` IDL 확장 (`src/hyeopdong_interfaces/action/ExecuteMotion.action`)
기존 `TYPE_MOVE_LINE(1) ~ TYPE_STEP_JOG(6)` 필드를 100% 보존하면서 `motion_type` 상수 3개와 힘·진동·종료조건 필드를 추가합니다.

```text
# 추가 motion_type 상수
uint8 TYPE_FORCE_DOWN   = 7   # Z 하향 순응+힘 가압 후 목표 힘 도달 시 정지 및 접촉 좌표 반환
uint8 TYPE_WIGGLE_PLACE = 8   # 순응+힘 가압 + 비동기 주기 진동(amove_periodic) 중 목표 Z 도달 시 정지
uint8 TYPE_SLIDE_TO     = 9   # Z 하향 가압 유지 + 저속 직선 이동 중 측면 외력(ΔFxy) 감지 시 정지

# 추가 Goal 파라미터 (기존 필드 아래 확장)
float32 force_push_n          # 하향 가압 목표 힘 크기 (양수 N, 내부에서 -force_push_n 적용)
float32 force_threshold_n     # TYPE_FORCE_DOWN 접촉 판정 임계 힘 (양수 N) 또는 TYPE_SLIDE_TO 측면 ΔFxy 한계 (N)
float32 hold_sec              # 힘 도달 후 유지 시간 (s)
float32 timeout_sec           # 조건 감시 최대 대기 시간 (s)
float32 min_travel_mm         # 최소 하강 이동량 (mm, 0 이하 비활성; 오검출 시 바이어스 보정 1회 재시도)
float32 target_z_max_mm       # TYPE_WIGGLE_PLACE 맞물림 판정 상한 Base Z (mm, cur_z <= target_z_max_mm 시 성공)
float64[6] periodic_amp       # TYPE_WIGGLE_PLACE 진폭 [mm, mm, mm, deg, deg, deg]
float64[6] periodic_period    # TYPE_WIGGLE_PLACE 주기 [s x 6]
string periodic_ref           # 'tool' (기본) 또는 'base'
float64[6] stiffness          # 순응 제어 강성 (빈 배열/0이면 프리미티브별 기본 강성 사용)
---
# 추가 Result 필드 (기존 ok, http_equiv_code, error_code, message, final_pose 유지)
bool condition_met            # 접촉/맞물림/측면접촉 조건 달성 여부 (타임아웃 완주와 구분)
float64 contact_z_mm          # 정지 시점 실측 Base Z (mm)
float64 travel_mm             # 시작점 대비 실제 이동 거리 (mm)
```

> **호환성 참고**: `TYPE_WIGGLE_PLACE`와 `TYPE_SLIDE_TO`에서 타임아웃까지 조건이 안 맞더라도 로봇이 정상 정지·해제되었다면 `ok=True, condition_met=False, final_pose=...`로 반환하여, 상위 스킬(`GatewaySkills.place`)이 `hold_press`나 `press_and_verify` 후속 단계로 유연하게 넘어가거나 `VERIFY_FAIL`로 분기할 수 있게 합니다 (단, E-STOP·드라이버 알람·센서 바이어스 초과 시에는 `ok=False`).

### 3.2 `DoosanBackend` 추가 DSR 서비스 클라이언트 및 프리미티브별 실행 규약

`DoosanBackend._srvs` (`io_cb_group`)에 아래 4개 두산 표준 서비스 클라이언트를 추가합니다:
- `check_force`: `CheckForceCondition` → `/dsr01/force/check_force_condition`
- `check_pos`: `CheckPositionCondition` → `/dsr01/force/check_position_condition`
- `move_periodic`: `MovePeriodic` → `/dsr01/motion/move_periodic`
- `get_tool_force`: `GetToolForce` → `/dsr01/aux_control/get_tool_force`

#### ① `force_down(push_n, threshold_n, hold_sec=0.0, timeout_sec=10.0, min_travel_mm=0.0, stiffness=STX_HARD)`
1. 시작 전 `current_posx(ref=0)`으로 `z0_base` 측정. `min_travel_mm > 0`이면 `get_tool_force(ref=0)`로 초기 `fz0` 확인:
   - `|fz0| > 10.0 N` (`FZ_BIAS_MAX`)이면 즉시 `CommandResult(False, '힘 센서 초기 바이어스 초과', error_code='FORCE_BIAS')` 반환.
   - 양의 바이어스 `bias = max(fz0, 0.0)`만큼 `push_eff = push_n + bias`, `th_eff = threshold_n + bias` 자동 보정.
2. `try:` 블록 진입:
   - `TaskComplianceCtrl(stx=stiffness, ref=DR_BASE, time=0.0)` → `0.15 s` 안정화 대기 (취소 이벤트 감시 포함)
   - `SetDesiredForce(fd=[0, 0, -push_eff, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], ref=DR_BASE, time=0.0, mod=DR_FC_MOD_ABS)`
   - `40 ms` 주기로 취소(`cancel_checker`), 안전정지(`dsr_state`), `CheckForceCondition(axis=DR_AXIS_Z, min=th_eff, max=-10000.0, ref=DR_BASE)` 확인
   - 조건 만족 시 `hold_sec` 대기(취소 감시 포함) → `current_posx(ref=0)`로 `final_pose` 및 `z1_base` 측정
3. `finally:` 블록에서 **`ReleaseForce` → `ReleaseComplianceCtrl`** 100% 보장.
4. `min_travel_mm > 0`이고 `(z0_base - z1_base) < min_travel_mm`이면 `0.3 s` 대기 후 1회 재시도, 재실패 시 `error_code='FORCE_FALSE_TRIGGER'`로 실패 반환.

#### ② `wiggle_place(target_z_max_mm, push_n=20.0, amp=WIGGLE_AMP, period=WIGGLE_PERIOD, timeout_sec=5.0, periodic_ref='tool', stiffness=STX_SOFT)`
1. `try:` 블록 진입:
   - `TaskComplianceCtrl(stx=stiffness, ref=DR_BASE, time=0.0)` → `0.15 s` 대기
   - `SetDesiredForce(fd=[0, 0, -push_n, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], ref=DR_BASE, time=0.0, mod=DR_FC_MOD_ABS)`
   - `MovePeriodic(amp=amp, periodic=period, acc=0.2, repeat=20, ref=DR_TOOL if periodic_ref=='tool' else DR_BASE, sync_type=1)` (비동기 기동)
   - `40 ms` 주기로 취소/안전정지 + `CheckPositionCondition(axis=DR_AXIS_Z, min=-10000.0, max=target_z_max_mm, ref=DR_BASE, mode=0)` 또는 `CheckMotion() == 0` 폴링
   - `target_z_max_mm` 이하 도달 시 `condition_met = True` 마킹 후 즉시 루프 종료
2. `finally:` 블록:
   - **`MoveStop(DR_SSTOP)` → `CheckMotion() == 0` 대기 → `0.2 s` 안착 대기 → `ReleaseForce` → `ReleaseComplianceCtrl`**
   - `current_posx(ref=0)` 측정 후 `CommandResult(True, ..., data={'condition_met': condition_met, 'contact_z_mm': final_pose[2], 'final_pose': final_pose})` 반환.

#### ③ `slide_to(target_pose_base, vel=5.0, force_limit_n=5.0, push_n=5.0, timeout_sec=8.0, stiffness=STX_SLIDE)`
1. 시작 전 `get_tool_force(ref=0)`로 초기 수평 외력 `(fx0, fy0)` 측정.
2. `try:` 블록 진입:
   - `TaskComplianceCtrl(stx=stiffness, ref=DR_BASE, time=0.0)` → `0.15 s` 대기
   - `SetDesiredForce(fd=[0, 0, -push_n, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], ref=DR_BASE, time=0.0, mod=DR_FC_MOD_ABS)`
   - `MoveLine(pos=target_pose_base, vel=[vel, 30.0], acc=[vel*2, 60.0], ref=DR_BASE, mode=0, sync_type=1)` (비동기 직선 이동)
   - `0.15 s` 초기 가속 스킵 후 `40 ms` 주기로 `get_tool_force(ref=0)` 측정:
     - `hypot(fx - fx0, fy - fy0) > force_limit_n` 이면 `condition_met = True` (이웃 블록 벽 접촉) → 루프 종료
     - `CheckMotion() == 0` 이면 목표점 완주(`condition_met = False`) → 루프 종료
3. `finally:` 블록:
   - **`MoveStop(DR_SSTOP)` → `CheckMotion() == 0` 대기 → `0.2 s` 대기 → `ReleaseForce` → `ReleaseComplianceCtrl`**
   - `current_posx(ref=0)` 측정 후 멈춘 실제 `final_pose`와 `condition_met`(`hit`) 반환.

---

## 4. `block_control` 경로 계획기 및 5단계 스킬 고도화 설계

### 4.1 `AStarSceneTransport` (`src/block_control/block_control/transport.py` 확장)
기존 `TransportPlanner` 인터페이스를 유지하면서 `block_world_game/robot/path_plan.py`의 기하·우회 알고리즘을 정식 플래너로 통합합니다 (`SafeZTransport`도 경량 폴백으로 보존).
- **RG2 3단 도면 기하 반영**: 파지 개구폭(`opening_for`)에 따라 ① 손가락 패드(`0~30 mm`), ② 링크 팔(`30~81 mm`, 측면 돌출 `+19.5 mm`), ③ 하우징 몸통(`81 mm~`, `65×36 mm` 회전 포락선) + 파지 블록 바닥 돌출량(`held_below_tcp`) 계산.
- **구간 한정 동적 안전 높이 (`need_z_line`)**: 전체 보드의 최고층이 아니라 **출발점→도착점 선분이 실제로 지나는 띠 영역의 기배치 블록**만 검사해 불필요한 고공 상승을 제거.
- **천장 도달 한계(`Z_MAX_U = 300 mm`) 초과 시 격자 A\* 우회**: 직선 경로가 고층 타워에 막히면 `24×24 + pad(6)` 격자에서 A\*로 우회 경유점 열을 생성하고, 각 경유점을 `BoardTransform.board_to_base_pose()` + `normalize_zyz_pose()`로 변환해 `waypoints_base`로 반환.
- **하강 간섭 사전 검사 (`descent_hits`)**: `place` 직전 수직 하강(및 이웃 회피 오프셋 하강) 위치에서 손가락·링크팔·하우징이 주변 기배치 블록과 닿는지 검사해 충돌 전 안전하게 차단.

### 4.2 `GatewaySkills` 5단계 실기 알고리즘 매핑 (`src/block_control/block_control/gateway_skills.py`)

```mermaid
flowchart LR
    P0["(주문 첫 블록 1회)\ncalibrate_plate\nforce_down 15N"] --> P1["1. pick\n닫은 손가락 force_down 8N\n빈 레인(REFILL) 검사\n실측 top_z 기준 파지"]
    P1 --> P2["2. regrasp (필요 시)\n수직 정렬 + 회전 재파지\n구간 동적 안전 높이 상승"]
    P2 --> P3["3. transport\nAStarSceneTransport\n동적 높이 / A* 우회"]
    P3 --> P4["4. place\n단독: wiggle_place\n인접: 비켜하강→slide_to→자유축 wiggle\n걸침/지붕: hold_press(25~35N)\n그리퍼 열기"]
    P4 --> P5["5. press_and_verify\n지지중심 30N → 대각 귀퉁이 20~35N\n미달 시 35~45N 재압입\n공차 이탈 시 VERIFY_FAIL"]
```

| 메서드 | 상세 동작 및 파라미터 (`station.yaml` / `robot_config.json` 튜닝 가능) | 반환 (`SkillResult`) |
|---|---|---|
| **`calibrate_plate`** *(옵션, 기본 활성)* | 주문 시작 후 첫 블록 실행 전 1회, 닫은 손가락으로 첫 블록 지지 스터드 위에서 `force_down(15 N, th=10 N, min_travel=1.0 mm)` → 실측 `plate_top_z` 오프셋 저장 (`±8 mm` 초과 시 `ABORT`) | 내부 보정값 갱신 (Mock/dry-run 시 자동 스킵) |
| **`pick(task)`** | 1) 그리퍼 닫기(`close`) → 레인 상공 진입 → 예상 접촉점 `+30 mm`까지 저속 이동<br>2) `force_down(8 N, th=6 N, hold=0.3 s, min_travel=1.0 mm)`으로 블록(돌기) 윗면 접촉 Z 실측<br>3) `d = z_contact - z_expected`: `d < -8.0 mm`이면 **빈 레인(`REFILL`)**, `|d| > 10.0 mm`이면 **좌표 이상(`ABORT`)**<br>4) `+2.5 mm` 상승 → 그리퍼 열기(`open`) → 실측 `grip_z = z_contact - tip - stud - grasp_depth` 하강 → 닫기(`close`) → `lift_for()` 동적 안전 높이 상승 | `OK` / `REFILL` / `ABORT` |
| **`regrasp(task)`** | `needs_regrasp`가 거짓이면 즉시 `OK`. 참이면 재파지 스테이션 상공 이동 → 안착(`gz+1 mm`) → 열기 → 상공 후퇴 → 목표 각도 회전(`normalize_zyz_pose`) → 재파지 → `lift_for()` 동적 안전 높이 상승 | `OK` / `ABORT` |
| **`transport(task, placed)`** | `AStarSceneTransport.plan()`으로 다중 경유점 산출 → 경유점별 `move_line` 실행 | `OK` / `ABORT` |
| **`place(task)`** | 1) `descent_hits` 하강 간섭 검사<br>2) 같은 층 인접 블록(`neighbours`) 없을 때: `Z + 6 mm` 이동 → `wiggle_place(z_max=Z + 3 mm, push=20 N)`<br>3) 같은 층 인접 블록 있을 때: 이웃 반대쪽 `6 mm` 비켜 `Zs = Z + stud + 1 mm` 하강 → `slide_to(vel=5, f_lim=5 N, push=5 N)` 밀착 → 자유축 제한 `wiggle_place`<br>4) 부분 지지(`support[0] < support[1]`) 또는 `slope` 지붕이면 열기 전 `hold_press(25→30→35 N)` 수행 (`HOLD_SLIP=3 mm` 미끄럼 방어)<br>5) 그리퍼 열기(`open`) 후 안전 상승 | `OK` / `ABORT` |
| **`press_and_verify(task)`** | 1) `slope`는 놓기 전 `hold_press`로 결합 완료되므로 즉시 `OK`<br>2) 일반 블록(`2x2`, `3x2`): 그리퍼 닫기(`close`) → 지지 칸 중심 `force_down(30 N)` 선압입 → 대각 순서 귀퉁이 `press_cell([20, 25, 30, 35] N)` + 실측 높이 `exp + [-4.0, +1.0] mm` 검사<br>3) 미달 칸 존재 시 전체 칸 `35 N` 고르게 압입 후 미달 칸 `[35, 40, 45] N` 재시도 → 최종 미달 시 **`VERIFY_FAIL`** | `OK` / `VERIFY_FAIL` / `ABORT` |

> **단위테스트 호환성**: `GatewaySkills(..., use_force_pick=True, calibrate_first=True)` 플래그를 두어, 기존 `skill_test --step place`처럼 앞 단계(`pick`) 없이 특정 단계만 단독 호출할 때도 `calibrate_first=False` 또는 기본 `plate_top_z`로 즉시 독립 실행되게 보장합니다.

---

## 5. 단계별 구현 계획 (4 Stages) 및 변경 대상 파일

### Stage F1 — IDL 및 아비터 백엔드 원자적 힘 프리미티브 3종 구현
- **수정 파일**:
  - `src/hyeopdong_interfaces/action/ExecuteMotion.action`: `TYPE_FORCE_DOWN(7)`, `TYPE_WIGGLE_PLACE(8)`, `TYPE_SLIDE_TO(9)` 및 파라미터/결과 필드 추가
  - `src/robot_gateway/robot_gateway/backend.py`: `RobotBackend` 추상/기본 인터페이스에 `force_down`, `wiggle_place`, `slide_to` 추가
  - `src/robot_gateway/robot_gateway/backends/doosan_backend.py`: DSR 서비스 4종 연결, 25 Hz 스로틀링, `DR_COND_NONE=-10000.0`, 바이어스 보정, `MoveStop → CheckMotion==0 → ReleaseForce → ReleaseComplianceCtrl` 안전 종료 구현
  - `src/robot_gateway/robot_gateway/backends/mock_backend.py`: `FaultInjectableMockBackend`에 3종 시뮬레이션 및 fault injection 훅(빈 레인 오프셋, 센서 바이어스 초과, 측면 벽 접촉, 위글 미달 등) 추가
  - `src/robot_gateway/robot_gateway/gateway.py` & `arbiter_node.py`: 직렬화 가드(`_run_serialized`), `abort_epoch` 취소 연동, `ExecuteMotion` 디스패치 연결

### Stage F2 — ROS 2 / HTTP 어댑터 및 원격 클라이언트 대칭 연결
- **수정 파일**:
  - `src/robot_gateway/robot_gateway/ros2_proxy.py`: `Ros2GatewayProxy`에 3종 프리미티브 Action 호출 추가
  - `src/m0609_monitor/m0609_monitor/web/routes_gateway.py`: `POST /api/gateway/{force_down,wiggle_place,slide_to}` 라우트 추가
  - `src/robot_gateway/robot_gateway/http_client.py`: `GatewayClient`에 `force_down`, `wiggle_place`, `slide_to` 메서드 추가 (원격 팀원 단위테스트 지원)
  - `src/block_control/block_control/gateway_skills.py` (`GatewayAdapter`) & `ros2_adapter.py` (`Ros2GatewayAdapter`): `ExecuteMotion` 3종 Goal/Result 매핑

### Stage F3 — `AStarSceneTransport` 및 `GatewaySkills` 실기 조립 알고리즘 이식
- **수정/추가 파일**:
  - `src/block_control/block_control/scene_plan.py` *(신규, 순수 Python)* & `transport.py`: `path_plan.py`의 RG2 3단 기하·구간 동적 높이·격자 A\* 우회·하강 간섭 검사를 `AStarSceneTransport(TransportPlanner)`로 모듈화
  - `src/block_control/block_control/gateway_skills.py`: `calibrate_plate`, 힘 기반 `pick`, `regrasp`, `place`(`wiggle_place` + `slide_to` + `hold_press`), `press_and_verify`(중심+대각 다단계 압입 검증) 구현 및 `placed` 컨텍스트 연동
  - `src/block_control/block_control/skill_test_cli.py`: `--no-calibrate`, `--simple-pick` 등 단위테스트 편의 옵션 보강

### Stage F4 — 단위/통합 테스트 및 실기 단계별 검증
- **신규/보강 테스트**:
  - `src/robot_gateway/test/test_force_primitives.py` *(신규)*: 3종 프리미티브 정상/타임아웃/바이어스오류/E-STOP 즉시 중단 및 `finally` 힘 해제 보장 검증
  - `src/block_control/test/test_scene_transport.py` *(신규)*: RG2 3단 하우징 간섭, 구간 동적 높이, 고층 타워 A\* 우회, `descent_hits` 골든 테스트 (`path_plan.py` 기존 7개 케이스 포함)
  - `src/block_control/test/test_gateway_skills_force.py` *(신규)*: 빈 레인 → `REFILL`(`PAUSED_REFILL`), 단독/인접 블록 `place`, 걸친 블록/지붕 `hold_press`, 덜 끼워진 칸 재압입 및 최종 실패 → `VERIFY_FAIL`(`PAUSED_VERIFY`) E2E 검증

---

## 6. 검증 전략 (L1 ~ L4)

| 단계 | 환경 | 검증 항목 및 합격 기준 |
|---|---|---|
| **L1 단위 검증** | 로컬 `pytest` (`MockBackend`) | 기존 166건 회귀 0건 + 신규 힘 프리미티브·A\* 경로·스킬 분기(`OK`/`REFILL`/`VERIFY_FAIL`/`ABORT`) 전 케이스 통과 |
| **L2 ROS 2 셀 통합** | `m0609_arbiter_node --mock` + `block_fsm_node` | `ExecuteMotion` Action 7/8/9번 호출, 도중 `E-STOP` 시 힘 해제 플래그 `force_active == False` & `comp_active == False` 100% 보장 |
| **L3 실기 단발 스모크** | 실기 M0609 (`skill_test` + `DEV` PIN) | ① 허공/스펀지 `force_down(8 N)` 접촉 정지 및 RTT(`< 50 ms`) 확인<br>② 빈 레인 1회 `REFILL` 감지 확인<br>③ `2x2/red` 1블록 `pick → transport → place(wiggle) → verify` 저속 통과 |
| **L4 실기 E2E 완주** | `:8610` 웹 주문 → `:8609` HMI | ① 인접 블록(`slide_to`) 포함 1층 2~3블록 조립<br>② `tower-7-2x2.json` 다층 적층 및 `slope` 지붕 결합 → `WAITING_PICKUP` 수거 확인 |
