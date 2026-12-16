# 통합 인터페이스 명세서 (JSON 스키마 · HTTP/SSE API · ROS 2 `dsr_msgs2`)

> **문서 성격**: 본 프로젝트의 **단일 인터페이스 원본(Single Source of Truth)** — 데이터 스키마, HTTP/SSE API, `dsr_msgs2` 토픽·서비스 명세  
> **작성일**: 2026-12-15  
> **상위 문서**: [문서 목차](../README.md) · [시스템 아키텍처 v2.0](../architecture.md) · [상세 구현 설계서](./v2_detailed_design.md)

---

## 1. 표준 데이터 스키마 5종 (JSON / YAML)

### 1.1 `MapDesign` (순수 설계도 — 사용자 웹 → 주문 저장소 / `assembly_planner`)
조립 순서(`order`)·파지(`grip`)·가압(`press`)·재파지(`regrasp`) 없이 순수 배치 도면만 담습니다. 높이는 `slope`(1.5층 = 28.5 mm) 대응을 위해 `base_mm` 절대 높이 기준을 사용합니다.

```json
{
  "version": 1,
  "board": { "cols": 24, "rows": 24, "pitch_mm": 15.95, "layer_mm": 19.0 },
  "blocks": [
    { "id": 14, "type": "slope", "color": "red",  "x": 10, "y": 8, "layer": 1, "base_mm": 0.0,  "rotation": 0 },
    { "id": 16, "type": "2x2",   "color": "blue", "x": 10, "y": 9, "layer": 3, "base_mm": 28.5, "rotation": 0 }
  ]
}
```

### 1.2 `AssemblyPlan` (실행 계획 — `assembly_planner` → `block_fsm`)
```json
{
  "version": 1,
  "robot_ready": true,
  "ungrippable": [],
  "violations": [],
  "board": { "cols": 24, "rows": 24, "pitch_mm": 15.95, "layer_mm": 19.0, "max_layer": 7, "max_top_mm": 133.0 },
  "blocks": [
    {
      "order": 1, "id": 14, "type": "slope", "color": "red",
      "x": 10, "y": 8, "layer": 1, "base_mm": 0.0, "rotation": 0,
      "grip": "y",
      "regrasp": false,
      "placement_strategy": "default_wiggle",
      "press": [[10, 8], [10, 9], [11, 8], [11, 9]]
    }
  ]
}
```
- `regrasp`: `3x2` · `slope` 블록이 레인 파지 방향과 놓기 방향이 어긋날 때 `regrasp_station`을 거쳐 방향을 돌려 다시 잡을지 여부.

### 1.3 `AssemblyProgress` & `AssemblyStateDB` (`block_fsm` → HMI / 사용자 웹 / `moveit_planner`)
```json
{
  "order_id": "ORD-001",
  "fsm_state": "PLACING",
  "packml_state": "EXECUTE",
  "total_blocks": 42,
  "completed_ids": [1, 2, 3],
  "interrupted_block": null,
  "active_block": { "order": 4, "id": 14, "type": "slope", "color": "red", "layer": 1 },
  "holding_block": { "type": "slope", "color": "red" },
  "db_synced": true,
  "scene_synced": true,
  "alert": null,
  "queue_count": 1
}
```
- `fsm_state`: `IDLE` | `PLANNING` | `PICKING` | `REGRASPING` | `PLACING` | `VERIFYING` | `PAUSED_REFILL` | `PAUSED_VERIFY` | `WAITING_PICKUP` | `DONE` | `ABORTED`
- `brick_steps.status` (State DB 내부): `PENDING` | `IN_PROGRESS` | `COMPLETED` | `UNKNOWN_INTERRUPTED` | `SKIPPED` (`substep`: `PICKING` | `REGRASPING` | `TRANSPORT` | `PLACING` | `VERIFYING` 병행 기록)

### 1.4 `config/station.yaml` v2 (일반화 티칭 좌표 — 12/14 실측 보드 기준 반영)
```yaml
version: 2
tcp_name: "GripperDA_v2"
board_frame:
  mode: "software_mapper"      # "software_mapper" | "controller_user"
  user_coord_id: 101           # controller_user 모드일 때 DRCF 사용자 좌표계 ID (101~200)
  flip_y: true                 # 게임 Y축(화면 아래 +)과 로봇 +Y축 반전 보정
  plate_top_z_mm: -9.95        # 3점(p00,p_x,p_y)이 정의하는 보드 평면(T_base<-board / User Frame 101) 대비 판 윗면 Δz 실측값
points:
  # 판 기준점: 2x2 블록 중심 기준 (거리 22칸 = 350.9 mm, 실측 351 mm · 직각도 90±2° · 오른손 검증)
  - id: "p00"
    group: "board_ref"         # board_ref | feeder | regrasp | safe | custom
    pose: [301.1, -179.0, 40.0, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { role: "origin", cell_x: 0, cell_y: 22 }
    note: "판 원점 ③ (게임 (0,22) 2x2 블록 중심)"
  - id: "p_x"
    group: "board_ref"
    pose: [652.0, -179.0, 40.0, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { role: "axis_x", cell_x: 22, cell_y: 22 }
    note: "+X 기준점 ① (게임 (22,22) 2x2 블록 중심)"
  - id: "p_y"
    group: "board_ref"
    pose: [301.1, 172.0, 40.0, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { role: "axis_y", cell_x: 0, cell_y: 0 }
    note: "+Y 기준점 ④ (게임 (0,0) 2x2 블록 중심)"
  - id: "lane_2x2_red"
    group: "feeder"
    pose: [380.0, -263.2, 46.26, 144.32, 176.93, 176.75]
    coord_ref: "base"
    meta: { block_type: "2x2", color: "red", top_z_min: 5.0, top_z_max: 65.0 }
    note: "공급대 1번 레인"
  - id: "regrasp_1"
    group: "regrasp"
    pose: [459.27, 232.85, 47.86, 16.7, -178.73, 47.15]
    coord_ref: "base"
    meta: { for: ["3x2", "slope"] }
    note: "방향 전환용 재파지 스테이션"
  - id: "discard"              # 선택. 없으면 임시 자리 (베이스 약 (360, 240), 판 위 40 mm)
    group: "custom"
    pose: [360.0, 240.0, 81.0, 0.0, 180.0, 0.0]
    coord_ref: "base"
    note: "끼움 실패 블록 폐기 자리 (그리퍼를 여는 높이로 교시)"
```

### 1.5 `config/assembly_rules.json` (판·블록·규칙 단일 설정)
```json
{
  "version": 1,
  "board": { "cols": 24, "rows": 24, "pitch_mm": 15.95, "layer_mm": 19.0, "max_layer": 7, "max_top_mm": 133.0, "stud_h_mm": 4.5 },
  "gripper": { "finger_clearance_cells": 2, "finger_thickness_mm": 11.5, "finger_width_mm": 22.0 },
  "block_types": {
    "2x2":   { "w": 2, "d": 2, "height_mm": 19.0, "has_studs": true },
    "3x2":   { "w": 3, "d": 2, "height_mm": 19.0, "has_studs": true },
    "slope": { "w": 2, "d": 2, "height_mm": 28.5, "has_studs": false }
  },
  "enabled_rules": ["bounds", "max_height", "level_match", "support", "grip_clearance"]
}
```

---

## 2. HTTP / SSE REST API 명세 (`:8609` RBAC 관문 · `127.0.0.1:8608` 내부 Arbiter · `:8610` 사용자 웹)

### 2.1 단일 토큰 · 공통 헤더 · HTTP 상태 코드 규약
- **단일 제어권 토큰(Single Authority Token)**: `ControlGate`는 PIN·역할 인증(Authentication/RBAC)만 수행하고, 통과 시 **`LeaseManager`가 단일 `X-Control-Token`을 발급**합니다(웹 작업자/관리자=`HMI_MANUAL`, 공정=`AUTO`, 개발자=`DEV`). 이중 토큰 경합이 발생하지 않으며, 현행 `/api/control/*`와 `/api/auto/*`는 이 단일 `LeaseManager`의 호환 별칭으로 동작합니다.
- **외부 진입 단일화**: `m0609_arbiter`는 **`127.0.0.1:8608` 로컬 루프백 전용**으로 바인딩하고, 외부 브라우저와 원격 `GatewayClient`는 **전부 `:8609` HMI Gateway에서 인증·RBAC 검증을 통과한 뒤** 내부 Arbiter로 전달됩니다.
- **쓰기 요청 필수 헤더**: `Content-Type: application/json`, `X-Monitor: 1`, `X-Control-Token: <token>` *(로컬 E-STOP만 토큰 예외)*
- **공통 명령 응답 JSON**: `{"ok": true|false, "message": "설명", "data": {...}}`

| HTTP 코드 | 의미 | 대표 발생 상황 |
|---:|---|---|
| **`200`** | 정상 처리 | 조회·모션·전이·Lease 성공 (`ok: true`) |
| **`400`** | 입력 오류 | 잘못된 JSON, 조그/속도/웨이포인트 한계 초과, 출발 자세 오차 `> 2°`, 관절 범위 위반 |
| **`403`** | 인증·권한 부족 | PIN 불일치, 토큰 누락·만료, 역할 부족(예: `operator`의 `admin` 설정 호출, `DEV` 모드 비허용) |
| **`409`** | 제어권·상태 경합 | 타 주체 점유 중 비강제 인수 시도, 물리 E-STOP 미해제 시 `CLEAR_FAULT`, 금지된 PackML 전이 |
| **`423`** | 안전·모드 잠금 | E-STOP 래치/`ABORTED`, `DsrState` 안전정지 중 일반 모션, `AUTO`/`MANUAL` 충돌 (`GatewayLockedError`) |
| **`503`** | 드라이버 불가 | `dsr_controller2` 서비스 미준비, 연결 끊김 또는 타임아웃 |

### 2.2 엔드포인트 전체 목록

#### ① 조회 · 실시간 스트림 (Read)
| 메서드 · 경로 | 허용 역할 | 설명 및 핵심 응답 |
|---|---|---|
| `GET /api/state` | `viewer` / `operator` / `admin` / `DEV` | `GatewayClient` 루프용 경량 상태 (`GET /api/stream`과 동일한 `RbacPolicy.filter_read` 적용 — 로봇 텔레메트리 기본 개방, `audit`/`programs`/`node_events`/`planning_scene`은 `admin` 전용) |
| `GET /api/stream` | `viewer` / `operator` / `admin` | 10 Hz SSE 스트림 *(역할별 RBAC Read 필터링 적용)* |
| `GET /api/model` / `GET /mesh/{i}` | 전체 | 3D 링크·메쉬 인덱스·작업 반경 메타 / VTK 삼각화 바이너리 메쉬 |
| `GET /api/station?file=<name>` | 전체 | 현재(또는 지정) `station.yaml` v2 조회 |
| `GET /api/audit` | `admin` | 게이트웨이 명령 감사 로그 최근 30건 |

#### ② 단일 Lease · 인증 · PackML 전이
| 메서드 · 경로 | 허용 역할 | 요청 JSON 예시 |
|---|---|---|
| `POST /api/lease/acquire` *(호환: `/api/control/acquire`, `/api/auto/acquire`)* | PIN 인증 (`operator` / `admin` / `dev_pin`) 또는 로컬 `block_fsm` | `{"pin": "1234", "client_id": "jsb", "auth_role": "operator"\|"admin", "lease_role": "HMI_MANUAL"\|"DEV"\|"AUTO", "ttl_sec": 30.0, "preempt": false}` (`preempt=true`는 `admin` 전용; `DEV` Lease는 `admin`이 `dev_enabled=True`로 허용한 상태에서 `dev_pin` 또는 미설정 시 `operator` PIN으로 인증) |
| `POST /api/lease/renew` *(호환: `/api/control/heartbeat`)* | 토큰 보유자 | `{"ttl_sec": 30.0}` (TTL 연장) |
| `POST /api/lease/release` *(호환: `/api/control/release`, `/api/auto/release`)* | 토큰 보유자 | `{}` (명시적 반납) |
| `POST /api/transition` *(호환: `/api/estop*`)* | `operator` / `admin` | `{"command": "CLEAR_FAULT"\|"ENTER_MANUAL"\|"EXIT_RECOVERY"\|"START_AUTO"\|"HOLD"\|"RESUME"\|"SOFT_STOP"\|"SERVO_OFF", "reason": "..."}` *(안전 가드 `safe_home_ok`·`db_synced`·`scene_synced`는 클라이언트 입력 불가 — 서버 내부 상태만 신뢰)* |
| `POST /internal/sync_status` *(루프백 전용 `127.0.0.1:8608`)* | 메인 PC 로컬 `block_fsm` / `moveit_planner` 전용 | `{"db_synced": true, "scene_synced": true, "interrupted_block": null}` (외부 `:8609` 미노출) |

#### ③ 범용 실행 프리미티브 (`AUTO` / `DEV` Lease — `GatewayClient` 1:1 매핑)
| 메서드 · 경로 | 요청 JSON 예시 | 안전 검사 / 비고 |
|---|---|---|
| `POST /api/gateway/move_line` | `{"owner": "dev", "pos": [400,0,200,0,180,0], "vel": 60, "acc": 80, "coord_ref": "base", "mode": "abs", "user_coord_id": null}` | `vel ≤ 250 mm/s`, `acc ≤ 500`, `coord_ref`: `base`\|`tool`\|`user(101~200)` |
| `POST /api/gateway/move_joint` | `{"owner": "dev", "pos_deg": [0,0,90,0,90,0], "vel": 30, "acc": 40, "mode": "abs"}` | `vel ≤ 120 deg/s`, `acc ≤ 200` |
| `POST /api/gateway/move_joint_path` | `{"owner": "dev", "waypoints_deg": [[...],[...]], "vel": 20, "acc": 40}` | `vel ≤ 60 deg/s`, `acc ≤ 120 deg/s²`, `check_joint_path` (1~100점, M0609 URDF 관절한계, 이웃 ≤ 20°, 출발 오차 ≤ 2°) |
| `POST /api/gateway/force` | `{"owner": "dev", "enable": true, "f_target": [0,0,-15,0,0,0], "f_dir": [0,0,1,0,0,0], "stiffness": [3000,3000,3000,200,200,200], "coord_ref": "base", "mod": 0}` | `enable=false`는 E-STOP 래치 중에도 해제 허용. `f_target=null` 또는 `f_dir=[0,0,0,0,0,0]`은 순수 순응 모드(`TaskComplianceCtrl`만 활성). `HOLD`/Lease 만료 시 자동 역순 해제 |
| `POST /api/gateway/gripper` | `{"owner": "dev", "action": "open"\|"close"}` | RG2 DO 1·2 엣지 트리거 안전 시퀀스 |

#### ④ 수동 제어 · 복구 · 관리자 설정 · 계획/공정
| 메서드 · 경로 | 허용 역할 | 요청 JSON 예시 |
|---|---|---|
| `POST /api/estop` / `POST /api/manual/servo_off` | 로컬 또는 `operator`/`admin` | `{}` (1단계 급정지+래치 / 2단계 SS1 서보 차단) |
| `POST /api/manual/step_jog` | `operator` / `admin` | `{"dx": 0, "dy": -5, "dz": 0, "drz": 0, "vel": 30, "coord_ref": "base"\|"tool"}` (`±50mm`, `±30°`, `5~100mm/s`) |
| `POST /api/manual/jog_hold` *(v2)* | `operator` / `admin` | `{"axis": 6, "ref": 0, "speed_pct": 20.0, "deadman_pressed": true, "seq": 12}` (250 ms Watchdog) |
| `POST /api/manual/retract_z` / `move_home` | `operator` / `admin` | `{"dz": 50, "vel": 30}` / `{"safe_z": 120, "vel_j": 25}` |
| `POST /api/manual/robot_mode` / `speed` / `gripper` | `operator` / `admin` | `{"mode": "manual"\|"auto"}` / `{"percent": 50}` / `{"action": "open"\|"close"}` |
| `POST /api/station` *(저장)* / `POST /api/admin/dev_mode` / `POST /api/admin/rules` | **`admin` 전용** | `{"filename": "station.yaml", "data": {...}}` / `{"enabled": true}` |
| `POST /api/plan/check` / `POST /api/plan` | `user` / `operator` / `admin` | `MapDesign` JSON → `{"robot_ready": bool, "violations": [...], "plan": ...}` |
| `POST /api/process/brick_decision` *(v2)* | `operator` / `admin` | `{"order_id": "ORD-001", "step_order": 4, "action": "RETRY"\|"SKIP", "gripper_cleared": true}` (`RETRY` 시 실물 `rg2_finger_joint` 개방 검증, 가상/미수신 시 `gripper_cleared=true` 필수) |

---

## 3. ROS 2 `dsr_msgs2` 드라이버 인터페이스 일람 (네임스페이스 `/dsr01`)

### 3.1 구독 토픽 (4종 — 이벤트 푸시 기반 안전 감지 포함)

| 토픽 경로 | 메시지 타입 | 발행 주체 | 용도 및 처리 규약 |
|---|---|---|---|
| `/dsr01/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` / `joint_state_publisher` | 6축 관절각(`joint_1..6`). `rg2_` 포함 재전송 메시지는 그리퍼 값만 취하고 팔 복사본은 무시 |
| `/dsr01/gripper_joint_states` | `sensor_msgs/msg/JointState` | `gripper_joint_state_publisher` (`real` 전용) | RG2 손가락 관절각(`rg2_finger_joint`) |
| `/dsr01/error` | `dsr_msgs2/msg/RobotError` | `dsr_controller2` | 알람 등급(`level 1~3`), 그룹(`1~5`). **안전 제어기(`group=5`) 또는 치명 알람(`level=3`) 수신 시 폴링을 기다리지 않고 즉시 `ABORTING` 트리거** |
| `/dsr01/robot_disconnection` | `dsr_msgs2/msg/RobotDisconnection` | `dsr_controller2` | 드라이버↔제어기 연결 끊김 즉시 감지 (`ABORTING` 트리거) |

### 3.2 읽기 서비스 (10종 — 접두사 `/dsr01/dsr_controller2/`)

| 서비스 경로 | 타입 (`dsr_msgs2/srv/*`) | 주기 | 주요 응답 필드 / 용도 |
|---|---|---:|---|
| `system/get_robot_state` | `GetRobotState` | **평시 2~5 Hz** *(복구 검증 시 10 Hz)* | `int8 robot_state` (`0~10, 15`). 호출 시 드라이버 터미널 로그 출력(`monitor.yaml`)을 고려해 평시 2~5 Hz 유지, 즉시 감지는 `/dsr01/error` 푸시와 병행 |
| `aux_control/get_tool_force` | `GetToolForce` | 10 Hz | `float64[6] tool_force` (`Fx..Mz`, 경고 기준 `30 N`) |
| `aux_control/get_external_torque` | `GetExternalTorque` | 10 Hz | `float64[6] ext_torque` (`J1..J6` 외력 토크 Nm) |
| `aux_control/get_current_posx` | `GetCurrentPosx` | 5 Hz | `task_pos_info[0].data` (`[X,Y,Z,A,B,C]` — 정지 시 플랜지→TCP 오프셋 자동 보정) |
| `aux_control/get_current_posj` | `GetCurrentPosj` | 온디맨드 | `float64[6] pos` (deg) — `check_joint_path` 출발 오차 `≤ 2°` 검증 |
| `motion/check_motion` | `CheckMotion` | **10 Hz** *(이동 중)* | `int8 status` (`0=IDLE, 1=INIT, 2=BUSY`) — 비동기 모션 완료 판정 (`1/2` 미관측 시 알람·목표 오차 교차 검증) |
| `system/get_robot_system` | `GetRobotSystem` | 0.2 Hz | `int8 robot_system` (`0=real, 1=virtual`) |
| `tcp/get_current_tcp` | `GetCurrentTcp` | 0.2 Hz | `string info` (`GripperDA_v2`) |
| `system/get_robot_mode` | `GetRobotMode` | 0.2 Hz | `int8 robot_mode` (`0=MANUAL, 1=AUTONOMOUS`) |
| `system/get_robot_speed_mode` | `GetRobotSpeedMode` | 0.2 Hz | `int8 speed_mode` (`0=NORMAL, 1=REDUCED`) |

### 3.3 쓰기 서비스 (15종 — 접두사 `/dsr01/dsr_controller2/`, Arbiter 독점)

| 서비스 경로 | 타입 (`dsr_msgs2/srv/*`) | 드라이버 콜백 그룹 | 주요 요청 파라미터 · 드라이버 실측 주의사항 |
|---|---|---|---|
| `motion/move_stop` | `MoveStop` | **독립 `cb_group_`** | `stop_mode`: `0=STO`, `1=DR_QSTOP(Cat2)`, `2=DR_SSTO`. **유일한 비차단 끼어들기 정지** |
| `system/servo_off` | `ServoOff` | 기본 그룹 | `stop_type`: `0=STO`, `1=STOP_TYPE_QUICK(SS1)`. 호출 전 `move_stop` 선행 필수 |
| `system/set_safe_stop_reset_type` | `SetSafeStopResetType` | 기본 그룹 | `reset_type`: `0=DEFAULT(PROGRAM_STOP)`, `1=PROGRAM_RESUME`. `SAFE_STOP` 리셋 전 `0` 호출 |
| `system/set_robot_control` | `SetRobotControl` | 기본 그룹 | `robot_control`: `2=RESET_SAFE_STOP`, `3=RESET_SAFE_OFF`, `4=RECOVERY_SAFE_STOP`, `5=RECOVERY_SAFE_OFF`, `7=RESET_RECOVERY`. **무조건 `success=true` 반환 → `GetRobotState` 재확인 필수** |
| `system/set_robot_mode` | `SetRobotMode` | 기본 그룹 | `robot_mode`: `0=MANUAL(직접교시)`, `1=AUTONOMOUS(PC 원격)` |
| `motion/change_operation_speed` | `ChangeOperationSpeed` | 기본 그룹 | `speed`: `1~100 %`. 비동기 모션(`sync_type=1`) 사용 시 동작 중 즉시 적용 |
| `motion/move_line` | `MoveLine` | 기본 그룹 | `pos[6]`, `vel[2]`, `acc[2]`, `ref(0/1/101..200)`, `mode(0=abs/1=rel)`, **`sync_type=1(amovel)`** |
| `motion/move_joint` | `MoveJoint` | 기본 그룹 | `pos[6]` (deg), `vel`, `acc`, `mode(0/1)`, **`sync_type=1(amovej)`** |
| `motion/move_spline_joint` | `MoveSplineJoint` | 기본 그룹 | `pos[1..100][6]`, `pos_cnt`, `vel[6]`, `acc[6]`, `mode=0`, **`sync_type=1(amovesj)`** |
| `motion/jog` | `Jog` | 기본 그룹 | `jog_axis(0..5 관절 / 6..11 직교)`, `move_reference(0=BASE/1=TOOL)`, `speed(-100..+100%, 0=정지; 100%=250 mm/s)` |
| `force/task_compliance_ctrl` | `TaskComplianceCtrl` | 기본 그룹 | `stx[6]` (기본 `[3000,3000,3000,200,200,200]`), `ref`, `time` |
| `force/set_desired_force` | `SetDesiredForce` | 기본 그룹 | `fd[6]`, `dir[6]` (`0\|1`), `ref`, `time`, `mod(0=abs/1=rel)` |
| `force/release_force` | `ReleaseForce` | 기본 그룹 | E-STOP 및 힘제어 해제 시 호출 |
| `force/release_compliance_ctrl` | `ReleaseComplianceCtrl` | 기본 그룹 | E-STOP 및 순응제어 해제 시 호출 |
| `io/set_ctrl_box_digital_output` | `SetCtrlBoxDigitalOutput` | 기본 그룹 | `index(1=RG2 닫기, 2=RG2 열기)`, `value(0/1)`. 안전 시퀀스: `DO1=0, DO2=0 → 0.2s → 목표=1` |
