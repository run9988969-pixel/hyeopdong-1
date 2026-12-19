# 통합 인터페이스 명세서 (JSON 스키마 · HTTP/SSE API · ROS 2 `dsr_msgs2`+`hyeopdong_interfaces` · State DB)

> **문서 성격**: 본 프로젝트의 **단일 인터페이스 원본(Single Source of Truth)** — 데이터 스키마, HTTP/SSE API, `dsr_msgs2`(드라이버) 토픽·서비스, **프로젝트 커스텀 ROS 인터페이스(`hyeopdong_interfaces`, 노드간 API)**, **State DB 스키마** 명세  
> **작성일**: 2026-12-15 · **rev.2 (2026-12-18)**: §4 커스텀 ROS 인터페이스·§5 State DB 스키마 추가, §1.4·§1.5 드리프트 주석  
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
```

> **⚠️ 드리프트 주석 (2026-12-18 대조 검증)**: 위 예시는 12/14 기준. 현재 `config/station.yaml`(12-17 교시)과의 차이 — ① `board_frame.calib_method: 4point` 필드 추가(예시 미포함, p_xy 4점 교시), ② feeder 메타가 `top_z_range: [min, max]`(예시는 `top_z_min`/`top_z_max`), ③ 기준점 좌표·셀 재교시(p00 원점 cell (0,0)). **실제 파일이 원본**이며 예시는 포맷 참고용. 교시 점 분석은 `stop_recovery_scenarios.md` §1 및 2026-12-18 세션 리포트 참조.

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

> **⚠️ 드리프트 주석 (2026-12-18 대조 검증)**: 위 예시는 `schema_version: 1`. 현재 `config/assembly_rules.json`은 **`schema_version: 2`** — `board`에 `stud_height_mm(4.6)/plate_thickness_mm(1.3)/plate_top_z_mm(-4.33)/max_layers(7)/max_height_mm(133)/user_frame(id 101, origin_cell [0,22], flip_y)` 추가, `block_types`→**`blocks`** 개편(`footprint_cells/body_height_mm/layer_step_mm/stud_total_mm/grasp_from_top_mm/stackable_top/colors`, slope는 `low_lip_height_mm/stud_cells/regrasp_depth_mm/needs_regrasp_for_adjacent` 추가). **실제 파일이 원본.**

---

## 2. HTTP / SSE REST API 명세 (`:8609` RBAC 관문 · `:8610` 사용자 웹 — 내부 아비터는 ROS 2 `/cell/arbiter/*`)

### 2.1 단일 토큰 · 공통 헤더 · HTTP 상태 코드 규약
- **단일 제어권 토큰(Single Authority Token)**: `ControlGate`는 PIN·역할 인증(Authentication/RBAC)만 수행하고, 통과 시 **`LeaseManager`가 단일 `X-Control-Token`을 발급**합니다(웹 작업자/관리자=`HMI_MANUAL`, 공정=`AUTO`, 개발자=`DEV`). 이중 토큰 경합이 발생하지 않으며, 현행 `/api/control/*`와 `/api/auto/*`는 이 단일 `LeaseManager`의 호환 별칭으로 동작합니다.
- **외부 진입 단일화**: 아비터는 ROS 2 노드(`/cell/arbiter/*`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)라 외부에서 직접 호출할 수 없고, 외부 브라우저와 원격 `GatewayClient`는 **전부 `:8609` HMI Gateway에서 인증·RBAC 검증을 통과한 뒤** 아비터로 전달됩니다.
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
| ~~`POST /internal/sync_status`~~ → ROS 2 `/cell/arbiter/sync_status`(SyncStatus) | 메인 PC 로컬 `block_fsm` / `moveit_planner` 전용 | `{"db_synced": true, "scene_synced": true, "interrupted_block": null}` (외부 `:8609` 미노출) |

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

### 2.3 사용자 웹 `:8610` (`client_web_node`, 인증 없음 · 쓰기는 주문/도면 제출만)

| 메서드 · 경로 | 설명 |
|---|---|
| `GET /`, `/watch`, `/order_overlay.js`, `/watch.js`, `/watch3d.js`, `/vendor/*` | 설계 게임 · 실시간 3D 관전 정적 자산 |
| `GET /health` | 서버·ROS 브리지 상태 |
| `GET /api/orders` · `GET /api/orders/{id}` | 주문 목록 · 진행 상세 (`FsmStatus` + `GetOrderSteps`) |
| `GET /api/watch/{robot,board,scene,mesh/{i}}` · `GET /api/watch/stream` | 관전용 로봇 모델·보드·씬·SSE |
| `POST /api/plan/check` | `MapDesign` 사전 검증 (`assembly_planner`) |
| `POST /api/orders` | 주문 제출 → ROS 2 `/cell/fsm/submit_order` |
| `POST /api/designs` | 도면 저장 (JSON + SQLite, `db/data/`). `file://`로 연 게임은 `127.0.0.1:8613`(`db/tools/design_server.py`) 폴백 |

## 3. ROS 2 `dsr_msgs2` 드라이버 인터페이스 일람 (네임스페이스 `/dsr01`)

### 3.1 구독 토픽 (6종 — 이벤트 푸시 기반 안전 감지 + 외력 RT 토픽)

| 토픽 경로 | 메시지 타입 | 발행 주체 | 용도 및 처리 규약 |
|---|---|---|---|
| `/dsr01/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` / `joint_state_publisher` | 6축 관절각(`joint_1..6`). `rg2_` 포함 재전송 메시지는 그리퍼 값만 취하고 팔 복사본은 무시 |
| `/dsr01/gripper_joint_states` | `sensor_msgs/msg/JointState` | `gripper_joint_state_publisher` (`real` 전용) | RG2 손가락 관절각(`rg2_finger_joint`) |
| `/dsr01/error` | `dsr_msgs2/msg/RobotError` | `dsr_controller2` | 알람 등급(`level 1~3`), 그룹(`1~5`). **안전 제어기(`group=5`) 또는 치명 알람(`level=3`) 수신 시 폴링을 기다리지 않고 즉시 `ABORTING` 트리거** |
| `/dsr01/robot_disconnection` | `dsr_msgs2/msg/RobotDisconnection` | `dsr_controller2` | 드라이버↔제어기 연결 끊김 즉시 감지 (`ABORTING` 트리거) |
| `/rt_topic/external_tcp_force` | `std_msgs/msg/Float64MultiArray` | `dsr_controller2` (`use_rt_topic_pub: true`, `rt_timer_ms: 50`) | TCP 외력 6축. **`m0609_monitor` 전용 구독** — 모션 중에도 끊기지 않음. 2 s 무수신 시 `GetToolForce` 서비스 폴링으로 자동 폴백 |
| `/rt_topic/external_joint_torque` | `std_msgs/msg/Float64MultiArray` | `dsr_controller2` | 관절 외력 토크 6축 (위와 동일 규칙, `GetExternalTorque` 폴백) |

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

---

## 4. 프로젝트 커스텀 ROS 인터페이스 (`hyeopdong_interfaces`) — 노드간 API

> **성격**: 프로젝트 노드(arbiter·block_fsm·station_tf·monitor·client_web) **간의** 통신 인터페이스. §3의 `dsr_msgs2`(두산 드라이버 `/dsr01/*`)와 별개이며 전부 **`/cell/*` 네임스페이스**를 사용한다.
> **출처**: `src/hyeopdong_interfaces/` — msg 4종 · srv 13종 · action 2종 = **19종**. 2026-12-19 코드 대조 검증(`GetOrderSteps` 추가, `ArbiterStatus.tcp_pose_valid`).
> **QoS**: 상태 메시지는 `STATUS_QOS`(transient_local + keep_last) — 지체 합류 구독어도 최근 상태 수신.

### 4.1 메시지 (4종)

| 메시지 | 토픽(엔드포인트) | 발행주체 → 구독 | 주요 필드 |
|---|---|---|---|
| `ArbiterStatus` | `/cell/arbiter/status` | arbiter → monitor·client_web·ros2_proxy | `packml_state`·`dsr_state`·`estop_latched`/`estop_reason`·`safe_home_ok`/`db_synced`/`scene_synced`·`abort_epoch`·`lease_*`(locked/owner/role/auth_role/seq/dev_enabled/ttl_remaining)·`joint_deg`/`tcp_pose_mm_deg`/`tcp_pose_valid`·`force_xyz_n`/`force_mag_n`/`ext_torque_nm`·`gripper_rad`/`gripper_fresh`·`active_cmd_json`/`recent_cmds_json` |
| `FsmStatus` | `/cell/fsm/status` | block_fsm → monitor·client_web | `fsm_state`·`active_order_id`·`current_step_order`·`completed_blocks`/`total_blocks`·`active_block_id`·`substep`·`holding_block_json`·`placed_count`/`queued_count`/`unresolved_count`·`interrupted_steps_json`·`orders_summary_json`·`station_version`·`alert` |
| `JogCommand` | `/cell/arbiter/jog_cmd` | ros2_proxy(수동) → arbiter | `lease_token`·`owner_id`·`session_key`·`axis`·`coord_ref`·`speed_pct`·`deadman_pressed`·`seq` (250 ms 워치독 하트비트) |
| `StationConfig` | `/cell/station/config` | station_tf → block_fsm | `station_version`·`plate_top_z_mm`·`board_frame_mode`·`station_yaml_json` |

### 4.2 서비스 (13종)

| 서비스 | 엔드포인트 (서버 노드) | 클라이언트 | 주요 요청 → 응답 |
|---|---|---|---|
| `ManageLease` | `/cell/arbiter/lease` (arbiter) | ros2_proxy | op(ACQUIRE/RENEW/RELEASE/VALIDATE/UPGRADE/SET_DEV_MODE)·owner·role·auth_role·token·ttl_sec·preempt → token·role·seq·ttl·locked·record_json |
| `Transition` | `/cell/arbiter/transition` (arbiter) | ros2_proxy | command(CLEAR_FAULT/ENTER_MANUAL/EXIT_RECOVERY/START_AUTO/HOLD/RESUME/SOFT_STOP/SERVO_OFF)·reason·moving → packml_state·data_json |
| `Estop` | `/cell/arbiter/estop` (arbiter) | ros2_proxy | action(QSTOP/SERVO_OFF)·owner·reason → ok·message |
| `SystemCommand` | `/cell/arbiter/system_cmd` (arbiter) | ros2_proxy | cmd(CLEAR_ESTOP/RESET_SAFETY/RESET_DEMO_ESTOP/SET_ROBOT_MODE/SET_SPEED/RELEASE_FORCE/GET_AUDIT)·owner·lease_token → ok·message·payload_json |
| `SyncStatus` | `/cell/arbiter/sync_status` (arbiter) | ros2_proxy | db_synced·scene_synced·interrupted_block_json → ok·message |
| `SetForceControl` | `/cell/arbiter/set_force_control` (arbiter) | ros2_proxy | enable·f_target[6]·f_dir[6]·stiffness[6]·coord_ref·user_coord_id·mod → ok·message |
| `SetGripper` | `/cell/arbiter/set_gripper` (arbiter) | ros2_proxy | action(OPEN/CLOSE/WIDTH)·width_mm·force_n → finger_rad·gripper_fresh |
| `SubmitOrder` | `/cell/fsm/submit_order` (block_fsm) | monitor·client_web | map_design_json·requester → order_id·total_blocks·order_json·violations_json |
| `BrickDecision` | `/cell/fsm/brick_decision` (block_fsm) | monitor | order_id·decision·step_order·gripper_cleared·regrasp_station_cleared·gripper_open_verified → new_fsm_state·new_order_status·unresolved_count |
| `CancelOrder` | `/cell/fsm/cancel_order` (block_fsm) | monitor | order_id·reason → new_order_status |
| `ConfirmPickup` | `/cell/fsm/confirm_pickup` (block_fsm) | monitor | order_id·operator_id → new_fsm_state |
| `GetOrderSteps` | `/cell/fsm/get_order_steps` (block_fsm) | client_web | order_id → 블록별 단계 상태(관전·진행률) |
| `SaveCalibration` | `/cell/station/save_calibration` (station_tf) | monitor | filename·station_yaml_json → station_version |

### 4.3 액션 (2종)

| 액션 | 엔드포인트 (서버) | 클라이언트 | Goal → Result / Feedback |
|---|---|---|---|
| `ExecuteMotion` | `/cell/arbiter/execute_motion` (arbiter) | ros2_proxy·ros2_adapter(block_fsm) | **Goal**: motion_type(MOVE_LINE/JOINT/JOINT_PATH/HOME/RETRACT_Z/STEP_JOG/FORCE_DOWN/WIGGLE_PLACE/SLIDE_TO)·lease_token·owner_id·target_pose[6]·waypoints_flat·vel·acc·coord_ref·user_coord_id·mode·safe_z·force_push_n/threshold_n/hold_sec/timeout_sec·min_travel_mm·periodic_*·stiffness[6] → **Result**: ok·http_equiv_code·error_code·final_pose[6]·condition_met·contact_z_mm·travel_mm / **Feedback**: elapsed_sec·current_pose[6]·progress_ratio |
| `RunOrder` | `/cell/fsm/run_order` (block_fsm) | monitor(fsm_bridge) | **Goal**: order_id → **Result**: ok·final_fsm_state·completed_blocks·total_blocks·message / **Feedback**: fsm_state·current_step_order·completed_blocks·total_blocks·active_block_id·substep |

### 4.4 노드간 통신 맵

| 노드 | 발행 | 구독 | 서비스(서버) | 서비스(클라이언트) | 액션 |
|---|---|---|---|---|---|
| **arbiter** | ArbiterStatus | JogCommand; /dsr01 JointState·RobotError·RobotDisconnection | lease·transition·estop·system_cmd·sync_status·set_force_control·set_gripper | /dsr01 GetRobotState·GetRobotSystem·GetCurrentPosx + 쓰기 15종 | **서버** ExecuteMotion |
| **block_fsm** | FsmStatus | StationConfig · ArbiterStatus(ros2_adapter) | submit_order·brick_decision·confirm_pickup·cancel_order·get_order_steps | arbiter 6종(lease·transition·sync_status·set_force_control·set_gripper + status 구독) | **서버** RunOrder · **클라이언트** ExecuteMotion(ros2_adapter) |
| **station_tf** | StationConfig | — | save_calibration | — | — |
| **monitor** | —(HTTP/SSE 출력) | /dsr01 JointState·gripper_joint_states·RobotError·RobotDisconnection · **/rt_topic/external_tcp_force·external_joint_torque**(RT, 2 s 무수신 시 서비스 폴링 폴백) · ArbiterStatus·FsmStatus | — | fsm 4종·station save_calibration | **클라이언트** RunOrder |
| **client_web** | —(HTTP 출력) | FsmStatus·ArbiterStatus·StationConfig | — | fsm submit_order·get_order_steps | — |
| **ros2_proxy**(GatewayClient) | JogCommand | ArbiterStatus | — | arbiter 7종(estop·lease·transition·system_cmd·sync_status·set_force_control·set_gripper) | **클라이언트** ExecuteMotion |

> **핵심**: arbiter가 **유일한 모션·안전 허브** — 모든 모션(ExecuteMotion)·lease·transition·E-STOP가 arbiter를 경유. block_fsm은 **공정 오케스트레이션**(주문→스텝→서브스텝)을 하고 ros2_adapter로 arbiter ExecuteMotion을 호출. monitor/client_web는 **읽기 + 명령 진입점**(HTTP/SSE ↔ ROS 브리지).

---

## 5. State DB 스키마 (SQLite)

> **출처**: `src/block_control/block_control/state_db.py` · 기본 경로 `~/.local/share/hyeopdong1/assembly_state.db` · 2026-12-18 검증.
> **PRAGMA**: `journal_mode=WAL` · `synchronous=NORMAL` · `foreign_keys=ON`.
> **역할**: 공정 상태의 **지속화 단일 진실 공급원** — orders(주문) + brick_steps(블록 스텝). 중단(UNKNOWN_INTERRUPTED)·재기동 복구의 근거.

### 5.1 `orders` 테이블 (주문 단위)

| 컬럼 | 타입 | 제약 | 의미 |
|---|---|---|---|
| `order_id` | TEXT | **PRIMARY KEY** | 주문 ID (`ORD-YYYYMMDD-HHMMSS-<hash>`) |
| `status` | TEXT | **CHECK** `QUEUED`/`RUNNING`/`PAUSED`/`WAITING_PICKUP`/`DONE`/`CANCELLED`/`ABORTED` | 주문 상태 |
| `map_json` | TEXT | NOT NULL | MapDesign JSON (§1.1) |
| `plan_json` | TEXT | NOT NULL | AssemblyPlan JSON (§1.2) |
| `total_steps` | INTEGER | DEFAULT 0 | 전체 스텝 수 |
| `created_at`/`updated_at` | TEXT | NOT NULL | 생성/갱신 (UTC ISO) |
| `last_error` | TEXT | — | 마지막 오류 메시지 (예: force_down 접촉 타임아웃) |

### 5.2 `brick_steps` 테이블 (블록 스텝 단위)

| 컬럼 | 타입 | 제약 | 의미 |
|---|---|---|---|
| `order_id` | TEXT | **FK → orders** `ON DELETE CASCADE` | 상위 주문 |
| `step_order` | INTEGER | **PK (order_id, step_order)** | 스텝 순번 |
| `block_id` | TEXT | NOT NULL | 블록 ID |
| `block_json` | TEXT | NOT NULL | 블록 상세 (type/color/x/y/layer…) |
| `status` | TEXT | **CHECK** `PENDING`/`IN_PROGRESS`/`COMPLETED`/`UNKNOWN_INTERRUPTED`/`SKIPPED` | 스텝 상태 |
| `substep` | TEXT | **CHECK** `IDLE`/`PICKING`/`REGRASPING`/`TRANSPORT`/`PLACING`/`VERIFYING` | 서브스텝 (status와 병행 기록) |
| `attempts` | INTEGER | DEFAULT 0 | 시도 횟수 |
| `reason` | TEXT | — | 중단/실패 사유 |
| `updated_at` | TEXT | NOT NULL | 갱신 시각 |

### 5.3 인덱스
- `idx_orders_status` ON `orders(status)`
- `idx_steps_status` ON `brick_steps(order_id, status)`

### 5.4 상태 라이프사이클 · 복구 로직
- **스텝 전이**: `PENDING` →(mark_step_in_progress) `IN_PROGRESS` →(mark_step_completed) `COMPLETED`; 중단 시(mark_active_interrupted) **`UNKNOWN_INTERRUPTED`**; 스킵 결정 시 `SKIPPED`.
- **중단 해결**: `apply_decision`(BrickDecision RETRY/SKIP) → `UNKNOWN_INTERRUPTED`를 `PENDING`(재시도) 또는 `SKIPPED`로. **`unresolved_interrupted_count()==0`이어야 재개 가능**.
- **재기동 복구**: `recover_on_startup` — `IN_PROGRESS` 잔존 스텝 → `UNKNOWN_INTERRUPTED`; unresolved>0 → FSM `ABORTED`("재기동 복구 필요").
- **주문 전이**: `_maybe_transition_aborted_to_paused` — 미해결 스텝 조건부 ABORTED→PAUSED.
- **정리**: `prune_orders`(CANCELLED/DONE 삭제)·`delete_order`(CASCADE).

### 5.5 데이터 흐름 (쓰기/읽기 주체)

| 주체 | 쓰기 | 읽기 |
|---|---|---|
| **block_fsm** (StateDB 소유) | orders·brick_steps 전체 CRUD (create_order·mark_*·apply_decision·reset_step_for_pause) | get_order·list_orders·get_interrupted_steps·get_next_pending_step·get_placed_blocks·unresolved_interrupted_count |
| **monitor** (HTTP/SSE) | — | fsm_bridge 경유 읽기 전용 (orders_summary·interrupted_steps → FsmStatus/SSE 투영) |
| **client_web** | — | SubmitOrder 응답·FsmStatus 읽기 전용 |

> **불변식**: `UNKNOWN_INTERRUPTED` 잔존 시 `db_synced=True` 보고 절대 금지 (`block_fsm.py:169`) — DB 중단 상태가 아비터 복구 불변식과 직접 연동.
