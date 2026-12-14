# hyeopdong-1 시스템 아키텍처 설계서

> **상태**: 팀원 검토용 초안 (v1.1)  
> **작성일**: 2026-12-14  
> **기준 브랜치**: `feat/web-hmi` (`monitor` · `admin-hmi` · `block-world-game` 머지 기준, `house-build` 합류 예정)  
> **관련 문서**: [웹 분리 계획(web_plan.md)](./web_plan.md), [관리자 HMI 테스트 기록](./tests/admin_hmi_unit_test.md)

---

## 1. 목적 및 배경

본 문서는 **두산 협동로봇(M0609 + RG2) 기반 블록 조립 자동화 시스템**의 전체 계층 구조, 모듈 간 데이터 계약, 안전·제어 경계를 정리합니다.

현재 저장소에 분산·진행 중인 4개 작업 축을 하나의 일관된 구조로 통합합니다.

| 작업 축 | 현재 상태 | 본 아키텍처에서의 위치 |
|---|---|---|
| `block_world_game/` | 3D 설계 게임 + 규칙/순서 JS 구현 완료 (`sample1.json` 생성) | **사용자 웹(설계 화면)** → 규칙·플래너를 백엔드와 단일화 |
| `src/m0609_monitor/` + `feat/admin-hmi` | 웹 HMI(3D·모니터링·수동 제어·티칭·모드/속도·노드 감시) | **작업자용 웹 HMI (`:8609`)** |
| `src/robot_gateway/` | Doosan/Mock 백엔드, 모션 직렬화, 감사 로그, 모드/속도 | **단일 쓰기·안전 관문** (2단 E-STOP · AUTO/MANUAL 중재 확장) |
| `origin/house-build` | `BrickPlacement` 힘제어·와이글·당김검사, CSV `planner.py` | **실물 조립 스킬(`AssemblySkills`)** 및 플래너 통합 대상 |

---

## 2. 전체 시스템 5계층 아키텍처

```mermaid
flowchart TB
    subgraph L1["1. 웹 / 사용자 계층 (접속 포트 · 권한 분리)"]
        subgraph CW["사용자(고객) 웹 (:8610) — 제어 API 미노출"]
            GAME["① 블록 설계 · 주문 화면<br/>(block_world_game 기반)"]
            CSTATUS["② 실시간 조립 현황 화면<br/>(주문 진행률 · 3D 로봇/블록 조립 관전)"]
            GAME -. "주문 제출 후 전환" .-> CSTATUS
        end
        WHMI["작업자용 웹 HMI (:8609)<br/>모니터링(3D·외력·통신·알람) · 수동/티칭 · E-STOP · 공정 개입"]
    end

    subgraph L2["2. 주문 · 계획 계층 (단일 진실 공급원)"]
        RULES[("config/assembly_rules.json<br/>(판 규격 · 블록 타입 · 제약 파라미터)")]
        PLANNER["assembly_planner (Python)<br/>플러그인형 제약 검증 · 순서 · 파지 · 가압·배치 계획"]
        ODB[("Order Store / DB<br/>(주문 대기열 · MapDesign · 상태)")]
    end

    subgraph L3["3. 공정 제어 계층 (추상 상태머신)"]
        FSM["block_fsm (스케줄러 / FSM)<br/>IDLE → PLANNING → PICKING → PLACING → VERIFYING → DONE"]
    end

    subgraph L4["4. 실물 동작 실행 계층 (파지·배치 알고리즘 + 좌표 변환)"]
        MAPPER["BoardCoordinateMapper<br/>격자(x,y,base_mm,rot,grip) + station.yaml → 로봇 TCP 6축 좌표"]
        SKILLS["AssemblySkills (Pick / Place / Press·Verify 알고리즘)<br/>MockSkills ↔ DoosanSkills (BrickPlacement)"]
    end

    subgraph L5["5. 단일 쓰기 · 안전 관문 및 드라이버"]
        GW["robot_gateway<br/>2단 E-STOP(래치+SS1) · AUTO/MANUAL 중재 · 기본 모션/힘제어 채널 · 감사 로그"]
        DSR["dsr_controller2 (M0609 + RG2)<br/>ROS 2 Jazzy (Underlay: ws_dsr)"]
    end

    RULES --> PLANNER
    RULES -. "파라미터 공유" .-> GAME
    GAME -- "POST /api/plan/check (동일 엔진 검증)" --> PLANNER
    GAME -- "MapDesign (순수 설계도) 제출" --> ODB
    ODB --> PLANNER
    PLANNER -- "AssemblyPlan (순서 · 파지 · 배치/가압 계획)" --> FSM

    WHMI -- "수동 조그 · 티칭 · E-STOP" --> GW
    WHMI <-- "공정 시작/재개/보충/회수 · 상세 진행 상태" --> FSM
    FSM -- "진행 상태 · 3D 조립 현황 (AssemblyProgress)" --> CSTATUS

    FSM -- "추상 작업 단위 호출" --> SKILLS
    MAPPER --> SKILLS
    SKILLS -- "모션 · 힘제어 · 순응제어 · 그리퍼 기본 명령" --> GW
    GW -- "MoveStop · ServoOff · MoveLine/Joint · Force · DO" --> DSR
```

### 계층별 책임 원칙 (Dependency Rule)
1. **1층(웹 UI)**은 두산 드라이버 API를 직접 알지 못하며, HTTP/SSE API로만 통신합니다.
   - **작업자 HMI(`:8609`)**와 **사용자 웹(`:8610`)** 모두 실시간 조립 과정(진행률 + 3D 로봇·블록)을 보여주되, 디테일과 권한을 분리합니다.
2. **2층(`assembly_planner`)**은 로봇 좌표나 티칭 값을 알지 못하며, 격자·기하·제약 규칙만 다룹니다.
3. **3층(`block_fsm`)**은 `AssemblyPlan`의 블록 목록을 순서대로 진행하고 예외(보충/결합실패/E-STOP)만 관리합니다. 도면마다 별도 코드를 짜지 않습니다.
4. **4층(`BoardCoordinateMapper` + `AssemblySkills`)**:
   - `BoardCoordinateMapper`: 도면의 격자 좌표(`x, y, base_mm, rotation, grip`)와 티칭된 판 기준점(`station.yaml`)을 조합해 **실제 로봇 TCP 6축 좌표(`[X, Y, Z, A, B, C]`)**로 변환합니다.
   - `AssemblySkills`: **블록 파지(Pick) · 배치/삽입(Place: 힘제어·와이글) · 가압/검사(Press·Verify)** 등 실제 물리 조작 알고리즘(`BrickPlacement`)이 들어가는 모듈입니다. `MockSkills`와 `DoosanSkills`를 교체해 로봇 없이도 전체 공정을 검증할 수 있습니다.
5. **5층(`robot_gateway`)**은 **모든 로봇 쓰기 명령이 예외 없이 통과하는 단일 관문**입니다. `AssemblySkills` 역시 `dsr_controller2`를 직접 호출하지 않고 `robot_gateway`의 기본 실행 채널을 거쳐 중재받습니다.

---

## 3. 핵심 설계 원칙

### 3.1 규칙 플러그인 단일화 (`assembly_rules.json` + Python `assembly_planner`)

현재 `block_world_game/index.html`(JS)과 `origin/house-build/planner.py`(Python)에 동일한 역순 벗겨내기 알고리즘이 두 벌로 중복되어 있고, 규격도 이미 불일치(`3x2/slope/7층` vs `2x3/3층`)가 발생했습니다. 이를 아래와 같이 단일화합니다.

- **파라미터 단일화 (`config/assembly_rules.json`)**:
  - `pitch_mm (15.95)`, `layer_mm (19.0)`, `max_layer (7)`, `max_top_mm (133.0)`, `finger_clearance (2)`, `block_types (2x2, 3x2, slope)`, 활성 규칙 ON/OFF를 단일 파일에서 관리합니다.
  - 실측 후 수치 변경(예: `finger_clearance: 2 → 1`, `max_layer: 7 → 5`) 시 파일 1곳만 수정하면 게임과 로봇 플래너에 동시 반영됩니다.
- **규칙 로직 단일화 (Python 플러그인 1벌)**:
  - `assembly_planner/rules/` 아래에 제약 규칙을 플러그인 단위로 분리합니다 (`bounds`, `max_height`, `level_match`, `min_support`, `studs_support`, `grip_clearance` 등).
  - 로봇 공정(FSM)은 Python 함수로 직접 호출하고, **사용자 웹(설계 화면)은 격자 셀이 바뀔 때 / 설치 확정 시 `POST /api/plan/check` 경량 API로 같은 엔진을 호출**합니다 *(50~100블록 기준 처리 시간 < 1 ms)*.
  - 향후 파지·배치 알고리즘 고도화로 제약이 완화·변경되어도 **Python 플러그인 1곳만 수정·교체하면 사용자 웹 설치 제한과 로봇 플래너에 즉시 동일하게 반영**됩니다 *(단독 오프라인 데모 시에만 기존 JS 내장 규칙을 폴백으로 유지 가능)*.

---

### 3.2 데이터 계약 4종 (표준 스키마)

#### ① `MapDesign` (사용자 웹 출력 — 순수 설계도)
사용자가 설계한 **순수 맵 정보만** 담습니다. 조립 순서(`order`), 파지 축(`grip`), 가압 지점(`press`), 배치 방식 등은 포함하지 않습니다.

```json
{
  "version": 1,
  "board": { "cols": 24, "rows": 24, "pitch_mm": 15.95, "layer_mm": 19 },
  "blocks": [
    { "id": 14, "type": "slope", "color": "red", "x": 10, "y": 8, "layer": 1, "base_mm": 0, "rotation": 0 },
    { "id": 16, "type": "2x2", "color": "blue", "x": 10, "y": 9, "layer": 3, "base_mm": 28.5, "rotation": 0 }
  ]
}
```

#### ② `AssemblyPlan` (`assembly_planner` 출력 — 조립 실행 계획)
`MapDesign`을 입력받아 플래너가 **제약 검증 결과 + 조립 순서 + 파지·배치·가압 방식**을 계산해 덧붙인 산출물입니다.

```json
{
  "version": 1,
  "robot_ready": true,
  "ungrippable": [],
  "violations": [],
  "board": { "cols": 24, "rows": 24, "pitch_mm": 15.95, "layer_mm": 19, "max_layer": 7, "max_top_mm": 133 },
  "blocks": [
    {
      "order": 1, "id": 14, "type": "slope", "color": "red",
      "x": 10, "y": 8, "layer": 1, "base_mm": 0, "rotation": 0,
      "grip": "y",
      "placement_strategy": "default_wiggle",
      "press": [[10,8], [10,9], [11,8], [11,9]]
    }
  ]
}
```
- **높이 기준**: `slope`(1.5층 = 28.5 mm)로 인해 반층(9.5 mm) 오프셋이 발생하므로, 로봇 Z 계산은 `layer * 19`가 아닌 **`base_mm` 절대 높이**를 기준으로 합니다.
- **호환성 (`OrderAdapter`)**: 과도기에 현재 `block_world_game`이 내보내는 `sample1.json`(설계+계획 합본)이나 `house-build` CSV(`2x3`, `rot`)가 들어오면, 어댑터가 `MapDesign`으로 정규화한 뒤 플래너를 통과시켜 동일한 `AssemblyPlan`으로 통일합니다.

#### ③ 일반화 티칭 좌표 스키마 (`config/station.yaml`)
기본은 **보드 전체 3개 기준점(`p00`, `p_x`, `p_y`)**으로 보정하되, 향후 실측 오차가 커져 4점 또는 2×2·3×3 다점 그리드 보정을 도입하거나 공급대 레인이 늘어나더라도 **스키마·UI 수정 없이 확장**할 수 있도록 단일 `Point` 레코드로 일반화합니다.

```yaml
version: 2
tcp_name: "GripperDA_v2"
points:
  # 기본 3점 보정 (향후 오차 보정 필요 시 p00_00 ~ p02_02 다점 그리드로 무수정 확장 가능)
  - id: "p00"
    group: "board_ref"           # board_ref | feeder | safe | custom
    pose: [247.0, -190.0, 12.5, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { role: "origin", cell_x: 0, cell_y: 0 }
    note: "판 원점 기준점"
  - id: "p_x"
    group: "board_ref"
    pose: [613.8, -190.0, 12.5, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { role: "axis_x", cell_x: 23, cell_y: 0 }
    note: "+X 방향 기준점"
  - id: "lane_2x2_red"
    group: "feeder"
    pose: [310.0, 180.0, 45.0, 140.0, 180.0, 170.0]
    coord_ref: "base"
    meta: { block_type: "2x2", color: "red", top_z_min: 5.0, top_z_max: 25.0 }
    note: "공급대 1번 레인"
```

#### ④ 공정 진행 상태 (`AssemblyProgress` — FSM → 작업자 HMI / 사용자 웹 공통)
```json
{
  "order_id": "ORD-001",
  "fsm_state": "PLACING",
  "total_blocks": 13,
  "completed_ids": [14, 15],
  "active_block": { "order": 3, "id": 26, "type": "slope", "color": "red", "layer": 1 },
  "holding_block": { "type": "slope", "color": "red" },
  "alert": null,
  "queue_count": 1
}
```
- `fsm_state`: `IDLE` · `PLANNING` · `PICKING` · `PLACING` · `VERIFYING` · `PAUSED_REFILL` · `PAUSED_VERIFY` · `WAITING_PICKUP` · `DONE` · `ABORTED`

---

### 3.3 제어 · 안전 경계 (`robot_gateway`)

#### ① 단일 쓰기 채널 원칙 (`AssemblySkills → robot_gateway → dsr_controller2`)
- **모든 로봇 제어 호출은 `robot_gateway`를 통과**합니다. `AssemblySkills`(`BrickPlacement` 등)가 `dsr_controller2`를 우회 호출하지 않습니다.
- 다만 과잉 추상화를 피하기 위해 `robot_gateway`에는 조립 도메인 메서드(`wiggle_slope()` 등)를 넣지 않고, **기종 독립 기본 프리미티브 채널(`move_line`, `move_joint`, `force_ctrl`, `compliance_ctrl`, `gripper` 등)**만 제공합니다.
- `AssemblySkills`는 `AUTO` 실행 권한(Lease)을 보유한 상태에서 이 기본 채널을 조합해 파지·와이글·가압 알고리즘을 수행합니다.
  - E-STOP 래치가 걸리거나 `MANUAL` 모드로 바뀌면, `AssemblySkills`가 호출하는 다음 기본 명령이 **게이트웨이 단에서 100% 자동 거부**됩니다.

#### ② 용어 분리 (혼선 방지)
| 구분 | 값 | 의미 |
|---|---|---|
| **로봇 하드웨어 모드** (`SetRobotMode`) | `직접교시 (Direct Teach)` / `PC 원격제어 (Remote)` | 두산 제어기 모드 (직접교시 중 PC 모션 불가) |
| **공정 운영 모드** (`RobotGateway`) | `AUTO (자동 조립)` / `MANUAL (HMI 수동 조그)` | 상위 제어 주체 (AUTO 중 HMI 조그 잠금, MANUAL 중 FSM 실행 거부) |

#### ③ 2단 비상정지 (서버 래치 + 드라이버 차단)
두산 `dsr_controller2.cpp` 분석 결과, 독립 `cb_group_` 스레드에서 블로킹 모션을 즉시 끼어들어 중단할 수 있는 서비스는 **`motion/move_stop`뿐**이며, `system/servo_off`와 `motion/change_operation_speed`는 기본 `MutuallyExclusive` 콜백 그룹에 묶여 있습니다. 이에 맞춰 2단 차단으로 설계합니다.

1. **1단계 `■ E-STOP` (기본, 상단 고정 — 빠른 수동 복구용)**:
   - `motion/move_stop(DR_QSTOP, Cat 2)` 즉시 전송 + 힘/순응 해제(`release_force`, `release_compliance_ctrl`).
   - **서버(`RobotGateway`)에 `_estop_latched = True` 설정**: 명시적 `[비상정지 해제]` 전까지 HMI 수동 명령과 `AssemblySkills` 후속 호출을 서버 단에서 전부 거부 (`423 Locked`).
   - 서보가 살아 있어 브레이크 충격·재기동 없이 원인 확인 후 즉시 수동 후퇴/조그 복구 가능.
2. **2단계 `서보 차단 (SS1)` (고수준 비상 / 하드 차단용)**:
   - `move_stop(DR_QSTOP)` 직후 `system/servo_off(STOP_TYPE_QUICK)` 호출 → 제어기를 `STATE_SAFE_OFF(3)`으로 전환.
   - 물리적 전원 차단이 필요하거나, 통합 전 개발 단계에서 게이트웨이 밖 외부 스크립트가 실행 중일 때까지 드라이버 수준에서 원천 차단. (복구 시 `SetRobotControl(3: CONTROL_RESET_SAFE_OFF)` 사용)

---

### 3.4 웹 2분할 구성 및 내부 모듈화

#### ① 작업자 HMI (`:8609`) vs 사용자 웹 (`:8610`) 비교
두 웹 모두 **실시간 조립 현황(진행률 + 3D 로봇·블록)**을 보여주되, 접속 포트·권한·정보 밀도를 분리합니다.

| 구분 | 작업자용 웹 HMI (`:8609`) | 사용자(고객) 웹 (`:8610`) |
|---|---|---|
| **주요 화면** | `모니터링` · `수동 제어·티칭` · `공정 운영` | `① 블록 설계·주문` → `② 실시간 조립 현황` (단일 앱 흐름) |
| **조립 현황 표시** | 현재 블록 ID/좌표/층, 진행률, 보충 요청, 결합 실패 위치, 3D 로봇+외력 벡터 | 주문번호, 대기 순번, 진행률, 층별 완성 현황, 3D 로봇+블록 조립 관전 |
| **제어·개입 기능** | PIN 제어권, 2단 E-STOP, 수동 조그(`Base/TCP`·키보드), 좌표 티칭, 공정 `START/STOP`·보충/재개/회수 확인 | **제어 API 미노출** (설계·주문 제출 + 조립 관전만 허용) |
| **진단 정보** | 통신 상태(RTT·손실률·토픽 Hz/Stale·ROS 노드) · 센서(외력/토크) · `INFO/WARN/ERROR` 필터 로그 | 비노출 |

- *참고*: 현재 `block_world_game/`은 설계 화면만 단일 HTML로 선행 구현되어 있으며, 조립 현황 화면(`②`)은 향후 사용자 웹(`:8610`)으로 통합 구현 예정입니다. (오프라인 시연 대비 Three.js 로컬 번들링 전환 예정)

#### ② 내부 코드 모듈화 방향 (`m0609_monitor`)
- `web_server.py`(519줄) → `web/hub.py` + 도메인 라우터(`routes_manual.py`, `routes_station.py`, `routes_process.py`)로 분할.
- `CommandClient`의 중복 pass-through 메서드를 단순화해 `robot_gateway` 확장 시 수정 지점 축소.
- `web_static/panels/manual.js` + `teach.js` 통합 후 기능별 분할: `panels/manual/{safety.js, jog.js, points.js}`.

---

## 4. 목표 디렉터리 및 패키지 경계

```text
hyeopdong-1/
├── config/                         # 공유 설정 (단일 진실 공급원)
│   ├── assembly_rules.json         # 판·블록 규격 및 배치 제약 파라미터
│   └── station.yaml                # (로컬 실측 저장, 일반화 Point 스키마)
├── docs/
│   ├── architecture.md             # 본 문서 (시스템 아키텍처 설계서)
│   ├── web_plan.md                 # 작업자 HMI vs 사용자 웹 상세 계획
│   └── tests/                      # 연결 단위 테스트 기록
├── block_world_game/               # 블록 월드 설계 UI 원형 (추후 사용자 웹으로 통합, COLCON_IGNORE)
├── settings/net/                   # 멀티 PC FastDDS Discovery 설정 (COLCON_IGNORE)
├── legacy/drl/                     # 초기 DRL 보관 (COLCON_IGNORE)
└── src/
    ├── robot_gateway/              # [관문] 2단 E-STOP · AUTO/MANUAL 중재 · 기본 제어 채널 · Doosan/Mock 백엔드
    ├── assembly_planner/           # [계획] 규칙 플러그인 · 순서/파지/배치/가압 계획 · OrderAdapter
    ├── block_control/              # [공정] block_fsm(스케줄러) · BoardCoordinateMapper · Mock/DoosanSkills
    ├── m0609_monitor/              # [작업자 HMI :8609] 3D · 통신/센서 진단 · 수동·티칭 · 공정 운영
    └── client_web/                 # [사용자 웹 :8610] 설계·주문(block_world_game 통합) + 실시간 조립 현황
```
