# 하드웨어 · 네트워크 · 좌표계(TF) 관계도

> **문서 성격**: 물리 장비 구성, 안전 배선, 네트워크 포트·프로토콜, 작업장 기구 및 좌표계(TF) 관계 기준서  
> **작성일**: 2026-12-15  
> **상위 문서**: [문서 목차](../README.md) · [시스템 아키텍처 v2.0](../architecture.md) · [노드·프로세스 관계도](./node_topology.md) · [통합 인터페이스 명세](./interface_spec.md)

---

## 1. 물리 장비 · 안전 인터록 · 네트워크 연결 관계도

```mermaid
flowchart TB
    subgraph SAFETY["물리 안전 계층 (하드웨어 인터록 최우선)"]
        ESTOP_HW["물리 E-STOP 버튼 (티치펜던트 / 비상스위치, IEC 60947-5-5)"]
    end

    subgraph CELL["로봇 작업장 (Physical Robot Cell)"]
        DRCF["두산 로봇 제어기 (DRCF, 192.168.1.100)"]
        M0609["Doosan M0609 6축 협동로봇 (가반 6kg · 반경 900mm · J1~J6)"]
        CB_DO["컨트롤박스 Digital I/O (DO 1: 닫기 · DO 2: 열기)"]
        RG2_BOX["OnRobot Compute Box (Modbus TCP 192.168.1.1:502)"]
        RG2["OnRobot RG2 그리퍼 (GripperDA_v2 TCP · Fail-Hold)"]
        BOARD["조립 작업판 (24x24 보드 · 기준변 22칸 351mm · 최대 7층 133mm)"]
        FEEDER["블록 공급대 레인 (2x2 · 3x2 · slope)"]
        REGRASP["재파지 스테이션 (regrasp_station · 3x2/slope 방향 전환)"]
    end

    subgraph MAIN_PC["로봇 직결 메인 PC (Ubuntu 24.04 · ROS 2 Jazzy)"]
        DDS_LOCAL["ROS 2 로컬 루프백 (To-Be: LOCALHOST 격리)"]
        BRINGUP["m0609_rg2_bringup (dsr_controller2 · OnRobot 드라이버)"]
        ARBITER["m0609_arbiter_node (ROS 2 /cell/arbiter/* — 단일 제어·안전 관문)"]
        HMI_SRV["m0609_monitor (:8609) — 운영자·관리자·개발자 RBAC 게이트웨이"]
        CWEB_SRV["client_web (:8610) — 사용자 설계·관전 웹"]
    end

    subgraph LAN["외부 접속 단말 (LAN / Wi-Fi — /dsr01/* · /cell/* 직접 접근 차단 (LOCALHOST DDS))"]
        OP_BR["운영자 · 관리자 브라우저 (:8609)"]
        USER_BR["사용자 · 고객 브라우저 (:8610)"]
        DEV_HIL["팀원 노트북 HIL (GatewayClient -> :8609 RBAC 경유)"]
        DEV_SIL["팀원 노트북 SIL (로컬 Docker dsr_emulator 127.0.0.1:12345)"]
    end

    ESTOP_HW -- "이중화 Safety I/O (STO / SS1)" --> DRCF
    DRCF -- "전원 · 엔코더 · 토크 피드백" --> M0609
    DRCF --- CB_DO
    CB_DO -- "DO 1(닫기) · DO 2(열기) 엣지 트리거" --> RG2
    RG2 -- "그리퍼 폭 피드백 (ggwd)" --> RG2_BOX
    M0609 --- RG2
    RG2 -. "파지 · 운반 · 힘제어 압입" .-> BOARD
    RG2 -. "블록 파지" .-> FEEDER
    RG2 -. "방향 전환 재파지" .-> REGRASP

    BRINGUP -- "유선 Ethernet TCP :12345 (DRFL) + RT UDP (실물 100Hz)" --> DRCF
    BRINGUP -- "Modbus TCP :502 (실물 너비 조회)" --> RG2_BOX
    BRINGUP --- DDS_LOCAL
    DDS_LOCAL --- ARBITER
    ARBITER -- "ROS 2 /cell/arbiter/* (로컬 DDS)" --- HMI_SRV
    ARBITER -. "상태 · 진행률 간접 전달" .-> CWEB_SRV

    OP_BR -- "HTTP / SSE (:8609, RBAC)" --> HMI_SRV
    USER_BR -- "HTTP / SSE (:8610, 제어 API 비노출)" --> CWEB_SRV
    DEV_HIL -- "HTTP + Heartbeat (:8609 RBAC -> DEV Lease)" --> HMI_SRV
```

---

## 2. 하드웨어 사양 및 통신 포트 · 프로토콜 일람

### 2.1 주요 하드웨어 사양

| 장비 | 모델 / 규격 | 핵심 파라미터 (코드 기준) | 비고 |
|---|---|---|---|
| **협동로봇 팔** | Doosan Robotics M0609 | 6축, 가반 6 kg, 반경 900 mm, 반복정밀도 ±0.03 mm<br>URDF 기구학 범위: J1·2·4·5·6 `±360°`, **J3 `±150°`** *(실기 J2 작업·케이블 한계는 별도 Reach·PlanningScene으로 보호)* | `HOME_JOINTS_DEG = [0, 0, 90, 0, 90, 0]`<br>외력 경고 기준 `30.0 N`, 바닥 한계 `floor_z = 0 mm` |
| **로봇 제어기** | Doosan DRCF | `host = 192.168.1.100`, `port = 12345`, `update_rate = 100 Hz` | 물리 E-STOP Safety I/O 직결, 내장 힘·순응제어 및 사용자 좌표계(`101~200`) 지원 |
| **그리퍼** | OnRobot RG2 | 제어기 TCP `GripperDA_v2` 실측: **플랜지→TCP `[0, 0, 208.4 mm]`, `rz = 30.0°`**<br>손가락 끝 실측: **두께 `11.5 mm` × 폭 `22.0 mm`** (하우징 폭 `160 mm`, 손가락 시작 `185 mm`) | **구동**: 컨트롤박스 DO 1(닫기) · DO 2(열기)<br>**센서**: Compute Box Modbus (`ggwd` 폭 → `rg2_finger_joint`)<br>**E-STOP 정책**: Fail-Hold (DO 미변경) |
| **조립 작업판 · 재파지대** | 24×24 블록 베이스플레이트 + `regrasp_station` | `pitch = 15.95 mm`, `layer = 19.0 mm`, `slope = 28.5 mm` (1.5층, 가정)<br>`max_layer = 7` (`133.0 mm`), `stud_h = 4.5 mm`<br>실측 기준점(2×2 블록 중심): `(0,22)`·`(22,22)`·`(0,0)` (22칸 = `350.9 mm`, 실측 `351 mm`), `flip_y = true`, `plate_top_z = -9.95 mm` | 블록 타입: `2x2`, `3x2`, `slope`<br>`3x2`·`slope` 방향 전환용 `regrasp_station` 별도 배치 (`station.yaml` `group: regrasp`) |
| **가상 제어기 (SIL)** | Docker `doosanrobot/dsr_emulator:3.0.1` | `mode:=virtual`, `host:=127.0.0.1`, `port:=12345` | RT 스트림·물리 외력·Modbus 그리퍼 미지원 (DRCF 모션·상태 서비스 동일) |

### 2.2 네트워크 IP · 포트 · 프로토콜 맵

| 구간 | 출발지 → 목적지 | 프로토콜 / 포트 | 용도 | 비고 |
|---|---|---|---|---|
| **로봇 명령/상태** | 메인 PC → DRCF | TCP `192.168.1.100:12345` | DRFL 모션·시스템·힘·DO 제어 | 유선 직결 필수 |
| **실시간 피드백** | 메인 PC ↔ DRCF | RT UDP (`connect_rt_control`) | 실물 관절 위치·속도 100 Hz 읽기 (`read_data_rt`) | `mode:=real` 전용 |
| **그리퍼 센서** | 메인 PC ↔ Compute Box | Modbus TCP `192.168.1.1:502` | `OnRobotRGControllerServer` (`changer_addr=65`) | `mode:=real` 전용 |
| **ROS 2 로컬 통신** | 메인 PC 내부 노드 간 | FastDDS Loopback (`LOCALHOST`) | `/dsr01/*` 토픽·서비스 격리 (To-Be) | 과도기: Discovery Server `172.24.1.204:11811` (`DOMAIN_ID=140`) |
| **Arbiter 내부 API** | 메인 PC 내부 (`HMI` / `block_fsm`) → Arbiter | ROS 2 Service/Action/Topic **`/cell/arbiter/*`** *(LOCALHOST DDS, 외부 비노출)* | 단일 쓰기·Lease·PackML·상태 스트림 *(외부 LAN 비노출 → RBAC 우회 차단)* |
| **작업자·관리자·개발자 관문** | 브라우저 / 원격 `GatewayClient` → 메인 PC | HTTP + SSE `:8609` | 3D·모니터링·수동·티칭·복구·**RBAC 인증/권한 검증 후 아비터(ROS 2 `/cell/arbiter/*`)로 전달** |
| **사용자 웹** | 고객 브라우저 → 서버 | HTTP + SSE `:8610` | 블록 설계·주문·실시간 조립 관전 | Arbiter 제어 API 미노출 |

---

## 3. 로봇 기구 · 작업장 좌표계(TF) 관계도

실제 `m0609_rg2_bringup`의 `my_m0609_rg2.urdf.xacro`와 `station.yaml` v2 기준의 전체 좌표계 트리입니다.

```mermaid
flowchart TB
    WORLD["world (고정 기준 프레임)"]
    BASE["base_link (로봇 베이스 원점 · DR_BASE = 0)"]
    ARM["link_1 -> link_2(어깨) -> link_3 -> link_4 -> link_5(손목) -> link_6(플랜지)"]
    TOOL0["tool0 (link_6 기준 rpy: pi, -pi/2, 0)"]
    RG2_BASE["rg2_base_link (그리퍼 하우징)"]
    RG2_FINGERS["rg2_left/right_outer_knuckle -> inner_knuckle -> inner_finger"]
    TCP["GripperDA_v2 TCP (정지 시 제어기 posx로 플랜지->TCP 오프셋 자동 보정 · DR_TOOL = 1)"]

    BOARD_FRAME["작업판 좌표계 (2x2 중심 기준: p00(0,22) · p_x(22,22) · p_y(0,0) · flip_y=true)"]
    SW_MAP["방식 A: software_mapper (BoardCoordinateMapper가 격자 -> Base 6축 TCP 변환)"]
    USER_COORD["방식 B: controller_user (DRCF 사용자 좌표계 ID 101..200 · ref=101)"]
    CELL_POSE["개별 블록 목표 TCP [X, Y, Z(base_mm 기준), A, B, C]"]
    FEEDER_POSE["공급대 레인 파지 좌표 (station.yaml group=feeder, coord_ref=base)"]
    REGRASP_POSE["재파지 스테이션 좌표 (station.yaml group=regrasp, 3x2/slope 방향 전환)"]

    WORLD -- "static_transform_publisher (0,0,0)" --> BASE
    BASE -- "joint_1..joint_6 (revolute)" --> ARM
    ARM -- "joint_6-tool0 (fixed)" --> TOOL0
    TOOL0 --> RG2_BASE
    RG2_BASE -- "rg2_finger_joint 등" --> RG2_FINGERS
    ARM -. "flange^-1 * posx_matrix (실측 Z=208.4mm, rz=30°)" .-> TCP

    BASE -. "station.yaml v2 (변 351mm · 직각도 90±2° · 오른손 검증)" .-> BOARD_FRAME
    BOARD_FRAME --> SW_MAP
    BOARD_FRAME --> USER_COORD
    SW_MAP --> CELL_POSE
    USER_COORD --> CELL_POSE
    BASE -. "티칭 캡처" .-> FEEDER_POSE
    BASE -. "티칭 캡처" .-> REGRASP_POSE
```

### 좌표계 및 보정 핵심 규약
1. **3종 기준 좌표계 (`coord_ref`)**:
   - `base` (`ref = 0`, `DR_BASE`): 로봇 베이스 기준 월드 좌표계. 수직 후퇴(`+Z`), 판 기준점·레인 저장의 기본 기준.
   - `tool` (`ref = 1`, `DR_TOOL`): `GripperDA_v2` TCP 기준 좌표계. 수동 TCP 스텝 조그·그리퍼 축 정렬용.
   - `user` (`ref = 101..200`, `DR_USER`): 두산 제어기 사용자 좌표계. `station.yaml`의 `board_frame.mode = "controller_user"` 선택 시 사용하며, 제어기 재부팅 시 초기화될 수 있으므로 기동 시 `station.yaml` 기준점으로부터 재등록 가능하게 유지.
2. **보드 3D 변환($T_{\text{base}\leftarrow\text{board}}$) 및 높이(`Z`) 단일 기준**:
   - `p00`, `p_x`, `p_y` 3점(동일 기준 높이에서 티칭)으로 Gram-Schmidt 직교정규화한 **단일 4×4 강체 변환행렬 $T_{\text{base}\leftarrow\text{board}}$**(Roll/Pitch/Yaw 3D 기울기 포함)가 DRCF User Frame 101 평면과 기하학적으로 동일합니다.
   - `plate_top_z_mm`(`-9.95 mm`)는 이 평면 대비 판 윗면 Δz이며, `software_mapper` · `controller_user` · `moveit_planner`(`PlanningScene`) 3곳이 모두 동일한 $T_{\text{base}\leftarrow\text{board}}$와 실측 `GripperDA_v2` TCP(`[0, 0, 208.4 mm]`, `rz=30°`)를 공유합니다.
   - `slope` 블록(1.5층 = `28.5 mm`)의 반층(`9.5 mm`) 오프셋 반영을 위해 층 번호 곱셈(`layer * 19`)이 아닌 **`plate_top_z_mm + base_mm` 절대 높이**를 기준으로 Z 좌표를 산출합니다.
3. **안전 높이 및 작업 반경**:
   - `MoveHome` 실행 시 현재 TCP 높이가 `safe_z (120.0 mm)` 미만이면 먼저 Base `+Z` 수직 후퇴를 선행합니다.
   - `m0609_monitor`의 `Reach` 계산기는 `link_2(어깨)`–`link_5(손목)` 거리와 바닥(`floor_z_mm = 0 mm`) 여유를 실시간 감시해 작업 반경 경계(`warn_margin_mm = 100 mm`) 접근을 경고합니다.
