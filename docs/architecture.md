# hyeopdong-1 시스템 아키텍처 설계서 (To-Be v2.0)

> **상태**: 목표 아키텍처 및 인터페이스 계약 기준서 (v2.0)  
> **작성일**: 2026-12-15  
> **기준 브랜치**: `feat/web-hmi` (`651c91f`) + `feat/moveit-avoid` (`2c0f42b`) 통합 기준  
> **관련 문서**: [문서 목차(docs/README.md)](./README.md) · [상세 설계서](./design/v2_detailed_design.md) · [하드웨어·TF 관계도](./design/hardware_topology.md) · [노드·프로세스 관계도](./design/node_topology.md) · [통합 인터페이스 명세](./design/interface_spec.md) · [설계 근거(ADR-001)](./adr/001-control-architecture-v2.md) · [웹·RBAC 계획](./web_plan.md) · [테스트 가이드](./unit_test_guide.md)

---

## 1. 목적 및 핵심 설계 원칙

본 문서는 **두산 협동로봇(M0609 + OnRobot RG2) 기반 블록 조립 자동화 시스템**의 목표 아키텍처, 안전·제어 경계, 모듈 간 인터페이스 계약(Contract-First)을 정의합니다.

두산 ROS 2 드라이버(`dsr_controller2`, `dsr_hardware2`) 실제 소스 분석과 실기 테스트 결과를 바탕으로 다음 **5대 아키텍처 원칙**을 채택합니다.

1. **단일 제어권 + 인프라 레벨 네트워크 격리**: 로봇 직결 메인 PC 1대만 `/dsr01/*`를 로컬 루프백(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)으로 격리해 접근하고, 모든 외부 제어·모니터링·단위테스트는 독립 Arbiter 데몬(`robot_gateway`)의 게이트웨이 API를 통과합니다.
2. **안전-제어 계층 분리 (PackML + 자동 재기동 금지)**: 물리 E-STOP(Safety I/O)을 최상위 인터록으로 두고, Arbiter가 PackML 상태머신과 `State DB`(`RETRY`/`SKIP`) 정합성 검증을 강제해 안전 정지·비상 정지 후 무승인 자동 재기동을 원천 차단합니다.
3. **단일 실행 파이프 + 비동기 드라이버 호출**: 두산 드라이버의 `dsr_controller2` 콜백 데드락과 `dsr_hw_interface2`의 가상/실물 분기를 회피하기 위해, 모든 실물 실행을 **`robot_gateway → dsr_controller2` 단일 파이프(비동기 `amovel`/`amovej`/`amovesj` + `check_motion`)**로 통일합니다.
4. **MoveIt 2 상주 Plan-only + ROI 기반 2단 폴백**: `dsr_moveit_controller` 스위칭 대신 상주 Plan-only `move_group`으로 `PlanningScene` 사전 충돌·IK·관절한계 검증을 수행하고, 기본은 `safe_z` 상공 경유 + 수직 직선/힘제어, 충돌 시에만 `OMPL + MoveSplineJoint` 우회를 선택합니다.
5. **3역할 RBAC (Read 필터링 + Write 도메인 분리)**: 사용자(`:8610`), 운영자·관리자(`:8609`)의 읽기 데이터를 역할별로 필터링하고, 쓰기 명령을 성격에 따라 `Task FSM` / `Arbiter` / `Admin Config`로 분리 라우팅합니다.

---

## 2. 전체 시스템 목표 아키텍처 (To-Be)

```mermaid
flowchart TB
    subgraph EXT["외부 접속 · 병렬 개발 환경 (ROS /dsr01/* 직접 접근 불가)"]
        USER_UI["사용자 웹 클라이언트 (:8610) — User"]
        OP_UI["작업자·관리자 웹 HMI (:8609) — Operator / Admin"]
        DEV_SIL["팀원 PC (SIL: Docker sodvir + LOCALHOST + 개인 DOMAIN_ID)"]
        DEV_HIL["팀원 PC (HIL 단위테스트: HTTP GatewayClient + DEV Lease)"]
    end

    subgraph HOST["로봇 직결 메인 PC — ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"]
        subgraph WEB["1. 웹 게이트웨이 계층 (RBAC Read 필터링 · Write 도메인 라우팅)"]
            CWEB["client_web (:8610) — 설계·주문 제출 · 진행률·3D 관전"]
            HMI["m0609_monitor (:8609) — HMI Gateway · 3D · 통신/센서 진단 · 수동·티칭·복구"]
        end

        subgraph PLAN["2. 주문 · 계획 · 상태 저장 계층 (단일 진실 공급원)"]
            RULES[("config/assembly_rules.json")]
            STATION[("config/station.yaml v2")]
            APLAN["assembly_planner — 플러그인 규칙 · 순서 · 파지 · 가압 계획"]
            STATEDB[("Assembly State DB — 주문 · 블록 스텝 · UNKNOWN_INTERRUPTED/RETRY/SKIP")]
            MOVEIT["moveit_planner (상주 Plan-only move_group) — PlanningScene · IK · OMPL/Pilz"]
        end

        subgraph TASK["3. 공정 제어 · 실물 스킬 계층"]
            FSM["block_fsm — 공정 상태머신 · 예외·보충·Scene 재동기화"]
            SKILLS["BoardCoordinateMapper + AssemblySkills (Mock / Doosan · BrickPlacement)"]
        end

        subgraph ARB["4. 독립 중앙 중재기 (m0609_arbiter — 127.0.0.1:8608 루프백 전용)"]
            CORE["PackML 상태머신 · 단일 LeaseManager(TTL/Heartbeat) · 250ms Deadman Watchdog · 감사 로그"]
            BACKEND["RobotBackend (Doosan / Mock) — MultiThreadedExecutor · 비동기 amovel/amovej/amovesj"]
        end

        subgraph DRV["5. 드라이버 계층 (호스트 로컬 격리)"]
            DSR["m0609_rg2_bringup / dsr_controller2 (/dsr01/* — 자동 리셋 비활성화 점검)"]
        end
    end

    USER_UI --> CWEB
    OP_UI --> HMI
    DEV_HIL -- "HTTP + Heartbeat (:8609 RBAC 검증 -> DEV Lease)" --> HMI

    CWEB -- "POST /api/plan/check" --> APLAN
    CWEB -- "주문 제출 · 정상 정지" --> FSM
    CWEB -. "필터링 Read (진행률 · 3D)" .-> STATEDB

    HMI -- "작업 명령 (Start/Pause/RETRY/SKIP)" --> FSM
    HMI -- "안전·수동·제어권 (E-STOP/Clear/Jog/Preempt)" --> CORE
    HMI -- "Admin 설정 (station.yaml · DEV 허용 · 파라미터)" --> STATION
    HMI -. "역할별 필터링 Read (PackML · 토크 · RTT · Scene)" .-> CORE
    HMI -. "Read" .-> STATEDB

    RULES --> APLAN
    APLAN --> STATEDB
    STATEDB --> FSM
    STATEDB -- "복구 시 CollisionObject Diff 재동기화" --> MOVEIT
    STATION --> SKILLS

    FSM --> SKILLS
    SKILLS -- "사전 충돌·IK 검증 / 조건부 OMPL 폴백" --> MOVEIT
    SKILLS -- "AUTO Lease + 모션·힘제어·그리퍼 프리미티브" --> CORE
    CORE --> BACKEND
    BACKEND -- "MoveStop · SetRobotControl · amovel/amovej · Force · Jog · DO" --> DSR
```

### 계층별 책임 및 의존 규칙
1. **웹 게이트웨이(`:8609`, `:8610`)**는 두산 드라이버를 직접 호출하지 않으며, 인증·RBAC 검증 후 작업 명령은 `block_fsm`, 안전·수동·제어권 명령은 `m0609_arbiter`로 분기합니다. `m0609_monitor`가 재시작되어도 `m0609_arbiter`의 안전 상태·E-STOP 래치·제어권은 유지됩니다.
2. **계획 계층(`assembly_planner`, `moveit_planner`)**은 로봇에 쓰기 명령을 내리지 않는 순수 연산·검증 계층입니다.
3. **공정·스킬 계층(`block_fsm`, `AssemblySkills`)**은 `AssemblyPlan`과 `Assembly State DB`를 기준으로 동작하며, 모든 물리 동작은 `m0609_arbiter`의 범용 프리미티브 채널만 호출합니다.
4. **독립 Arbiter(`m0609_arbiter` / `robot_gateway`)**는 `/dsr01/*`의 **유일한 쓰기·상태 폴링 주체**입니다.

---

## 3. 단일 제어권 · 네트워크 격리 · SIL/HIL 병렬 개발

### 3.1 네트워크 로컬 격리 (인프라 레벨 우회 차단)
- **로봇 직결 메인 PC**: `settings/net/`의 공용 Discovery Server로 `/dsr01/*`를 외부에 개방하지 않고, 호스트 내부 루프백으로 격리합니다.
  - ROS 2 Jazzy 기준: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 설정 (및 기존 `ROS_DISCOVERY_SERVER` / `FASTDDS_DEFAULT_PROFILES_FILE` 해제 후 `ros2 daemon stop`).
  - 외부 팀원 PC와 웹 브라우저는 메인 PC가 노출하는 **HTTP + SSE/WebSocket 게이트웨이 API**로만 통신합니다.
- **팀원 개인 PC (SIL 병렬 개발)**: 각자 로컬에서 Docker 가상 제어기(`mode:=virtual`, `sodvir`)를 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + 개별 `ROS_DOMAIN_ID`로 실행해 로직·경로·상태 전이를 검증합니다.
- **실물 로봇 검증 (HIL)**: 팀원 PC는 `GatewayClient`로 메인 PC Arbiter에 `DEV` 역할 Lease를 요청해 물리 공차·힘제어·그리퍼 검증만 순차 수행합니다.
- **과도기 전환 안내**: 독립 Arbiter 데몬(`m0609_arbiter`)과 `DEV` Lease가 코드로 완성되기 전까지는, 현재 `m0609_monitor`에 구현된 HTTP API(`GatewayClient` `/api/gateway/*`)와 로컬 `sodvir` / 실물 단독 테스트를 그대로 병행하며, 독립 데몬 준비 완료 시점에 메인 PC를 `LOCALHOST` 격리로 일괄 전환합니다.

### 3.2 독립 Arbiter 프로세스 및 단일 `LeaseManager` (TTL + Heartbeat)
- `RobotGateway` 코어를 `m0609_monitor` 웹 서버에서 분리해 **독립 중앙 데몬(`m0609_arbiter`, `127.0.0.1:8608` 루프백 전용)**으로 실행합니다. 외부 브라우저와 원격 `GatewayClient`는 모두 `:8609` RBAC 관문을 거쳐 내부 Arbiter로 전달되므로 `:8608` 직접 우회가 차단됩니다.
- **단일 제어권 토큰(Single Authority Token)**: `ControlGate`는 PIN·역할 인증만 담당하고, 통과 시 **`LeaseManager`가 단일 `X-Control-Token`을 발급**해 한 시점에 오직 1명의 `owner_id`만 실행 권한을 보유합니다. 모든 Lease는 **TTL + 주기적 Heartbeat**로 관리됩니다.

| Lease 역할 (`role`) | 허용 PackML 상태 | 기본 TTL | Heartbeat 끊김/만료 시 처리 | 용도 |
|---|---|---|---|---|
| `AUTO` | `EXECUTE` | 5~10 s | `MoveStop(SLOW)` + `HELD` 전이 + 권한 회수 | `block_fsm` 자동 조립 공정 |
| `DEV` | `IDLE` *(Admin 허용 시)* | 10~30 s | `MoveStop(SLOW)` + `IDLE` 복귀 + 권한 회수 | 팀원 `GatewayClient` HIL 단위테스트 |
| `HMI_MANUAL` | `CLEARING` · `MANUAL_RECOVERY` · `IDLE` | 30 s *(조그 중 250 ms Watchdog 별도)* | 조그 즉시 정지 + 권한 반납 | 운영자·관리자 수동 복구·조그·티칭 |

- 일반 사용자/개발자 간 강제 인수는 `409 Conflict`로 차단하며, 오직 **안전 정지 감지(`ABORTING`)** 또는 **관리자(`admin`) 명시적 비상 회수(`preempt=True`)**만 기존 Lease를 선점할 수 있습니다.
- **Lease 회수 범위 (v3)**: 비상정지·장애 발생 시(`estop` · `servo_off` · 안전 정지 감지 · 드라이버 연결 끊김 · 안전 알람) `revoke_execution_leases()`는 **실행 계열(`AUTO`/`DEV`) Lease만 즉시 회수**하고, `HMI_MANUAL` 세션은 복구 조작(수동 조그·복구)을 위해 **유지**합니다.
- **Lease 일관성 보호 (v3 S3)**: `release_auto_lease`는 `HELD` 상태를 해제하지 않으며, `/api/lease/release`는 `EXECUTE`에서만 `STOP_AUTO`를 허용하고, `CLEAR_FAULT`/`EXIT_RECOVERY`는 호출자의 `HMI_MANUAL` Lease를 보존합니다(유효 Lease 위 새 토큰 덮어쓰기 금지).

---

## 4. 비상 정지 · PackML 수동 복구 · 두산 드라이버 실측 제약 대응

### 4.1 안전 기본 원칙
- **물리 E-STOP 우선 (ISO 10218 / IEC 60947-5-5)**: 웹 HMI의 빨간 `■ E-STOP` 버튼은 통신 지연·브라우저 프리징 한계가 있는 **소프트웨어 제어 정지 + 서버 래치(Controlled Stop / Latch)**이며, 인명·장비 보호용 비상 정지는 반드시 로봇 컨트롤러/티치펜던트의 물리 E-STOP(Safety I/O 직결)에 의존합니다. 웹 E-STOP(`/api/estop`)은 **제어권(Lease)과 무관하게 허용**됩니다(v3 S1 — `--enable-control` 활성화 전제, 읽기 전용 모드에선 403); 감사 로그는 호출자 실체(`local/remote:<ip>`)를 기록해 스푸핑을 방지합니다(§3.2 Lease 회수 범위 참조).
- **그리퍼 파지 유지(Fail-Hold)**: E-STOP 또는 안전 정지 시 RG2 DO 1/2를 변경하지 않아 파지 중인 블록이 낙하하지 않게 유지합니다. 블록 제거는 `MANUAL_RECOVERY` 진입 후 운영자가 수동으로 수행합니다.
- **자동 재기동 원천 차단(No Auto-Restart)**: 안전 정지 리셋이나 수동 복구 완료만으로 자동 조립이 즉시 재개되지 않으며, 반드시 `IDLE` 대기를 거쳐 운영자의 명시적 `START` 입력으로만 `EXECUTE`에 진입합니다.

### 4.2 PackML 상태 머신 및 전이 규격

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> EXECUTE: "운영자 START + AUTO Lease"
    IDLE --> MANUAL_RECOVERY: "HMI 수동 진입"
    EXECUTE --> HELD: "일시정지 / AUTO Lease 만료"
    HELD --> EXECUTE: "운영자 RESUME"
    HELD --> MANUAL_RECOVERY: "수동 개입 전환"
    HELD --> IDLE: "공정 중단 확정"
    EXECUTE --> IDLE: "공정 완료"

    IDLE --> ABORTING: "HW/SW E-STOP · SAFE_STOP/OFF"
    EXECUTE --> ABORTING: "HW/SW E-STOP · SAFE_STOP/OFF"
    HELD --> ABORTING: "HW/SW E-STOP · SAFE_STOP/OFF"
    MANUAL_RECOVERY --> ABORTING: "HW/SW E-STOP · SAFE_STOP/OFF"

    ABORTING --> ABORTED: "Lease 전체 회수 · 모션 취소 · MoveStop · 현재 블록 UNKNOWN_INTERRUPTED"
    ABORTED --> CLEARING: "운영자 CLEAR_FAULT (물리 E-STOP 해제 확인)"
    CLEARING --> ABORTED: "SetRobotControl 후 GetRobotState 미전환"
    CLEARING --> MANUAL_RECOVERY: "리셋/RECOVERY 진입 확인 + HMI_MANUAL Lease"
    MANUAL_RECOVERY --> IDLE: "RECOVERY 탈출 (+ 공정 중단 시 Safe Home·DB·Scene 재동기화)"
```

#### 두산 `DsrState` ↔ `SetRobotControl` 복구 매핑

| 두산 `ROBOT_STATE` | 코드 | Arbiter 강제 동작 | `CLEARING` / 탈출 시 복구 명령 |
|---|---:|---|---|
| `STATE_SAFE_OFF` | 3 | `ABORTING → ABORTED` | `CONTROL_RESET_SAFE_OFF (3)` → `STANDBY(1)` 확인 |
| `STATE_SAFE_STOP` | 5 | `ABORTING → ABORTED` | `set_safe_stop_reset_type(0)` 후 `CONTROL_RESET_SAFE_STOP (2)` → `STANDBY(1)` 확인 |
| `STATE_EMERGENCY_STOP` | 6 | `ABORTING → ABORTED` | 물리 E-STOP 래치 해제 전 리셋 거부 (`409/423`) |
| `STATE_SAFE_STOP2` | 9 | `ABORTING → ABORTED` | `CONTROL_RECOVERY_SAFE_STOP (4)` → `RECOVERY(8)` 진입 확인 |
| `STATE_SAFE_OFF2` | 10 | `ABORTING → ABORTED` | `CONTROL_RECOVERY_SAFE_OFF (5)` → `RECOVERY(8)` 진입 확인 |
| `STATE_RECOVERY` | 8 | `MANUAL_RECOVERY` 저속 탈출만 허용 | 안전 영역 탈출 후 `CONTROL_RESET_RECOVERY (7)` → `STANDBY(1)` 확인 |

### 4.3 듀얼 수동 조그 및 250 ms Deadman Watchdog
- **정밀 스텝 조그 (`step_jog`, 기존 유지)**: 1클릭 1스텝(`±50 mm`, `±30°`, `5~100 mm/s`, `Base`/`TCP` 좌표계) — 0.5~5 mm 단위 티칭·정밀 정렬용.
- **연속 Hold-to-Run 조그 (`motion/jog`, 신규 추가)**: 버튼/키를 누르고 있는 동안만 저속 이동(TCP ≤ 250 mm/s 상한 클램핑), 브라우저가 50~100 ms 주기로 하트비트 전송.
  - **250 ms Watchdog**: Arbiter의 독립 안전 타이머(20 Hz)가 250 ms 이상 조그 패킷 단절을 감지하면 즉시 `Jog(speed=0)` 전송(필요 시 독립 스레드 `MoveStop` 폴백)으로 로봇을 정지합니다.

### 4.4 두산 드라이버(`doosan-robot2`) 실측 제약 및 필수 대응 4가지
실제 설치된 `ws_dsr` 드라이버 소스 분석 결과, 일반 ROS 2 이론만으로는 막히지 않는 아래 4가지 함정을 Arbiter 설계에 의무 반영합니다.

1. **동기 모션(`sync_type=0`) 콜백 데드락 차단 (`dsr_controller2.cpp`)**:
   - `dsr_controller2`는 `motion/move_stop`만 독립 `cb_group_`에 있고, `move_line`, `move_joint`, `get_robot_state`, `set_robot_control`, `set_robot_mode`, `change_operation_speed`, `servo_off`, `jog`가 **전부 기본 `MutuallyExclusive` 콜백 그룹**에 묶여 있습니다.
   - `SAFE_STOP` 상태에서 동기 `movel`을 호출하거나 긴 동기 모션이 돌면 드라이버의 모든 상태 조회·복구·속도 변경 서비스가 타임아웃으로 멈춥니다.
   - **대응**:
     - Arbiter ROS 노드는 **`MultiThreadedExecutor` + 콜백 그룹 분리**(`safety_group` / `io_group`) 사용.
     - 드라이버 모션 호출은 **비동기 `sync_type=1`(`amovel` · `amovej` · `amovesj`) + `check_motion` 폴링**으로 전환해 `dsr_controller2` 콜백 그룹을 점유하지 않게 함.
     - Arbiter가 `ABORTED` 또는 `DsrState ∈ {3, 5, 6, 8, 9, 10}` 상태에서 모든 일반 모션 호출을 사전 거부(`423 Locked`).
2. **`set_robot_control_cb` 무조건 `true` 반환 버그 (`dsr_controller2.cpp:409-414`)**:
   - 드라이버가 `Drfl->set_robot_control()` 반환값을 무시하고 항상 `res->success = true`를 돌려줍니다.
   - **대응**: `CLEARING` 및 `RESET_RECOVERY` 성공 여부는 서비스 반환값이 아니라 **호출 후 `GetRobotState` 폴링으로 목표 상태(`STANDBY` 또는 `RECOVERY`) 전이 여부를 직접 확인**해 판정합니다.
3. **드라이버 내부 자동 리셋 콜백 점검 및 `/dsr01/error` 이중 감지 (`dsr_controller2.cpp:3056-3098`)**:
   - `OnMonitoringStateCB` 내부에 `STATE_SAFE_STOP` → `CONTROL_RESET_SAFET_STOP`, `STATE_SAFE_STOP2/OFF2` → `CONTROL_RECOVERY_*` 자동 호출 코드가 활성화되어 있습니다. 또한 `get_robot_state` 호출 시 드라이버 터미널에 로그가 출력되므로(`monitor.yaml`) 평시 폴링은 `2~5 Hz`로 유지합니다.
   - **대응**: 실물 운용 시 드라이버 자동 리셋 비활성화(패치)를 점검하고, 폴링 사이 상태가 먼저 리셋되어도 놓치지 않도록 **푸시 토픽 `/dsr01/error`(안전 제어기 `group=5` · 치명 `level=3`) 및 `/dsr01/robot_disconnection` 수신 즉시 `ABORTING`을 트리거**하도록 이중화합니다.
4. **`SetRobotMode(MANUAL)` 전환과 PC 조그 호환성**:
   - 두산 제어기에서 `ROBOT_MODE_MANUAL(0)`은 직접교시(손 조작) 모드이므로 PC 원격 `Jog`/`MoveLine`과 동작 조건이 다릅니다. 자동 재기동 차단은 **Arbiter의 `PackMLState.MANUAL_RECOVERY`(AUTO/DEV Lease 거부)**로 강제하고, `ROBOT_MODE_MANUAL`은 작업자가 명시적으로 `[직접교시]`를 선택할 때만 전환합니다.

---

## 5. MoveIt 2 통합 및 하이브리드 모션 전략

### 5.1 `dsr_moveit_controller` 스위칭 미채택 근거 (단일 `dsr_controller2` 실행 파이프)
`dsr_hw_interface2.cpp:501-561` 실측 결과, `dsr_moveit_controller`(`JointTrajectoryController`)가 사용하는 `DRHWInterface::write()`는:
- `mode:=real`: 100 Hz RT 스트림 `servoj_rt(pos, vel, acc=0, servo_time=dt*20)` + `dt` 지터 범위(`[0.3x, 1.5x]`) 이탈 시 틱 스킵
- `mode:=virtual`: RT 미지원 → 매 틱 `amovej(pos, 70, 70)` 호출

즉 **가상(SIL)과 실물(HIL)의 실행 엔진 자체가 달라** 가상 검증 신뢰도가 떨어지며, 매 블록 힘·순응제어 압입 구간마다 `switch_controller`로 `dsr_moveit_controller`를 비활성화/재활성화하면 수십 회 전환 중 급발진(Snap-back) 리스크가 커집니다.

따라서 **실행 파이프는 `m0609_arbiter → dsr_controller2` 단일 채널로 고정**하고(`switch_controller` 0회), `RobotBackend` 추상화 경계만 유지해 추후 실물에서 `MoveSplineJoint` 경유점 이탈이 허용 오차를 초과할 때만 `dsr_moveit_controller` 단방향 토글 백엔드로 교체할 수 있게 열어둡니다.

### 5.2 상주 Plan-only `move_group` + ROI 기반 2단 폴백 파이프라인
24×24 보드(최대 7층, 133 mm) 작업 특성상 대부분 이송은 안전 높이 상공 경유로 충분하므로, MoveIt 2를 **상주 Plan-only 계획·검증 서버**로 두고 다음 2단 전략을 적용합니다.

1. **상주 Plan-only `move_group` (실행 기능 비활성화)**:
   - 블록마다 서브프로세스를 새로 띄우지 않고 호스트 PC에 `move_group`(컨트롤러 미연결, `plan_only`) 1개를 상주시켜 `PlanningScene`(판 + 기배치 블록 + 그리퍼 하우징/손가락 + 파지 블록)을 실시간 유지하고, HMI에 3D 계획 경로·장애물 미리보기를 제공합니다.
2. **구간별 하이브리드 모션 (2단 폴백)**:
   - **자유 공간 운반 — 1단계 기본 경로**: 동적 `safe_z`(현재 최고층 + 여유 높이) 상공 경유 직선/관절 이동 + `PlanningScene` 사전 충돌·IK·관절한계·IK 점프(`≤ 15°`) 검증.
   - **자유 공간 운반 — 2단계 조건부 폴백**: `PlanningScene` 검증에서 인접 고층 벽·지붕 손목 회전 등으로 직선 상공 이동이 막히거나 저고도 우회가 필요할 때만 `OMPL(RRTConnect, 다중 시도 최단 경로)`로 계획 → **`MoveSplineJoint` 스플라인 이탈 대비 장애물 패딩 마진 기본 `10 mm`(실물 실측에 따라 `10~15 mm` 조정) + 경유점 간격 `≤ 10°`** → `check_joint_path`(관절 범위, 이웃 차 `≤ 20°`, 출발각 차 `≤ 2°`, `vel ≤ 60 deg/s`, `acc ≤ 120 deg/s²`) 검증 후 `dsr_controller2` `MoveSplineJoint` 실행.
   - **수직 접근·이탈 (Approach / Retract)**: `MoveLine`(직교 수직 직선) 또는 `Pilz LIN` 기반 직선 검증.
   - **최종 압입·검사 (Press / Verify)**: `dsr_controller2` `TaskComplianceCtrl` + `SetDesiredForce` + 와이글·당김검사(`BrickPlacement`).
3. **`State DB ↔ PlanningScene` 강제 재동기화**:
   - `ABORTED → MANUAL_RECOVERY`에서 운영자가 브릭을 제거하거나 `RETRY`/`SKIP`을 확정해 `IDLE`로 복귀할 때, `Assembly State DB`의 실제 배치 완료 목록으로 `move_group` `PlanningScene`의 `CollisionObject`를 Diff 재동기화해야만 복귀를 승인합니다.

---

## 6. 3역할 HMI 구조 (RBAC) 및 웹 2분할

웹 애플리케이션은 **접속 포트 기준 2개 앱(`:8610` 사용자 웹, `:8609` 운영자·관리자 통합 HMI)**으로 유지하되, 백엔드 게이트웨이가 **Read 스트림 필터링**과 **Write 도메인 라우팅**을 역할별로 강제합니다.

| 역할 (`role`) | 접속 앱 | Read (필터링 노출 데이터) | Write (허용 명령) | 명령 전달 대상 |
|---|---|---|---|---|
| **사용자 (`user`)** | 사용자 웹 (`:8610`) | 주문 상태, 진행률, 예상 완료 시간, 단순 상태등(가동/대기/오류), 3D 로봇·블록 조립 관전 | 블록 설계 검증(`/api/plan/check`), 주문 제출, *(선택)* 본인 주문 정상 정지 요청 | `assembly_planner`, `block_fsm` *(Arbiter 직접 접근 불가)* |
| **운영자 (`operator`)** | 작업자 HMI (`:8609`) | 사용자 정보 + PackML 상태, 알람 코드, 그리퍼 상태, 현재 브릭 스텝, 제어권 소유자 | 공정 시작/일시정지/재개, `RETRY`/`SKIP` 확정, SW E-STOP, `CLEAR_FAULT`, 저속 스텝·Deadman 조그, 그리퍼 수동, Safe Home 복귀, `EXIT_RECOVERY` | `block_fsm` + `m0609_arbiter` *(FSM 장애 시에도 수동 탈출 가능)* |
| **관리자 (`admin`)** | 작업자 HMI (`:8609`) | 운영자 정보 + 관절 토크·외력 상세, 통신 진단(RTT·손실률·Hz), ROS 노드, 감사 로그, 3D `PlanningScene` | 운영자 명령 전체 + 제어권 강제 회수(`preempt`), `DEV` 단위테스트 허용, `station.yaml` 캘리브레이션 저장, `assembly_rules.json`·속도 파라미터 설정 | `m0609_arbiter` + `block_fsm` + `Config/MoveIt` |
| **관전자 (`viewer`)** | 작업자 HMI (`:8609`, 미인증) | 3D 로봇 자세, 연결·운전 상태 배지, 진행률 등 기본 관전 정보만 허용 *(토크·감사 로그·제어 API 비노출)* | 없음 *(단, 메인 PC 로컬 E-STOP 예외 허용)* | 읽기 전용 |

---

## 7. 모듈 간 표준 데이터 계약 (Contract-First 요약)

> **상세 스키마·JSON 예시·HTTP/SSE API·상태 코드(`200/400/403/409/423/503`)·`dsr_msgs2` 서비스 일람 원본**: [docs/design/interface_spec.md](./design/interface_spec.md)

- **규칙 단일화 (`config/assembly_rules.json` + `assembly_planner`)**: 판 규격(`24×24`, `pitch=15.95 mm`, `layer=19.0 mm`, `max_layer=7` `133 mm`)·블록(`2x2`/`3x2`/`slope`)·제약 규칙을 Python 플러그인 1벌로 관리하며, 사용자 웹은 `POST /api/plan/check`로 동일 엔진을 호출합니다.
- **5종 표준 스키마 경계**:
  1. **`MapDesign`**: 사용자 웹 출력 순수 설계도 (`base_mm` 절대 높이 기준, 순서·파지·가압 미포함).
  2. **`AssemblyPlan`**: `assembly_planner` 출력 (`order`, `grip`, `regrasp`, `placement_strategy`, `press`).
  3. **`AssemblyProgress` & `AssemblyStateDB`**: 공정 상태·원자성 관리 (`ABORTED` 시 `UNKNOWN_INTERRUPTED` 마킹 → `RETRY`/`SKIP` 확정 + `PlanningScene` 재동기화).
  4. **`config/station.yaml` v2**: 적응형 보드 좌표계(`software_mapper` | `controller_user`, `flip_y`, `plate_top_z_mm`) + 단일 `points` 배열(`board_ref` · `feeder` · `regrasp` · `safe` · `custom`).
  5. **Arbiter 게이트웨이 API**: 단일 `X-Control-Token` 기반 `GET /api/state`, `POST /api/lease/*`, `POST /api/transition`, `POST /api/gateway/{move_line,move_joint,move_joint_path,force,gripper}`, `POST /api/manual/*`.
- **HMI 단일 상태 해석기 (`cell_state`, v3 S4)**: 상태 해석과 버튼·API 허용 판정(Permissives)을 `m0609_monitor/core/cell_state.py`(순수·무상태) 한 곳에 집중합니다. 출력 스키마는 ① 14단계 우선순위 분류 `status`(key/level/icon/title/subtitle/banner/pill·배너 점프 여부), ② 복구 카드 `recovery`(kind/heading/need_hazard_ack/steps/buttons/primary_btn), ③ 인터락 허용 `gates`(estop·manual_motion·process), ④ FSM UI 힌트 `fsm`(badge_class/show_home_warn/show_pickup_card/intervention)이며, 주문 시작 판정 `check_start_preflight()`는 **시작 버튼 UI 활성화 조건과 서버 `/api/process/start` 409 거절 조건이 동일 판정을 공유하는 단일 진실 공급원(SSOT)**입니다. `Hub.tick()`이 SSE 페이로드에 `d['cell_state']`를 탑재하고, 프론트(`status_model.js` 어댑터 `getCellState(s)`)는 이를 소비하는 **얇은 렌더러**로 전환됩니다 — 인터락 판정은 서버가 권위이며, 브라우저 로컬 상태(제어권·arm·명령 진행·모드)는 UI 조합용으로만 병행 유지합니다.

---

## 8. 목표 디렉터리 및 패키지 경계

```text
hyeopdong-1/
├── config/                         # 공유 설정 (단일 진실 공급원)
│   ├── assembly_rules.json         # 판·블록 규격 및 배치 제약 파라미터
│   └── station.yaml                # 실측 티칭 좌표 v2 (software_mapper | controller_user)
├── docs/                           # 설계·관계도·인터페이스·테스트 문서 (목차: docs/README.md)
│   ├── README.md                   # 관점별 전체 문서 목차
│   ├── architecture.md             # 본 문서 (To-Be v2.0 아키텍처 기준서)
│   ├── web_plan.md                 # 작업자 HMI(:8609) · 사용자 웹(:8610) RBAC 구성
│   ├── unit_test_guide.md          # 권장 L1~L4 테스트 피라미드 및 SkillRunner 가이드
│   ├── dev_guide.md                # 개발·기록 참고 메모
│   ├── adr/                        # 아키텍처 의사결정 기록 (ADR-001)
│   ├── design/                     # 상세 설계서 · 하드웨어/노드 관계도 · 통합 인터페이스 명세
│   └── tests/                      # 단위·통합·실기 검증 기록
├── block_world_game/               # 3D 설계 웹 원형 및 MoveIt 회피 선행 검증 코드 (COLCON_IGNORE)
├── settings/net/                   # 호스트 로컬 격리 / 개발 환경 스크립트 (COLCON_IGNORE)
├── legacy/                         # 초기 DRL·단독 스크립트 보관 (COLCON_IGNORE)
└── src/
    ├── robot_gateway/              # [독립 Arbiter 데몬(127.0.0.1:8608) + GatewayClient]
    │                               # PackML · 단일 TTL Lease · Watchdog · 비동기 Doosan/Mock 백엔드 · check_joint_path
    ├── assembly_planner/           # [계획] 규칙 플러그인 · 순서/파지/재파지/배치/가압 계획 · OrderAdapter
    ├── moveit_planner/             # [충돌검증/회피] 상주 Plan-only move_group · PlanningScene · OMPL/Pilz 폴백
    ├── block_control/              # [공정] block_fsm · AssemblyStateDB · BoardCoordinateMapper · SkillRunner · AssemblySkills
    ├── m0609_monitor/              # [외부 RBAC 관문 :8609] 3D · 통신/센서 진단 · 수동·티칭·복구 · 원격 GatewayClient 프록시
    └── client_web/                 # [사용자 웹 :8610] 설계·주문(block_world_game 통합) + 실시간 조립 관전
```
