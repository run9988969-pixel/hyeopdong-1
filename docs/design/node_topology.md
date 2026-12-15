# ROS 2 노드 · 프로세스 · 통신 관계도

> **문서 성격**: Underlay(`m0609_rg2_bringup`)와 Overlay(`hyeopdong-1`) 전체 프로세스·노드 구성, 토픽·서비스·HTTP 연결 맵, `real` vs `virtual` 차이 기준서  
> **작성일**: 2026-12-15  
> **상위 문서**: [문서 목차](../README.md) · [시스템 아키텍처 v2.0](../architecture.md) · [하드웨어·TF 관계도](./hardware_topology.md) · [통합 인터페이스 명세](./interface_spec.md)

---

## 1. 전체 프로세스 · ROS 2 노드 통신 관계도 (To-Be)

```mermaid
flowchart TB
    subgraph ROS_DSR["ROS 2 Underlay — m0609_rg2_bringup (ns: /dsr01 · LOCALHOST 격리)"]
        CM["ros2_control_node (controller_manager)"]
        JSB["joint_state_broadcaster (100Hz 관절 발행)"]
        DSRC["dsr_controller2 (DRFL 서비스 · 독립 cb_group_: move_stop)"]
        EMU["run_emulator [virtual 전용] (Docker dsr01_emulator)"]
        RG_REAL["OnRobotRGControllerServer + gripper_joint_state_publisher [real 전용]"]
        RG_VIR["gripper_virtual_node [virtual 전용]"]
        JSP["joint_state_publisher (팔 + 그리퍼 통합)"]
        RSP["robot_state_publisher + static_transform_publisher"]
        CM --- JSB
        CM --- DSRC
        JSB -- "/dsr01/joint_states" --> JSP
        RG_REAL -- "/dsr01/gripper_joint_states" --> JSP
        JSP --> RSP
    end

    subgraph ROS_PLAN["격리 Plan-only 도메인 (ROS_DOMAIN_ID 분리 · LOCALHOST)"]
        MG["move_group (Plan-only · 컨트롤러 미연결 · OMPL + Pilz)"]
        MPL["moveit_planner 서비스 래퍼 (PlanningScene Diff · 2단 폴백)"]
        MPL <--> MG
    end

    subgraph ARB_PROC["독립 중앙 중재기 프로세스 — m0609_arbiter (127.0.0.1:8608 루프백 전용)"]
        ARB_NODE["m0609_arbiter ROS 노드 (MultiThreadedExecutor · ROS 2 로컬 DDS)"]
        ARB_CORE["RobotGateway (PackML · 단일 LeaseManager · 250ms Watchdog · 내부 HTTP/SSE)"]
        ARB_NODE --- ARB_CORE
    end

    subgraph APP_PROC["공정 · 계획 · 웹 게이트웨이 프로세스 (HTTP 계층)"]
        APLAN["assembly_planner (규칙 플러그인 · /api/plan/check)"]
        FSM["block_fsm + AssemblyStateDB + AssemblySkills"]
        HMI["m0609_monitor (:8609 — RBAC 관문 · 3D · Recorder · 외부 GatewayClient 진입점)"]
        CWEB["client_web (:8610 — 사용자 설계·주문·관전 웹)"]
    end

    subgraph EXT_CLI["외부 클라이언트 (LAN / Wi-Fi — /dsr01/* · :8608 직접 접근 불가)"]
        DEV_GC["GatewayClient (팀원 HIL 테스트 · :8609 RBAC -> DEV Lease)"]
        BR_OP["운영자 · 관리자 브라우저"]
        BR_USER["사용자 브라우저"]
    end

    JSB -- "/dsr01/joint_states (ROS 2)" --> ARB_NODE
    RG_REAL -- "/dsr01/gripper_joint_states (ROS 2)" --> ARB_NODE
    DSRC -- "/dsr01/error · /dsr01/robot_disconnection (이벤트 푸시)" --> ARB_NODE
    ARB_NODE -- "/dsr01/dsr_controller2/{system,motion,aux_control,force,io}/* (ROS 2)" --> DSRC

    FSM -- "로컬 HTTP + AUTO Lease (127.0.0.1:8608)" --> ARB_CORE
    FSM -- "HTTP /plan/transport · /scene/sync" --> MPL
    APLAN -- "AssemblyPlan" --> FSM
    HMI -- "로컬 HTTP + SSE (127.0.0.1:8608, RBAC 통과 후 전달)" --> ARB_CORE
    HMI -- "로컬 HTTP (작업 제어 · RETRY/SKIP)" --> FSM
    CWEB -- "POST /api/plan/check" --> APLAN
    CWEB -- "주문 제출 · 진행률 구독" --> FSM

    DEV_GC -- "HTTP + Heartbeat (:8609 RBAC 검증)" --> HMI
    BR_OP -- "HTTP + SSE (:8609, RBAC)" --> HMI
    BR_USER -- "HTTP + SSE (:8610)" --> CWEB
```

> **Phase 1~3 과도기 참고**: Phase 4에서 `m0609_arbiter`를 `:8608` 독립 프로세스로 분리하기 전까지는 `m0609_monitor` 프로세스 내부의 `RosSource` + `CommandClient(RobotGateway)`가 `/dsr01/*` 구독·호출과 `:8609` HTTP/SSE 서빙을 함께 수행합니다.

---

## 2. 노드 · 프로세스별 상세 일람

### 2.1 Underlay 노드 (`m0609_rg2_bringup`, 네임스페이스 `/dsr01`)

| 노드 / 프로세스 | 패키지 | 실행 조건 | 발행 / 제공 인터페이스 | 역할 |
|---|---|---|---|---|
| `controller_manager` (`ros2_control_node`) | `controller_manager` | 공통 | `joint_state_broadcaster`, `dsr_controller2` 로드 | `dsr_hardware2::DRHWInterface` 호스팅 (`update_rate=100 Hz`) |
| `joint_state_broadcaster` | `controller_manager` | 공통 | Pub `/dsr01/joint_states` (`JointState`) | 6축 팔 관절각(`joint_1..6`) 발행 |
| `dsr_controller2` | `dsr_controller2` | 공통 | Pub `/dsr01/error`, `/dsr01/robot_disconnection`<br>Srv `/dsr01/dsr_controller2/{system,motion,aux_control,tcp,force,io}/*` | 두산 DRFL 서비스 제공. **`motion/move_stop`만 독립 `cb_group_`**, 나머지는 기본 `MutuallyExclusive` |
| `run_emulator` | `dsr_bringup2` | `virtual` 전용 | Docker `dsr01_emulator` (`127.0.0.1:12345`) | DRCF 가상 에뮬레이터 기동 및 종료 정리 |
| `OnRobotRGControllerServer` | `onrobot_rg_control` | `real` 전용 | Modbus `192.168.1.1:502`, remap `/onrobot_joint_states` | 실물 RG2 상태 읽기 (`OnRobotRGInput.ggwd`) |
| `gripper_joint_state_publisher` | `m0609_rg2_bringup` | `real` 전용 | Pub `/dsr01/gripper_joint_states` (`rg2_finger_joint`) | 그리퍼 폭(`ggwd`)을 URDF 관절각으로 변환 |
| `gripper_virtual_node` | `m0609_rg2_bringup` | `virtual` 전용 | Srv `/onrobot/sendCommand` | 가상 모드 그리퍼 스텁 (관절 토픽 미발행 → 0 고정) |
| `joint_state_publisher` | `joint_state_publisher` | 공통 | Sub `joint_states`, `gripper_joint_states` → 통합 재발행 | 팔·그리퍼 관절 병합 *(모니터는 `rg2_` 재전송 시 팔 관절 복사본을 필터링해 지연 방지)* |
| `robot_state_publisher` / `static_transform_publisher` | ROS 2 표준 | 공통 | Pub `/tf`, `/tf_static` (`world → base_link → ...`) | RViz2 및 TF 소비자용 기구학 브로드캐스트 |

### 2.2 Overlay 노드 및 서비스 프로세스 (`hyeopdong-1`)

| 프로세스 / 노드 | 패키지 | 통신 포트 / ROS | 주요 역할 |
|---|---|---|---|
| `m0609_arbiter` *(To-Be Phase 4)* | `robot_gateway` | 아래쪽: ROS `/dsr01/*` (로컬 DDS)<br>위쪽: **`127.0.0.1:8608`** (루프백 전용 HTTP/SSE) | `/dsr01/*` 유일한 호출자. `MultiThreadedExecutor`, 평시 2~5 Hz 상태 폴링 + `/dsr01/error` 즉시 감지, 20 Hz Watchdog, PackML, 단일 TTL Lease, 비동기 모션(`amovel`/`amovej`/`amovesj`) |
| `m0609_monitor` | `m0609_monitor` | 외부 **`0.0.0.0:8609`** HTTP/SSE *(내부 `127.0.0.1:8608` 프록시)* | 외부 단일 RBAC 관문(브라우저 + 원격 `GatewayClient`), 3D 메쉬·통신 진단·녹화·티칭·수동/복구. PyQt 데스크톱 모드 병행 지원 |
| `moveit_planner` + `move_group` | `moveit_planner` | 격리 `ROS_DOMAIN_ID` + 내부 HTTP | 상주 Plan-only `move_group` (실행 비활성화). `PlanningScene` 유지, 1단계 직선 검증 → 2단계 `OMPL` 폴백 |
| `assembly_planner` | `assembly_planner` | 내부 Python / HTTP `/api/plan*` | `config/assembly_rules.json` 기반 플러그인 제약 검증·순서·파지·가압 계획 |
| `block_fsm` + `SkillRunner` | `block_control` | 내부 HTTP → Arbiter / MoveIt | `AssemblyPlan` 실행, `AssemblyStateDB` 관리(`UNKNOWN_INTERRUPTED → RETRY/SKIP`), `AssemblyProgress` 발행 |
| `client_web` | `client_web` | HTTP/SSE `:8610` | `block_world_game` 통합 설계·주문 화면 + 실시간 3D 조립 관전 (Arbiter 접근 불가) |

---

## 3. `mode:=real` vs `mode:=virtual` (`sodvir`) 노드 · 동작 비교

| 항목 | 실물 (`mode:=real`) | 가상 (`mode:=virtual` / `sodvir`) | 테스트 시 주의점 |
|---|---|---|---|
| **제어기 대상** | 실물 DRCF (`192.168.1.100:12345`) | Docker `dsr01_emulator` (`127.0.0.1:12345`) | `bringup.launch.py`가 기동 전 잔여 `dsr01_emulator` 컨테이너 자동 정리 |
| **관절 읽기 (`DRHWInterface::read`)** | RT UDP `read_data_rt()` (위치 + 속도 100 Hz) | `GetCurrentPose()` (위치만, 속도=0) | 3D/좌표 테스트는 동일, 실제 100 Hz RT 부하는 실물만 반영 |
| **모션 서비스 (`dsr_controller2`)** | DRCF 내부 보간기 (`amovel`/`amovej`/`amovesj`/`jog`) | 동일 DRCF 에뮬레이터 보간기 | **단일 파이프 기준 동작 일치도 높음** |
| **외력 · 토크 · 충돌 정지** | 실제 토크센서 피드백, 충돌 시 `SAFE_STOP`/`OFF2` | 외력·토크 `0` 고정, 물리 충돌 없음 | 충돌·복구 로직은 **L2 결함 주입**으로 사전 검증 |
| **그리퍼 노드** | `OnRobotRGControllerServer` + `gripper_joint_state_publisher` | `gripper_virtual_node` (손가락 각도 0 고정) | DO 1/2 서비스 응답은 가상에서도 확인 가능, 실제 파지는 실물 확인 |
| **DRL 서비스** | 사용 가능 | 차단 (`g_bIsEmulatorMode`) | 본 프로젝트는 DRL 미사용 (영향 없음) |

---

## 4. DDS 네트워크 격리 토폴로지 (과도기 vs To-Be)

| 구분 | 과도기 (현행 `settings/net/`) | 목표 (To-Be Phase 4) |
|---|---|---|
| **메인 PC DDS** | FastDDS Discovery Server (`172.24.1.204:11811`, `DOMAIN_ID=140`) | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (루프백 완전 격리) |
| **외부 팀원 PC 접근** | Discovery Server로 `/dsr01/*` 가시 + HTTP `GatewayClient` 병행 | `/dsr01/*` · `:8608` 비노출, **`:8609` RBAC 관문(`GatewayClient`)으로만 접근** |
| **팀원 PC 로컬 SIL** | `unset ROS_DISCOVERY_SERVER ...` + `LOCALHOST` + 개인 `DOMAIN_ID` | 동일 (`LOCALHOST` + 개인 `DOMAIN_ID`) |
| **Plan-only `move_group`** | 별도 `ROS_DOMAIN_ID=187` + `LOCALHOST` (`avoid_path.py`) | 동일 (로봇 도메인과 완전 분리해 토픽·TF 혼선 원천 차단) |
