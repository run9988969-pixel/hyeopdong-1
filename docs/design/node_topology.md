# ROS 2 노드 · 프로세스 · 통신 관계도

> **문서 성격**: Underlay(`m0609_rg2_bringup`)와 Overlay(`hyeopdong-1`) 전체 프로세스·노드 구성, 토픽·서비스·HTTP 연결 맵, `real` vs `virtual` 차이 기준서  
> **작성일**: 2026-12-15 · **rev.2 (2026-12-19)**: 노드 간 HTTP(:8608/:8612) 폐기·ROS 2 네이티브 현행화  
> **상위 문서**: [문서 목차](../README.md) · [시스템 아키텍처 v2.0](../architecture.md) · [하드웨어·TF 관계도](./hardware_topology.md) · [통합 인터페이스 명세](./interface_spec.md)

---

## 1. 전체 프로세스 · ROS 2 노드 통신 관계도 (현행 `main`)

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

    subgraph CELL["Overlay — hyeopdong-1 (메인 PC · ROS 2 LOCALHOST DDS · cell_bringup.launch.py)"]
        ARB["m0609_arbiter_node (Lifecycle)\n단일 쓰기 창구 · PackML · Lease · Watchdog 250ms"]
        FSM["block_fsm_node (Lifecycle)\n주문→스텝 FSM · assembly_planner(라이브러리) · SkillRunner"]
        STN["station_tf_node\nstation.yaml → /tf_static · StationConfig"]
        LCM["cell_lifecycle_manager\n노드 수명주기 자동 활성화"]
        HMI["m0609_monitor (:8609)\nRBAC 관문 · 3D · Recorder · fsm_bridge · ros2_proxy"]
        CWEB["client_web_node (:8610)\n설계·주문 게임 · /watch 관전 · /api/designs"]
        DB[("assembly_state.db\nSQLite WAL")]
    end

    subgraph EXT_CLI["외부 클라이언트 (LAN / Wi-Fi — /dsr01/* 직접 접근 불가)"]
        DEV_GC["skill_test CLI (GatewayClient · :8609 DEV Lease)"]
        BR_OP["운영자 · 관리자 브라우저"]
        BR_USER["사용자 브라우저"]
    end

    JSB -- "/dsr01/joint_states" --> ARB
    RG_REAL -- "/dsr01/gripper_joint_states" --> ARB
    DSRC -- "/dsr01/error · robot_disconnection" --> ARB
    ARB -- "/dsr01/dsr_controller2/{system,motion,aux_control,force,io}/* (Srv)" --> DSRC
    DSRC -- "/dsr01/joint_states · error · /rt_topic/external_tcp_force · external_joint_torque (읽기 전용 직결)" --> HMI

    ARB -- "/cell/arbiter/status (ArbiterStatus)" --> FSM
    ARB -- "/cell/arbiter/status" --> HMI
    ARB -- "/cell/arbiter/status" --> CWEB
    FSM -- "Action execute_motion · Srv lease · transition · sync_status · set_force_control · set_gripper" --> ARB
    HMI -- "Srv lease · transition · estop · system_cmd · … · Topic jog_cmd · Action execute_motion" --> ARB
    FSM -- "/cell/fsm/status (FsmStatus)" --> HMI
    FSM -- "/cell/fsm/status" --> CWEB
    HMI -- "Srv submit/cancel/brick_decision/confirm_pickup · Action run_order" --> FSM
    CWEB -- "Srv submit_order · get_order_steps" --> FSM
    STN -- "/cell/station/config (TRANSIENT_LOCAL)" --> FSM
    STN -- "/cell/station/config" --> CWEB
    HMI -- "Srv save_calibration" --> STN
    FSM --- DB
    LCM -. "lifecycle change_state" .-> ARB
    LCM -. "lifecycle change_state" .-> FSM

    DEV_GC -- "HTTP + Heartbeat (:8609 RBAC)" --> HMI
    BR_OP -- "HTTP + SSE (:8609)" --> HMI
    BR_USER -- "HTTP + SSE (:8610)" --> CWEB
```

> **참고**: 노드 간 통신은 모두 ROS 2(`/cell/*`)이며 내부 HTTP(`:8608`·`:8612`)는 폐기되었다. 모션 플래너(`moveit_planner`/`move_group`)는 아직 구현되지 않은 선택 항목이다. 노드별 발행·구독·서버·클라이언트 표는 [interface_spec.md §4.4](./interface_spec.md) 참조.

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

### 2.2 Overlay 노드 및 서비스 프로세스 (`hyeopdong-1`, `cell_bringup.launch.py`가 6개 기동)

| 프로세스 / 노드 | 패키지 · 실행 | 통신 | 주요 역할 |
|---|---|---|---|
| `m0609_arbiter_node` | `robot_gateway` · `arbiter_node` (Lifecycle) | 아래: `/dsr01/*` ROS 2 · 위: `/cell/arbiter/*` Srv/Action/Topic | `/dsr01` 쓰기 서비스의 **유일한 호출자**. PackML · 단일 Lease · 250 ms Watchdog · E-STOP · TCP 위치 폴러(`tcp_pose_valid`) |
| `block_fsm_node` | `block_control` · `block_fsm_node` (Lifecycle) | `/cell/fsm/*` · SQLite(`assembly_state.db`) | 주문→블록 스텝 FSM, `assembly_planner` 호출, 스킬(`skills:=gateway\|script`), 중단 복구(RETRY/SKIP) |
| `station_tf_node` | `block_control` | `/cell/station/config`(TRANSIENT_LOCAL) · `/tf_static` · `save_calibration` | `config/station.yaml` → TF·설정 배포 (1 s 주기 reload) |
| `cell_lifecycle_manager` | `block_control` | lifecycle 서비스 | 위 Lifecycle 노드 자동 활성화 |
| `m0609_monitor` | `m0609_monitor` · `monitor --web --enable-control --use-ros2-arbiter` | **`0.0.0.0:8609`** HTTP/SSE · `/cell/*` 클라이언트 · `/dsr01`·`/rt_topic` 읽기 구독 | 운영자·관리자 HMI(RBAC · 3D · 외력 RT 토픽 · 녹화 · 티칭 · 수동/복구). 읽기는 드라이버 직결, 쓰기는 아비터 경유 |
| `client_web_node` | `client_web` | **`0.0.0.0:8610`** HTTP/SSE · `/cell/fsm/submit_order` · 상태 구독 | 설계 게임 · 주문 · `/watch` 3D 관전 · `POST /api/designs`(도면 저장) |

> 미구현(선택): `moveit_planner` + `move_group`(Plan-only). `assembly_planner`는 노드가 아니라 `block_fsm_node`·`client_web`이 import하는 순수 Python 라이브러리.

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

| 구분 | 원격 개발 모드 (`settings/net/env_client.sh`) | 현장 기본 (`cell_bringup.launch.py`) |
|---|---|---|
| **메인 PC DDS** | FastDDS Discovery Server (`172.24.1.204:11811`, `DOMAIN_ID=140`) | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (루프백 완전 격리) |
| **외부 팀원 PC 접근** | Discovery Server로 `/dsr01/*` 가시 + HTTP `GatewayClient` 병행 | `/dsr01/*` 비노출, **`:8609` RBAC 관문(`GatewayClient`)으로만 접근** |
| **팀원 PC 로컬 SIL** | `unset ROS_DISCOVERY_SERVER ...` + `LOCALHOST` + 개인 `DOMAIN_ID` | 동일 (`LOCALHOST` + 개인 `DOMAIN_ID`) |
| **Plan-only `move_group`** | 별도 `ROS_DOMAIN_ID=187` + `LOCALHOST` (`avoid_path.py`) | 동일 (로봇 도메인과 완전 분리해 토픽·TF 혼선 원천 차단) |
