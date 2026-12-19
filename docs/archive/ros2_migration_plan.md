# 경로 B 상세 구현 계획서: ROS 2 네이티브 선전환 및 Wave 2 UI 통합

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-16  
> **기준 브랜치**: `main` @ `ffd246a`  
> **연계 설계 문서**: [아키텍처 비교 목차](../architecture_detail/01_topology_and_connections.md) · [ROS 2 토폴로지](../architecture_detail/01_topology_and_connections.md) · [ROS 2 런타임·인터페이스](../architecture_detail/02_runtime_and_interfaces.md) · [ROS 2 상태 전이도](../architecture_detail/03_state_diagrams.md)

---

## 1. 목적 및 전환 전략 (Why Path B?)

### 1.1 경로 B 채택 근거
현재 `main`에는 Phase 1~4 안전 코어(`robot_gateway`, `m0609_monitor`)와 Phase 5 Wave 1 공정 코어(`assembly_planner`, `block_control` v2)가 로컬 HTTP(`:8608`, `:8612`) 기반으로 구현·검증(단위 테스트 135건 PASS, 실기 HIL 스모크 4/4 PASS)되어 있으며, Wave 2 UI(`m0609_monitor` 공정 탭 + `client_web :8610`)만 남아 있습니다.

**경로 B**는 Wave 2 UI를 임시 HTTP 프록시 위에 만들었다가 다시 ROS 2로 고치는 이중 작업을 생략하고, 다음 순서로 최종 목표 아키텍처에 직행합니다:
1. **내부 프로세스 간 통신(`:8608`, `:8612`)을 먼저 `LOCALHOST` 전용 ROS 2 네이티브(Topic · Service · Action · TF2 · LifecycleNode)로 전환** (`Stage R1 ~ R3`)
2. **전환된 ROS 2 백엔드(`/cell/*`) 위에 운영자 HMI 공정 탭(`:8609`)과 고객 주문·관전 웹(`:8610`)을 한 번에 연동** (`Stage R4`)

### 1.2 자산 재사용 vs 교체 경계 (도메인 코어 재작성 0%)

전환 대상은 **통신·수명주기 껍데기(Transport & Node Shell)**에 한정되며, 이미 검증된 순수 Python 도메인 코어는 그대로 재사용합니다. 전환 중 회귀 방지를 위해 기존 `arbiter_server.py`·`fsm_server.py`는 실기 검증 완료 시점까지 레거시 실행 진입점으로 보존합니다.

| 계층 | 100% 재사용 (수정 없음 또는 최소 확장) | 신규 작성 / ROS 2 교체 대상 |
|---|---|---|
| **IDL 계약** | `config/assembly_rules.json`, `station.yaml` v2 | **[신규]** `src/hyeopdong_interfaces/` (`.msg` 4종, `.srv` 11종, `.action` 2종) |
| **안전·로봇 게이트웨이** | `PackMLMachine`, `LeaseManager`, `JogWatchdog`, `PathSafety`, `RobotGateway`, `DoosanBackend`, `FaultInjectableMockBackend`, `GatewayClient`(원격 `:8609` HTTP 클라이언트) | **[신규]** `m0609_arbiter_node` (`LifecycleNode`), `Ros2GatewayProxy` / `Ros2LeaseProxy` (`arbiter_proxy.py`의 ROS 2 대응판) |
| **배치 규칙·운반 계획** | `AssemblyPlanner` (6규칙 + 32 골든 케이스), `TransportPlanner` ABC, `SafeZTransport` (2단 160 mm 하우징 AABB) | 변경 없음 (`block_fsm_node` 및 `client_web`에서 in-process `import` 유지) |
| **좌표계·공정·스킬** | `StateDB` (SQLite WAL), `StationLoader` + `BoardTransform` + `normalize_zyz_pose`, `GatewaySkills` (5대 스킬 본체), `BlockFSM` (11상태 도메인 코어), `skill_test_cli.py` | **[신규]** `station_tf_node` (`/tf_static` + `StationConfig`), `Ros2GatewayAdapter`, `block_fsm_node` (`LifecycleNode`), `cell_bringup.launch.py` |
| **웹 브리지 & Wave 2 UI** | `m0609_monitor` 3D 뷰·수동제어·티칭·PIN RBAC·`/api/gateway/*`, `block_world_game/index.html` | **[신규/확장]** `CommandClient` ROS 2 셀 모드, `routes_process.py` + `panels/process.js`, `src/client_web/` (`client_web_bridge_node :8610`) |

---

## 2. 착수 전 고정하는 4대 핵심 기술 제약 (Invariants)

### 2.1 제약 ①: `LOCALHOST` DDS 격리 및 외부 2포트 단일 관문
- 메인 PC의 모든 ROS 2 노드는 **`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`** 환경 아래에서만 기동합니다. 외부 LAN에 Discovery Server를 열지 않으므로 `/dsr01/*` 두산 드라이버나 `/cell/*` 내부 토픽·서비스에 외부 PC가 직접 붙어 Arbiter를 우회하는 경로가 원천 차단됩니다.
- 외부 LAN에서 접근 가능한 통로는 아래 2개뿐입니다:
  - **`0.0.0.0:8609` (`hmi_web_bridge_node`)**: PIN RBAC(`viewer`/`operator`/`admin`) 인증 관문. 원격 개발자 PC의 `skill_test_cli.py` 역시 기존과 동일하게 `GatewayClient`로 `:8609/api/gateway/*` (`DEV` Lease)를 경유합니다. (호스트 로컬 터미널에서만 `ros2 action/service` 직접 호출 허용)
  - **`0.0.0.0:8610` (`client_web_bridge_node`)**: 최소 권한 원칙(Least Privilege) 적용. 내부적으로 `/cell/fsm/submit_order` 서비스 클라이언트와 `/cell/fsm/status`·`/cell/arbiter/status`(관전용 `joint_deg` 읽기 전용) 구독자만 생성하며, **어떠한 모션·전환·Lease 서비스/액션 클라이언트도 코드상에 생성하지 않습니다.**

### 2.2 제약 ②: ROS 2 Jazzy `rclpy` 100 Hz GIL 스핀 회피 + 무데드락 실행기 분리
실기 HIL 검증(`arbiter_server.py:465-469`, `ros_source.py:189`)과 Jazzy 로컬 벤치마크에서 확인된 두 가지 상충 요구사항을 **프로세스 내 Dual-Executor 분리**로 동시에 해결합니다:
- **현상**: ROS 2 Jazzy `rclpy`에서 100 Hz `/dsr01/joint_states` 구독 노드를 `MultiThreadedExecutor`에 올리면 `wait_set` 스핀 경합으로 CPU 100% 및 1~2초 GIL 지연이 발생함. 반면 `LifecycleNode`에서 장기 실행 `ActionServer`(`ExecuteMotion`, `RunOrder`)와 `CancelGoal`·`on_deactivate()`를 데드락 없이 처리하려면 제어 평면에 `MultiThreadedExecutor` + 콜백 그룹 분리가 필수임.
- **확정 구조 (Jazzy 실측 CPU ~8.5% 검증 완료)**:
  1. **`m0609_arbiter_node` 프로세스 (2-Node / 2-Executor 분리)**:
     - `dsr_io_node` → 전용 **`SingleThreadedExecutor` 스레드**: 100 Hz `/dsr01/joint_states`, `/dsr01/error`, `/dsr01/robot_disconnection`, 2 Hz `GetRobotState` 폴러, `DoosanBackend`의 모든 비차단 `call_async` + `done_callback` 전담 (`--mock` 모드 시 생략).
     - `m0609_arbiter_node` (`LifecycleNode`) → 전용 **`MultiThreadedExecutor(num_threads=4)` 스레드**: 100 Hz 구독 0개. `/cell/arbiter/*` (10 Hz `status`, 12.5 Hz `jog_cmd`, Services, `ExecuteMotion` ActionServer) 전담.
     - 콜백 그룹: `lifecycle_cb_group = MutuallyExclusiveCallbackGroup()`, `safety_cb_group = ReentrantCallbackGroup()`(`/estop` 최우선 처리), `ctrl_cb_group = ReentrantCallbackGroup()`(Lease/Service/Action/Jog).
  2. **`block_fsm_node` 프로세스 (`LifecycleNode`)**:
     - 100 Hz 토픽 구독이 없으므로(최대 10 Hz `/cell/arbiter/status`) 단일 **`MultiThreadedExecutor(num_threads=4)`** + `lifecycle_cb_group`(`MutuallyExclusive`) / `action_io_cb_group`(`Reentrant`) 분리.
  3. **전 노드 공통 금지 규칙**: 콜백이나 HTTP 스레드 내부에서 **`rclpy.spin_until_future_complete()` 호출 절대 금지**. 모든 하위 비동기 호출 대기는 `future.add_done_callback(event.set)` + `threading.Event.wait(timeout)`으로만 처리합니다.

### 2.3 제약 ③: `RunOrder` Action 수명주기 및 일시정지·복구 단일화
- **시작 및 재개의 유일한 진입점**: `Action /cell/fsm/run_order` (`order_id`). `orders.status ∈ {'QUEUED', 'PAUSED'}` 모두 허용하며 별도 `/resume` 서비스는 두지 않습니다.
- **`PAUSED_REFILL` / `PAUSED_VERIFY` 발생 시**:
  1. `block_fsm_node`가 Arbiter `HOLD` 전이 후 **`AUTO` Lease를 즉시 반납**하고 FSM 상태를 `PAUSED_REFILL` 또는 `PAUSED_VERIFY`로 전환합니다 (이 시간 동안 작업자가 `HMI_MANUAL` 제어권을 획득해 로봇을 수동 조그로 들어 올려 블록을 점검할 수 있음).
  2. 장기 유휴 Action 세션을 매달아 두지 않고 **`RunOrder` Action을 `SUCCEEDED(ok=False, final_fsm_state="PAUSED_REFILL" | "PAUSED_VERIFY")`로 즉시 정상 종료**합니다.
  3. 작업자가 조치 후 `Srv /cell/fsm/brick_decision` (`REFILL_DONE` / `VERIFY_RETRY` / `VERIFY_SKIP`)을 호출하면 주문 상태는 `PAUSED`, FSM 상태는 `IDLE`이 되며, 작업자가 `[조립 재개]`를 누르면 HMI가 `HMI_MANUAL` Lease 선반납(Handoff) 후 **`RunOrder` Action을 새로 `SendGoal`**해 중단 스텝부터 이어갑니다 (`ABORTED` 복구 후 재개 경로와 100% 동일).
- **운영자 수동 `[일시정지]` 클릭 시**: 진행 중인 `RunOrder` Goal에 **`CancelGoal`**을 전송합니다 → 하위 `ExecuteMotion` 안전 취소/정지 → 미완료 활성 스텝 `PENDING` 복원(또는 안전 확인 필요 시 `UNKNOWN_INTERRUPTED`) → `FINISH`/`HOLD` 및 `AUTO` Lease 반납 → 주문 `PAUSED` 전환 후 `CANCELED` 종료.

### 2.4 제약 ④: 도메인 안전 불변식 100% 보존
- **단일 쓰기 경계**: `/dsr01/*` 모션·힘·그리퍼·리셋 서비스 호출 권한은 오직 `m0609_arbiter_node`만 보유.
- **PackML 3대 출발 가드**: `safe_home_ok == True`, `db_synced == True`, `scene_synced == True` 미충족 시 `START_AUTO` 거절, 거절 즉시 `block_fsm_node`는 `AUTO` Lease를 반납해 교착 방지. (`unresolved_interrupted_count() > 0`일 때 `db_synced=True` 보고 절대 금지)
- **완성품 수거 게이트 (`WAITING_PICKUP`)**: 마지막 블록 완료 시 `DONE → WAITING_PICKUP`으로 전이하며 `placed_blocks`를 유지. `Srv /cell/fsm/confirm_pickup` 호출 전까지 다음 주문 시작 차단.
- **`RETRY` 2차 충돌 가드**: `UNKNOWN_INTERRUPTED`에서 `RETRY` 시 그리퍼 비움 확인(`real`+`gripper_fresh` 자동 확인 또는 `gripper_cleared=True`) + `substep == 'REGRASPING'`일 때 `regrasp_station_cleared=True` 필수.

---

## 3. 단계별 상세 구현 계획 (Stage R1 ~ Stage R4)

### Stage R1: 인터페이스 패키지 `src/hyeopdong_interfaces` 구축 (`ament_cmake`)

#### 3.1.1 패키지 구성 및 전체 IDL 목록
`rosidl_generate_interfaces`로 컴파일되는 순수 인터페이스 패키지 `src/hyeopdong_interfaces/`를 생성합니다 (`builtin_interfaces`, `action_msgs` 의존).

| 구분 | 파일명 | 매핑 토픽 / 서비스 / 액션 | 핵심 필드 및 설계 포인트 |
|---|---|---|---|
| **Msg** | `msg/ArbiterStatus.msg` | `/cell/arbiter/status` (`RELIABLE + TRANSIENT_LOCAL`, 10 Hz + 이벤트 즉시) | `stamp`, `packml_state`, `dsr_state`, `system_mode` (`"real"\|"virtual"\|"mock"`), `driver_unresponsive`, `estop_latched`, `estop_reason`, `busy`, `op_mode`, `safe_home_ok`, `db_synced`, `scene_synced`, `interrupted_block_json`, `abort_epoch`, `force_active`, `speed_pct`, `lease_locked`, `lease_owner`, `lease_role`, `lease_auth_role`, `lease_seq`, `lease_dev_enabled`, `lease_ttl_remaining`, `joint_deg[6]`, `tcp_pose_mm_deg[6]`, `force_xyz_n[3]`, `force_mag_n`, `ext_torque_nm[6]`, `gripper_rad`, `gripper_fresh` |
| **Msg** | `msg/JogCommand.msg` | `/cell/arbiter/jog_cmd` (`BEST_EFFORT + VOLATILE`, 12.5 Hz) | `stamp`, `lease_token`, `owner_id`, `session_key`, `axis` (`0..6`), `coord_ref` (`0=BASE, 1=TOOL`), `speed_pct`, `deadman_pressed`, `seq` |
| **Msg** | `msg/FsmStatus.msg` | `/cell/fsm/status` (`RELIABLE + TRANSIENT_LOCAL`) | `stamp`, `fsm_state`, `active_order_id`, `current_step_order`, `completed_blocks`, `total_blocks`, `active_block_id`, `substep`, `holding_block_json`, `placed_count`, `unresolved_count`, `interrupted_steps_json`, `orders_summary_json`, `station_version`, `alert` |
| **Msg** | `msg/StationConfig.msg` | `/cell/station/config` (`RELIABLE + TRANSIENT_LOCAL`) | `stamp`, `station_version`, `plate_top_z_mm`, `board_frame_mode`, `station_yaml_json` (레인 `block_type`, `color`, `top_z_min/max`, `regrasp` 등 전체 비-기하 공정 메타데이터) |
| **Srv** | `srv/ManageLease.srv` | `/cell/arbiter/lease` | `op` (`ACQUIRE=1, RENEW=2, RELEASE=3, VALIDATE=4, UPGRADE=5, SET_DEV_MODE=6`), `owner_id`, `role`, `auth_role`, `token`, `new_role`, `ttl_sec`, `preempt`, `touch`, `dev_enabled`, `allowed_lease_roles[]`, `allowed_auth_roles[]` → `ok`, `http_equiv_code`, `token`, `owner_id`, `role`, `auth_role`, `seq`, `ttl_remaining`, `dev_enabled`, `message` (`ControlGate`/`RemoteLeaseProxy` 100% 호환) |
| **Srv** | `srv/Estop.srv` | `/cell/arbiter/estop` | **무인증 최우선 안전 채널** (`safety_cb_group`): `action` (`QSTOP=1, SERVO_OFF=2`), `owner_id`, `reason` → `ok`, `message` |
| **Srv** | `srv/Transition.srv` | `/cell/arbiter/transition` | `owner_id`, `lease_token`, `command` (`START_AUTO`, `HOLD`, `RESUME`, `FINISH`, `ENTER_MANUAL`, `EXIT_RECOVERY`, `CLEAR_FAULT`), `reason`, `moving` → `ok`, `http_equiv_code`, `packml_state`, `message` |
| **Srv** | `srv/SystemCommand.srv` | `/cell/arbiter/system_cmd` | 수동 복구·설정·감사 조회 통합: `cmd` (`CLEAR_ESTOP=1, RESET_SAFETY=2, RESET_DEMO_ESTOP=3, SET_ROBOT_MODE=4, SET_SPEED=5, RELEASE_FORCE=6, GET_AUDIT=7`), `owner_id`, `lease_token`, `mode_str`, `int_arg`, `moving` → `ok`, `http_equiv_code`, `message`, `payload_json` |
| **Srv** | `srv/SyncStatus.srv` | `/cell/arbiter/sync_status` | `db_synced`, `scene_synced`, `interrupted_block_json` → `ok`, `message` |
| **Srv** | `srv/SetForceControl.srv` | `/cell/arbiter/set_force_control` | `enable`, `lease_token`, `owner_id`, `caller`, `f_target[6]`, `f_dir[6]`, `stiffness[6]`, `coord_ref`, `user_coord_id`, `mod` → `ok`, `http_equiv_code`, `message` |
| **Srv** | `srv/SetGripper.srv` | `/cell/arbiter/set_gripper` | `action` (`OPEN=1, CLOSE=2, WIDTH=3`), `lease_token`, `owner_id`, `caller`, `width_mm`, `force_n` → `ok`, `http_equiv_code`, `finger_rad`, `gripper_fresh`, `message` |
| **Srv** | `srv/SubmitOrder.srv` | `/cell/fsm/submit_order` | `map_design_json`, `requester` → `ok`, `http_equiv_code`, `order_id`, `total_blocks`, `violations_json`, `message` |
| **Srv** | `srv/BrickDecision.srv` | `/cell/fsm/brick_decision` | `order_id`, `decision` (`RETRY`, `SKIP`, `REFILL_DONE`, `VERIFY_RETRY`, `VERIFY_SKIP`), `step_order` (`-1`이면 자동 대상), `gripper_cleared`, `regrasp_station_cleared` → `ok`, `http_equiv_code`, `new_fsm_state`, `new_order_status`, `unresolved_count`, `message` |
| **Srv** | `srv/ConfirmPickup.srv` | `/cell/fsm/confirm_pickup` | `order_id`, `operator_id` → `ok`, `http_equiv_code`, `new_fsm_state`, `message` |
| **Srv** | `srv/CancelOrder.srv` | `/cell/fsm/cancel_order` | `order_id`, `reason` → `ok`, `http_equiv_code`, `new_order_status`, `message` |
| **Srv** | `srv/SaveCalibration.srv` | `/cell/station/save_calibration` | `filename`, `station_yaml_json` → `ok`, `station_version`, `message` |
| **Action** | `action/ExecuteMotion.action` | `/cell/arbiter/execute_motion` | **Goal**: `motion_type` (`MOVE_LINE=1, MOVE_JOINT=2, MOVE_JOINT_PATH=3, MOVE_HOME=4, RETRACT_Z=5, STEP_JOG=6`), `lease_token`, `owner_id`, `caller`, `target_pose[6]`, `waypoints_flat[]`, `vel`, `acc`, `coord_ref`, `user_coord_id`, `mode`, `safe_z`, `current_z`, `check_start`<br>**Result**: `ok`, `http_equiv_code`, `error_code`, `message`, `final_pose[6]`<br>**Feedback (10 Hz)**: `elapsed_sec`, `current_pose[6]`, `progress_ratio` |
| **Action** | `action/RunOrder.action` | `/cell/fsm/run_order` | **Goal**: `order_id`<br>**Result**: `ok`, `final_fsm_state`, `completed_blocks`, `total_blocks`, `message`<br>**Feedback**: `fsm_state`, `current_step_order`, `completed_blocks`, `total_blocks`, `active_block_id`, `substep` |

#### 3.1.2 Stage R1 완료 기준
- `colcon build --packages-select hyeopdong_interfaces` 경고/오류 0건 통과
- Python에서 `from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus, JogCommand, StationConfig` 및 전체 `.srv`/`.action` 심볼 import 성공

---

### Stage R2: `m0609_arbiter_node` 및 `Ros2GatewayProxy` 구현 (`src/robot_gateway`)

#### 3.2.1 신규 파일 및 진입점
- `src/robot_gateway/robot_gateway/arbiter_node.py` (`console_scripts`: `arbiter_node = robot_gateway.arbiter_node:main`, `--mock` / `--ns dsr01` / `--controller dsr_controller2` / `--debug` 지원)
- `src/robot_gateway/robot_gateway/ros2_proxy.py`: `Ros2LeaseProxy` + `Ros2GatewayProxy` (`RemoteGatewayProxy`와 **100% 동일한 메서드 시그니처** 제공)
- `src/robot_gateway/test/test_arbiter_node.py`: Mock 백엔드 기반 ROS 2 Lifecycle + Action/Service/Topic 통합 테스트

#### 3.2.2 핵심 동작 규격
1. **Lifecycle 전이 규격**:
   - `on_configure()`: `RobotGateway` + `DoosanBackend`(또는 `FaultInjectableMockBackend`) 초기화, `/cell/arbiter/*` LifecyclePublisher·Subscription·Service·ActionServer 생성.
   - `on_activate()`: `LifecyclePublisher` 활성화, 20 Hz 워치독 타이머(`tick_watchdog()` + Lease 만료 체크) 및 10 Hz `ArbiterStatus` 발행 타이머 시작 (`PackML=IDLE`). 상태 전이·Lease 변경·E-STOP 발생 시에는 타이머를 기다리지 않고 **즉시 `ArbiterStatus` 추가 발행**.
   - `on_deactivate()` / `on_shutdown()`: 진행 중인 `ExecuteMotion` 활성 Goal 즉시 정지(`estop` / `MoveStop`) 및 `abort()`, 힘제어 강제 해제(`release_force_if_active()`), 활성 Lease 반납, 타이머 중지.
2. **`ExecuteMotion` Action 실행 · 취소 · 선점**:
   - `goal_callback`: 노드가 `Active`가 아니거나 Lease 토큰/PackML 가드 위배 시 즉시 `REJECT` 또는 `ABORT`(`LOCKED_423`) 반환.
   - `execute_callback` (`MultiThreadedExecutor` 워커 스레드): 별도 피드백 루프(10 Hz)와 모션 실행을 병행하며, ① `goal_handle.is_cancel_requested` 감지 시 `backend.stop()` 감속 정지 후 `goal_handle.canceled()` 반환, ② 모션 중 `gateway.abort_epoch` 증가(물리 `SAFE_STOP` / `/estop` 수신) 시 즉시 `goal_handle.abort()` 반환.
3. **`Ros2GatewayProxy` 0-ms 상태 캐시**:
   - `/cell/arbiter/status` (`TRANSIENT_LOCAL`) 구독 콜백이 최신 스냅샷을 메모리에 갱신하므로, `hmi_web_bridge_node`의 10 Hz SSE 루프에서 `gateway.status()`와 `leases.status_dict()` 호출 시 네트워크 왕복 지연이 **0 ms**가 됩니다.

---

### Stage R3: `station_tf_node` + `Ros2GatewayAdapter` + `block_fsm_node` (`src/block_control`)

#### 3.3.1 신규 파일 및 진입점
- `src/block_control/block_control/station_tf_node.py` (`console_scripts`: `station_tf_node = block_control.station_tf_node:main`)
- `src/block_control/block_control/ros2_adapter.py`: `Ros2GatewayAdapter` (`GatewayAdapter` 서브클래스/동일 인터페이스)
- `src/block_control/block_control/block_fsm_node.py` (`console_scripts`: `block_fsm_node = block_control.block_fsm_node:main`)
- `src/block_control/block_control/cell_lifecycle_manager.py` & `src/block_control/launch/cell_bringup.launch.py`
- `src/block_control/test/test_block_fsm_node.py`

#### 3.3.2 핵심 동작 규격
1. **`station_tf_node`**:
   - 기동 시 `config/station.yaml`을 로드(파일이 아직 없으면 기본 항등 보드 프레임으로 대기)해 `tf2_ros.StaticTransformBroadcaster`로 `base_link -> board_frame`, `base_link -> lane_<id>`, `base_link -> regrasp_frame`을 `/tf_static`에 발행하고, 동시에 `/cell/station/config`(`TRANSIENT_LOCAL`)에 `station_version`과 전체 메타데이터 JSON을 발행합니다.
   - `Srv /cell/station/save_calibration` 호출 또는 파일 `mtime` 변경 감지 시 `station.yaml`을 원자적으로 저장하고 `station_version += 1`과 함께 `/tf_static` + `/cell/station/config`를 즉시 재발행합니다.
2. **`Ros2GatewayAdapter`**:
   - `GatewaySkills`가 호출하는 `move_line`, `move_joint`, `force_control`, `gripper`, `acquire_auto_lease`, `release_auto_lease`, `transition`, `get_state`를 그대로 구현합니다 (`GatewaySkills` 본체 코드 수정 0줄).
   - 내부적으로 `ExecuteMotion` ActionClient + `SetForceControl`/`SetGripper`/`ManageLease`/`Transition`/`SyncStatus` ServiceClient를 사용하며, `AUTO` Lease 유지 중 백그라운드 하트비트(`OP_RENEW`, TTL의 1/3 주기)를 자동 갱신합니다.
   - `/cell/arbiter/status` 구독 콜백을 통해 `packml_state == 'ABORTED'`가 도착하는 즉시(폴링 지연 0 ms) `BlockFSM`의 중단 핸들러(`UNKNOWN_INTERRUPTED` 마킹 + `sync_status(False, False)` + Lease 정리)를 트리거합니다.
3. **`block_fsm_node` (`LifecycleNode`)**:
   - `on_configure()`: `StateDB`(SQLite WAL) 열기 및 크래시 복구(`IN_PROGRESS -> UNKNOWN_INTERRUPTED`), `AssemblyPlanner` 인프로세스 로드, `Ros2GatewayAdapter` 및 `/cell/station/config` 구독자 연결, `/cell/fsm/*` 인터페이스 생성.
   - `on_activate()`: `/cell/fsm/status`(`TRANSIENT_LOCAL`) 발행 활성화 및 초기 `sync_status`를 `m0609_arbiter_node`에 보고.
   - `RunOrder` ActionServer:
     - 스텝 진행마다 `RunOrder.Feedback`과 `/cell/fsm/status` 토픽을 동시 송출(HMI와 고객 관전 웹이 동일 상태를 즉시 수신).
     - 정상 완료 시 `WAITING_PICKUP` 도달 후 `SUCCEEDED` 반환.
     - `PAUSED_REFILL` / `PAUSED_VERIFY` 도달 시 `HOLD` + `AUTO` Lease 반납 후 `SUCCEEDED(ok=False, final_fsm_state="PAUSED_*")`로 즉시 반환.
     - `CancelGoal` 수신 시 활성 모션 Goal 연쇄 취소 + 안전 정지 + `AUTO` Lease 반납 + 주문 `PAUSED` 전환 후 `CANCELED` 반환.
4. **`cell_bringup.launch.py` & `cell_lifecycle_manager`**:
   - 런치 파일 최상단에 `SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')` 강제 적용.
   - `cell_lifecycle_manager`가 ① `m0609_arbiter_node` (`configure → activate`) → ② `station_tf_node` 준비 확인 → ③ `block_fsm_node` (`configure → activate`) 순서로 안전하게 기동하며, 종료 시 역순(`block_fsm_node` → `m0609_arbiter_node`) 비활성화를 수행합니다.

---

### Stage R4: 웹 브리지 전환 및 Wave 2 UI 통합 (`:8609` HMI + `:8610` 고객 웹)

#### 3.4.1 `m0609_monitor(:8609)` → `hmi_web_bridge_node` 확장 (`src/m0609_monitor`)
1. **Arbiter 연결부 ROS 2 브리지 추가 (`CommandClient`)**:
   - 기존 `--demo`(로컬 Mock), 직접 드라이버 모드, `--arbiter-url`(레거시 HTTP)을 깨뜨리지 않고 **`--use-ros2-arbiter` (런치 기본값)** 모드를 추가합니다.
   - `--use-ros2-arbiter` 활성 시 `CommandClient.gateway`에 `Ros2GatewayProxy(source.node, callback_group=source.io_cb_group)`를 장착합니다. 이로써 기존 `routes_manual.py`, `routes_arbiter.py`, `routes_gateway.py`(원격 `skill_test_cli`용 `/api/gateway/*`), `ControlGate`가 **단 한 줄의 라우터 프로토콜 변경 없이** ROS 2 `m0609_arbiter_node`와 통신합니다.
   - `routes_station.py`: 좌표 티칭 저장 시 로컬 파일 저장과 함께 `/cell/station/save_calibration` 서비스가 열려 있으면 즉시 호출해 `station_tf_node`와 `block_fsm_node`에 실시간 반영합니다.
2. **Wave 2 공정(Process) 탭 백엔드 (`web/routes_process.py` + `web/fsm_bridge.py`)**:
   - `FsmRosBridge`: `/cell/fsm/status`(`TRANSIENT_LOCAL`) 구독 스냅샷을 `Hub`의 SSE 프레임(`process` 키)에 0-오버헤드로 병합하고, `/cell/fsm/run_order` ActionClient 및 `/submit_order`·`/brick_decision`·`/confirm_pickup`·`/cancel_order` ServiceClient를 래핑합니다 (`block_fsm_node` 미기동 시에도 HMI 수동 제어·모니터링은 정상 동작).
   - **Lease 자동 인계 (Handoff)**: `POST /api/process/start` 진입 시 요청자의 `X-Control-Token`이 현재 `HMI_MANUAL` Lease를 보유 중이면 먼저 `ManageLease(OP_RELEASE)`로 반납한 뒤 `RunOrder` `SendGoal`을 전송해 `409 Conflict`를 원천 차단합니다 (타 사용자나 `DEV`가 점유 중이면 `409` 거절).
   - 제공 REST 엔드포인트 (3역할 PIN RBAC 적용):
     - `GET /api/process/status` (`viewer` 이상): 최신 `FsmStatus` + 대기열 요약
     - `POST /api/process/orders` (`operator` 이상): 도면 검증 및 `QUEUED` 주문 등록
     - `POST /api/process/start` (`operator` 이상): Lease Handoff 후 `RunOrder` `SendGoal` (신규 시작 및 `PAUSED` 재개 공용)
     - `POST /api/process/pause` (`operator` 이상): 활성 `RunOrder` Goal에 `CancelGoal` 전송
     - `POST /api/process/cancel` (`operator` 이상): `Srv /cell/fsm/cancel_order`
     - `POST /api/process/brick_decision` (`operator` 이상): 5종 의사결정 (`RETRY`, `SKIP`, `REFILL_DONE`, `VERIFY_RETRY`, `VERIFY_SKIP`)
     - `POST /api/process/confirm_pickup` (`operator` 이상): `WAITING_PICKUP → IDLE` 완성품 수거·판 비움 확인
3. **Wave 2 공정(Process) 탭 프론트엔드 (`web_static/panels/process.js`)**:
   - 우측 탭 바에 `공정 관리` 탭 추가 (`모니터링` / `수동 제어·티칭` / `공정 관리`).
   - 주문 대기열 카드 (`QUEUED` / `RUNNING` / `PAUSED` / `WAITING_PICKUP` / `ABORTED` 배지, 블록 진행률 바, 도면 JSON 업로드 버튼) + `[조립 시작 / 이어하기]` · `[일시정지]` · `[주문 취소]` 제어 바.
   - **안전 게이트 배너**:
     - `safe_home_ok == false` 시 출발 잠금 안내 + `[안전 홈 복귀]` 원클릭 단축 버튼.
     - `WAITING_PICKUP` 시 강조 배너 + **`[완성품 수거 · 판 비움 확인]`** 버튼 (미확인 시 다음 주문 시작 비활성).
   - **비차단 복구·개입 모달/패널**:
     - `PAUSED_REFILL`: 부족 블록 타입·색상 안내 + `[보충 완료 (대기 상태로 전환)]` 버튼.
     - `PAUSED_VERIFY`: 결합 오차 블록 표시 + 수동 조그 점검 안내 + `[끼움 재시도]` / `[건너뛰기]`.
     - `ABORTED` (`UNKNOWN_INTERRUPTED`): 중단된 `step_order`·`block_id`·`substep` 표시. `RETRY` 선택 시 그리퍼 개방 여부 표시 및 `"그리퍼 비움 확인"` 체크박스 강제 + **`substep == 'REGRASPING'`일 때 `"재파지 스테이션 비움 확인"` 체크박스 추가 강제**.

#### 3.4.2 고객 주문·관전 웹 패키지 `src/client_web` (`0.0.0.0:8610`)
`ament_python` 신규 패키지 `src/client_web/` (`console_scripts`: `client_web_node = client_web.web_server:main`)을 생성합니다.
- **권한 경계**: 로봇 제어·비상정지·PIN·감사 로그와 완전히 격리된 고객 전용 포트(`:8610`).
- **제공 기능**:
  - `GET /`: 기존 `block_world_game/index.html` 기반 3D 블록 도면 에디터 서빙 + 상단/우측에 `[서버 규칙 검증]` 및 `[조립 주문 제출]` 위젯 연결.
  - `POST /api/plan/check`: 서버 측 `AssemblyPlanner.check()` / `plan()` 인프로세스 실행 결과(`robot_ready`, `violations`, 총 블록 수) 반환 — 클라이언트 JS 규칙과의 미세 불일치를 서버 원본으로 최종 방어.
  - `POST /api/orders`: 본문 크기 제한(`≤ 256 KB`) 검증 후 `Srv /cell/fsm/submit_order` 호출 → `order_id` 및 대기 순번 반환 (`QUEUED` 적재만 수행, 자동 실행 절대 불가).
  - `GET /api/watch/stream` (SSE) & `GET /api/orders/<order_id>`: `/cell/fsm/status` 진행률(`fsm_state`, `completed / total`, `active_block_id`, `substep`, 대기 순번)과 `/cell/arbiter/status`에서 필터링한 읽기 전용 `joint_deg[6]`만 중계.
  - `GET /watch`: 주문 번호별 실시간 조립 진행 단계·블록 달성률·현재 작업 블록 관전 대시보드.

---

## 4. 전체 패키지 · 파일 변경 맵

```text
src/
├── hyeopdong_interfaces/                         # [Stage R1 신규 - ament_cmake]
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── msg/{ArbiterStatus,FsmStatus,JogCommand,StationConfig}.msg
│   ├── srv/{ManageLease,Estop,Transition,SystemCommand,SyncStatus,
│   │        SetForceControl,SetGripper,SubmitOrder,BrickDecision,
│   │        ConfirmPickup,CancelOrder,SaveCalibration}.srv
│   └── action/{ExecuteMotion,RunOrder}.action
│
├── robot_gateway/                                # [Stage R2 확장 - 기존 코어 보존]
│   ├── package.xml, setup.py                     # hyeopdong_interfaces 의존성 & arbiter_node 진입점 추가
│   ├── robot_gateway/
│   │   ├── arbiter_node.py                       # [신규] LifecycleNode + Dual-Executor (dsr_io / arbiter)
│   │   └── ros2_proxy.py                         # [신규] Ros2LeaseProxy + Ros2GatewayProxy (0-ms 캐시)
│   └── test/
│       └── test_arbiter_node.py                  # [신규] Lifecycle · Lease · Action · Cancel · E-STOP 검증
│
├── block_control/                                # [Stage R3 확장 - 기존 코어 보존]
│   ├── package.xml, setup.py                     # station_tf_node, block_fsm_node, launch 설치 추가
│   ├── launch/
│   │   └── cell_bringup.launch.py                # [신규] LOCALHOST 잠금 + 전체 셀 통합 런치
│   ├── block_control/
│   │   ├── station_tf_node.py                    # [신규] /tf_static + /cell/station/config + SaveCalibration
│   │   ├── ros2_adapter.py                       # [신규] Ros2GatewayAdapter (Action/Service 클라이언트)
│   │   ├── block_fsm_node.py                     # [신규] LifecycleNode + RunOrder ActionServer
│   │   └── cell_lifecycle_manager.py             # [신규] arbiter -> station -> fsm 순차 활성화 매니저
│   └── test/
│       └── test_block_fsm_node.py                # [신규] ROS 2 노드 간 조립·PAUSED_*·WAITING_PICKUP·ABORTED E2E
│
├── m0609_monitor/                                # [Stage R4-A 확장 - :8609 운영자 HMI]
│   ├── m0609_monitor/
│   │   ├── core/command_client.py                # [수정] --use-ros2-arbiter (Ros2GatewayProxy) 모드 추가
│   │   ├── web_server.py, web/hub.py             # [수정] FsmRosBridge 연동 및 routes_process 라우팅 연결
│   │   ├── web/routes_station.py                 # [수정] 저장 시 /cell/station/save_calibration 동기화
│   │   ├── web/fsm_bridge.py                     # [신규] /cell/fsm/* Action/Service/Topic 브리지
│   │   ├── web/routes_process.py                 # [신규] Lease Handoff + 공정 제어 REST API 7종
│   │   └── web_static/
│   │       ├── index.html, app.js, style.css     # [수정] '공정 관리' 탭 추가
│   │       └── panels/process.js                 # [신규] 대기열 · 수거 확인 · 5종 복구 모달 UI
│   └── test/
│       └── test_process_routes.py                # [신규] Lease Handoff · RBAC · 복구 가드 · SSE 병합 테스트
│
└── client_web/                                   # [Stage R4-B 신규 - :8610 고객 웹]
    ├── package.xml, setup.py, setup.cfg
    ├── client_web/
    │   ├── __init__.py
    │   └── web_server.py                         # [신규] 최소 권한 ROS 2 브리지 + :8610 HTTP/SSE 서버
    ├── web_static/
    │   ├── order_overlay.js                      # [신규] block_world_game 위 주문 제출·규칙 검증 오버레이
    │   └── watch.html, watch.js                  # [신규] 고객 실시간 조립 관전 페이지
    └── test/
        └── test_client_web.py                    # [신규] 도면 검증 · QUEUED 제출 · 최소 권한 필터링 테스트
```

---

## 5. 실행 순서 · 병렬화 · 검증 및 커밋 로드맵

### 5.1 단계 간 의존성 및 병렬 실행 가능 구간

```mermaid
flowchart LR
    R1["Stage R1\nhyeopdong_interfaces\n(IDL 확정 · colcon build)"]
    R2["Stage R2\nm0609_arbiter_node\n+ Ros2GatewayProxy"]
    R3A["Stage R3-A\nstation_tf_node"]
    R3B["Stage R3-B\nRos2GatewayAdapter\n+ block_fsm_node\n+ cell_bringup.launch.py"]
    R4A["Stage R4-A\nm0609_monitor (:8609)\nROS 2 브리지 + 공정 탭"]
    R4B["Stage R4-B\nclient_web (:8610)\n주문 제출 + 관전 웹"]
    E2E["통합 검증 (L2/L3)\nMock 풀스택 E2E +\n기존 135 테스트 회귀"]

    R1 --> R2
    R1 --> R3A
    R1 --> R4B
    R2 --> R3B
    R3A --> R3B
    R2 --> R4A
    R3B --> R4A
    R3B --> E2E
    R4A --> E2E
    R4B --> E2E
```

- **선행 필수 (`Stage R1`)**: 모든 노드가 `hyeopdong_interfaces` Python 바인딩을 import하므로 `Stage R1`을 가장 먼저 빌드·검증합니다.
- **병렬 작업 가능 구간**: `Stage R1` 완료 직후 `m0609_arbiter_node`(`Stage R2`), `station_tf_node`(`Stage R3-A`), `client_web`(`Stage R4-B`)은 서로 코드 충돌이 없는 독립 패키지/파일이므로 병렬 구현이 가능합니다.
- **통합 마감**: `Stage R3-B`(`block_fsm_node`)와 `Stage R4-A`(`m0609_monitor` 공정 탭)를 연결한 뒤 전체 Mock DDS E2E 테스트를 수행합니다.

### 5.2 단계별 검증 매트릭스 및 원자적 커밋 계획

모든 빌드·테스트는 `source /opt/ros/jazzy/setup.bash && source ~/ws_cobot_pjt/ws_dsr/install/setup.bash` 및 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 환경에서 실행하며, 각 단계 검증 통과 시 원자적으로 커밋합니다 (`sample/` 커밋 제외, 원격 `push`는 사용자 요청 시 수행).

| 단계 | 커밋 단위 (예시) | 필수 검증 명령 및 합격 기준 (Exit Criteria) |
|---|---|---|
| **Stage R1** | `feat(interfaces): add hyeopdong_interfaces ROS 2 msg/srv/action package` | `colcon build --packages-select hyeopdong_interfaces` 성공 + Python에서 17개 IDL 타입 전체 import 확인 |
| **Stage R2** | `feat(gateway): add ROS 2 Lifecycle m0609_arbiter_node and Ros2GatewayProxy` | `pytest src/robot_gateway/test -q` 전체 PASS (기존 테스트 + `Lifecycle` 활성화, `ManageLease` 6개 op, `ExecuteMotion` 피드백·`CancelGoal`·E-STOP 선점 `abort`, 250 ms 조그 워치독, `Ros2GatewayProxy` 0-ms 캐시) |
| **Stage R3** | `feat(block_control): add station_tf_node, Ros2GatewayAdapter, and block_fsm_node` | `pytest src/block_control/test -q` 전체 PASS (`station_tf_node` `/tf_static`+`StationConfig` 발행, `arbiter_node(Mock)` ↔ `block_fsm_node` 간 `RunOrder` 완주 → `WAITING_PICKUP` → `confirm_pickup`, `PAUSED_REFILL`/`PAUSED_VERIFY` Action 종료 후 재전송 재개, E-STOP 토픽 즉시 `ABORTED` 전파 및 `RETRY`/`SKIP` 가드) |
| **Stage R4** | `feat(web): integrate ROS 2 HMI process tab (:8609) and client_web (:8610)` | ① 전체 6패키지(`hyeopdong_interfaces`, `assembly_planner`, `robot_gateway`, `block_control`, `m0609_monitor`, `client_web`) `colcon build` 성공<br>② JS ESM 구문 검사(`node --check` 등) 통과<br>③ 전체 `pytest` 회귀(기존 135건 + 신규 ROS 2/Wave 2 E2E: `client_web(:8610)` 주문 제출 → HMI(`:8609`) Lease Handoff & `RunOrder` 시작 → 원격 `GatewayClient` `skill_test` 호환 → 수거 확인) 100% PASS |
| **현장 SIL/HIL** *(구현 후 선택)* | 실기/가상 운전 검증 | ① `start_virtual.sh` (`mode:=virtual`) + `ros2 launch block_control cell_bringup.launch.py` SIL 조립 완주<br>② 메인 PC(`172.24.1.204`) 실물 M0609+RG2에서 `hil_smoke_test.py` 및 1~2블록 저속 실조립 검증 |
