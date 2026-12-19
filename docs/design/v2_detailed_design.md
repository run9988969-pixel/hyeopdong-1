# hyeopdong-1 To-Be v2.0 상세 설계서 (Implementation Design Blueprint)

> **문서 성격**: Phase 1~5 구현용 모듈·클래스·스레딩·API·상태 전이 상세 설계서  
> **작성일**: 2026-12-15  
> **상위 문서**: [시스템 아키텍처 v2.0](../architecture.md) · [설계 근거 ADR-001](../adr/001-control-architecture-v2.md) · [테스트 가이드](../unit_test_guide.md)  
> **검증 기준**: `dsr_msgs2` (ROS 2 Jazzy `ws_dsr`), `feat/web-hmi` (`8683f98`), `origin/feat/moveit-avoid` (`2c0f42b`)


> **현행화 주의 (2026-12-19)**: 본 문서의 프로세스 분리·`127.0.0.1:8608`·`:8612` HTTP 서술은 설계 당시(Phase 1~5) 기준이며, 구현은 **ROS 2 네이티브 노드(`/cell/*`)** 로 전환되었다. 현행 구조는 [node_topology.md](./node_topology.md)·[interface_spec.md §4](./interface_spec.md)를 따른다. PackML·Lease·Watchdog 규칙 등 안전 로직 설계는 유효하다.

---

## 1. 전체 모듈 및 클래스 분해 구조

핵심 비즈니스·안전 로직(`PackMLMachine`, `LeaseManager`, `JogWatchdog`, `RobotGateway`, `check_joint_path`, `RbacPolicy`, `AssemblyStateDB`)은 모두 **`rclpy.Node`와 분리된 순수 Python 모듈**로 설계해 L1/L2 테스트와 Phase 4 독립 데몬 분리를 무수정으로 지원합니다.

```mermaid
classDiagram
    class PackMLMachine {
        +PackMLState state
        +DsrState dsr_state
        +str abort_reason
        +bool db_synced
        +bool scene_synced
        +bool safe_home_ok
        +on_dsr_state(code) bool
        +can_transition(target) bool
        +transition(target, reason) Tuple
        +is_motion_allowed(role) Tuple
    }

    class LeaseManager {
        +LeaseRecord current
        +bool dev_enabled
        +acquire(client_id, role, ttl_sec, preempt) Tuple
        +renew(token, ttl_sec) bool
        +release(token) bool
        +validate(token, allowed_roles) bool
        +revoke_all() Optional
        +pop_expired(now) Optional
    }

    class JogWatchdog {
        +float timeout_sec
        +bool active
        +float last_rx
        +int last_seq
        +tuple last_cmd
        +on_packet(now, seq, axis, ref, speed_pct, deadman) str
        +check_timeout(now) bool
    }

    class RobotGateway {
        +RobotBackend backend
        +PackMLMachine packml
        +LeaseManager leases
        +JogWatchdog jog_wd
        +int abort_epoch
        +bool force_active
        +bool comp_active
        +on_robot_state_sample(dsr_state)
        +tick_watchdog()
        +release_force_if_active()
        +estop(owner, reason) CommandResult
        +servo_off(owner, reason) CommandResult
        +transition(owner, command, kwargs) CommandResult
        +move_line(...) CommandResult
        +move_joint(...) CommandResult
        +move_joint_path(...) CommandResult
        +follow_joint_path(...) CommandResult
        +jog_hold(...) CommandResult
    }

    class RobotBackend {
        <<interface>>
        +estop() CommandResult
        +servo_off() CommandResult
        +reset_safety(robot_state) CommandResult
        +get_robot_state() Optional
        +current_joints() Optional
        +jog(axis, ref, speed_pct) CommandResult
        +jog_stop() CommandResult
        +move_line(...) CommandResult
        +move_joint(...) CommandResult
        +move_joint_path(...) CommandResult
        +force_control(...) CommandResult
        +gripper(action) CommandResult
    }

    class DoosanBackend {
        +MultiThreadedExecutor executor
        +MutuallyExclusiveCallbackGroup safety_group
        +ReentrantCallbackGroup io_group
        -_exec_async_motion(key, req, timeout) CommandResult
        -_wait_robot_state(targets, timeout) Tuple
    }

    class FaultInjectableMockBackend {
        +inject_dsr_state(code, delay_sec)
        +inject_reset_failure(flag)
    }

    class ArbiterServer {
        +RobotGateway gateway
        +serve_http(host, port)
        +publish_sse_state()
    }

    class GatewayClient {
        +auto_session(task_name, ttl_sec)
        +dev_session(task_name, ttl_sec)
        +transition(command, kwargs) CommandResult
        +move_line(...) CommandResult
        +move_joint_path(...) CommandResult
    }

    RobotGateway *-- PackMLMachine
    RobotGateway *-- LeaseManager
    RobotGateway *-- JogWatchdog
    RobotGateway --> RobotBackend
    RobotBackend <|-- DoosanBackend
    RobotBackend <|-- FaultInjectableMockBackend
    ArbiterServer *-- RobotGateway
    GatewayClient ..> ArbiterServer : "HTTP + Heartbeat"
```

---

## 2. Phase 1 상세 설계 — `robot_gateway` 안전 코어 v2

### 2.1 `PackMLMachine` (`src/robot_gateway/robot_gateway/packml.py`)

#### 상태 열거형 및 두산 `DsrState` 분류
```python
class DsrState(IntEnum):
    INITIALIZING = 0
    STANDBY = 1
    MOVING = 2
    SAFE_OFF = 3
    TEACHING = 4
    SAFE_STOP = 5
    EMERGENCY_STOP = 6
    HOMING = 7
    RECOVERY = 8
    SAFE_STOP2 = 9
    SAFE_OFF2 = 10
    NOT_READY = 15

# 감지 즉시 ABORTING -> ABORTED 강제 전이를 유발하는 상태
ABORT_TRIGGER_STATES = {
    DsrState.SAFE_OFF, DsrState.SAFE_STOP, DsrState.EMERGENCY_STOP,
    DsrState.SAFE_STOP2, DsrState.SAFE_OFF2,
}
# 일반 모션(AUTO/DEV/홈/스텝조그)을 사전 차단하는 상태 (RECOVERY는 수동 탈출 조그만 허용)
MOTION_BLOCK_STATES = ABORT_TRIGGER_STATES | {DsrState.RECOVERY, DsrState.NOT_READY}
```

#### 허용 상태 전이 및 가드 조건 매트릭스

| 현재 상태 | 전이 명령 / 이벤트 | 목표 상태 | 사전 가드 조건 | 부수 효과 (Side Effects) |
|---|---|---|---|---|
| `ANY` *(except `ABORTING`/`ABORTED`/`CLEARING`)* | `HW Fault` (`dsr_state ∈ ABORT_TRIGGER_STATES` **또는 `/dsr01/error` 안전/치명 알람 · 연결끊김**) 또는 `SOFT_STOP` / `SERVO_OFF` | `ABORTING → ABORTED` | 없음 (최우선) | `abort_epoch += 1`, 모든 Lease 즉시 회수, **`release_force → release_compliance_ctrl` 역순 강제 해제**, `backend.estop()` / `servo_off()`, 공정 진행 중이었다면 `db_synced=False`, `scene_synced=False`, `safe_home_ok=False` |
| `ABORTED` | `CLEAR_FAULT` | `CLEARING → MANUAL_RECOVERY` *(실패 시 `ABORTED` 복귀)* | `dsr_state != EMERGENCY_STOP(6)` | `HMI_MANUAL` Lease 선점 부여 → `backend.reset_safety(dsr_state)` 호출 + `GetRobotState` 목표 상태 전이 확인 |
| `IDLE` / `HELD` | `ENTER_MANUAL` | `MANUAL_RECOVERY` | 로봇 정지(`not moving`), `dsr_state in {STANDBY, TEACHING, RECOVERY}` | `HMI_MANUAL` Lease 부여 |
| `MANUAL_RECOVERY` | `EXIT_RECOVERY` | `IDLE` | `dsr_state ∈ {STANDBY, RECOVERY}` *(공정 중단 상태 `interrupted_block != null`일 때만 `safe_home_ok && db_synced && scene_synced` 강제; 평상시 수동 티칭 중 복귀는 `STANDBY` 전환만으로 허용)* | `dsr_state == RECOVERY(8)`이면 `CONTROL_RESET_RECOVERY(7)` 실행 및 `STANDBY(1)` 확인 → `HMI_MANUAL` Lease 반납 |
| `IDLE` | `START_AUTO` | `EXECUTE` | `dsr_state == STANDBY(1)` AND 유효 `AUTO` Lease **AND `safe_home_ok && db_synced && scene_synced`** | 자동 실행 허용 (`HMI` 수동 조그 `423` 잠금) |
| `EXECUTE` | `HOLD` 또는 `AUTO Lease 만료` | `HELD` | 없음 | `abort_epoch += 1`, `MoveStop(SLOW)` 호출, **힘/순응제어 활성 시 `release_force → release_compliance_ctrl` 역순 강제 해제** |
| `HELD` | `RESUME` | `EXECUTE` | `dsr_state == STANDBY(1)` AND 유효 `AUTO` Lease | 자동 실행 재개 |
| `EXECUTE` / `HELD` | `FINISH` / `STOP_AUTO` | `IDLE` | 로봇 정지 | `AUTO` Lease 반납 |

- **안전 가드 신뢰 경계 및 비공정 E-STOP 불변식 (교착·우회 방지)**:
  - `POST /api/transition`은 `safe_home_ok`·`db_synced`·`scene_synced`를 **클라이언트 요청 본문으로 받지 않습니다.**
  - `safe_home_ok`: Arbiter가 실시간 관절각 `q`와 `HOME_JOINTS_DEG([0,0,90,0,90,0])` 오차 `max(|q_i - home_i|) ≤ 2.0°` AND `not moving`으로 직접 계산합니다.
  - `db_synced` / `scene_synced`: 외부 `:8609`에서 수정 불가하며, 메인 PC 로컬 `127.0.0.1:8608`의 `POST /internal/sync_status`로 `block_fsm`/`moveit_planner`만 갱신합니다.
  - **비공정 E-STOP 불변식**: 활성 공정 중단(`interrupted_block != null`)이 아닌 수동 티칭 중 E-STOP에서는 `db_synced=True`, `scene_synced=True` 기본값을 유지합니다(공정 실행 중 중단일 때만 `False` 전환). 또한 **`IDLE`과 `MANUAL_RECOVERY` 양쪽 모두에서 `HMI_MANUAL` Lease로 `move_home` 실행을 허용**해, 수동 티칭 후 `[안전 홈 복귀]`로 `safe_home_ok == True`를 만족시킨 뒤 `START_AUTO`로 자연스럽게 진입할 수 있게 보장합니다.
- **취소 레이스 방지(`abort_epoch` 단조 카운터) 및 힘제어 잔류(Force Leak) 차단**:
  - 단일 `threading.Event`의 Check-Then-Clear 경쟁 조건(`move_home`의 1단계 `retract_z` 종료 직후 E-STOP이 들어왔는데 2단계 `move_joint` 시작 시 `clear()`로 지워지는 문제)을 제거하기 위해 `RobotGateway`에 정수 카운터 **`_abort_epoch`**를 둡니다.
  - `ABORTING`, `HOLD`, Lease 만료·회수 시 `_state_lock` 하에서 `_abort_epoch += 1`을 증가시키고, `_run_serialized()` 진입 시 캡처한 `my_epoch`와 비교하는 `is_cancelled = lambda: self._abort_epoch != my_epoch`를 백엔드 전 단계에 전달합니다.
  - `RobotGateway`는 `_force_active` · `_comp_active` 상태를 추적하며, `ABORTING`뿐 아니라 **`HOLD` · Lease 만료/반납 · 예외 종료 시에도 항상 `release_force → release_compliance_ctrl` 역순 강제 해제**를 수행합니다. 또한 `force_control`에서 `f_target=None` 또는 `f_dir=[0,0,0,0,0,0]`인 경우 `SetDesiredForce` 없이 **순수 순응 모드(`TaskComplianceCtrl`만 활성)**를 명시 지원합니다.
- **기존 HMI 하위 호환 매핑**:
  - `gateway.estop()` → `ABORTING → ABORTED` (`_estop_latched` 프로퍼티는 `packml.state in (ABORTING, ABORTED)`로 계산해 기존 UI·테스트 100% 호환).
  - `gateway.clear_estop()` → `dsr_state`가 정상(`STANDBY` 등)일 때 `ABORTED → IDLE` (단순 SW 래치 해제), `dsr_state ∈ ABORT_TRIGGER_STATES`이면 `409 Conflict`로 `[안전정지·서보 리셋]`(`CLEAR_FAULT`) 안내.

### 2.2 단일 제어권 `LeaseManager` (`src/robot_gateway/robot_gateway/lease.py`)

> **이중 토큰 방지 원칙**: `ControlGate`는 PIN·역할 인증(Authentication/RBAC)만 수행하고, 통과 시 **`LeaseManager`가 단일 `X-Control-Token`을 발급**합니다. 웹 작업자(`HMI_MANUAL`), 자동 공정(`AUTO`), 개발자(`DEV`)가 모두 같은 `LeaseManager` 1곳을 통해 제어권을 경합하므로 이중 제어권 충돌이 원천적으로 불가능합니다. (기존 `/api/control/*`·`/api/auto/*`는 호환 래퍼로 유지)

```python
@dataclass
class LeaseRecord:
    owner_id: str
    role: str              # 'AUTO' | 'DEV' | 'HMI_MANUAL'
    auth_role: str         # 'operator' | 'admin' | 'system' (RBAC 판별용)
    token: str             # 단일 X-Control-Token
    seq: int               # 브라우저 SSE 지연 패킷 방어용 단조 증가 번호
    acquired_at: float     # time.monotonic()
    expires_at: float      # time.monotonic() + ttl_sec
```

- **기본 TTL 및 인증 정책**:
  - `AUTO`: 기본 `10.0 s` (범위 `3.0 ~ 60.0 s`)
  - `DEV`: 기본 `20.0 s` (범위 `5.0 ~ 120.0 s`). `admin`이 `dev_enabled=True`로 허용한 상태에서 **`dev_pin`(선택 설정, 미설정 시 `operator` PIN 공용)**으로 인증해 `admin` PIN 공유 없이 안전하게 발급.
  - `HMI_MANUAL`: 기본 `30.0 s` (브라우저 기존 `/api/control/heartbeat`가 함께 갱신)
- **만료 감시**:
  - 20 Hz(50 ms) 워치독 틱에서 `leases.pop_expired(now)`를 호출.
  - 만료된 Lease가 `AUTO`이고 `packml.state == EXECUTE`이면 즉시 `MoveStop(SLOW)` + `packml.transition(HELD, 'AUTO Lease 만료')` 실행.
  - 만료된 Lease가 `DEV`이면 즉시 `MoveStop(SLOW)` + 활성 모션 cancel.
- **선점(`preempt`) 규칙**:
  - 일반 요청(`preempt=False`): 이미 다른 `owner_id`가 유효한 Lease를 점유 중이면 `(409, False, None, 'BUSY: ...')` 반환.
  - 관리자 강제 회수 또는 `CLEAR_FAULT`(`preempt=True`): 기존 Lease를 감사 로그에 기록하고 회수 후 새 토큰 발급.

### 2.3 관절 경로 안전 검사 통합 (`src/robot_gateway/robot_gateway/path_safety.py`)

팀원 `origin/feat/moveit-avoid`의 검증 로직을 단일 모듈로 흡수해 `move_joint_path`와 `follow_joint_path`(호환 별칭)가 공통 사용합니다.

| 검사 항목 | 상수 | 기준 | 위반 시 반환 |
|---|---|---|---|
| 경유점 수 | `PATH_MAX_POINTS` | `1 ~ 100` *(단, `follow_joint_path`는 `2 ~ 100`)* | `400 Bad Request` |
| 관절 범위 (URDF 기구학) | `JOINT_LIMITS_DEG` | J1/2/4/5/6 `±360°`, **J3 `±150°`** *(실기 J2 바닥/케이블 한계는 Reach·PlanningScene 병행 보호)* | `400 Bad Request` |
| 이웃 경유점 차 | `PATH_MAX_STEP_DEG` | `max(|q[i+1] - q[i]|) ≤ 20.0°` | `400 Bad Request` |
| 출발 자세 일치 | `PATH_START_TOL_DEG` | `max(|q[0] - current_joints()|) ≤ 2.0°` *(옵션 `check_start=True` 기본 활성)* | `400 Bad Request` (`다시 계획 필요`) |
| 속도 / 가속 상한 | `PATH_MAX_VEL_DEG_S` / `ACC` | `vel ≤ 60.0 deg/s`, `acc ≤ 120.0 deg/s²` | 안전 클램핑 |

### 2.4 즉시 버그 수정 (`src/m0609_monitor/m0609_monitor/core/state.py`)
- `Store.snapshot()`의 `L321-326`에서 `self._track.append((now, p))`와 `next(...)` 순회가 `self._lock` 바깥에 있음 → `with self._lock:` 블록 안으로 옮겨 20 Hz 메인 루프와 HTTP 워커 스레드(`hub.tick(send=True)`) 간 `deque mutated during iteration` 레이스를 완전 제거.

---

## 3. Phase 2 상세 설계 — `DoosanBackend` 비동기화 · 콜백 분리 · 전상태 복구

### 3.1 ROS 2 Executor 및 콜백 그룹 분리

```mermaid
flowchart LR
    subgraph EXEC["MultiThreadedExecutor (num_threads=4)"]
        subgraph SAFE["safety_cb_group (MutuallyExclusive)"]
            S_ERR["Sub: /dsr01/error · /dsr01/robot_disconnection (이벤트 푸시 즉시 ABORT)"]
            T_POLL["평시 2~5 Hz GetRobotState 폴러 (복구 검증 시 10 Hz 부스트)"]
            T_WD["20 Hz Lease/Jog Watchdog 타이머"]
            C_STOP["Client: motion/move_stop (드라이버 독립 cb_group_)"]
        end
        subgraph IO["io_cb_group (Reentrant)"]
            C_MOT["Clients: move_line · move_joint · move_spline_joint (sync_type=1)"]
            C_CHK["Client: motion/check_motion · aux_control/get_current_posj"]
            C_SYS["Clients: set_robot_control · set_safe_stop_reset_type · set_robot_mode · servo_off · change_operation_speed"]
            C_JOG["Clients: motion/jog · force/* · io/set_ctrl_box_digital_output"]
        end
    end
```

### 3.2 비동기 모션 + `check_motion` 완료 대기 시퀀스

`dsr_controller2.cpp:443-465, 551-553`에서 `MoveLine`, `MoveJoint`, `MoveSplineJoint`는 모두 `sync_type = 1`일 때 비동기 DRFL(`amovel`, `amovej`, `amovesj`)을 호출하고 즉시 반환합니다. `DoosanBackend`에 공통 헬퍼 `_exec_async_motion()`을 도입합니다.

```mermaid
sequenceDiagram
    participant GW as RobotGateway (abort_epoch)
    participant DB as DoosanBackend (_exec_async_motion)
    participant DSR as dsr_controller2 (/dsr01)

    GW->>DB: move_line / move_joint / move_joint_path (is_cancelled, target)
    DB->>DB: err_seq_before = error_seq, 비필수 폴링 감속(1Hz)
    DB->>DSR: MoveLine/MoveJoint/MoveSplineJoint (sync_type=1)
    DSR-->>DB: success=true (즉시 반환, 콜백그룹 점유 0ms)

    loop 10 Hz (100ms 간격, 최대 timeout_sec)
        alt is_cancelled() (abort_epoch 변경: E-STOP/HOLD/Lease만료)
            DB->>DSR: motion/move_stop (DR_QSTOP)
            DB-->>GW: CommandResult(False, "모션 중단됨", locked=True)
        else dsr_state in ABORT_TRIGGER_STATES 또는 신규 /dsr01/error
            DB-->>GW: CommandResult(False, "안전정지/알람으로 모션 중단")
        else 정상 폴링
            DB->>DSR: motion/check_motion
            DSR-->>DB: status (0=IDLE, 1=INIT, 2=BUSY)
            Note over DB: status in (1,2) 관측 후 0 복귀 시 완료. 단, 1/2 미관측 채 0 종료 시 신규 알람 부재 + 목표 좌표 도달 오차 교차 검증 필수
        end
    end
    DB->>DB: 폴링 주기 원복
    DB-->>GW: CommandResult(True, "완료") 또는 False-Success 거부 반환
```

- **효과 및 드라이버 실측 대응**:
  1. **무이동 성공(`False-Success`) 차단**: DRCF가 특이점·작업반경 초과·관절 한계로 비동기 모션을 내부 거부하면 `amovel`은 `true`를 반환하고 `check_motion`은 계속 `0(IDLE)`에 머뭅니다. 따라서 `status ∈ {1, 2}`를 한 번도 관측하지 못한 채 유예(`0.05 s ~ 0.25 s` 적응형)가 끝나면 **① 호출 이후 신규 `/dsr01/error` 알람 유무**와 **② 실제 현재 좌표(`q` `≤ 0.5°` 또는 `posx` `≤ 1.0 mm / 1.0°`)가 목표에 도달했는지**를 교차 검증해, 미도달 시 `CommandResult(False, "비동기 모션 미실행(목표 미도달)")`로 실패 처리합니다.
  2. **드라이버 단일 큐 포화 방지 (폴링 예산 스케줄링)**: 클라이언트가 `MultiThreadedExecutor`여도 `dsr_controller2` 기본 `MutuallyExclusive` 큐는 1개입니다. `jog_hold` 활성 · `CLEARING` · 비동기 모션 완료 대기 중에는 비필수 폴링(`get_current_posx`, `get_external_torque`, `info`)을 `1 Hz`로 감속(또는 일시 중지)하고 `check_motion`을 기본 `10 Hz`로 제한해 `jog(speed=0)`나 `SetRobotControl`이 큐 뒤에 밀리지 않게 보장합니다.
  3. **`monitor.yaml` 로그 폭주 & 자동 리셋 이중 방어**: `get_robot_state`는 평시 `2~5 Hz`로 제한하고, **안전 정지 감지는 `/dsr01/error`(안전 제어기 `group=5` · 치명 `level=3`) 이벤트 푸시로 이중화**합니다.
  4. **즉시 취소**: `abort_epoch` 증가 + `move_stop`으로 `_motion_lock`이 최대 100 ms 안에 즉시 풀려 바로 수동 후퇴가 가능합니다.
- **실기 검증 포인트**: `MoveSplineJoint(sync_type=1)`(`amovesj`)가 실제 M0609 / `sodvir`에서 `check_motion()` 상태 `1/2 → 0`을 정상 전이하는지 Phase 2에서 확인하고, 예외 시 `sync_type` 설정으로 폴백 가능하게 플래그화.

### 3.3 전상태 안전 복구 및 `GetRobotState` 검증 (`DoosanBackend.reset_safety`)

`dsr_controller2.cpp:409-414`가 `SetRobotControl` 응답에 무조건 `res->success = true`를 넣는 버그를 우회하기 위해, 명령 전송 후 반드시 **`_wait_robot_state(expected_states, timeout)`**으로 실제 전이를 확인합니다.

| 입력 `dsr_state` | 호출 시퀀스 (`dsr_msgs2`) | 기대 전이 상태 | 대기 타임아웃 | 실패 시 반환 |
|---|---|---|---:|---|
| `6 (EMERGENCY_STOP)` | 호출 안 함 | — | — | `False`, `"물리 E-STOP 버튼을 먼저 해제하세요"` (`409`) |
| `5 (SAFE_STOP)` | ① `system/set_safe_stop_reset_type(reset_type=0)`<br>② `system/set_robot_control(robot_control=2)` | `{1 (STANDBY)}` | 3.0 s | `False`, `"SAFE_STOP 미해제 (현재 상태: ...)"` |
| `3 (SAFE_OFF)` | `system/set_robot_control(robot_control=3)` | `{1 (STANDBY)}` | 5.0 s | `False`, `"서보 ON 미완료 (현재 상태: ...)"` |
| `9 (SAFE_STOP2)` | `system/set_robot_control(robot_control=4)` | `{8 (RECOVERY), 1 (STANDBY)}` | 3.0 s | `False`, `"RECOVERY 모드 진입 실패"` |
| `10 (SAFE_OFF2)` | `system/set_robot_control(robot_control=5)` | `{8 (RECOVERY), 1 (STANDBY)}` | 5.0 s | `False`, `"RECOVERY 모드 진입 실패"` |
| `8 (RECOVERY)` *(탈출 전용)* | `system/set_robot_control(robot_control=7)` | `{1 (STANDBY)}` | 3.0 s | `False`, `"RECOVERY 탈출 실패 (관절 한계·충돌 구간 확인)"` |

---

## 4. Phase 3 상세 설계 — 웹 HMI(`:8609`) v2 · RBAC · 250 ms Watchdog · `GatewayClient`

### 4.1 3역할 RBAC 정책 모듈 (`src/m0609_monitor/m0609_monitor/core/rbac.py`)

#### ① `GET /api/stream` 및 `GET /api/state` 공통 Read 필드 필터링
`:8609`는 내부 팀원·운영자·관리자 전용 HMI이므로(외부 고객은 `:8610` 분리), **로봇 운전·안전·센서·통신 텔레메트리는 제어권(Lease)을 뺏지 않고도 관전(`viewer`)할 수 있게 기본 개방**하고, 관리자 전용 민감 정보(`audit`, 실행 프로세스 상세 `programs`/`node_events`, `planning_scene`)와 모든 쓰기 제어(Write)만 PIN 역할로 제한합니다.

| 필드 그룹 | `viewer` (미인증) | `operator` / `DEV` | `admin` |
|---|:---:|:---:|:---:|
| `clock, connected, demo, system, grade, state, state_ko, moving, q, fk, tcp, posx, info, control, operation, force(합력·6축), ext_torque, reach, comm(Hz/RTT/스트림), events, last_alarm, last_stop, nodes(개수)` | O | O | O |
| `rec` *(기록 제어 상태)* · 공정 상세 스텝 | X | O | O |
| `audit` *(감사 로그)* · `programs` · `node_events` *(실행 프로세스 명령 상세)* · `planning_scene` | X | X | O |

#### ② Write 엔드포인트 역할 매트릭스
- `POST /api/estop`, `POST /api/manual/servo_off`: 로컬 PC(`is_local=True`) 또는 `operator` / `admin`
- `POST /api/transition`, `POST /api/manual/{step_jog, jog_hold, retract_z, move_home, robot_mode, speed, gripper}`, `POST /api/process/{start, pause, resume, brick_decision}`: `operator` / `admin`
- `POST /api/control/acquire (force=true)`, `POST /api/lease/acquire (preempt=true)`, `POST /api/station` *(저장)*, `POST /api/admin/dev_mode`, `POST /api/admin/rules`: **`admin` 전용** *(위반 시 `403 Forbidden`)*

### 4.2 Hold-to-Run 연속 조그 + 250 ms Watchdog

`dsr_msgs2/srv/Jog` 공식 수식: **`실제 직교 속도 = 250 mm/s × (speed / 100)`**.
따라서 `speed_pct`를 기본 `±40%` (`100 mm/s`), 최대 `±100%` (`250 mm/s`, ISO/TS 15066 수동 저속 상한)로 클램핑합니다.

```mermaid
sequenceDiagram
    participant UI as 브라우저 (HMI 수동 탭 · HTTP/1.1 Keep-Alive)
    participant GW as RobotGateway (JogWatchdog)
    participant DSR as dsr_controller2

    UI->>GW: pointerdown -> POST /api/manual/jog_hold (deadman=true, axis=6, ref=0, speed=20, seq=1)
    GW->>GW: seq > last_seq 검증 · PackML/Lease 검증 · 비필수 폴링 감속(1Hz)
    GW->>DSR: motion/jog (axis=6, ref=0, speed=20.0) [상태 변경 시에만 호출]
    Note over UI,GW: 유지 중 80ms 주기 seq=2,3,... 전송 -> 동일 (axis,ref,speed)이면 last_rx만 갱신 (드라이버 재호출 금지)

    alt 정상 버튼 해제 (pointerup / blur / keyup, seq=4)
        UI->>GW: POST /api/manual/jog_hold (deadman=false, seq=4)
        GW->>DSR: motion/jog (axis=0, ref=0, speed=0.0)
        Note over GW: 지연 도착한 seq<=4 패킷은 무조건 폐기 (정지 후 재기동 차단)
    else 네트워크 끊김 · 브라우저 프리징 (> 250ms 무수신)
        GW->>GW: 20Hz Watchdog 타이머 만료 감지
        GW->>DSR: motion/jog (speed=0.0)
        opt jog 응답 100ms 초과 또는 실패
            GW->>DSR: motion/move_stop (DR_QSTOP, 독립 cb_group_)
        end
    end
```

- **HTTP/1.1 Keep-Alive 및 타임아웃 계층 정합화 (`web_server.py` · `http_client.py` · `arbiter_server.py`)**:
  - `BaseHTTPRequestHandler` 기본값(`HTTP/1.0`, 요청당 새 TCP 연결)과 `Handler.timeout = 15`는 80 ms Wi-Fi 조그 핸드셰이크 지터(250 ms Watchdog 오탐)와 긴 모션(`move_home` 25 s, `move_joint_path` 60 s) 소켓 끊김을 유발합니다.
  - **`protocol_version = "HTTP/1.1"` + 명시적 `Content-Length`**로 Keep-Alive 연결을 유지합니다 *(SSE `/api/stream`만 `Connection: close` 예외)*.
  - 타임아웃 계층을 바깥쪽이 항상 더 길도록 통일합니다: **드라이버 모션 상한(`60 s`) < 내부 `:8608` 프록시(`70 s`) < 외부 `GatewayClient`(`75 s`)**, `Handler` 소켓 타임아웃도 모션 대기 구간에 맞춰 `75 s`로 분리 적용합니다.

### 4.3 `GatewayClient` v2 (`src/robot_gateway/robot_gateway/http_client.py`)
- `dev_session(task_name, ttl_sec=15.0)` 및 `auto_session(task_name, ttl_sec=10.0)` 컨텍스트 매니저에 **백그라운드 Heartbeat 스레드**(`ttl_sec / 3` 주기로 `POST /api/lease/renew` 호출) 내장.
- 컨텍스트 종료·예외·프로세스 중단 시 자동 반납(비정상 `kill -9` 시에는 서버 TTL 만료로 자동 정지).
- 팀원 호환용 `follow_joint_path(path_deg, vel, acc)` 별칭 및 `transition(command, **kw)` 메서드 추가.

---

## 5. Phase 4 상세 설계 — `m0609_arbiter` 독립 데몬 분리 및 무중단 전환

Phase 1~3에서는 기존 구조를 깨지 않기 위해 `CommandClient`가 `RobotGateway`를 직접 생성(인프로세스 모드)하지만, Phase 4에서 **프로세스 경계만 분리**합니다.

```mermaid
flowchart LR
    subgraph P1["프로세스 1: 드라이버 (LOCALHOST)"]
        DSR["m0609_rg2_bringup (/dsr01/*)"]
    end

    subgraph P2["프로세스 2: ros2 run robot_gateway arbiter (127.0.0.1:8608 루프백 전용)"]
        ARB["ArbiterServer + RobotGateway + DoosanBackend + ROS State Poller"]
    end

    subgraph P3["프로세스 3: m0609_monitor (0.0.0.0:8609 — 외부 단일 RBAC 관문)"]
        WEB["Web HMI (RBAC 인증/권한 · VTK/Three.js · Recorder · 외부 GatewayClient 프록시)"]
    end

    subgraph P4["프로세스 4+: 공정 · 외부 개발자"]
        FSM["block_fsm (메인 PC 로컬)"]
        EXT_GC["외부 팀원 GatewayClient (LAN/Wi-Fi)"]
    end

    ARB -- "ROS 2 (LOCALHOST)" --> DSR
    WEB -- "내부 HTTP + SSE (127.0.0.1:8608)" --> ARB
    FSM -- "내부 HTTP + Heartbeat (127.0.0.1:8608)" --> ARB
    EXT_GC -- "외부 HTTP + Heartbeat (:8609 RBAC 검증)" --> WEB
```

- **보안 경계 (`127.0.0.1:8608` 루프백 전용 바인딩)**: `m0609_arbiter`는 반드시 `127.0.0.1:8608`에만 바인딩해 LAN에서 `:8608`로 직접 접근해 `:8609` RBAC을 우회하는 경로를 원천 차단합니다. 외부 브라우저와 원격 `GatewayClient`는 모두 `:8609` HMI Gateway에서 인증·권한 검증을 통과한 뒤 내부 `:8608`로 전달됩니다.
- **무중단 전환 설계 (`CommandClient` 어댑터 교체)**:
  - `m0609_monitor`의 라우터(`routes_manual.py`, `routes_gateway.py`)와 프론트엔드는 `CommandClient` 인터페이스만 바라보므로, `m0609_monitor --arbiter-url http://127.0.0.1:8608` 옵션이 켜지면 `CommandClient`가 로컬 `DoosanBackend` 대신 `ArbiterClient`를 통해 `:8608` 데몬에 위임합니다.
  - 웹 HMI가 재시작되더라도 `m0609_arbiter` 데몬의 PackML 상태·E-STOP 래치·Lease·로봇 연결은 그대로 유지됩니다.
- **로컬 격리 스크립트(`settings/net/env_host_local.sh`)**:
  - `unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE`
  - `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`

---

## 6. Phase 5 상세 설계 — 공정 · 계획 · MoveIt 2단 폴백 · `AssemblyStateDB`

### 6.1 `AssemblyStateDB` (`src/block_control/block_control/state_db.py`)
- 저장 방식: SQLite (`~/.local/share/hyeopdong1/assembly_state.db`, WAL 모드) 또는 원자적 JSON(`os.replace`) — 전원/프로세스 크래시 시에도 주문과 완료 블록 목록이 손실되지 않음.
- 테이블 / 상태 전이:
  - `orders(order_id, status, map_design_json, plan_json, created_at, updated_at)`
  - `brick_steps(order_id, step_order, block_id, status, substep, attempts, updated_at)`
    - `status ∈ {'PENDING', 'IN_PROGRESS', 'COMPLETED', 'UNKNOWN_INTERRUPTED', 'SKIPPED'}`
    - `substep ∈ {'PICKING', 'REGRASPING', 'TRANSPORT', 'PLACING', 'VERIFYING'}` (중단 시점의 파지 여부 판별용)
- **원자성 및 Fail-Hold 2차 충돌 방지 규칙**:
  1. 블록 단계 진입 시 `status='IN_PROGRESS'`, `substep` 갱신.
  2. 완료 검증 통과 시 `IN_PROGRESS → COMPLETED`.
  3. Arbiter `ABORTED` 감지 시 `IN_PROGRESS → UNKNOWN_INTERRUPTED` 자동 마킹 (`db_synced=False`).
  4. 운영자가 HMI에서 `POST /api/process/brick_decision {order_id, step_order, action: "RETRY"|"SKIP", gripper_cleared: bool}` 실행:
     - **`RETRY` (공급대 재파지 시 2차 충돌 차단)**: Fail-Hold로 블록을 문 채 `PICKING`으로 돌아가 공급대 레인을 찍는 사고를 막기 위해, **`mode:=real`이고 `/dsr01/gripper_joint_states`(`rg2_finger_joint`)가 최신이면 실제 그리퍼 개방 범위인지 자동 검증**하고, `mode:=virtual` 또는 미수신 시에는 HMI **"그리퍼 비움 확인(`gripper_cleared=true`)"** 체크를 강제한 뒤에만 `UNKNOWN_INTERRUPTED → PENDING` 전환 허용.
     - `SKIP`: `UNKNOWN_INTERRUPTED → SKIPPED` (수동 체결 완료 간주, 판 위 장애물로 포함).
  5. `UNKNOWN_INTERRUPTED` 건수가 0이 되면 `db_synced=True` → `moveit_planner`에 `COMPLETED ∪ SKIPPED` 목록으로 `PlanningScene` Diff 재동기화 요청 → 성공 시 `scene_synced=True` → 로컬 `POST /internal/sync_status`로 Arbiter에 보고.

### 6.2 상주 Plan-only `moveit_planner` 2단 폴백 파이프라인 및 3D 좌표계 동기화
- 기존 `block_world_game/robot/avoid_path.py`의 `AvoidServer`를 상주 HTTP/ROS 서비스로 승격(컨트롤러 미연결, `ROS_DOMAIN_ID` 격리 유지).
- **물리 좌표계 · 3D 기울기 단일 동기화**:
  - `station.yaml` v2의 3점(`p00, p_x, p_y`)을 Gram-Schmidt 직교정규화($\hat{x} = \text{norm}(p_x - p_{00})$, $\hat{z} = \text{norm}(\hat{x} \times (p_y - p_{00}))$, $\hat{y} = \hat{z} \times \hat{x}$)하여 **단일 4×4 강체 변환행렬 $T_{\text{base}\leftarrow\text{board}}$**(Roll/Pitch/Yaw 3D 기울기 포함)를 산출합니다.
  - `plate_top_z_mm`(`-9.95 mm`)는 바로 이 보드 기준 평면($T_{\text{base}\leftarrow\text{board}}$, DRCF User Frame 101과 동일) 대비 판 윗면 Z 오프셋으로 정의하므로, `software_mapper`와 `controller_user` 두 모드의 최종 Base TCP 좌표가 수치적으로 일치합니다.
  - `moveit_planner`의 `PlanningScene` 역시 **동일한 4×4 행렬 $T_{\text{base}\leftarrow\text{board}}$(기울기 포함)과 실측 `GripperDA_v2` TCP 오프셋(`[0, 0, 208.4 mm]`, `rz=30°`) · 손가락 치수(`11.5×22.0 mm`)**를 그대로 적용해 0.5° 판 기울기(끝단 3 mm 오차)로 인한 실물 스침·거짓 충돌을 방지합니다.
- 요청 인터페이스:
  1. `POST /scene/sync`: `placed_blocks` + `T_base_board`(4×4) + `plate_top_z_mm` + 실측 그리퍼 치수 반영 → `CollisionObject` Diff 갱신.
  2. `POST /plan/transport`: 입력 `{q_start_deg, target_pose, held_block, safe_z_mm}`:
     - **1단계 (기본)**: 동적 `safe_z` 상공 경유 직선/관절 경로 생성 + `PlanningScene` 1° 간격 충돌·IK 점프(`≤ 15°`)·관절한계 검증 → 통과 시 `mode: "direct_safe_z"` 반환.
     - **2단계 (조건부 폴백)**: 1단계 충돌/불가 시에만 `OMPL RRTConnect`(5회 최단 경로) + 경로 단순화(`≤ 10°` 간격) + 1° 재검증 → `mode: "ompl_avoid"` 반환. **스플라인 이탈 대비 `PlanningScene` 장애물 패딩 기본 `10 mm` (실물 이탈 실측에 따라 `10~15 mm` 조정)** 적용.
     - 둘 다 불가 시 `ok: false`와 충돌 대상 ID 반환.

### 6.3 `assembly_planner` 플러그인 구조
- `config/assembly_rules.json`에서 `board`, `block_types`, `finger_clearance`, `enabled_rules` 로드.
- `src/assembly_planner/assembly_planner/rules/`: 규칙당 1클래스(`Rule.check(design, block, ctx) -> list[Violation]`): `BoundsRule`, `MaxHeightRule`, `LevelMatchRule`, `SupportRule`, `GripClearanceRule`.
- `POST /api/plan/check` (사용자 웹 설계 화면 실시간 검증) 및 `POST /api/plan` (`MapDesign → AssemblyPlan`) 노출.

---

## 7. Phase 1~5 파일 단위 변경 맵 (구현 체크리스트)

| Phase | 신규 생성 파일 | 수정 파일 | 핵심 검증 항목 |
|---|---|---|---|
| **Phase 1** | `src/robot_gateway/robot_gateway/packml.py`<br>`src/robot_gateway/robot_gateway/lease.py`<br>`src/robot_gateway/robot_gateway/path_safety.py`<br>`src/robot_gateway/test/test_packml_lease.py` | `src/m0609_monitor/m0609_monitor/core/state.py` (`_track` 락)<br>`src/robot_gateway/robot_gateway/backend.py`<br>`src/robot_gateway/robot_gateway/gateway.py`<br>`src/robot_gateway/robot_gateway/backends/mock_backend.py`<br>`src/robot_gateway/robot_gateway/__init__.py` | `pytest` 기존 46건 + L1 PackML/Lease/경로검사 + L2 결함주입(`SAFE_STOP`/`OFF2`/TTL 만료) 전체 통과 |
| **Phase 2** | `src/robot_gateway/test/test_doosan_async.py` | `src/robot_gateway/robot_gateway/backends/doosan_backend.py`<br>`src/m0609_monitor/m0609_monitor/core/ros_source.py`<br>`src/m0609_monitor/m0609_monitor/core/command_client.py` | `MultiThreadedExecutor` + 비동기 `amovel`/`amovej`/`amovesj` + `check_motion` + 전상태 `reset_safety` 실기/가상 확인 |
| **Phase 3** | `src/robot_gateway/robot_gateway/watchdog.py`<br>`src/m0609_monitor/m0609_monitor/core/rbac.py`<br>`src/m0609_monitor/m0609_monitor/web/routes_arbiter.py` | `src/robot_gateway/robot_gateway/http_client.py`<br>`src/m0609_monitor/m0609_monitor/core/control_gate.py`<br>`src/m0609_monitor/m0609_monitor/web/{hub,routes_manual,routes_station,routes_gateway}.py`<br>`src/m0609_monitor/m0609_monitor/web_static/panels/manual/{safety,jog}.js` | RBAC Read 필터링 & `admin` 권한 거부(`403`), 250 ms Watchdog 정지, `GatewayClient` Heartbeat, PackML 복구 UI |
| **Phase 4** | `src/robot_gateway/robot_gateway/arbiter_server.py`<br>`src/robot_gateway/robot_gateway/arbiter_proxy.py`<br>`settings/net/env_host_local.sh` | `src/robot_gateway/setup.py` (`console_scripts`: `arbiter`)<br>`src/m0609_monitor/m0609_monitor/core/command_client.py`<br>`src/m0609_monitor/m0609_monitor/web_server.py` | 웹 HMI 재시작 후 Arbiter E-STOP/Lease 유지 확인, `LOCALHOST` 격리 후 외부 `/dsr01/*` 비노출 확인 |
| **Phase 5** | `config/assembly_rules.json`<br>`src/assembly_planner/`<br>`src/moveit_planner/`<br>`src/block_control/` (팀원 코드 승격 + `state_db.py`)<br>`src/client_web/`<br>`src/m0609_monitor/.../panels/process.js` | `docs/architecture.md` (구현 완료 상태 갱신)<br>`block_world_game/index.html` (`/api/plan/check` 연동) | 규칙 단일화(게임=플래너), `ABORTED → RETRY/SKIP → Scene 재동기화` E2E, `:8610` 사용자 웹 조립 관전 |
