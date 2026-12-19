# [ROS 2 네이티브 구조 — 현행] 02. 실행 동작 흐름 및 예시 인터페이스

---

## 1. 주요 시나리오별 실행 동작 흐름

### 1.1 자동 조립 1사이클 (Action 기반 실행 + 피드백 + 토픽 감시)

```mermaid
sequenceDiagram
    actor Op as 운영자 브라우저
    participant HMI as hmi_web_bridge_node (:8609)
    participant FSM as block_fsm_node
    participant DB as StateDB (SQLite)
    participant Arb as m0609_arbiter_node
    participant ROS as ROS 2 /dsr01/*

    Op->>HMI: POST /api/process/start {order_id}
    Note over HMI: Lease Handoff: HMI_MANUAL Lease 선반납
    HMI->>Arb: Service /cell/arbiter/lease (RELEASE, HMI_MANUAL)
    HMI->>FSM: Action SendGoal /cell/fsm/run_order {order_id}
    FSM-->>HMI: Goal Accepted

    FSM->>DB: unresolved == 0 검증
    FSM->>Arb: Service /cell/arbiter/sync_status {db_synced:true, scene_synced:true}
    FSM->>Arb: Service /cell/arbiter/lease (ACQUIRE, role=AUTO, ttl=30s)
    FSM->>Arb: Service /cell/arbiter/transition {command: START_AUTO}
    Arb-->>FSM: ok=true (PackML: IDLE -> EXECUTE)
    Arb--)FSM: Topic /cell/arbiter/status (packml=EXECUTE)

    loop 각 PENDING 블록 스텝
        FSM->>DB: step=IN_PROGRESS, substep=PICKING
        FSM--)HMI: Action Feedback {order_id, step_idx, substep:"PICKING", progress_pct}
        FSM->>Arb: Action SendGoal /cell/arbiter/execute_motion {type: MOVE_LINE, pose, lease_token}
        Arb->>ROS: /dsr01/motion/move_line + check_motion
        Arb--)FSM: Action Feedback {elapsed_sec, tcp_pose}
        ROS-->>Arb: 완료
        Arb-->>FSM: Action Result {ok:true, final_pose}

        FSM->>Arb: Service /cell/arbiter/set_gripper {action: CLOSE, lease_token}
        Arb-->>FSM: Response {ok:true, finger_rad}

        Note over FSM: SafeZTransport (또는 /cell/planner/plan_transport Action)로 경로 산출 후\nMOVE_LINE / MOVE_JOINT_PATH Action 순차 실행
        Note over FSM: Place & Verify: Service /set_force_control(enable=true) + 위글 MOVE_LINE + /set_force_control(enable=false) + Z 검증
        FSM->>DB: step=COMPLETED
    end

    FSM->>Arb: Service /cell/arbiter/transition {command: FINISH}
    FSM->>Arb: Service /cell/arbiter/lease (RELEASE, AUTO)
    FSM-->>HMI: Action Result {ok:true, final_fsm_state:"WAITING_PICKUP"}
```

> **PAUSED_* 수명주기 통일 규칙**: 실행 중 `REFILL`(빈 파지) 또는 `VERIFY_FAIL`(Z오차 초과)이 발생하면 `block_fsm_node`는 `HOLD` + `AUTO` Lease 반납 후 **`RunOrder` Action을 `SUCCEEDED(final_fsm_state="PAUSED_REFILL" | "PAUSED_VERIFY")`로 깔끔히 종료**합니다. 운영자가 보충·확인 후 `Srv /cell/fsm/brick_decision`으로 상태를 정리하면, 별도 `/resume` 서비스 없이 HMI가 **`RunOrder` Action을 다시 `SendGoal`**해 중단된 스텝부터 이어서 실행합니다 (`ABORTED` 복구 후 재개 경로와 100% 동일). 실행 중 운영자 일시정지는 `RunOrder`의 `CancelGoal`을 사용합니다.

### 1.2 모션 중 물리 E-STOP / 충돌 발생 시 (이벤트 기반 즉시 전파 + Action 자동 Abort)

```mermaid
sequenceDiagram
    participant HW as Doosan 제어기 / E-STOP
    participant Arb as m0609_arbiter_node
    participant FSM as block_fsm_node
    participant DB as StateDB (SQLite)

    HW->>Arb: DsrState = SAFE_STOP(5) 또는 EMERGENCY_STOP(6)
    Note over Arb: PackML: EXECUTE -> ABORTING -> ABORTED
    Arb-->>FSM: 진행 중이던 ExecuteMotion Action 즉시 abort() 응답 (code=ABORTED)
    Arb--)FSM: Topic /cell/arbiter/status (packml=ABORTED, dsr_state=5)
    Note over FSM: 모션 중이 아니어도 토픽 콜백으로 즉시 수신 (폴링 0)
    FSM->>DB: 활성 스텝 = UNKNOWN_INTERRUPTED
    FSM->>Arb: Service /cell/arbiter/sync_status {db_synced:false, scene_synced:false}
    FSM->>Arb: Service /cell/arbiter/lease (RELEASE, AUTO)
    FSM--)HMI: Topic /cell/fsm/status (fsm_state=ABORTED, interrupted_block)
```

### 1.3 Hold-to-Run 조그 (Topic 스트리밍 + 250ms 워치독)

- 현재 HTTP 방식은 80ms마다 `POST /command/jog_hold`를 보냅니다.
- ROS 2 네이티브 방식에서는 `hmi_web_bridge_node`가 `BEST_EFFORT` QoS로 `/cell/arbiter/jog_cmd` 토픽을 12.5 Hz로 발행하고, `m0609_arbiter_node`의 타이머(250 ms)가 마지막 수신 시각을 초과하거나 `deadman_pressed == false`가 되면 즉시 정지합니다.

---

## 2. 예시 인터페이스 정의 (`src/hyeopdong_interfaces/`)

ROS 2 전환 시 신규 `ament_cmake` 인터페이스 패키지 `hyeopdong_interfaces`에 아래 IDL 파일을 정의합니다.

### 2.1 상태 메시지 (`msg/ArbiterStatus.msg`, `msg/FsmStatus.msg`)

```idl
# msg/ArbiterStatus.msg  (Topic: /cell/arbiter/status, TRANSIENT_LOCAL)
builtin_interfaces/Time stamp
string packml_state          # IDLE, EXECUTE, HELD, ABORTING, ABORTED, CLEARING, MANUAL_RECOVERY
int32 dsr_state              # 1=STANDBY, 2=MOVING, 5=SAFE_STOP, 6=EMERGENCY_STOP, ...
bool driver_unresponsive
bool estop_latched
bool moving
bool safe_home_ok
bool db_synced
bool scene_synced
string lease_owner
string lease_role            # "", "HMI_MANUAL", "AUTO", "DEV"
float32 lease_ttl_remaining
float64[6] joint_deg
float64[6] tcp_pose_mm_deg   # [X, Y, Z, A, B, C]
float32 gripper_rad
bool gripper_fresh
```

```idl
# msg/JogCommand.msg  (Topic: /cell/arbiter/jog_cmd, BEST_EFFORT)
builtin_interfaces/Time stamp
string lease_token
uint8 axis                   # 0..5 (X,Y,Z,Rx,Ry,Rz) or joint
uint8 coord_ref              # 0=BASE, 1=TOOL
float32 speed_pct
bool deadman_pressed
uint64 seq
```

```idl
# msg/StationConfig.msg  (Topic: /cell/station/config, RELIABLE + TRANSIENT_LOCAL)
# TF2(/tf_static)가 운반하지 않는 공급 레인 메타데이터 및 버전 동기화용
builtin_interfaces/Time stamp
uint64 station_version
float64 plate_top_z_mm
string lanes_json            # [{"id","block_type","color","top_z_min","top_z_max",...}]
string regrasp_json          # 재파지대 메타데이터
```

### 2.2 제어권·힘제어·그리퍼·의사결정 서비스 (`srv/*.srv`)

```idl
# srv/ManageLease.srv  (Service: /cell/arbiter/lease)
uint8 OP_ACQUIRE = 1
uint8 OP_RENEW   = 2
uint8 OP_RELEASE = 3

uint8 op
string owner_id
string role                  # "HMI_MANUAL", "AUTO", "DEV"
string auth_role             # "operator", "admin"
string token                 # RENEW/RELEASE 시 필수
float32 ttl_sec
bool preempt
---
bool ok
uint16 http_equiv_code       # 200, 409, 423 등 기존 에러 코드 호환
string token
uint64 seq
string message
```

```idl
# srv/SetForceControl.srv  (Service: /cell/arbiter/set_force_control)
bool enable                  # true: TaskComplianceCtrl + SetDesiredForce / false: ReleaseForce + ReleaseComplianceCtrl
string lease_token
string caller                # "auto", "dev", "manual"
float64[6] f_target          # 목표 힘/토크 [Fx, Fy, Fz, Tx, Ty, Tz] (N, Nm)
uint8[6] f_dir               # 힘제어 활성 축 마스크 (0/1)
float64[6] stiffness         # 순응 강성 [Kx..Krz] (N/m, Nm/rad)
string coord_ref             # "base", "tool", "user"
int32 user_coord_id          # coord_ref == "user"일 때 사용자 좌표계 ID (예: 101)
uint8 mod                    # 0=DR_FC_MOD_ABS, 1=DR_FC_MOD_REL
---
bool ok
uint16 http_equiv_code       # 200, 409, 423
string message
```

```idl
# srv/SetGripper.srv  (Service: /cell/arbiter/set_gripper — 0.2~0.3s 단발성 제어)
uint8 ACTION_OPEN  = 1
uint8 ACTION_CLOSE = 2
uint8 ACTION_WIDTH = 3       # 향후 RG2 Modbus 정밀 폭 제어 확장용

uint8 action
string lease_token
string caller                # "auto", "dev", "manual"
float32 width_mm             # ACTION_WIDTH 시 사용 (0.0이면 무시)
float32 force_n              # ACTION_WIDTH 시 사용 (0.0이면 기본 파지력)
---
bool ok
uint16 http_equiv_code
float32 finger_rad           # 동작 완료 후 rg2_finger_joint 최신값
bool gripper_fresh
string message
```

```idl
# srv/BrickDecision.srv  (Service: /cell/fsm/brick_decision)
string order_id
string decision              # "RETRY", "SKIP", "REFILL_DONE", "VERIFY_RETRY", "VERIFY_SKIP"
bool gripper_cleared
bool regrasp_station_cleared
---
bool ok
string new_fsm_state         # 해결 완료 시 IDLE (이후 HMI가 RunOrder Action 재전송)
string new_order_status      # PAUSED (재개 가능) 또는 DONE
string message
```

### 2.3 장기 모션 & 주문 실행 액션 (`action/ExecuteMotion.action`, `action/RunOrder.action`)

```idl
# action/ExecuteMotion.action  (Action: /cell/arbiter/execute_motion)
uint8 TYPE_MOVE_LINE       = 1
uint8 TYPE_MOVE_JOINT      = 2
uint8 TYPE_MOVE_JOINT_PATH = 3
uint8 TYPE_MOVE_HOME       = 4
uint8 TYPE_RETRACT_Z       = 5

uint8 motion_type
string lease_token
string caller                # "auto", "dev", "manual"
float64[6] target_pose       # [X,Y,Z,A,B,C] 또는 [J1..J6]
float64[] waypoints_flat     # MOVE_JOINT_PATH용 (N * 6)
float32 vel
float32 acc
string coord_ref             # "base", "tool", "user"
int32 user_coord_id
string mode                  # "abs", "rel"
---
# Result
bool ok
string error_code            # "OK", "LOCKED_423", "PATH_LIMIT", "ABORTED", "CANCELED"
string message
float64[6] final_pose
---
# Feedback (10 Hz)
float32 elapsed_sec
float64[6] current_pose
float32 progress_ratio       # 0.0 ~ 1.0
```

```idl
# action/RunOrder.action  (Action: /cell/fsm/run_order — 시작 및 PAUSED 재개 단일 진입점)
string order_id
---
# Result
bool ok
string final_fsm_state       # "WAITING_PICKUP", "PAUSED_REFILL", "PAUSED_VERIFY", "ABORTED", "IDLE"
uint32 completed_blocks
uint32 total_blocks
string message
---
# Feedback
string fsm_state
uint32 current_step_order
uint32 completed_blocks
uint32 total_blocks
string active_block_id
string substep               # "PICKING", "REGRASPING", "PLACING", "VERIFYING"
```

### 2.4 ROS 2 어댑터 패턴 및 `rclpy` 스레드·콜백 그룹 규칙

현재 `block_control`의 `GatewaySkills`는 `GatewayAdapter`를 통해 모션을 호출하므로, ROS 2 전환 시에도 아래처럼 **어댑터 클래스 1개만 교체**하면 스킬·FSM 코어 로직은 거의 그대로 유지됩니다.

```python
# 현재: HTTP 기반 어댑터
class GatewayAdapter:
    def move_line(self, pos, vel, acc, ...):
        return self.gw.move_line(...)  # POST :8608/command/move_line
    def force_control(self, enable, f_target, f_dir, stiffness, ...):
        return self.gw.force_control(...)

# ROS 2 전환 시: Action/Service Client 기반 어댑터 (동일 메서드 시그니처 유지)
class Ros2GatewayAdapter:
    def move_line(self, pos, vel, acc, ...):
        goal = ExecuteMotion.Goal(
            motion_type=ExecuteMotion.Goal.TYPE_MOVE_LINE,
            lease_token=self.lease_token,
            target_pose=pos, vel=vel, acc=acc,
        )
        return self._send_motion_goal_and_wait(goal)

    def force_control(self, enable, f_target, f_dir, stiffness, ...):
        req = SetForceControl.Request(
            enable=enable, lease_token=self.lease_token,
            f_target=f_target, f_dir=f_dir, stiffness=stiffness,
        )
        return self._call_service(self._force_cli, req)
```

- **데드락 방지 구현 규칙**: `m0609_arbiter_node`와 `block_fsm_node`는 `MultiThreadedExecutor(num_threads >= 4)`를 사용하고, `Lifecycle` 전이 콜백은 `MutuallyExclusiveCallbackGroup`, 하위 Action/Service 클라이언트·구독 콜백은 `ReentrantCallbackGroup`으로 분리합니다. (`on_deactivate()`·`on_shutdown()` 내부에서 `rclpy.spin_until_future_complete()` 호출 금지, `threading.Event` 대기 사용)
