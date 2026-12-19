# [ROS 2 네이티브 구조 — 현행] 01. 노드·DDS 토폴로지 및 연결 관계

> 목적: (과거 HTTP 4-프로세스 구조에서 전환 완료) **ROS 2 Jazzy 네이티브 노드·토픽·서비스·액션** 중심으로 재설계했을 때의 토폴로지

---

## 1. 설계 원칙

1. **내부 프로세스 간 통신을 LOCALHOST DDS로 통합**: `:8608`, `:8612` 로컬 HTTP 서버를 제거하고, 메인 PC 내부 모듈을 ROS 2 노드(주로 `LifecycleNode`)로 전환해 **Topic · Service · Action · TF2**로 연결합니다. 단, 실기 격리 원칙을 유지하기 위해 메인 PC DDS는 **`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`**로 잠가 외부 LAN에서 `/dsr01/*` 드라이버를 우회 호출하는 경로를 원천 차단합니다.
2. **인터페이스 패키지 분리 (`hyeopdong_interfaces`)**: JSON 딕셔너리 대신 컴파일 타임 타입이 검증되는 `.msg` / `.srv` / `.action` IDL로 계약을 고정합니다.
3. **장기 작업은 Action, 단발 제어는 Service로 명확히 구분**: 장기 모션(`ExecuteMotion`)과 주문 실행(`RunOrder`)은 Action으로 피드백·취소(`CancelGoal`)를 처리하고, 힘·순응 제어(`SetForceControl`)와 0.2~0.3초 단발 그리퍼 제어(`SetGripper`)는 Service로 단순화합니다.
4. **웹 브라우저 및 원격 테스트 경계(Web Bridge) 유지**: 브라우저는 물론 외부 개발자 PC의 원격 단위테스트(`skill_test`)도 `hmi_web_bridge_node(:8609)` HTTP RBAC 관문(`DEV` Lease)을 통해서만 진입합니다. 직접 `ros2 action/service` 호출은 메인 PC 로컬 터미널(또는 시뮬레이션 전용 PC)에서만 허용합니다.
5. **표준 TF2 + 메타데이터 동기화**: `station_tf_node`가 `station.yaml`의 4×4 강체 변환을 `/tf_static`으로 발행하고, TF2가 운반하지 않는 공정 메타데이터(공급대 레인 `block_type`, `color`, `top_z_min/max`, `plate_top_z_mm`, `station_version`)는 `/cell/station/config` (`TRANSIENT_LOCAL`) 토픽으로 함께 동기화합니다.
6. **Executor 및 콜백 그룹 분리 (데드락 방지)**: `LifecycleNode` + `ActionServer` + 하위 `ActionClient`를 함께 구동하는 `m0609_arbiter_node`와 `block_fsm_node`는 반드시 `MultiThreadedExecutor(num_threads >= 4)`를 사용하고, Lifecycle 전환 콜백(`MutuallyExclusiveCallbackGroup`)과 Action/Service/Topic 콜백(`ReentrantCallbackGroup`)을 분리해 `on_deactivate()`·`on_shutdown()` 시 활성 Goal 취소 데드락을 방지합니다.

---

## 2. ROS 2 노드 및 DDS 연결 토폴로지

```mermaid
flowchart TB
    subgraph External["외부 LAN (브라우저 / 원격 개발자 PC)"]
        OP["운영자 · 관리자 브라우저"]
        CUST["고객 브라우저"]
        RCLI["원격 개발자 CLI\n(GatewayClient -> :8609 HTTP RBAC)"]
    end

    subgraph WebBridges["웹 브리지 노드 (0.0.0.0 HTTP/SSE ↔ LOCALHOST DDS)"]
        HMIB["hmi_web_bridge_node (:8609)\nPIN RBAC · 3D SSE · 티칭 UI · DEV 프록시"]
        CWEBB["client_web_bridge_node (:8610)\n도면 에디터 · 주문 제출 · 관전"]
    end

    subgraph CoreNodes["메인 PC 내부 ROS 2 코어 (DDS LOCALHOST 전용 /cell/*)"]
        LCLI["로컬 호스트 CLI\n(ros2 action/service 로컬 전용)"]
        LIFECYCLE["cell_lifecycle_manager\n(노드 기동 순서 · 헬스 감시)"]
        FSMN["block_fsm_node (LifecycleNode)\nMultiThreadedExecutor · 11상태 FSM · SQLite WAL"]
        PLAN["assembly_planner_node (선택적 Service Node\n또는 block_fsm_node 인프로세스 import)"]
        STAT["station_tf_node\n/tf_static + /cell/station/config 발행"]
        ARBN["m0609_arbiter_node (LifecycleNode)\nMultiThreadedExecutor · PackML · Lease · Watchdog"]
    end

    subgraph ExtOptional["향후 확장 노드 (LOCALHOST DDS 플러그인)"]
        MOVEIT["MoveIt 2 / RRT 플래너 노드\n(선택, 동일 TF2 · Action 연동)"]
        VIS["카메라 · 비전 검사 노드\n(선택, /cell/vision/* 토픽)"]
    end

    subgraph DriverLayer["로봇 드라이버 계층 (LOCALHOST DDS /dsr01/*)"]
        BR["m0609_rg2_bringup\nDSR Driver + RG2 Gripper Node"]
        HW["실물/가상 Doosan M0609\n192.168.1.100:12345 · Modbus:502"]
    end

    OP -->|"HTTP/SSE :8609 (PIN RBAC)"| HMIB
    CUST -->|"HTTP :8610 (읽기+주문만)"| CWEBB
    RCLI -->|"HTTP :8609 (/api/gateway/* DEV Lease)"| HMIB

    HMIB -->|"Service: /cell/arbiter/*, /cell/station/*\nAction: /cell/arbiter/execute_motion\nTopic: /cell/arbiter/status, /cell/arbiter/jog_cmd"| ARBN
    HMIB -->|"Action: /cell/fsm/run_order\nService: /cell/fsm/*\nTopic: /cell/fsm/status"| FSMN
    CWEBB -->|"Service: /cell/fsm/submit_order\nTopic: /cell/fsm/status (읽기 전용)"| FSMN
    CWEBB -.->|"Service 또는 import"| PLAN

    LCLI -.->|"로컬 터미널 전용 (DEV Lease)"| ARBN

    FSMN -->|"Service: /lease, /transition, /set_force_control, /set_gripper\nAction: /execute_motion (AUTO)\nTopic sub: /cell/arbiter/status"| ARBN
    FSMN -.->|"Service 또는 import"| PLAN
    FSMN -->|"TF2 lookup + Topic sub: /cell/station/config"| STAT

    LIFECYCLE -.->|"Lifecycle Service"| ARBN
    LIFECYCLE -.->|"Lifecycle Service"| FSMN

    MOVEIT -.->|"Action: /cell/planner/plan_transport"| FSMN
    VIS -.->|"Topic: /cell/vision/verify"| FSMN

    ARBN -->|"ROS 2 Service/Topic (/dsr01/*)"| BR
    BR <-->|"DRCF TCP / Modbus TCP"| HW
```

---

## 3. 노드 · 네임스페이스 · QoS 설계표

| 노드명 | 유형 | 주요 제공 인터페이스 (네임스페이스 `/cell/*`) | QoS 프로파일 |
|---|---|---|---|
| `m0609_arbiter_node` | `LifecycleNode` (`MultiThreadedExecutor`) | **Topic**: `/cell/arbiter/status` (10Hz + 상태변화 즉시)<br>**Service**: `/cell/arbiter/lease`, `/transition`, `/estop`, `/sync_status`, `/set_force_control`, `/set_gripper`<br>**Action**: `/cell/arbiter/execute_motion`<br>**Topic sub**: `/cell/arbiter/jog_cmd` (워치독 250ms) | `status`: `RELIABLE + TRANSIENT_LOCAL`<br>`jog_cmd`: `BEST_EFFORT + VOLATILE` (실시간성 우선, 최신 1프레임만) |
| `block_fsm_node` | `LifecycleNode` (`MultiThreadedExecutor`) | **Topic**: `/cell/fsm/status` (주문·스텝·상태)<br>**Service**: `/cell/fsm/submit_order`, `/cancel`, `/brick_decision`, `/confirm_pickup`<br>**Action**: `/cell/fsm/run_order` (시작·재개 단일 진입, `CancelGoal`로 일시정지) | `status`: `RELIABLE + TRANSIENT_LOCAL` (늦게 붙은 HMI/관전자도 최신 상태 즉시 수신) |
| `assembly_planner_node` | 일반 `Node` *(선택)* | **Service**: `/cell/planner/validate_and_plan` | `Services Default (RELIABLE)` |
| `station_tf_node` | 일반 `Node` | **Topic**: `/tf_static` (`base_link -> board_frame`, 레인 프레임), `/cell/station/config` (비-기하 메타데이터 JSON + `station_version`)<br>**Service**: `/cell/station/save_calibration` | `TF Static` & `config`: `RELIABLE + TRANSIENT_LOCAL` |
| `hmi_web_bridge_node` | `Node` + HTTP(`:8609`) | 브라우저용 HTTP/SSE + 원격 개발자 `DEV` 프록시 (`/api/gateway/*`, PIN RBAC 수행) | 외부 HTTP/SSE ↔ 내부 LOCALHOST DDS |
| `client_web_bridge_node` | `Node` + HTTP(`:8610`) | 고객 웹 제공 (`submit_order` + 읽기 전용 `/cell/fsm/status` 구독, **제어 토픽/서비스 미구독**) | 외부 HTTP ↔ 내부 DDS (최소 권한) |

---

## 4. 현재 HTTP 구조 대비 토폴로지 핵심 차이

1. **로컬 포트 2개(`:8608`, `:8612`)가 사라지고 LOCALHOST DDS로 대체됨**: 메인 PC 내부는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 잠가 실기 드라이버(`/dsr01/*`)의 외부 직접 노출을 원천 차단합니다.
2. **원격 단위 테스트 경로 일관성 유지**:
   - 외부 개발자 PC의 `skill_test`는 ROS 2 전환 후에도 동일하게 `hmi_web_bridge_node(:8609)` HTTP RBAC 관문(`DEV` Lease)을 경유합니다. (개발 PC에 ROS/Discovery Server 불필요 + 아비터 우회 불가)
   - `ros2 action send_goal` / `ros2 service call` 직접 호출은 메인 PC 로컬 터미널 또는 격리된 시뮬레이션 PC에서만 사용합니다.
3. **5 Hz 폴링 제거**: `block_fsm_node`가 `/cell/arbiter/status` 토픽을 이벤트 기반으로 구독하므로 E-STOP(`ABORTED`) 감지가 5Hz 폴링 지연(최대 200ms) 없이 수 ms 내에 도달합니다.
4. **MoveIt 2 / TF2 충돌 주의**: 만약 향후 MoveIt 2(`move_group`)를 같은 LOCALHOST DDS 도메인에 합류시키면, 두산 드라이버의 `robot_state_publisher`와 `/tf` 토픽이 충돌하지 않도록 네임스페이스/리매핑 검증 또는 별도 도메인 브리지 설계가 여전히 필요합니다.
