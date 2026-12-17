# [현재 구조] 02. 실행 동작 흐름 및 예시 인터페이스

---

## 1. 주요 시나리오별 실행 동작 흐름

### 1.1 자동 조립 1사이클 (운영자 시작 → 1블록 완료 → 수거 대기)

```mermaid
sequenceDiagram
    actor Op as 운영자 브라우저
    participant Mon as m0609_monitor (:8609)
    participant FSM as block_fsm (:8612)
    participant AP as assembly_planner (import)
    participant DB as StateDB (SQLite)
    participant Arb as m0609_arbiter (:8608)
    participant ROS as ROS 2 /dsr01/*

    Op->>Mon: POST /api/process/start {order_id}
    Note over Mon: Lease Handoff: 요청자의 HMI_MANUAL Lease 선반납
    Mon->>Arb: POST /lease/release (HMI_MANUAL)
    Mon->>FSM: POST /api/start {order_id}

    FSM->>DB: 미해결 중단 스텝(unresolved == 0) 확인
    FSM->>Arb: POST /internal/sync_status {db_synced:true, scene_synced:true}
    FSM->>Arb: POST /lease/acquire {role:"AUTO", ttl_sec:30}
    FSM->>Arb: POST /transition {command:"START_AUTO"}
    Arb-->>FSM: 200 OK (PackML: IDLE -> EXECUTE)

    loop 각 PENDING 블록 스텝
        FSM->>DB: step 상태 = IN_PROGRESS, substep = PICKING
        FSM->>Arb: POST /command/move_line (공급 레인 진입)
        Arb->>ROS: /dsr01/motion/move_line + check_motion
        ROS-->>Arb: 완료
        FSM->>Arb: POST /command/gripper {action:"close"}
        Note over FSM: Transport: SafeZTransport.plan() 2단 AABB 검사 후 3구간 move_line
        FSM->>Arb: POST /command/move_line (lift -> transit -> approach)
        Note over FSM: Place & Verify: 힘제어 ±0.8mm 위글 + press 셀 압착 Z 검증
        FSM->>Arb: POST /command/force_control / move_line / gripper
        FSM->>DB: step 상태 = COMPLETED
    end

    FSM->>Arb: POST /transition {command:"FINISH"}
    FSM->>Arb: POST /lease/release (AUTO)
    Note over FSM: FSM: DONE -> WAITING_PICKUP (placed_blocks 유지)
```

### 1.2 개발자 단위 테스트 (`skill_test`) 동작 흐름

```mermaid
sequenceDiagram
    actor Dev as 개발자 터미널
    participant CLI as skill_test_cli.py
    participant Mon as m0609_monitor (:8609)
    participant Arb as m0609_arbiter (:8608)

    Dev->>CLI: ros2 run block_control skill_test --url http://127.0.0.1:8609 --pin **** --step pick,transport,place
    CLI->>Mon: POST /api/auth/login {pin} -> 세션 쿠키 발급
    CLI->>Mon: POST /api/gateway/lease/acquire {role:"DEV", ttl_sec:60}
    Mon->>Arb: POST /lease/acquire {role:"DEV"}
    Arb-->>CLI: token 반환 (백그라운드 15초마다 /lease/renew)
    CLI->>Mon: POST /api/gateway/command/move_line ... (X-Lease-Token)
    Mon->>Arb: POST /command/move_line (토큰 검증 + 안전 가드)
    Arb-->>CLI: 200 OK {ok:true, message:"..."}
    CLI->>Mon: POST /api/gateway/lease/release (with 블록 종료 시 자동 반납)
```

### 1.3 모션 중 비상정지(E-STOP / SAFE_STOP) 발생 시

1. 물리 E-STOP 또는 충돌(`SAFE_STOP=5`) 발생 → `Arbiter`가 즉시 `PackML: ABORTING → ABORTED` 전이 및 모든 모션 요청에 `423 Locked` 반환.
2. `BlockFSM`의 **5 Hz 감시 스레드**가 `Arbiter /status`에서 `packml_state == ABORTED`를 감지(모션 사이 대기 중에도 누락 없음).
3. `BlockFSM`이 실행 중이던 스텝을 `state_db`에 `UNKNOWN_INTERRUPTED`로 기록하고 `POST /internal/sync_status {db_synced:false, scene_synced:false, interrupted_block:{...}}` 보고 후 `AUTO` Lease를 반납.
4. 운영자가 장애물 제거 → `:8609`에서 `CLEAR_FAULT` → 수동 안전 홈 복귀 → 공정 탭에서 `RETRY`(그리퍼/재파지대 비움 확인) 또는 `SKIP` 선택 → 주문이 `PAUSED`로 전환되어 끊긴 블록부터 재개 가능.

---

## 2. 예시 인터페이스 정의 (실제 구현 기준)

### 2.1 Arbiter 제어 API (`127.0.0.1:8608`, HTTP/1.1 JSON)

```http
# 1) Lease 획득
POST /lease/acquire HTTP/1.1
Content-Type: application/json

{
  "owner_id": "block_fsm",
  "role": "AUTO",
  "auth_role": "operator",
  "ttl_sec": 30.0,
  "preempt": false
}
```
```json
// 응답 (200 OK / 경합 시 409 Conflict)
{
  "ok": true,
  "seq": 14,
  "message": "AUTO 제어권 획득",
  "record": {
    "owner_id": "block_fsm",
    "role": "AUTO",
    "token": "a1b2c3...",
    "ttl_sec": 30.0
  }
}
```

```http
# 2) 직선 이동 명령
POST /command/move_line HTTP/1.1
Content-Type: application/json

{
  "owner": "block_fsm",
  "pos": [412.5, -35.0, 210.0, 90.0, 180.0, 90.0],
  "vel": 80.0,
  "acc": 120.0,
  "coord_ref": "base",
  "mode": "abs",
  "caller": "auto"
}
```
```json
// 응답 (200 OK)
{
  "ok": true,
  "message": "move_line (base/abs) 완료",
  "data": {"pos": [412.5, -35.0, 210.0, 90.0, 180.0, 90.0]}
}
```

### 2.2 BlockFSM 주문/공정 API (`127.0.0.1:8612`, HTTP/1.1 JSON)

```http
# 1) 주문 제출 (256 KB 제한, 큐 최대 20건, 서버측 assembly_planner 재검증 후 QUEUED 저장)
POST /api/orders HTTP/1.1
Content-Type: application/json

{
  "order_name": "sample-house",
  "design": {
    "version": 1,
    "board": {"cols": 24, "rows": 24},
    "blocks": [
      {"id": 1, "type": "2x2", "color": "yellow", "x": 2, "y": 1, "layer": 1, "rotation": 0}
    ]
  }
}
```

```http
# 2) 중단·보충·검증 실패 의사결정 (5종 통합)
POST /api/brick_decision HTTP/1.1
Content-Type: application/json

{
  "order_id": "ord-20261216-001",
  "decision": "RETRY",
  "gripper_cleared": true,
  "regrasp_station_cleared": true
}
```
- 허용 `decision`: `RETRY` | `SKIP` | `REFILL_DONE` | `VERIFY_RETRY` | `VERIFY_SKIP`

### 2.3 인프로세스 Python 플러그인 인터페이스 (ABC)

```python
# src/block_control/block_control/skills.py
class AssemblySkills(ABC):
    @abstractmethod
    def pick(self, task: dict) -> SkillResult: ...
    @abstractmethod
    def transport(self, task: dict, placed: list[dict]) -> SkillResult: ...
    @abstractmethod
    def place(self, task: dict) -> SkillResult: ...
    @abstractmethod
    def press_and_verify(self, task: dict) -> SkillResult: ...

# src/block_control/block_control/transport.py
class TransportPlanner(ABC):
    @abstractmethod
    def plan(
        self,
        cur_pose_base: Sequence[float],
        dst_pose_base: Sequence[float],
        dst_block: dict,
        placed_blocks: Sequence[dict],
        *,
        board_transform: Optional[BoardTransform] = None,
        station: Optional[StationLoader] = None,
    ) -> TransportPlan: ...
```

### 2.4 `assembly_planner` 출력 계약 (`PlannedBlock`)

```json
{
  "order": 1,
  "id": 1,
  "type": "2x2",
  "color": "yellow",
  "x": 2,
  "y": 1,
  "layer": 1,
  "base_mm": 0.0,
  "rotation": 0,
  "grip": "x",
  "regrasp": false,
  "placement_strategy": "normal",
  "press": [[2, 1], [3, 1], [2, 2], [3, 2]]
}
```
- `assembly_planner`는 격자 단위 논리 계획만 산출하고, 실제 mm 좌표 변환(`BoardTransform`)과 ZYZ 정규화(`normalize_zyz_pose`)는 `block_control.station_loader`가 수행합니다.
