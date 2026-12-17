# 단위 · 통합 테스트 피라미드 및 호환 가이드 (`L1~L4` · `SkillRunner`)

> **목적**: 로봇 1대를 공유하는 환경에서 팀원 각자가 파지·배치·충돌회피·공정 알고리즘을 병렬로 안전하게 검증하고, 추후 본 통합 시 코드 수정 없이 바로 합류할 수 있도록 **4단계 테스트 피라미드(L1~L4)**와 **공통 실행 틀(`SkillRunner` + `GatewayClient`)**을 정리합니다.
>
> **관련 문서**: [시스템 아키텍처 v2.0](./architecture.md) · [웹 분리·RBAC 계획](./web_plan.md) · [개발 참고 메모](./dev_guide.md) · [안전·버튼 흐름](../src/robot_gateway/README.md)

---

## 1. 로보틱스 4단계 테스트 피라미드 (L1 ~ L4, 권장 참고 모델)

실물 로봇 1대를 공유하는 환경에서 소프트웨어 로직·안전 결함을 가볍게 미리 걸러내기 위한 **권장 테스트 계층 모델**입니다. 다만 **경로 계획(MoveIt·기하 검증)과 파지·압입 체결(물리 접촉·힘제어)처럼 작업 성격에 따라 적합한 테스트 방식이 다르므로**, 모든 작업을 L1→L4 순서로 일괄 강제하지 않고 실물 환경 검증(L4)을 우선 병행하거나 필요한 단계만 유연하게 선택해 활용하는 것을 권장합니다.

| 단계 | 실행 환경 | 가상모드(`sodvir`) | 핵심 검증 대상 |
|---|---|:---:|---|
| **L1. 순수 단위 테스트** | 순수 Python (`pytest`, ROS 미들웨어 불필요) | 불필요 | `PackML` 허용/금지 전이표, `LeaseManager` TTL·선점, `ControlGate` RBAC, `BoardCoordinateMapper`, `assembly_planner` 규칙, `State DB` `RETRY`/`SKIP`, `check_joint_path` 한계 검사 |
| **L2. 노드 격리 · 결함 주입 테스트** | 가벼운 Mock 백엔드/드라이버 (`pytest` / `launch_testing`) | 불필요 | **실물·가상에서 재현하기 위험한 고장 강제 주입**: 모션 중 `SAFE_STOP`/`SAFE_OFF2`/`EMERGENCY_STOP` 발생 시 `ABORTED` 전이·Lease 회수·후속 모션 `423` 거부, 250 ms Deadman Watchdog 정지, `DEV`/`AUTO` Lease 만료 `HELD` 정지, RBAC 권한 거부 |
| **L3. SIL 시뮬레이션 테스트** | 팀원 PC 로컬 Docker 가상 제어기 (`sodvir`, `mode:=virtual`) + MoveIt | **필요** | 실제 `dsr_controller2` C++ 드라이버 서비스 응답성(`amovel`/`amovej`/`MoveSplineJoint`/`MoveStop`/`SetRobotControl`), `PlanningScene` 사전 충돌·OMPL 폴백, 웹 HMI + `GatewayClient` 전체 E2E |
| **L4. HIL 실물 검증** | 실물 M0609 + RG2 (`sodreal`, `mode:=real`, `DEV` Lease 점유) | 실물 로봇 | **가상모드가 흉내 못 내는 물리 특성만 집중 검증**: 레고 체결 공차·힘/순응제어 파라미터 튜닝, 물리 E-STOP → `RECOVERY` 수동 탈출 → `RETRY`/`SKIP` 재개, 실물 RG2 파지·케이블 간섭 |

### L1·L2가 가능해지는 설계 원칙
- **Core 로직과 ROS 래퍼 분리 (Humble Object)**: `RobotGateway`, `PackMLStateMachine`, `LeaseManager`, `ControlGate`, `BoardCoordinateMapper`, `assembly_planner`는 `rclpy.Node`를 상속하지 않는 순수 Python 모듈로 유지해 ROS 없이 밀리초 단위로 테스트합니다.
- **L3 가상모드(`sodvir`) 신뢰 범위 인지**: `dsr_controller2` 단일 파이프 기준 모션·상태머신·통신은 실물과 거의 동일하게 검증되지만, **물리 외력/토크(`0` 고정) · 충돌 정지 유발 · 실물 RG2 파지력**은 가상에서 재현되지 않으므로 반드시 L2 결함 주입과 L4 실물로 보완합니다.

---

## 2. 로컬 SIL 격리 권장 설정 (실물 로봇 혼선 방지)

팀원 개인 PC에서 `sodvir`로 L3 가상 테스트를 수행할 때 실물 로봇 네트워크와 토픽이 섞이지 않도록 아래 로컬 격리 설정을 권장합니다.

```bash
# Discovery Server 변수 해제 및 Jazzy 로컬 루프백 격리
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=<팀원_개인_번호>   # 실물/공용 도메인과 분리
ros2 daemon stop
```

- 로봇 직결 메인 PC 역시 `/dsr01/*`를 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 격리해 외부 스크립트의 드라이버 직접 호출을 원천 차단합니다.

---

## 3. 공통 단위테스트 실행 틀 (`SkillRunner` + `GatewayClient`)

```mermaid
flowchart TB
    subgraph ENTRY["단위테스트 실행 진입점 (2가지)"]
        E1["① 단일 스킬 실행 — test_skill --skill pick|place|press --lane lane_1"]
        E2["② 미니 도면(1~2블록) 실행 — run_plan --plan examples/one_block.json"]
    end

    RUNNER["SkillRunner / Mini FSM — station.yaml v2 로드 · DEV/AUTO Lease + Heartbeat · AssemblyProgress 발행"]

    subgraph SKILL["AssemblySkills 인터페이스 (팀원이 구현·튜닝하는 메서드)"]
        S1["pick(lane_pose, block_spec) -> SkillResult"]
        S2["transport(from_q, target_pose, placed) -> SkillResult"]
        S3["place_and_press(target_pose, press_poses, block_spec) -> SkillResult"]
    end

    MOCK["MockSkills (L1/L2 — 로봇 0대)"]
    REAL["DoosanSkills (L3/L4 — BrickPlacement · MoveIt 폴백 연결)"]
    CLIENT["GatewayClient (HTTP + TTL Heartbeat — 로컬/원격 동일 API)"]
    ARB["m0609_arbiter (robot_gateway) — PackML · Watchdog · 안전 한계 · 감사 로그"]
    DSR["dsr_controller2 (M0609 + RG2)"]

    E1 --> RUNNER
    E2 --> RUNNER
    RUNNER --> SKILL
    SKILL --> MOCK
    SKILL --> REAL
    REAL --> CLIENT
    CLIENT -- "DEV/AUTO Lease + move_line/move_joint/move_joint_path/force/gripper" --> ARB
    ARB --> DSR
```

### 팀원 코드와의 호환 방식
- **`house-build` (`BrickPlacement`)**: 모션/그리퍼/힘제어 콜백을 외부 주입받는 구조를 그대로 유지하고, `DoosanSkills`가 `GatewayClient` 프리미티브(`move_line`, `force_control`, `gripper`)를 주입합니다.
- **`feat/moveit-avoid` (`avoid_path` / `block_control`)**: `move_joint_path`(+ `check_joint_path` 안전 검사)로 경로 실행을 통합하고, `SkillRunner`의 `transport` 슬롯에 2단 폴백(기본 `safe_z` + `PlanningScene` 검증, 충돌 시 OMPL 우회)으로 연결합니다.

---

## 4. 모니터링(`m0609_monitor`) 및 안전 호환성

| 항목 | 호환 방식 | 기대 효과 |
|---|---|---|
| **① 티칭 좌표 (`station.yaml` v2)** | 웹 HMI에서 캡처·저장한 `config/station.yaml`(`board_frame.mode` 포함)을 `--station`으로 로드 | 코드 수정·재빌드 없이 티칭 직후 즉시 L3/L4 테스트 |
| **② `DEV` Lease + Heartbeat** | 팀원 노트북 `GatewayClient`가 메인 PC Arbiter에서 `DEV` Lease를 획득해 HTTP로 실행 | 스크립트 크래시·Wi-Fi 단절 시 TTL 만료로 자동 `MoveStop` + 권한 회수 |
| **③ 2단 E-STOP · PackML** | 모든 실물 모션이 Arbiter 단일 관문 통과 | 이상 시 웹 HMI `■ E-STOP` 즉시 정지 + `ABORTED` 잠금 → 후속 명령 100% 차단 → 수동 복구 |
| **④ 통합 로그 · 녹화** | 웹 HMI `● 기록 시작` + 프로그램 메모(예: `test_skill:place_2x2`) | 외력·토크·알람·통신 RTT·Arbiter 감사 로그를 한 시계열(`events.csv`)로 통합 기록 |

---

## 5. 실물(HIL) 테스트 시 권장 체크포인트

경로 회피 검증, 파지·압입 힘제어 튜닝 등 작업 성격에 따라 실물 환경에서 바로 테스트하는 편이 효율적인 경우가 많습니다. 방식은 각자 유연하게 선택하되, 실물 M0609(`L4`)에 새 동작을 투입할 때 아래 항목을 참고하는 것을 권장합니다.

1. **로직·경로 사전 확인 (해당 시)**: 순수 로직 변경은 `pytest`(L1/L2), 충돌 회피 경로 변경은 `sodvir`(L3)로 큰 오류를 먼저 점검.
2. **저속 빈손 1차 확인**: 처음 실행하는 궤적·스킬은 속도 10~20%, 블록 없음(`--empty`)으로 1사이클 확인 및 웹 HMI `■ E-STOP` / 수동 후퇴 동작 점검.
3. **실물 물리 튜닝 및 기록**: 파지·압입처럼 실물 접촉이 핵심인 테스트는 웹 HMI `● 기록 시작`(+ 메모)과 `station.yaml` 티칭을 활용해 반복 튜닝.
4. **전체 도면 확장**: 1블록 검증 후 미니 도면(`one_block.json`) → 전체 도면(`sample-house.json`) 순으로 파일만 교체해 통합 확인.
