# 실무 단위테스트 · 통합 호환 가이드 (`SkillRunner` / `Mini FSM`)

> **목적**: 팀원 각자가 블록 파지·배치·가압 알고리즘을 개발·튜닝할 때, 별도 단독 스크립트가 아닌 **공통 실행 틀(`SkillRunner` / `Mini FSM`)** 위에서 단위테스트를 수행해 **현재 웹 HMI(`m0609_monitor`) · `robot_gateway` · `station.yaml` v2와 100% 호환**되고, 추후 본 통합 시 코드 수정 없이 바로 합류할 수 있게 하는 구상 문서입니다.
>
> **관련 문서**: [시스템 아키텍처](./architecture.md) · [개발 참고 메모](./dev_guide.md) · [안전·버튼 흐름](../src/robot_gateway/README.md)

---

## 1. 왜 공통 단위테스트 틀(Harness)이 필요한가?

일반 소프트웨어와 달리 로봇 프로젝트는 **로봇이 1대뿐이고 물리적 안전·좌표·로그를 공유**해야 합니다.
각자 독립 `main()` 스크립트로 드라이버를 직접 호출하면 아래 문제가 반복됩니다.

- 좌표가 스크립트마다 하드코딩되어 웹 HMI 티칭(`config/station.yaml`)과 어긋남
- `robot_gateway`를 우회해 웹 HMI의 1단계 `■ E-STOP` 래치가 다음 루프 명령을 막지 못함
- 외력·알람·명령 감사 로그가 한 시계열로 묶이지 않아 트러블슈팅이 어려움
- 단위 기능 완성 후 FSM 통합 단계에서 구조를 다시 뜯어고쳐야 함

---

## 2. 공통 단위테스트 구조 (`SkillRunner` + `AssemblySkills`)

```mermaid
flowchart TB
    subgraph ENTRY["단위테스트 실행 진입점 (2가지)"]
        E1["① 단일 스킬 실행<br/>test_skill --skill pick|place|press --lane lane_1"]
        E2["② 미니 도면(1~2블록) 실행<br/>run_plan --plan examples/one_block.json"]
    end

    RUNNER["SkillRunner / Mini FSM (공통 실행 틀)<br/>• config/station.yaml v2 자동 로드 (판 3점 + 레인 + board_frame.mode)<br/>• RobotGateway AUTO Lease · E-STOP 래치 확인<br/>• 진행 상태(AssemblyProgress)를 웹 HMI로 발행"]

    subgraph SKILL["AssemblySkills 인터페이스 (팀원이 구현·튜닝하는 3개 메서드)"]
        S1["pick(lane_pose, block_spec) → SkillResult"]
        S2["place(target_pose, block_spec) → SkillResult"]
        S3["press_and_verify(press_poses, block_spec) → SkillResult"]
    end

    MOCK["MockSkills<br/>(로봇 0대 · PC 단위/회귀 테스트)"]
    REAL["DoosanSkills<br/>(팀원 BrickPlacement 등 실물 알고리즘 연결)"]
    GW["robot_gateway (단일 쓰기 관문)<br/>E-STOP 래치 · 안전 한계 · 감사 로그"]
    DSR["dsr_controller2 (M0609 + RG2)"]

    E1 --> RUNNER
    E2 --> RUNNER
    RUNNER --> SKILL
    SKILL --> MOCK
    SKILL --> REAL
    REAL -- "기본 모션 · 힘제어 · 그리퍼 프리미티브" --> GW
    GW --> DSR
```

### 팀원 코드(`origin/house-build`)와의 호환 방식
- `house_build/rokey/brick_placement.py`의 `BrickPlacement`처럼 **모션/그리퍼/힘제어 콜백을 외부 주입받는 구조**를 그대로 유지합니다.
- `DoosanSkills` 어댑터가 `robot_gateway`의 기본 제어 함수를 콜백으로 주입하므로, **파지·배치·와이글·당김검사 알고리즘 자체는 기존 코드 그대로 고도화**할 수 있습니다.

---

## 3. 현재 모니터링(`m0609_monitor`)과의 호환성 4가지

| 항목 | 호환 방식 | 기대 효과 |
|---|---|---|
| **① 티칭 좌표 (`station.yaml` v2)** | 웹 HMI `수동 제어·티칭` 탭에서 캡처·저장한 `config/station.yaml`을 `--station` 인자로 그대로 로드 | 코드 수정·재빌드 없이 티칭 직후 즉시 실기 단위테스트 |
| **② 안전 · 1단계 E-STOP** | 모든 실물 모션이 `robot_gateway` 기본 채널 통과 | 이상 시 웹 HMI `■ E-STOP` 1번으로 서보 유지 급정지 + 후속 명령 차단 → 바로 수동 후퇴 복구 |
| **③ 통합 로그 · 녹화** | 웹 HMI `● 기록 시작` + 프로그램 메모(예: `test_skill:place_2x2`) 활용 | 외력·토크·알람·게이트웨이 명령 로그가 한 `events.csv`에 시계열 통합 기록 |
| **④ ROS 노드 충돌 방지** | 메인 PC `m0609_monitor --web` 1대 유지, 하네스는 별도 노드명(`/dsr01/block_skill_runner`) 사용 | 모니터 `ROS 노드` 감시와 자연스럽게 연동 |

---

## 4. 3단계 단위테스트 → 본 통합 워크플로

1. **Stage 1 — 로봇 없는 PC 검증 (`--mock`)**
   - `run_plan --mock --plan examples/one_block.json`
   - 좌표 변환(`BoardCoordinateMapper`), FSM 상태 전이(`IDLE → PICKING → PLACING → VERIFYING → DONE`), E-STOP 중단, 보충 요청·결합 실패 복구 로직을 `pytest`와 데모 HMI로 먼저 검증.
2. **Stage 2 — 실물 1스킬 / 1블록 튜닝**
   - 웹 HMI에서 `station.yaml` 티칭(판 3점 + 테스트 레인) → 상단 `● 기록 시작` + 메모 입력.
   - `test_skill --skill pick --lane lane_1` 또는 `run_plan --plan examples/one_block.json`으로 파지 힘·와이글·가압 파라미터를 안전하게 튜닝.
   - 문제 발생 시 `■ E-STOP` → `[비상정지 해제]` → `↑ +50mm 수직 후퇴`로 즉시 복구하고, 저장된 `events.csv`/`samples.csv`로 원인 분석.
3. **Stage 3 — 본 통합 (도면 파일 교체만으로 전환)**
   - 1블록 검증이 완료되면 `examples/one_block.json` 대신 `sample1.json`(13블록) 또는 `block_world_game/examples/sample-house.json`(42블록)을 입력하면 **통합용 코드 수정 없이 전체 공정으로 확장**됩니다.
