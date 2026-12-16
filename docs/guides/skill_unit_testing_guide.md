# 스킬(파지·이동·결합·재파지) 단위테스트 및 알고리즘 고도화 가이드

이 문서는 팀원들이 전체 조립 공정(게임 주문 → 수십 개 블록 전체 조립)을 매번 실행하지 않고, **개별 스킬(`pick`, `regrasp`, `transport`, `place`, `verify`, `discard`)이나 고난도 조립 시나리오만 독립적으로 반복 검증·고도화**하는 방법을 정리합니다.

---

## 1. 핵심 원칙: 왜 아비터(`:8609` + `DEV` PIN)를 경유하는가?

- 메인 PC의 ROS 2 DDS는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 잠겨 있으며, 실기 드라이버(`/dsr01/*`) 쓰기 권한은 `m0609_arbiter_node`가 독점합니다.
- 팀원은 **자기 개인 PC(ROS 2 미설치 가능)**에서 메인 PC의 웹 HMI 관문(`http://<메인PC IP>:8609`)으로 접속해 **`DEV` 제어권(Lease)**을 빌려 테스트합니다.
- 이 방식을 쓰면 다음 안전장치가 테스트 중에도 그대로 동작합니다:
  - 단일 제어권(Lease): HMI 수동 조그나 자동 공정과 충돌 방지 (409 Conflict)
  - 즉시 비상정지(E-STOP) 및 작업 공간/관절 한계 보호
  - 모든 명령의 감사 로그 및 에러 시 관절각 스냅샷 기록

> **금지**: 메인 PC에서 `m0609_arbiter_node`가 켜진 상태로 `DSR_ROBOT2`를 직접 호출하는 레거시 스크립트를 동시 실행하지 마세요.

---

## 2. 고난도 조립 시나리오(사전 배치 Fixture) 중심 테스트 전략

알고리즘 고도화 단계에서는 단순 빈 판 1층 설치보다 **주변 블록이 이미 놓여 있는 까다로운 상황(Fixture)**을 미리 만들어 두고, 목표 블록 1개의 동작만 반복 검증하는 것이 효율적입니다.

### 대표 고난도 테스트 프리셋(Fixture) 예시

| 시나리오 | 테스트 목적 | 보드 사전 배치 (손으로 미리 꽂아둠) | 대상 단계 (`--step`) |
|---|---|---|---|
| **A. 포켓 / 인접 삽입** | 양옆 또는 앞뒤 블록 사이 좁은 공간 수직 하강·간섭 확인 | 목표 칸 인접(2칸~3칸 거리)에 동일 높이 또는 +1층 블록 배치 | `transport,place,verify` |
| **B. 고층 다층 적층** | 3~7층 누적 공차 보정·힘 피드백 압입 검증 | 목표 위치 하부에 2~5층 기둥을 미리 쌓아둠 | `place,verify` |
| **C. 인접 지붕(slope) 하우징 회피** | 160 mm RG2 하우징이 인접 지붕 돌기를 치지 않는지 확인 | 목표 칸 반경 5칸 이내에 `slope` 블록 사전 배치 | `transport,place` |
| **D. 지붕(slope) 가압 결합** | 경사면 위/지붕 블록의 15°·가압 파지 및 결합 검증 | 하부 지지 블록 사전 배치 + 지붕 블록 파지 | `pick,place,verify` |
| **E. 재파지(`regrasp`) 회전** | 파지 축 90° 전환 시 스테이션 안착·재파지 정밀도 | 재파지 스테이션 비움 확인, 그리퍼에 블록 물린 상태 | `regrasp` |
| **F. 빈 파지 / 결합 실패 복구** | `PAUSED_REFILL` / `PAUSED_VERIFY` 감지 임계치 튜닝 | 공급 레인 의도적 비움(파지) / 어긋난 위치(검증) | `pick` 또는 `verify` |
| **G. 끼움 실패 블록 버리기** | 덜 끼워진 블록을 다시 잡아 폐기 자리에 놓는지 확인 (FSM 은 `discard_retries` 를 켰을 때만(기본 꺼짐) 첫 끼움 실패 때 자동 실행 후 같은 블록 재시도) | 목표 칸에 블록을 덜 끼운 채 올려 둠, 폐기 자리(재파지 자리 왼쪽) 비움 | `discard` |

### 테스트 JSON(Fixture) 작성 팁
- 게임 UI(`:8610`)에서 원하는 고난도 상황을 만든 뒤 **`JSON 보기`**로 복사해 `my_fixture.json`으로 저장하면 바로 테스트 플랜으로 쓸 수 있습니다.
- `skill_test`에 `--plan my_fixture.json --order N`을 주면, **`1 ~ N-1`번 블록은 이미 보드에 놓여 있다고 가정(`placed` 리스트 자동 구성)**하고 **N번 블록의 지정 단계만** 실행합니다.

---

## 3. 방법 A: 기존 `skill_test` CLI로 단계별 단독 실행

구현된 `GatewaySkills`의 파라미터·좌표·특정 단계 동작을 바로 검증할 때 사용합니다.

### 3.1 오프라인 Mock 사전 검증 (팀원 PC 단독, 로봇 없음)
```bash
source install/setup.bash
ros2 run block_control skill_test --mock --plan my_fixture.json --order 5 --step place,verify
```

### 3.2 실기 / 에뮬레이터 원격 단위테스트 (`:8609` + `DEV` PIN)
메인 PC에서 `ros2 launch block_control cell_bringup.launch.py`가 실행 중일 때, 팀원 PC에서 실행합니다.

```bash
# 1) 파지(pick)만 단독 테스트 (공급 레인에 테스트 블록 1~2개 세팅)
ros2 run block_control skill_test \
  --url http://<메인PC IP>:8609 --pin <DEV_PIN> \
  --plan my_fixture.json --order 5 --step pick

# 2) 결합 + 당김 검사(place,verify)만 단독 테스트
#    ※ 사전 준비: 보드에 1~4번 Fixture 블록을 미리 꽂아두고,
#      HMI 수동 제어로 그리퍼를 열어 5번 블록을 손으로 물려둔 상태에서 실행
ros2 run block_control skill_test \
  --url http://<메인PC IP>:8609 --pin <DEV_PIN> \
  --plan my_fixture.json --order 5 --step place,verify

# 3) 이동 경로(transport)만 단독 테스트 (SafeZ + ZYZ 손목 회전 확인)
ros2 run block_control skill_test \
  --url http://<메인PC IP>:8609 --pin <DEV_PIN> \
  --plan my_fixture.json --order 5 --step transport

# 4) 끼움 실패 블록 버리기(discard)만 단독 테스트
#    ※ 목표 칸에 블록을 덜 끼운 채 올려 두고 실행 (다시 잡아 → 폐기 자리에 놓음). 기본 순서에는 없으므로 따로 지정
ros2 run block_control skill_test \
  --url http://<메인PC IP>:8609 --pin <DEV_PIN> \
  --plan my_fixture.json --order 5 --step discard

# 5) 재파지(regrasp)만 단독 테스트
ros2 run block_control skill_test \
  --url http://<메인PC IP>:8609 --pin <DEV_PIN> \
  --plan my_fixture.json --order 5 --step regrasp
```

---

## 4. 방법 B: 신규 알고리즘 실험용 `GatewayClient` Python 템플릿

기존 `AssemblySkills`를 수정하기 전에 새로운 결합 알고리즘(예: 나선 탐색, 순응/힘 피드백 압입, 새 파지 보정)을 실험할 때는 아래 템플릿처럼 `GatewayClient.dev_session()`을 사용합니다.

```python
"""신규 결합/힘제어 알고리즘 단위 실험 템플릿 (팀원 PC에서 실행 가능)."""
from robot_gateway.client import GatewayClient

HMI_URL = 'http://<메인PC IP>:8609'
DEV_PIN = '1234'  # 메인 PC 모니터 기동 시 출력된 PIN (또는 --dev-pin)

gw = GatewayClient(HMI_URL, pin=DEV_PIN, owner='dev_place_exp')

with gw.dev_session(ttl=120.0):
    # 1) 현재 상태·관절각 확인
    st = gw.get_state()
    print('현재 상태:', st.get('packml_state'), '관절각:', st.get('q'))

    # 2) 목표 상공 이동 (저속 테스트)
    gw.move_line([350.0, 0.0, 260.0, 0.0, 180.0, 30.0], vel=30.0, acc=60.0, ref='base')

    # 3) 순응 + 힘 제어 ON → 압입 → OFF (항상 try/finally로 해제 보장)
    try:
        gw.force_control(
            enable=True,
            f_target=[0.0, 0.0, -15.0, 0.0, 0.0, 0.0],
            f_dir=[0, 0, 1, 0, 0, 0],
            stiffness=[3000.0, 3000.0, 500.0, 200.0, 200.0, 200.0],
        )
        # ... 실험할 결합/탐색/검증 로직 ...
    finally:
        gw.force_control(enable=False)

    # 4) 그리퍼 해제 및 안전 상승
    gw.gripper('open')
    gw.move_line([0.0, 0.0, 50.0, 0.0, 0.0, 0.0], vel=30.0, acc=60.0, ref='base', mod='rel')
# with 블록 종료 시 DEV Lease 자동 반납
```

---

## 5. 실기 단위테스트 안전 체크리스트

1. **사전 좌표 확인**: 메인 PC에 현장 티칭된 `config/station.yaml`이 로드되어 있는지 HMI `좌표 티칭` 탭에서 확인합니다.
2. **Mock → 빈손 드라이런 → 실물 1블록 순서 준수**:
   - 새 로직은 반드시 `--mock`으로 1차 검증합니다.
   - 실기 첫 실행은 **블록 없이(빈손) + 저속(20~30 mm/s) + Z 오프셋 여유**로 궤적을 육안 확인합니다.
3. **물리 사전 세팅(Fixture) 확인**:
   - `place`/`verify` 단독 시: 보드 위 사전 배치 블록이 `my_fixture.json`의 `1 ~ N-1`번 좌표와 정확히 일치하는지 확인합니다.
   - `regrasp` 단독 시: 재파지 스테이션 위에 이전 블록이 남아 있지 않은지 확인합니다.
   - `discard` 단독 시: 폐기 자리(기본: 재파지 자리 왼쪽, 베이스 약 (360, 240))가 비어 있는지 확인합니다. 자리를 바꾸려면 HMI 좌표 티칭에서 id `discard` 점을 교시합니다.
4. **비상정지 준비**: 테스트 중에는 물리 E-STOP 버튼 또는 HMI 상단 `[비상 정지]` 버튼에 즉시 접근 가능한 상태를 유지합니다.

---

## 6. 검증 완료된 알고리즘의 본 코드 통합 절차

1. 실험 스크립트에서 검증된 로직을 해당 모듈에 반영합니다:
   - 파지/재파지/결합/검증 알고리즘 → `src/block_control/block_control/gateway_skills.py` (`GatewaySkills`) 및 `skills.py`
   - 장애물 회피 경로 계획 → `src/block_control/block_control/transport_planner.py` (`TransportPlanner` 서브클래스)
2. 단위 테스트(`pytest`)와 `skill_test --mock`을 통과시킨 뒤 PR을 생성합니다.
3. 병합 후에는 `block_fsm_node`가 별도 수정 없이 자동으로 새 스킬 알고리즘을 실행합니다.
