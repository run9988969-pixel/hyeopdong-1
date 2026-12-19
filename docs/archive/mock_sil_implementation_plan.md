# 목업/SIL 물리력 주입 구현 계획서

> **[완료·보관 문서]** 구현이 끝난 계획·기록입니다. 현재 상태·남은 작업은 [work_status.md](../work_status.md)를 보세요. 현행 구조/인터페이스는 [design/](../design/)가 기준입니다.

> **작성일**: 2026-12-19  
> **기준 브랜치**: `feat/mock-sil-physics` (`feat/group-bc-state-authority`에서 분기)  
> **목적**: [목업/SIL 물리력 주입 테스트 설계](../design/mock_sil_design.md)에서 확정한 결정 1~4를 구현한다. 실물 없이 조립 플로우·HMI·상태·복구를 검증하는 L2 목업 물리 주입을 추가한다.  
> **선행 문서**: [mock_sil_design.md](../design/mock_sil_design.md) (설계 합의 완료, 결정 1~4 확정)

---

## 1. 확정 범위 (설계 문서 결정 요약)

| # | 결정 | 확정 내용 |
|---|---|---|
| 1 | 힘 감지 인터페이스 | **서비스 방식 유지**(`check_force_condition`·`get_tool_force`). 토픽화 안 함. |
| 2 | 힘 주입 위치 | **`PhysicsMockBackend`** = `FaultInjectableMockBackend` 서브클래스(신규). |
| 3 | 월드 상태 소유자 | **공유 sim-world 모듈**(경량 데이터 모델). 레인 재고·파지·판 배치를 단일 주체가 소유. |
| 4 | 대상 경로 | **게이트웨이 경로**(`GatewaySkills`). 스크립트 경로(`build_run.py`)는 대상 아님. |

**명시적 제외 범위**
- **(a) sodvir 에뮬레이터/드라이버 힘 주입**(`dsr_hw_interface2.cpp` virtual 분기 확장): 보류(서드파티 Docker + 드라이버 수정).
- **힘 토픽화**: 보류(결정 1).
- **스크립트 경로(`build_run.py` `DryRobot`) 물리 주입**: 과도기 경로라 제외.
- **`BlockWorld`의 kinematics/RViz 재작업**: 별건(아래 §3 배치 결정 참고).

## 2. 패키지 의존 및 공유 월드 배치

**의존 방향(확인됨)**: `block_control → robot_gateway`, `m0609_monitor → robot_gateway`. `robot_gateway`는 `block_control`을 **의존하지 않음**(역방향 없음).

**결론**: 공유 월드 상태는 **`robot_gateway`에 경량 모듈로 배치**한다.
- `PhysicsMockBackend`(`robot_gateway`)가 직접 참조·갱신.
- `GatewaySkills`(`block_control`)·HMI(`m0609_monitor`)·테스트가 상위 의존으로 접근.
- **경량 유지**(numpy/scipy 불필요) — 논리적 블록 상태(레인 키·블록 식별자·개수)만 다룬다.
- 기존 `BlockWorld`(`block_control/sim_world.py`, kinematics+RViz)는 `KinematicSkills`용으로 **별건 유지**. 필요 시 추후 공유 월드 상태를 재사용하도록 리팩토링(이번 범위 아님).

## 3. 구현 단계

### 단계 1 — 공유 월드 상태 모듈 (`robot_gateway`)
- **신규**: `src/robot_gateway/robot_gateway/sim_world_state.py`
- **내용**: 경량 `WorldState` 데이터 모델.
  - 상태: `lanes`(레인 키 → 블록 종류/색/개수), `held`(파지 블록 종류/색 또는 `None`), `placed`(판에 놓인 블록 목록).
  - API: `spawn_lane(key, ...)`, `attach(block)`, `release()`, `query_lane(key)`, `snapshot()`.
  - 스레드 안전(lock) — 모션 폴링과 명령 호출이 동시 접근.
- **검증**: 순수 단위 테스트(ROS 없음, L1).

### 단계 2 — `PhysicsMockBackend` (`robot_gateway/backends`)
- **신규**: `src/robot_gateway/robot_gateway/backends/physics_mock_backend.py`
- **내용**: `FaultInjectableMockBackend` 상속.
  - **상황 판정(확정)**: `force_down` 파라미터 추론 — `min_travel_mm>0`→접촉 감지(pick/calibrate), `min_travel_mm=0`→힘 램프(press), `wiggle_place`/`slide_to`→place. 인터페이스 수정 없음.
  - `force_down`/`wiggle_place`/`slide_to`를 **상황인지** 오버라이드:
    - pick: `exp_contact` 부근 접촉 감지(임계힘 도달) → `contact_z_mm` 반환, `delta_z`로 REFILL/ABORT 판정 가능하게.
    - press: 목표힘(`push_n`)까지 램프 → 도달 성공.
    - place: wiggle/slide 접촉 시뮬레이션.
  - **월드 상태 연동**: `WorldState.active_lane` 조회 → 레인 재고로 접촉/레인 빔 판정("레인 비었음→REFILL"). 백엔드는 *읽기*만 하며, 파지·배치 갱신(`pick_block`/`place_block`)은 조립 라이프사이클을 아는 `GatewaySkills`(단계 3)가 주도한다.
  - **기존 결함 훅 유지**: `force_down_z_override`·`force_down_bias_n`·`force_down_timeout`·`wiggle_engaged`·`slide_hit`·`inject_dsr_state`·`motion_delay_sec`.
- **검증**: 단위 테스트(결함 주입 + 정상 프로파일, L2).

### 단계 3 — 게이트웨이 경로 연동 (`block_control`)
- **수정**: `src/block_control/block_control/gateway_skills.py`
  - `GatewaySkills`에 `world_state` 선택 인자 추가(목업/SIL 전용, 실물 경로는 `None`). 내부 `holding`/`last_placed`(조립 메타: order/id/기하)는 유지하고, 공유 `WorldState`(물리 월드: 레인 재고·파지/배치 식별)는 상보적으로 참조·갱신 — pick 전 `active_lane` 설정, pick/place 성공 시 갱신.
- **수정**: `src/block_control/launch/cell_bringup.launch.py`
  - 목업 물리 프로필 선택 옵션(예: `physics_mock:=true`) 추가 — `mock:=true`일 때 `PhysicsMockBackend` 사용.
- **검증**: 기동 확인 + 단일 블록 조립 목업 실행.

### 단계 4 — 테스트
- **신규**: `src/robot_gateway/test/test_physics_mock_backend.py` — 힘 프로파일 + 결함 주입 단위 테스트.
- **신규**: `src/block_control/test/test_mock_sil_e2e.py` — N2 시나리오 A~F 통합 + **pick 실패 재현**(`force_down_z_override`로 잘못된 접촉 Z → FSM 반응 확인).
- **검증**: `pytest src/robot_gateway/test/ src/block_control/test/ -q` (기존 163개 + 신규 통과).

## 4. 원자적 커밋 계획

1. `feat(robot_gateway): 목업 물리 테스트용 공유 월드 상태 모듈 추가 (WorldState)`
2. `feat(robot_gateway): PhysicsMockBackend 추가 — 상황인지 힘 프로파일 + 월드 상태 연동`
3. `feat(block_control): GatewaySkills 공유 월드 상태 연동 + 목업 물리 프로필 런치 옵션`
4. `test(robot_gateway,block_control): 목업/SIL 물리 테스트 — 힘 프로파일 단위 + N2 시나리오 + pick 실패 재현`

## 5. 검증 계획

| 단계 | 방법 | 기대 |
|---|---|---|
| 1 | `pytest`(순수, ROS 없음) | WorldState 단위 통과 |
| 2 | `pytest`(L2 결함 주입) | 힘 프로파일 + 결함 훅 통과 |
| 3 | 기동 + 단일 블록 목업 조립 | pick→place→press 정상 전이 |
| 4 | N2 A~F + pick 실패 재현 | 시나리오별 기대 상태 전이 |
| 전체 | 기존 테스트 회귀 | 163개 + 신규 전부 통과 |

## 6. 리스크·구현 시 확인 항목

1. **상황 판정 메커니즘**: **확정 — (b) 파라미터 추론 + `WorldState.active_lane`**. `force_down`의 `min_travel_mm>0`→접촉 감지(pick/calibrate), `min_travel_mm=0`→힘 램프(press), `wiggle_place`/`slide_to`→place. 레인 재고 조회는 `WorldState.active_lane`(게이트웨이 스킬이 pick 전 설정)로 한다. 인터페이스 수정 없음, fragile함은 테스트로 파라미터 규칙을 고정해 방어.
2. **`WorldState` 스키마**: 레인 키 형식(`2x2/red` 등)·블록 식별자·개수 표현을 `station.yaml`/`robot_config.json` 레인 메타와 일치시킬지. **구현 시 확인**(N4 레인 메타 버그와 연동 주의).
3. **`BlockWorld` 공존**: kinematics/RViz용 `BlockWorld`와 공유 `WorldState`의 역할 경계(이번엔 별건, 추후 통합 후보).
4. **기존 `mock:=true` 동작 보존**: `PhysicsMockBackend` 도입이 기존 `MockBackend` 기반 테스트(163개)를 깨지 않도록 기본값 유지.

## 7. 상태

- **계획 확정, 구현 착수 가능.** 설계 합의(결정 1~4) 완료.
- 구현 순서: 단계 1 → 2 → 3 → 4 (의존상 순차). 각 단계 커밋은 §4 원자적 커밋 계획 준수.
- 상세 설계·근거: [mock_sil_design.md](../design/mock_sil_design.md).