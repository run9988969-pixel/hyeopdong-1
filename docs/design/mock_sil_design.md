# 목업/SIL 물리력 주입 테스트 설계 (`mock_sil_design`)

> **목적**: 실물 로봇 없이(원격·재난·집 등) 조립 플로우(pick→transport→place→press)와 HMI·상태·복구 로직을 검증하기 위한 목업/SIL 테스트 설계. 2026-12-19 세션 논의의 확정·권고 사항을 기록한다.
>
> **브랜치**: `feat/mock-sil-physics` (`feat/group-bc-state-authority`에서 분기)
>
> **관련 문서**: [단위·통합 테스트 피라미드](../unit_test_guide.md) · [시스템 아키텍처 v2.0](../architecture.md) · [ADR 001](../adr/001-control-architecture-v2.md) · [하드웨어 토폴로지](./hardware_topology.md) · [보류 메모](./pending_work_notes.md)

---

## 1. 배경

- **직접 계기**: 메인 PC 실기 실행 시 첫 블록(2x2/red) 픽 하강이 블록까지 도달하지 못해 접촉 감지 실패 → `Arbiter ABORTED`. 원인 조사 중 `finger_tip_below_tcp_mm=0.0`(12/14 임시값)·힘 센서 치우침(12/15 `4.5 N`)·좌표계 어긋남을 의심.
- **현 제약**: 실험실 메인 PC 접근 불가(원격). 실물(L4) 검증 불가.
- **접근 전환**: 실물 대신 **목업/SIL**로 로직·상태·복구를 검증하고, 실물 복귀 전에 로직 버그를 먼저 걸러낸다.

## 2. 테스트 레이어와 재현 범위

4단계 피라미드(`unit_test_guide.md`) 중 **L2·L3**가 이 설계의 핵심이다.

| 레이어 | 환경 | 모션 비동기·콜백 | 물리 외력/힘 | 검증 대상 |
|---|---|:---:|:---:|---|
| L1 순수 단위 | `pytest`(ROS 없음) | — | — | PackML 전이표·Lease TTL·RBAC 등 순수 로직 |
| **L2 결함 주입** | **MockBackend**(`FaultInjectableMockBackend`) | ❌ (드라이버 우회) | **결함 주입 가능** | 게이트웨이 레벨 목업 + 고장 강제 주입 |
| **L3 SIL** | **sodvir**(`mode:=virtual`, Docker `dsr_emulator:3.0.1`) | ✅ (dsr_controller2 단일 파이프) | **❌ `0` 고정** | 모션·상태머신·통신·운동학 |
| L4 HIL | sodreal(`mode:=real`) | ✅ | ✅ 실측 | 실물 물리 튜닝·체결 공차 |

### 재현 범위 근거 (코드·문서 대조)

- **sodvir이 재현하는 것**: `dsr_controller2` 단일 파이프(비동기 `sync_type=1` amovel/amovej/amovesj + `check_motion` 폴링)의 모션·상태머신·통신. **콜백 그룹 경합도 드라이버에서 발생**하므로 sodvir에서 재현된다(`dsr_controller2.cpp:2413-2435`: `move_stop`만 독립 `cb_group_`, 나머지 `MutuallyExclusive` — ADR 001:79, `unit_test_guide.md:22`).
- **sodvir이 못 하는 것**: 물리 외력/토크 **`0` 고정**·충돌 정지 유발·실물 RG2 파지력(`unit_test_guide.md:22`). Docker 에뮬레이터가 물리를 미시뮬레이션하며 RT 스트림·Modbus 그리퍼도 미지원(`hardware_topology.md:77`). 하드웨어 실행 분기도 다르다: `dsr_hw_interface2.cpp`의 `real`(`servoj_rt`) vs `virtual`(`amovej`)(ADR 001:23).
- **MockBackend(L2)의 성격**: `dsr_controller2`를 **우회**하는 게이트웨이 레벨 목업. 명령 레벨에서 접촉·결함을 시뮬레이션한다. 드라이버를 타지 않으므로 sodvir의 비동기/콜백 재현은 못 한다.

## 3. 핵심 통찰: sodvir과 힘 주입은 경쟁이 아니라 보완

- sodvir(L3)는 **모션/드라이버/상태머신**을 재현하되 **물리력을 `0`으로 둔다**.
- 제안된 "상황별 물리력 주입 + 상태 갱신"은 **정확히 sodvir이 `0`인 물리력 레이어를 채우는 것**이다.
- 역할 분담:
  - **모션 비동기·콜백·상태머신** → sodvir(L3)가 재현(이미 됨).
  - **물리 힘/접촉 거동 + 결함** → L2 MockBackend 레이어에서 주입(여기에 "상황인지 힘 프로파일"을 추가).
  - **실제 물리 튜닝** → sodreal(L4).

## 4. 설계 결정

| # | 결정 사항 | 상태 | 내용 |
|---|---|---|---|
| 1 | 힘 감지 인터페이스 | **확정** | **현재 서비스 방식 유지**(`check_force_condition`·`get_tool_force`). 목업 FT 토픽 발행 + 힘 루프 리팩토링은 채택 안 함. |
| 2 | 힘 주입 위치 | **확정** | `PhysicsMockBackend` = `FaultInjectableMockBackend` 서브클래스(신규). 기존 결함 주입 훅 재사용, 백엔드 레이어 역할 유지. |
| 3 | 월드 상태 소유자 | **확정** | **공유 sim-world 모듈**(`BlockWorld` 일반화). 레인 재고·파지·판 배치를 단일 주체가 소유, 힘 주입자·스킬·HMI·테스트가 공유. |
| 4 | 대상 경로 | **확정** | **게이트웨이 경로**(`GatewaySkills`, 기본). 스크립트 경로(`build_run.py` `DryRobot`)는 과도기·얇음. |

### 결정 1 상세 (확정)
- 힘 감지는 서비스 기반이다(`doosan_backend`의 `check_force_condition`·`get_tool_force`). 목업도 명령/서비스 레벨에서 가로채므로 토픽이 필요 없다.
- 토픽화(힘 루프가 토픽을 구독)는 큰 리팩토링 + 테스트 이득 낮음 → 보류. 필요 시 재검토.

### 결정 2 상세 (확정)
- `PhysicsMockBackend`(가칭)는 `FaultInjectableMockBackend`을 상속한다.
  - 기존 훅 재사용: `force_down_z_override`·`force_down_bias_n`·`force_down_timeout`·`wiggle_engaged`·`slide_hit`·`inject_dsr_state`·`motion_delay_sec`.
  - 추가: **상황인지 힘 프로파일** — pick(접촉 임계값 감지)·press(목표힘 램프)·place(wiggle/slide 접촉)별 접촉 거동.
- 대안(기각): `GatewaySkills` 안에 주입 — 스킬 레이어에 물리 주입을 넣으면 역할이 혼란해진다.

### 결정 3 상세 (확정)
- "월드 상태" = 블록/사물의 **상태 데이터 모델**(레인 재고·파지 여부·판 배치). 힘 주입 그 자체가 아니다.
- 힘 주입자(`PhysicsMockBackend`)는 월드 상태를 **참조**만 한다("이 레인에 블록 있나? → 접촉 감지 여부"). 파지·배치 갱신(`pick_block`/`place_block`)은 조립 라이프사이클을 아는 `GatewaySkills`가 주도한다(read/write 책임 분리).
- 현재 분산 문제: `BlockWorld`(`sim_world.py:60`, `KinematicSkills`+RViz 종속) vs `GatewaySkills.holding/last_placed`(스킬 내부) vs `MockBackend`(pose만). 단일 권위 소스가 없어 불일치가 가능하다.
- 확정: `BlockWorld`를 일반화한 공유 모듈로 통일한다.

### 결정 4 상세 (확정)
- 게이트웨이 경로(`GatewaySkills`)가 기본·실구현·N2 대상이다. 스크립트 경로(`build_run.py`)는 "과도기"이고 `DryRobot`이 얇다.

## 5. 설계 상세

### 5.1 PhysicsMockBackend (상황인지 힘 주입)
- `FaultInjectableMockBackend`을 상속하고 `force_down`/`wiggle_place`/`slide_to`를 상황별로 오버라이드한다.
- **상황 판정(확정)**: `force_down` 파라미터로 추론한다 — `min_travel_mm>0`→접촉 감지(pick/calibrate), `min_travel_mm=0`→힘 램프(press), `wiggle_place`/`slide_to`→place. 레인 재고 조회는 `WorldState.active_lane`(게이트웨이 스킬이 pick 전 설정)로 한다. 인터페이스 수정 없음, fragile함은 테스트로 파라미터 규칙을 고정해 방어한다.
- **힘 프로파일 예**:
  - pick: `exp_contact` 부근에서 접촉 감지(임계힘 도달) → `contact_z_mm` 반환 → `delta_z`로 REFILL/ABORT 판정이 가능하게.
  - press: 목표힘(20/25/30/35 N)까지 램프 → 도달 성공.
  - place: wiggle/slide 접촉 시뮬레이션.
- **결함 주입**: 기존 훅으로 타임아웃·바이어스·오검출을 주입(L2 목적 유지).

### 5.2 공유 sim-world (블록 상태)
- `BlockWorld`(`sim_world.py`)를 일반화: `placed`/`held`/`lanes` + `attach`/`release`/`spawn_lane`.
- RViz 마커 출력은 옵션(가상 시각화). 게이트웨이 경로에서도 상태 참조·갱신이 가능하다.
- 힘 주입자·`GatewaySkills`·HMI·테스트가 동일 모델을 공유한다.

### 5.3 sodvir와의 결합
- **본 설계는 L2(MockBackend 확장)**: sodvir을 쓰지 않고 MockBackend가 힘+모션을 시뮬레이션한다.
- sodvir(L3)은 모션/드라이버 검증용으로 separately 유지한다(`unit_test_guide.md:96`: "로직·경로 사전 확인은 sodvir").
- **(a) sodvir 에뮬레이터/드라이버에 힘 주입**(`dsr_hw_interface2.cpp` virtual 분기 확장)은 **보류** — 서드파티 Docker 이미지 + 드라이버 수정이 필요하다.

## 6. 테스트 시나리오 (N2 매핑)

기존 N2 시나리오(`pending_work_notes.md`)를 목업/SIL 기준으로 구체화한다.

| 시나리오 | 내용 | 목업 주입 방법 |
|---|---|---|
| A | 일시정지/재개 | `motion_delay_sec`로 모션 지연 중 pause/resume |
| B | CancelGoal | 모션 중 취소 → `is_cancelled` 감지 |
| C | 중단복구 | ABORTED 후 복구(RETRY/SKIP) |
| D | preflight | 시작 전 점검 |
| E | HELD/lease | Lease 만료 → HELD 정지 |
| F | E-STOP | `inject_dsr_state(EMERGENCY_STOP)` |
| (추가) | **pick 실패 재현** | `force_down_z_override`로 잘못된 접촉 Z 주입 → FSM 반응(REFILL/ABORT) 확인 |

## 7. 미결·보류 항목

1. **(a) sodvir 힘 주입**(드라이버/에뮬레이터 수정): 보류. 필요 시 별도 착수.
2. **힘 토픽화**: 보류(결정 1로 서비스 유지).
3. **station.yaml 레인 메타/z 수정**: N4 규칙상 미확인 상태 적용 금지 → 별건(`pending_work_notes.md` N4).
4. **원래 pick 하강 실패 최종 원인**: 실물 복귀 후 재확인(센서 제로·좌표계). 목업으로 로직 검증은 가능.

## 8. 상태

- **설계 합의 완료 — 결정 1~4 모두 확정(2026-12-19). 구현 착수.**
- 구현 계획: [목업/SIL 구현 계획서](../archive/mock_sil_implementation_plan.md).
- 코드 구현은 설계 합의 후(“설계 합의 없이 코드 구현 금지”).
- 상세 논의: 2026-12-19 세션(sodvir 재현 범위 + L2 힘 주입 설계 + 월드 상태 소유자).