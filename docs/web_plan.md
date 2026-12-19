# hyeopdong-1 웹 HMI · 사용자 웹 구성 및 RBAC 계획 (v2.0)

> **상태**: To-Be v2.0 기준 웹 분리·권한·데이터 계약 계획  
> **기준 브랜치**: `feat/web-hmi`  
> **관련 문서**: [문서 목차](./README.md) · [시스템 아키텍처 v2.0](./architecture.md) · [통합 인터페이스 명세](./design/interface_spec.md) · [단위·통합 테스트 가이드](./unit_test_guide.md)

---

## 1. 웹 2분할 + 3역할 RBAC 원칙

웹 애플리케이션은 **접속 포트 기준 2개 앱(`:8609` 운영자·관리자 HMI, `:8610` 사용자 웹)**으로 분리하고, 백엔드 게이트웨이가 **Read(역할별 필터링)**와 **Write(도메인별 라우팅)**를 강제합니다.

| 구분 | 작업자·관리자 웹 HMI (`:8609`) | 사용자(고객) 웹 (`:8610`) |
|---|---|---|
| **접속 주소 (예시)** | `http://<메인PC_IP>:8609` | `http://<서버_IP>:8610` *(별도 포트 또는 별도 PC)* |
| **대상 역할** | 관전자(`viewer`) · 운영자(`operator`) · 관리자(`admin`) | 사용자(`user`) · 시연 관전자 |
| **Read 데이터 필터링** | `viewer`: 3D·연결·진행률 기본 정보만 노출<br>`operator`: + PackML 상태·알람·그리퍼·현재 브릭 스텝<br>`admin`: + 토크/외력 상세·통신 RTT·ROS 노드·감사 로그·3D `PlanningScene` | 주문번호·대기 순번·진행률·완료 예상 시간·단순 상태등(가동/대기/오류)·3D 로봇/블록 조립 관전 *(토크·알람 코드·감사 로그 비노출)* |
| **Write 허용 명령** | `operator`: 공정 시작/일시정지/재개, `RETRY`/`SKIP`, SW E-STOP, `CLEAR_FAULT`, 저속 스텝·Deadman 조그, 그리퍼, Safe Home, `EXIT_RECOVERY`<br>`admin`: 운영자 권한 전체 + 제어권 강제 회수(`preempt`), `DEV` 모드 허용, `station.yaml` 캘리브레이션 저장, 규칙/속도 설정 | 블록 설계 검증(`POST /api/plan/check`), 주문 제출(`MapDesign`), *(선택)* 본인 주문 정상 정지 요청<br>**로봇 직접 제어(Arbiter) API 미노출** |
| **주요 화면** | 좌측 고정(3D + 실시간 로그) + 우측 탭(`모니터링` · `수동 제어·티칭·복구` · `공정 운영`) | `① 블록 설계·주문(block_world_game 통합)` → `② 실시간 조립 현황 관전` |

---

## 2. Read / Write 경로 분리 (HMI Gateway → 하위 계층)

브라우저가 ROS 2 DDS(`/dsr01/*`)에 직접 붙지 않고, 웹 백엔드 게이트웨이가 인증·RBAC 검증 후 목적지를 분리합니다.

- **Read (분산 구독 후 역할별 필터링)**:
  - `m0609_arbiter`: `packml_state`, `dsr_state`, `lease(owner/role)`, `q`/`posx`/`force`/`ext_torque`, 통신 진단(`comm`), 감사 로그
  - `block_fsm` / `Assembly State DB`: `AssemblyProgress` (`order_id`, `completed_ids`, `active_block`, `interrupted_block`, `holding_block`, `db_synced`)
  - `moveit_planner`: 3D 계획 경로 미리보기, `PlanningScene` 장애물 목록 (`admin` 진단용)
- **Write (도메인별 단일 진입점)**:
  1. **작업 명령 (`block_fsm`)**: 모델 선택·주문 제출, 공정 시작/일시정지/재개, 중단 브릭 `RETRY`/`SKIP` 확정
  2. **안전·수동·제어권 명령 (`m0609_arbiter`)**: SW E-STOP, `SERVO_OFF`, `CLEAR_FAULT`, 스텝/Deadman 조그, 그리퍼 수동, `EXIT_RECOVERY`, 제어권 강제 회수 *(상위 FSM 장애 시에도 운영자가 직접 로봇을 안전 위치로 탈출 가능)*
  3. **관리자 설정 (`Admin Config`)**: `station.yaml` v2 캘리브레이션 저장, `DEV` 단위테스트 허용 토글, `assembly_rules.json`·속도 파라미터 조정

---

## 3. 모듈 간 웹 데이터 계약 요약

> 전체 JSON 스키마 및 API 엔드포인트 원본은 [docs/design/interface_spec.md](./design/interface_spec.md)에서 단일 관리합니다.

- **`MapDesign` (설계 입력)**: 24×24 보드, 최대 7층(`133 mm`), 블록(`2x2`·`3x2`·`slope`), `base_mm` 절대 높이 기준. 설계 화면은 `POST /api/plan/check`로 `assembly_planner`와 동일한 규칙을 실시간 검증합니다.
- **`AssemblyProgress` (실시간 진행)**: `holding_block`이 있으면 3D 디지털 트윈이 TCP 끝에 블록을 부착해 이동 표시하고, 배치 완료 시 `completed_ids`에 추가해 판 위에 고정합니다. `interrupted_block` 발생 시 운영자 HMI(`:8609`)에 `RETRY`/`SKIP` 확정 UI를 띄우고, 사용자 웹(`:8610`)에는 "점검 중(대기)" 단순 상태등만 표시합니다.
- **외부 `GatewayClient` 진입 경로**: 원격 개발자 클라이언트도 `:8609` HMI Gateway에서 인증·RBAC 검증을 통과한 뒤 아비터 노드(ROS 2 `/cell/arbiter/*`)로 전달됩니다.

---

## 4. 구현 현황 및 남은 웹 과제

- **구현 완료 (`m0609_monitor`, `:8609`)**:
  - 좌측 고정(3D + 실시간 통합 로그), 우측 탭(`모니터링` · `수동 제어·티칭`), 통신 진단(RTT 차트·손실률·토픽 Hz·3 LED), 2단 E-STOP(래치 + SS1), Base/TCP 스텝·키보드 조그, 일반화 `station.yaml` v2(`board_frame` 적응형), 개발/단위테스트용 REST API(`/api/gateway/*`) + `GatewayClient`.
- **보강 예정 (`:8609` HMI)**:
  - `m0609_arbiter` 독립 데몬 분리 연동 및 PackML 상태 배너·복구 절차 UI(`CLEAR_FAULT` → Deadman 조그/Safe Home → `RETRY`/`SKIP` → `EXIT_RECOVERY` → `START`).
  - `/api/stream` Read 역할별 필터링(`viewer` / `operator` / `admin`) 및 `/api/station`·`DEV` 허용의 `admin` 권한 강제.
  - `공정 운영` 탭 (`panels/process.js`) 추가.
- **구현 완료 (`src/client_web/`, `:8610`)**:
  - `block_world_game/` 설계 UI 통합(Three.js 로컬 번들링 · `POST /api/plan/check` 사전 검증 · `POST /api/orders` 주문 제출 · `POST /api/designs` 도면 저장) 및 `/watch` 실시간 3D 조립 관전 화면 제공.
