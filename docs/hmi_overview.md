# HMI (m0609_monitor) 개요 — 임시 발표용

> **목적**: 운영자 HMI(m0609_monitor)의 설계·인터페이스·시나리오를 발표용으로 정리한다.
> **기준 상태**: 브랜치 `feat/group-bc-state-authority` (코드 대조 검증 완료).
> **성격**: 코드 검증 기반 개요 — 미확정 항목은「구현 시 확인」으로 표시.
> **관련 문서**: [인터페이스 명세](./design/interface_spec.md) · [아키텍처](./architecture.md) · [보류 메모](./design/pending_work_notes.md)

---

## 1. HMI란 — 위치와 대상

**M0609 + RG2 로봇 셀의 관제·운영 화면**이다. 두 가지 UI를 제공한다.

| UI | 기술 | 용도 |
|---|---|---|
| **데스크톱 모니터** | PyQt5 + VTK 3D (`panels/`, `layers/`, `scene/`) | 로컬 개발·모니터링 |
| **웹 HMI** | 브라우저 + HTTP/SSE (`web_server.py :8609`, `web_static/`) | 운영자·팀원 관제 (주력) |

- **대상**: 팀원·운영자·관리자 **전용 관제 화면**. 외부 고객은 별도 `:8610`(client_web)으로 분리(`rbac.py` 독스트링).
- **실행 모드** (`web_server.py` argparse):
  - `monitor` — 데스크톱 모니터
  - `monitor --web` — 웹 **읽기 전용** (제어 API는 403, `--enable-control` 없음)
  - `monitor --web --enable-control` — 웹 + **제어 활성화** (PIN·E-STOP·수동제어·티칭)
  - `monitor --web --host 0.0.0.0` — 같은 네트워크 다른 기기 접근
  - `monitor --demo` — 로봇 없이 예시 데이터

---

## 2. 아키텍처 — 데이터·명령 흐름

```
[ROS 2 드라이버/아비터/FSM]
   │ 구독·폴링 (읽기)                      ▲ 쓰기 (명령)
   ▼                                       │
RosSource ──► Store ──► Hub ──► SSE ──► 브라우저 (읽기 전용)
                          ▲
                          │ POST (제어)
브라우저 ──► HTTP :8609 ──► ControlGate (PIN/RBAC 검증) ──► CommandClient ──► 아비터/게이트웨이
```

| 컴포넌트 | 파일 | 역할 |
|---|---|---|
| HTTP 서버 | `web_server.py` | `:8609` 진입점, 라우팅, SSE |
| 상태 허브 | `web/hub.py` | 스냅샷 직렬화·SSE 팬아웃·기록·station.yaml |
| **상태 권한 해석기** | `core/cell_state.py` | **단일 해석기** — SSE `cell_state` 생성 (프론트는 이 출력만 소비) |
| ROS 읽기 | `core/ros_source.py` | 토픽 구독·서비스 폴링 → Store |
| ROS 쓰기 | `core/command_client.py` | 아비터/게이트웨이 명령 호출 |
| 인증·제어권 | `core/control_gate.py` | PIN/RBAC 인증 + 단일 LeaseManager 통합 |
| RBAC 정책 | `core/rbac.py` | 역할별 Read 필드 필터링 |
| FSM 브리지 | `web/fsm_bridge.py` | `/cell/fsm/*` 토픽·서비스·액션 클라이언트 |

**설계 원칙**: 읽기(SSE 스트림)와 쓰기(POST 명령)가 **명확히 분리**되며, 쓰기는 항상 `ControlGate` 인증 + `LeaseManager` 단일 제어권을 통과한다.

---

## 3. 인터페이스

### 3.1 HTTP `:8609`

**GET (읽기)** — `web_server.py:89-128`

| 엔드포인트 | 내용 |
|---|---|
| `/api/stream` | **SSE 실시간 스트림** (Hub 팬아웃, `LOOP_HZ=20`·`SEND_HZ=10`, 최대 16 스트림) |
| `/api/me` | 현재 역할·제어권 상태 |
| `/api/state` | 전체 상태 스냅샷 |
| `/api/station` | 스테이션 설정 (station.yaml) |
| `/api/process/status` | 공정(FSM) 상태 |
| `/api/audit` | 감사 로그 (관리자 전용) |

**POST (쓰기)** — 모듈별 라우터

| 모듈 | 엔드포인트 |
|---|---|
| `routes_arbiter` | `/api/lease/acquire·renew·release`, `/api/transition`, `/api/admin/dev_mode` |
| `routes_gateway` | `/api/auto/acquire·release`, `/api/gateway/*` (모션 프리미티브) |
| `routes_manual` | `/api/estop`, `/api/estop/clear`, `/api/manual/servo_off`, `/api/manual/*` (조그·reset_safety), `/api/demo/resume` |
| `routes_process` | `/api/process/orders·start·pause·cancel·delete·prune·brick_decision·confirm_pickup` |
| `routes_station` | `/api/record/start·stop·memo`, `/api/control/acquire·release·heartbeat`, `/api/station`, `/api/station/reload` |

### 3.2 ROS 2 참여

| 방향 | 인터페이스 |
|---|---|
| **구독 (읽기)** | `/dsr01/joint_states`, `/dsr01/error`, `/dsr01/robot_disconnection`, `/cell/fsm/status` (TRANSIENT_LOCAL 0-ms 캐시), `/cell/arbiter/status` |
| **외력 (RT 토픽)** | `/rt_topic/external_tcp_force`·`external_joint_torque` 구독 (`dsr_controller2`의 `use_rt_topic_pub: true` 필요). 2 s 무수신 시 서비스 폴링으로 자동 폴백 |
| **서비스 폴링** | `GetRobotState`(2Hz)·`GetCurrentPosx`·`GetRobotMode` 등 + RT 폴백 시 `GetToolForce`·`GetExternalTorque` (`ros_source.py`) |
| **FSM 호출** | `/cell/fsm/*` 서비스·액션 (`fsm_bridge.py` — `call_async`/`send_goal_async`만 사용, `spin_until_future_complete` 금지) |
| **아비터 연결** | `--use-ros2-arbiter` (ROS 2 네이티브, `cell_bringup.launch.py` 기본) |

### 3.3 RBAC (3역할 + DEV)

`rbac.py` — 역할: `viewer` / `operator` / `dev` / `admin`

| 항목 | viewer | operator | dev | admin |
|---|---|---|---|---|
| 로봇 텔레메트리 (force·torque·reach·comm·events) | ○ | ○ | ○ | ○ |
| 민감 정보 (audit·programs·node_events·planning_scene) | ✕ | ✕ | ✕ | ○ |
| 모든 쓰기 제어 (Write) | ✕ | PIN 필요 | PIN 필요 | PIN 필요 |

- **PIN**: 작업자·관리자(비상회수)·DEV — `ControlGate`가 인증, 통과 시 공유 `LeaseManager`가 단일 토큰 발급 (단일 토큰 원칙).
- PIN은 런타임 지정(`--pin`/`--admin-pin`/`--dev-pin`), 기본값은 무작위 4자리, 관리자 PIN은 작업자 PIN에서 파생. 구성 예시 값(작업자 `1234`·관리자 `91234`)은「구현 시 확인」.

---

## 4. 주요 시나리오

| 시나리오 | 경로 | 핵심 동작 |
|---|---|---|
| **모니터링** | SSE `/api/stream` | 관절·TCP·힘·토크·도달·안전·노드 상태 실시간 표시 |
| **수동 제어 (조그)** | `/api/manual/*` | Hold-to-Run 스텝 조그, 서보 차단, 안전 리셋 — `gate.verify` 필요 |
| **비상 정지 (E-STOP)** | `/api/estop` | **ISO 13850 "정지는 상시 가능"** — Lease와 무관하게 항상 허용. 해제(`/api/estop/clear`)는 PIN 필요 |
| **제어권 (Lease)** | `/api/lease/*`, `/api/auto/*` | acquire·renew·release, AUTO 권한 — 단일 LeaseManager 통합 |
| **공정 관리** | `/api/process/*` | 주문 목록·시작·일시정지·취소·중단 블록 판단·수거 확인 |
| **티칭** | `panels/teach.py` | 현재 TCP 클릭 캡처 → 판 기준점(3점/4점) → station.yaml 저장 |
| **기록** | `/api/record/*` | 기록 시작·정지·메모 (`recorder.py`) |
| **관리** | `/api/admin/dev_mode`, `/api/audit` | DEV 모드 전환, 감사 로그 (관리자 전용) |

---

## 5. 상태 권한 — cell_state.py (현재 브랜치 신규)

- **단일 해석기(순수·무상태)**: `derive_cell_state()`가 4개 입력 딕셔너리를 읽어 SSE 페이로드에 `cell_state`를 탑재. 프론트(`app.js`/`safety.js`/`process.js`)는 **이 출력만 소비** (구 `status_model.js` 분류 로직 대체).
- **원칙**: 동일 입력 → 동일 출력 (parity 테스트 가능). 불변 티어 문구/구조는 구 분류기 따라 parity 유지.
- **핵심 상수**: `ACTIVE_FSM`(진행 중 상태 집합), `check_start_preflight()`(`/api/process/start`의 lease 반납 선행 검사 단일 구현).
- 테스트: `test/test_cell_state.py` (+parity 픽스처).

---

## 6. 보안 설계

| 항목 | 내용 |
|---|---|
| 기본 바인딩 | `127.0.0.1` (루프백) — `--host 0.0.0.0` 시에만 네트워크 노출 |
| 인증 | PIN + RBAC (`ControlGate`), 단일 토큰 원칙 |
| 쓰기 통제 | 모든 POST는 `gate.verify` + Lease 통과 필수 |
| E-STOP 예외 | 정지는 Lease 무관 항상 허용 (ISO 13850) |
| CSRF 방어 | `X-Monitor:1` 헤더 검증 (`web_server.do_POST` 업스트림) |
| 제어권 자동 반납 | `--control-timeout` (기본 300초) — 브라우저 끊김 시 자동 반납 |
| 읽기 전용 가드 | `--enable-control` 비활성 시 쓰기 403 (`!gate.enabled`) |

---

## 7. 발표 시 유의 (현재 브랜치 vs 팀 main / 미확정)

1. **아비터는 ROS 2 네이티브 노드** — `:8608` HTTP는 폐기됨. `cell_bringup.launch.py`가 `--use-ros2-arbiter`로 실행.
2. **3D 뷰는 HMI 자체 보유** — `scene/view.py`·`layers/robot_model.py`·`web_static/vendor/three.module.min.js`(OrbitControls). 팀 main의 client_web 3D 관전(`watch3d.js`)과는 **별개** — 혼동 주의.
3. **PIN 구성 값** — 작업자 `1234`·관리자 `91234`는 런타임 구성 값, 기본값은 무작위. 「구현 시 확인」.
4. **데스크톱(PyQt5) vs 웹 동시 지원** — 발표는 웹 HMI 기준, 데스크톱은 보조.

---

*작성: 2026-12-18 세션 (코드 대조 검증). 임시 발표용 초안 — 피드백 후 확정.*