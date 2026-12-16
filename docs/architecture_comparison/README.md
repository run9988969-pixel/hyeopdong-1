# 아키텍처 비교: 현재 HTTP 기반 구조 vs ROS 2 네이티브 전환 구조

> 작성일: 2026-12-16  
> 기준 저장소: `hyeopdong-1` (`main` @ `ce13f67`, Doosan M0609 + OnRobot RG2 블록 조립 셀)

이 디렉터리는 현재 구현된 **4-프로세스 HTTP + 단일 ROS 2 경계 아키텍처**(`current_http/`)와, 동일 기능을 **ROS 2 네이티브 노드·토픽·서비스·액션 중심으로 전환했을 때의 아키텍처**(`ros2_native/`)를 1:1 대칭 구조로 비교하기 위한 문서 모음입니다.

---

## 문서 목차 (1:1 대칭 비교)

| 주제 | 현재 구조 (`current_http/`) | ROS 2 전환 구조 (`ros2_native/`) |
|---|---|---|
| 1. 노드·프로세스 아키텍처 및 연결 관계 | [01_topology_and_connections.md](./current_http/01_topology_and_connections.md) | [01_topology_and_connections.md](./ros2_native/01_topology_and_connections.md) |
| 2. 실행 동작 흐름 및 예시 인터페이스 | [02_runtime_and_interfaces.md](./current_http/02_runtime_and_interfaces.md) | [02_runtime_and_interfaces.md](./ros2_native/02_runtime_and_interfaces.md) |
| 3. 상태 전이 다이어그램 | [03_state_diagrams.md](./current_http/03_state_diagrams.md) | [03_state_diagrams.md](./ros2_native/03_state_diagrams.md) |
| 4. 경로 B 구체 구현 계획 (Stage R1~R4) | — | [ros2_migration_plan.md](../design/ros2_migration_plan.md) |

---

## 핵심 아키텍처 비교 요약

| 비교 항목 | 현재 구조 (`current_http/`) | ROS 2 네이티브 전환 구조 (`ros2_native/`) |
|---|---|---|
| **ROS 2 통신 경계** | `m0609_arbiter(:8608)`와 `m0609_monitor(:8609)` 상태 구독에만 한정 (제어 명령은 `arbiter` 단일 출구) | `arbiter_node`, `block_fsm_node`, `assembly_planner_node`(선택), `web_bridge_node` 모두가 DDS 참여 |
| **프로세스 간 프로토콜** | 로컬 HTTP/1.1 JSON (`127.0.0.1:8608`, `:8612`) + 브라우저 SSE(`/api/stream`) | DDS Topic / Service / Action + 브라우저용 Web Bridge(`:8609`, `:8610`) |
| **인터페이스 스키마 관리** | Python `dataclass`/JSON 딕셔너리 + `ABC` (`AssemblySkills`, `TransportPlanner`) | 별도 `hyeopdong_interfaces` 패키지 (`.msg`, `.srv`, `.action` IDL 컴파일 필수) |
| **장기 모션 실행·취소** | 동기 HTTP 호출(60s 타임아웃) + 별도 `/command/estop` 즉시 중단 | ROS 2 Action (`SendGoal` / `Feedback` / `CancelGoal`)으로 진행률·취소·선점 네이티브 지원 |
| **노드 수명주기 관리** | OS 프로세스 단위 기동/재시작 + `/health` 확인 | ROS 2 `LifecycleNode` (`Unconfigured → Inactive → Active → Finalized`) + `launch` 연동 |
| **제어권(Lease)·RBAC** | Arbiter 단일 `LeaseManager` + Monitor PIN RBAC (HTTP 헤더/토큰 기반 명확한 인증) | DDS에는 기본 앱-레벨 RBAC/Lease 없음 → `arbiter_node` 내부에 동일한 Lease 토큰 검증 유지 필요 |
| **웹 브라우저 연동** | `m0609_monitor(:8609)` · `client_web(:8610)`가 내부 HTTP API를 그대로 프록시 | 브라우저가 DDS를 직접 못 쓰므로 **웹 브리지 노드(`:8609`, `:8610`)는 여전히 필수** |
| **원격/로컬 단위 테스트** | `GatewayClient(HTTP)` 하나로 LAN 원격·로컬·Mock 동일 실행 (ROS 환경 없이도 가능) | 실기 격리를 위해 내부 DDS는 `LOCALHOST` 잠금 → 원격 테스트는 동일하게 `:8609` HTTP RBAC 경유, 호스트 로컬에서만 `ros2 action/service` 직접 호출 |
| **관측성 · 표준 도구** | `curl`, 브라우저 DevTools, JSONL 감사 로그, SQLite | `ros2 topic/service/action`, `ros2 bag`, `rqt_graph`, Foxglove/RViz2 네이티브 연동 |
| **확장성 (MoveIt·비전·센서)** | 대용량 3D 포인트클라우드/TF2 연동 시 별도 ROS 래퍼 필요 | TF2, MoveIt 2, 카메라/비전 노드, BehaviorTree.CPP 등과 표준 토픽/액션으로 즉시 결합 |

---

## 전환 시 변경 범위와 유지되는 자산

ROS 2 네이티브 구조로 전환하더라도 **도메인 로직 대부분은 순수 Python 코어 그대로 재사용**되며, 주로 **통신 껍데기(Transport/Adapter 계층)**가 바뀝니다.

| 계층 | 유지 (재사용 가능) | 신규 작성 / 교체 필요 |
|---|---|---|
| **규칙·계획 코어** | `assembly_planner` (`rules/`, `geometry.py`, `planner.py`, `assembly_rules.json`) | 필요 시 ROS Service 래퍼 노드 추가 (또는 `block_fsm_node`가 그대로 `import`) |
| **안전·상태 코어** | `PackMLMachine`, `LeaseManager`, `Watchdog`, `PathSafety`, `DoosanBackend` | `arbiter_server.py`(HTTP) → `arbiter_node.py`(Lifecycle + Service/Action/Topic) |
| **공정·스킬 코어** | `StateDB`(SQLite), `StationLoader`, `SafeZTransport`, `GatewaySkills` 내부 시퀀스 | `GatewayAdapter`(HTTP) → `Ros2GatewayAdapter`(Action/Service Client), `fsm_server.py` → `block_fsm_node.py` |
| **인터페이스 정의** | — | 신규 패키지 `src/hyeopdong_interfaces/` (`.msg`, `.srv`, `.action` — `SetForceControl`/`SetGripper` 서비스 포함) |
| **웹 UI 계층** | `m0609_monitor/web_static/`, `client_web` 프론트엔드 | `routes_*.py`의 백엔드 호출을 HTTP 프록시 → ROS 2 Service/Action 클라이언트로 교체 |
| **단위 테스트 CLI** | `skill_test_cli.py`의 시나리오·파라미터 | `GatewayClient(HTTP)` → `rclpy` Action/Service 클라이언트 (또는 웹 브리지 경유 유지) |
