# [현재 구조] 01. 프로세스·모듈 아키텍처 및 연결 관계

> 기준: 현재 `main` 브랜치 구현 (`src/robot_gateway`, `src/m0609_monitor`, `src/assembly_planner`, `src/block_control`) + Wave 2 예정 (`client_web :8610`, HMI `공정` 탭)

---

## 1. 설계 원칙

1. **단일 ROS 2 제어 경계**: 로봇 쓰기 명령은 오직 `m0609_arbiter(:8608)` 한 프로세스에서만 ROS 2(`/dsr01/*`)로 나갑니다.
2. **4-프로세스 책임 분리**:
   - 안전·드라이버(`arbiter :8608`) / 운영자 HMI(`monitor :8609`) / 조립 공정(`block_fsm :8612`) / 고객 웹(`client_web :8610`)을 독립 프로세스로 분리해, 공정 로직 장애가 비상정지·모니터링을 무너뜨리지 않게 합니다.
3. **라이브러리 우선(Library-First)**: 상태가 없는 계산 모듈(`assembly_planner`, `SafeZTransport`)은 별도 데몬을 띄우지 않고 `block_fsm`이 Python `import`로 인프로세스 호출합니다.
4. **외부/내부 포트 격리**:
   - LAN 공개(`0.0.0.0`): `:8609` (RBAC 인증), `:8610` (주문 제출/관전 전용, 제어권 없음)
   - 루프백 전용(`127.0.0.1`): `:8608` (Arbiter), `:8612` (BlockFSM)

---

## 2. 프로세스 및 연결 토폴로지

```mermaid
flowchart TB
    subgraph External["외부 / 브라우저 / 개발자 CLI"]
        OP["운영자 · 관리자 브라우저"]
        CUST["고객 브라우저 (Wave 2)"]
        CLI["개발자 CLI\n(ros2 run block_control skill_test)"]
    end

    subgraph WebEdge["외부 공개 웹 경계 (0.0.0.0)"]
        MON["m0609_monitor (:8609)\nWeb HMI · RBAC · 3D 뷰\nroutes_arbiter / manual / gateway / station / process"]
        CWEB["client_web (:8610, Wave 2)\n도면 에디터 · 주문 제출 · 관전"]
    end

    subgraph InternalEngines["로컬 전용 내부 엔진 (127.0.0.1)"]
        FSM["block_fsm (:8612)\nfsm_server.py + BlockFSM(11상태)"]
        ARB["m0609_arbiter (:8608)\narbiter_server.py + RobotGateway\nPackML · Lease · Watchdog · PathSafety"]
    end

    subgraph InProc["block_fsm 인프로세스 라이브러리 & 저장소"]
        AP["assembly_planner (import)\n6대 규칙 검증 · 순서/파지 계획"]
        SK["GatewaySkills + SafeZTransport (import)\n2단 RG2 AABB 충돌검사 · 5스킬"]
        DB[("SQLite WAL\nstate_db.py")]
        CFG[("config/assembly_rules.json\nconfig/station.yaml")]
    end

    subgraph ROS2Layer["ROS 2 Jazzy (DDS /dsr01/*)"]
        BR["m0609_rg2_bringup\nDSR Driver + RG2 Gripper Node"]
        HW["실물/가상 Doosan M0609\n192.168.1.100:12345 · Modbus:502"]
    end

    OP -->|"HTTP/SSE :8609 (PIN RBAC)"| MON
    CUST -->|"HTTP :8610 (읽기+주문만)"| CWEB
    CLI -->|"HTTP DEV Lease (/api/gateway/*)"| MON
    CLI -.->|"로컬 직접 연결 옵션 (:8608)"| ARB

    MON -->|"HTTP :8608 (HMI_MANUAL / E-STOP / 전이)"| ARB
    MON -->|"HTTP :8612 (공정 탭 프록시, Wave 2)"| FSM
    CWEB -->|"HTTP :8612 (POST /api/orders QUEUED)"| FSM
    CWEB -.->|"import (도면 규칙 검증)"| AP

    FSM -->|"HTTP :8608 (AUTO Lease · 모션 · 5Hz 감시)"| ARB
    FSM --> AP
    FSM --> SK
    FSM --> DB
    AP --> CFG
    SK --> CFG

    ARB -->|"ROS 2 Service/Topic (/dsr01/*)"| BR
    BR -->|"상태 토픽 (/dsr01/joint_states, error, rg2)"| MON
    BR <-->|"DRCF TCP / Modbus TCP"| HW
```

---

## 3. 프로세스·포트·권한 매핑표

| 프로세스 | 바인딩 | 소유 패키지 | 역할 | 로봇 제어 권한(Lease) |
|---|---|---|---|---|
| `m0609_arbiter` | `127.0.0.1:8608` | `src/robot_gateway` | 안전 관문, PackML, 단일 Lease 발급·검증, ROS 2 드라이버 실행 | **권한 발급자 (Authority)** |
| `m0609_monitor` | `0.0.0.0:8609` | `src/m0609_monitor` | 실시간 3D 모니터링(20Hz SSE), RBAC 로그인, 수동 조그, 비상 복구, 좌표 티칭, 공정 탭 | `HMI_MANUAL` (사용자 PIN 인증 후), `DEV` 프록시 |
| `block_fsm` | `127.0.0.1:8612` | `src/block_control` | 주문 큐, SQLite WAL 영속화, 11상태 공정 실행, `assembly_planner`·`SafeZTransport`·`GatewaySkills` 호스팅 | `AUTO` (주문 실행 중에만 획득, 일시정지/종료 시 즉시 반납) |
| `client_web` *(Wave 2)* | `0.0.0.0:8610` | `src/client_web` | 고객 도면 제작, 서버 규칙 검증, 주문 제출(`QUEUED` 전용), 조립 관전 | **없음 (제어 API 비노출)** |
| `skill_test` *(온디맨드 CLI)* | 클라이언트 | `src/block_control` | 개발자·팀원 단위 테스트 CLI (`--mock` 또는 `:8609` 경유) | `DEV` (`dev_session()` TTL 자동 갱신·반납) |

---

## 4. 패키지 간 코드 의존성 (실제 구현 기준)

```text
config/assembly_rules.json ◄──┬── assembly_planner (mtime 자동 리로드)
config/station.yaml        ◄──┴── block_control.station_loader (mtime 자동 리로드)

robot_gateway (독립, 외부 패키지 의존 없음)
  ▲
  ├── m0609_monitor (ArbiterProxy + ROS 2 상태 구독)
  └── block_control (GatewayClient + BoardTransform)
        ▲
        └── assembly_planner (직접 Python import)
```

- **역의존 없음**: `robot_gateway`는 `block_control`이나 `assembly_planner`를 전혀 모릅니다.
- **단일 제어 클라이언트**: `GatewayClient`(`robot_gateway/http_client.py`)를 `skill_test_cli.py`(단위테스트)와 `block_fsm.py`(자동 공정)가 공통으로 사용합니다.
