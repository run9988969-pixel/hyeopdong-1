# hyeopdong-1 문서 목차 (Documentation Index)

두산 M0609 + OnRobot RG2 기반 블록 조립 자동화 프로젝트의 설계·인터페이스·관계도·테스트 문서를 관점별로 정리한 목차입니다.

---

## 관점별 문서 구성

| 분류 | 문서 | 핵심 내용 |
|---|---|---|
| **① 시스템 구조 · 설계 근거** | [architecture.md](./architecture.md) | 전체 5계층 목표 아키텍처(To-Be v2.0), 안전·제어 원칙, 과도기 전환 안내 |
| | [adr/001-control-architecture-v2.md](./adr/001-control-architecture-v2.md) | 8개 핵심 아키텍처 의사결정 과정, 대안 비교, 두산 드라이버 실측 근거(ADR) |
| | [web_plan.md](./web_plan.md) | 작업자·관리자 HMI(`:8609`) vs 사용자 웹(`:8610`) 2분할 및 3역할 RBAC 계획 |
| **② 상세 설계 · 관계도 · 인터페이스** | [design/v2_detailed_design.md](./design/v2_detailed_design.md) | 모듈·클래스 구조도, PackML/Lease/Watchdog/비동기 시퀀스, Phase 1~5 파일 변경 맵 |
| | [design/hardware_topology.md](./design/hardware_topology.md) | 물리 장비(M0609·DRCF·E-STOP·RG2 DO/Modbus), 네트워크 포트 맵, 작업장 TF/좌표계 트리 |
| | [design/node_topology.md](./design/node_topology.md) | ROS 2 Underlay/Overlay 노드·프로세스 통신 관계도, `real` vs `virtual` 비교, DDS 격리 |
| | [design/interface_spec.md](./design/interface_spec.md) | JSON/YAML 스키마 5종, HTTP/SSE REST API 및 상태코드, 두산 `dsr_msgs2` 서비스/토픽 일람 |
| | [architecture_comparison/README.md](./architecture_comparison/README.md) | 현재 HTTP 4-프로세스 구조 vs ROS 2 네이티브 전환 구조 1:1 대칭 비교 설계 |
| | [design/ros2_migration_plan.md](./design/ros2_migration_plan.md) | 경로 B 상세 구현 계획서 (Stage R1~R4 IDL·노드·Dual-Executor·Wave 2 UI 통합 로드맵) |
| **③ 운영 · 테스트 · 개발 참고** | [unit_test_guide.md](./unit_test_guide.md) | 권장 L1~L4 테스트 피라미드, 로컬 SIL 격리, `SkillRunner` · `GatewayClient` 호환 가이드 |
| | [dev_guide.md](./dev_guide.md) | 팀원·AI 에이전트용 개발·테스트·기록 참고 메모 |
| | [../src/robot_gateway/README.md](../src/robot_gateway/README.md) | 상황별 웹 HMI 버튼 조작 흐름 및 PackML · DsrState 안전 상태 전이도 |
| **④ 실기 테스트 기록** | [tests/admin_hmi_unit_test.md](./tests/admin_hmi_unit_test.md) | 관리자 HMI · 실물 로봇 연결 단위 테스트 기록 및 로그 |

---

## 디렉터리 구조

```text
docs/
├── README.md                             # 본 목차 (전체 문서 네비게이션)
├── architecture.md                       # 시스템 5계층 아키텍처 (To-Be v2.0)
├── web_plan.md                           # 웹 2분할(:8609/:8610) · 3역할 RBAC 계획
├── unit_test_guide.md                    # 권장 테스트 피라미드(L1~L4) · SkillRunner 가이드
├── dev_guide.md                          # 개발·테스트·기록 참고 메모
├── adr/
│   └── 001-control-architecture-v2.md    # 아키텍처 의사결정 및 두산 드라이버 실측 근거
├── design/
│   ├── v2_detailed_design.md             # Phase 1~5 모듈·클래스·시퀀스 상세 설계서
│   ├── ros2_migration_plan.md            # 경로 B: ROS 2 네이티브 전환 + Wave 2 UI 상세 구현 계획서
│   ├── hardware_topology.md              # 하드웨어·배선·네트워크·좌표계(TF) 관계도
│   ├── node_topology.md                  # ROS 2 노드·프로세스·통신 관계도
│   └── interface_spec.md                 # JSON 스키마 · HTTP/SSE API · dsr_msgs2 명세
├── architecture_comparison/              # 현재 HTTP vs ROS 2 네이티브 1:1 대칭 아키텍처 비교
│   ├── README.md
│   ├── current_http/
│   └── ros2_native/
└── tests/
    ├── admin_hmi_unit_test.md            # 실기 단위 테스트 기록
    └── logs/                             # 측정 로그 보관
```
