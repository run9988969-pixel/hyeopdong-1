# hyeopdong-1 문서 목차 (Documentation Index)

두산 M0609 + OnRobot RG2 기반 블록 조립 자동화 프로젝트 문서. **작업 상태는 [work_status.md](./work_status.md) 한 곳**에서 본다.

## 먼저 볼 문서

| 목적 | 문서 |
|---|---|
| 지금 뭐가 끝났고 뭐가 남았나 | [work_status.md](./work_status.md) |
| 빌드·실행·테스트 | [../README.md](../README.md) |
| 메인 PC 기동·RT 외력 설정·장애 대처 | [operations.md](./operations.md) |
| 노드별 발행·구독·서버·클라이언트 | [design/interface_spec.md §4](./design/interface_spec.md) (§4.4 노드간 통신 맵) |

## 관점별 문서

| 분류 | 문서 | 핵심 내용 |
|---|---|---|
| **① 구조 · 근거** | [architecture.md](./architecture.md) | 5계층 아키텍처, 안전·제어 원칙 |
| | [adr/001-control-architecture-v2.md](./adr/001-control-architecture-v2.md) | 핵심 의사결정, 두산 드라이버 실측 근거 |
| | [web_plan.md](./web_plan.md) | 운영 HMI(`:8609`) vs 사용자 웹(`:8610`), RBAC |
| | [architecture_detail/](./architecture_detail/) | ROS 2 노드 토폴로지 · 런타임 시퀀스 · 상태 다이어그램 |
| **② 설계 · 인터페이스** | [design/node_topology.md](./design/node_topology.md) | 노드·프로세스 관계도 (현행) |
| | [design/interface_spec.md](./design/interface_spec.md) | JSON/YAML 스키마, `:8609`/`:8610` API, `dsr_msgs2`, `hyeopdong_interfaces` 19종, State DB |
| | [design/hardware_topology.md](./design/hardware_topology.md) | 장비·배선·네트워크·TF |
| | [design/v2_detailed_design.md](./design/v2_detailed_design.md) | PackML/Lease/Watchdog 상세 설계 (전송 계층은 ROS 2로 대체됨) |
| | [design/stop_recovery_scenarios.md](./design/stop_recovery_scenarios.md) · [design/mock_sil_design.md](./design/mock_sil_design.md) | 정지/복구 시나리오, SIL 설계 |
| | [hmi_overview.md](./hmi_overview.md) | 운영 HMI 구조·모드·RBAC |
| **③ 열린 작업 근거** | [design/pending_work_notes.md](./design/pending_work_notes.md) · [design/group_bc_defect_followup_plan.md](./design/group_bc_defect_followup_plan.md) · [design/manual_jog_estop_recovery_design.md](./design/manual_jog_estop_recovery_design.md) | 진행/대기 항목 상세 (상태는 work_status) |
| **④ 운영 · 테스트** | [unit_test_guide.md](./unit_test_guide.md) · [guides/skill_unit_testing_guide.md](./guides/skill_unit_testing_guide.md) · [dev_guide.md](./dev_guide.md) | 테스트 피라미드, 스킬 단위테스트, 기술 스택·저장 경로 |
| | [tests/admin_hmi_unit_test.md](./tests/admin_hmi_unit_test.md) · [evidence/](./evidence/) | 실기 테스트 기록·증거 |
| **⑤ 이력** | [archive/](./archive/) | 완료된 계획·구현 기록·인계 문서 (읽기 전용) |

## 디렉터리 구조

```text
docs/
├── README.md · work_status.md · operations.md · architecture.md · web_plan.md · hmi_overview.md
├── unit_test_guide.md · dev_guide.md
├── adr/              # 의사결정 기록
├── architecture_detail/  # ROS 2 노드·런타임·상태 다이어그램
├── design/           # 현행 설계·인터페이스 + 열린 작업 근거
├── archive/          # 완료된 계획·기록
├── guides/ · diagrams/ · evidence/ · tests/ · videos/
```
