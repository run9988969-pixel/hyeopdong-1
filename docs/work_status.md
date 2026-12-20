# 작업 현황 (완료 · 진행 · 보류) — 단일 진입점

> 갱신: 2026-12-20 · 기준 `main` `e023e8a` 이후
> 계획·기록 문서가 흩어져 헷갈리지 않도록 **상태는 이 문서 한 곳**에서 본다. 완료된 계획서는 [archive/](./archive/)로 옮겼고, 아직 열려 있는 항목의 상세 근거만 `design/`에 남겼다.

## 1. 완료 (상세: `archive/`)

| 묶음 | 내용 | 기록 |
|---|---|---|
| ROS 2 네이티브 전환 | 아비터·FSM·station_tf·lifecycle 노드화, 내부 HTTP(`:8608`/`:8612`) 폐기, `hyeopdong_interfaces` 19종 | [ros2_migration_plan](./archive/ros2_migration_plan.md) |
| Group A (상태 무관 선행 수정) | B1·B3·B5·B9·B10·B2 일부, 경량 관측성 | [group_a plan](./archive/group_a_non_state_implementation_plan.md) |
| Group B/C (상태·제어권 통합) | S1 E-STOP↔Lease 분리, S2 Pre-flight/TOCTOU, S3 PackML×Lease, S4 `cell_state` 단일 해석기, S5 협조적 일시정지 | [spec v3](./archive/group_bc_state_and_authority_plan.md) · [실행 계획](./archive/group_bc_revised_execution_plan.md) · [구현 기록](./archive/group_bc_implementation_record.md) |
| 결함 후속 P0·P1·P2(명확) | W1~W5·W8~W10 | [defect_followup §5](./design/group_bc_defect_followup_plan.md) |
| 힘 제어 프리미티브 · 스킬 이식 | 실기 조립 스킬(`script`/`gateway` 모드) | [force_primitives plan](./archive/force_primitives_and_skill_migration_plan.md) |
| Mock/SIL 물리력 주입 | `--physics-mock`, SIL E2E 테스트 | [mock_sil_implementation_plan](./archive/mock_sil_implementation_plan.md) |
| 외력 RT 토픽 직결 | `/rt_topic/external_*` 구독 + 폴링 폴백 (`b2d4f17`) | [interface_spec §3.1](./design/interface_spec.md) |
| 사용자 웹 도면 저장 | `:8610 POST /api/designs` (`a601376`) | [interface_spec §2.3](./design/interface_spec.md) |
| HMI E-STOP 분리 · 3D minDistance · jog 감사 로그 | `b2d4f17` | — |
| 문서 정합화 | 실행·환경 문서 ↔ 구현, 인터페이스 19종·RT·포트 현행화 | [docs_runtime_sync_plan](./archive/docs_runtime_sync_plan.md) |

## 2. 진행/대기 (열린 항목)

| ID | 항목 | 상태 | 상세 |
|---|---|---|---|
| **S-FIX** | **4계층 상태 경계 · 세션 재기동 · 실사용 시나리오 결함 9건 정합화** (E-STOP 복구 후 이어하기 잠금, 재기동 시 `WAITING_PICKUP` 증발·`Ctrl+C` 중단 은폐·이전 세션 `PAUSED` 확인, `script_skills` 일시정지 안전화) | **계획 수립 완료** (제출 정리 후 착수) | [state_session_scenario_fix_plan](./design/state_session_scenario_fix_plan.md) |
| W6 | `cell_state` gates 보강(자문 설계 철학 결정 — S-FIX Phase 1과 통합) | 합의 필요 | [defect_followup §W6](./design/group_bc_defect_followup_plan.md) |
| W7 | Pre-flight fail-closed 여부 | 합의 필요 | 〃 §W7 |
| W11 | 그리퍼 임계값 통일(-0.35 vs 0.25) | **실기 3종 실측 대기** (실측 전 코드 변경 금지) | 〃 §W11 |
| E1·C1~C4 | MockBackend E2E 4건, 검증 공백 | 미착수 | 〃 §3 |
| N1 | **실시간 로그 상세화**: 이동 목표 좌표, 명령 주체(FSM/수동 제어권자) | 설계 합의 필요 (발표 후 우선) | [pending N1](./design/pending_work_notes.md) |
| N2 | E2E 검증 미완(이월) | 미착수 | 〃 N2 |
| N3 | 아키텍처 단순화 Stage 1: **레거시 HTTP 코드 제거**(`arbiter_server.py`, `fsm_server.py`, `http_client.py`, `arbiter_proxy.py`, PyQt5) | 방향 확정, 미실행 — 아래 §3 주의 | 〃 N3 |
| N4 | `station.yaml` 좌표 교시 후속(점 메타/z 확인) | 사용자 확인 대기 | 〃 N4 |
| N5 | 정지 원인 정의 + 로그/UI 가시성 | 설계 합의 필요 | 〃 N5 · [stop_recovery_scenarios](./design/stop_recovery_scenarios.md) |
| N6/N7 | `state_db.py` ↔ `db/hyeopdong_db` 통합 방향, 발표 PDF 대조 후속 | 아키텍처 결정 필요 | 〃 N6·N7 |
| N8 | 외력 읽기 경로 정리(RT 토픽 적용으로 일부 해소) | 잔여: 단일 릴레이 불필요 결론 반영 | 〃 N8 |
| — | 수동 조그 신뢰성·안전정지 복구 설계 | 설계 합의 대기 | [manual_jog_estop_recovery_design](./design/manual_jog_estop_recovery_design.md) |
| — | 메인 PC 반영: `git pull` 후 `hyeopdong_interfaces` 재빌드 | 배포 시 1회 | [operations.md](./operations.md) |

## 3. 레거시 코드 제거(N3)가 아직 남은 이유

문서·`legacy/` 디렉터리·HTTP 비교 문서는 삭제했지만, **코드의 HTTP 계층은 아직 살아 있고 다른 곳이 의존**한다:

- `arbiter_node.py`가 `arbiter_server.py`의 `ARM_JOINTS`, `ErrorLogWriter`, `_rec_dict`를 import
- `skill_test_cli.py`, `test_ros2_fullstack_e2e.py`가 `http_client.GatewayClient` 사용 (원격 `:8609` 단위테스트 경로)
- `test_arbiter.py`, `test_block_fsm.py`가 `ArbiterServer`/`FsmHTTPServer`를 직접 테스트
- `command_client.py`의 `--arbiter-url`(`RemoteGatewayProxy`) 분기

제거 순서(제안): ① 공용 유틸(`ErrorLogWriter` 등)을 별도 모듈로 분리 → ② `fsm_server`/`arbiter_server`와 해당 테스트·`setup.py` 엔트리 삭제 → ③ `--arbiter-url` 분기 삭제 → ④ `GatewayClient`는 원격 테스트용이라 유지 여부 결정. 별도 커밋·테스트 통과 확인 후 진행.

## 4. 문서 지도

- 현행 구조/인터페이스: [design/node_topology.md](./design/node_topology.md) · [design/interface_spec.md](./design/interface_spec.md) (§4 = 노드별 발행·구독·서버·클라이언트) · [architecture_detail/](./architecture_detail/)
- 실행·환경: [../README.md](../README.md) · [operations.md](./operations.md)
- 이력: [archive/](./archive/) · [adr/](./adr/)
