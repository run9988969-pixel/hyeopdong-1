# 개발 · 테스트 · 기록 참고 메모 (팀원 · AI 에이전트용)

> 이 문서는 작업 방식을 강제하는 규약이 아니라, 각자 모듈을 개발할 때 **단위 테스트 · 트러블슈팅 · 발표 자료 확보 · 통합**을 수월하게 하기 위해 염두에 두면 좋은 방향을 약식으로 정리한 메모입니다. 구체적인 구현·기록 방식은 각자 편한 방법을 선택합니다.

- **단위 테스트가 쉬운 경계 유지**: 실물 로봇이나 다른 팀원 모듈이 없어도 내 모듈의 핵심 로직을 단독으로 돌려볼 수 있게(예: Mock, 샘플 JSON, 설정 파일 분리) 구조를 잡아 두면 테스트와 디버깅이 빨라집니다.
- **트러블슈팅 · 발표 근거 염두에 두기**: 개발·실험 중 마주친 문제, 원인 분석, 전후 수치, 테스트 결과나 HMI 기록 로그 등을 각자 편한 형태로 남겨 두면 추후 트러블슈팅과 발표 자료 정리에 바로 활용할 수 있습니다.
- **모듈 경계와 계약 참고**: 전체 구조와 입출력 데이터 형식은 [architecture.md](./architecture.md)를 기준으로 맞추되, 경계 스키마 변경이 필요하면 팀원과 먼저 공유합니다.
- **실물 로봇 안전**: 로봇에 직접 쓰기 명령을 보내는 경로는 `robot_gateway`를 경유하는 방향을 지향합니다.
- **스킬 단위테스트 · 고난도 Fixture 테스트**: 파지·이동·결합·재파지 개별 테스트와 `GatewayClient` 실험 템플릿은 [guides/skill_unit_testing_guide.md](./guides/skill_unit_testing_guide.md)를 참고합니다.

---

## 기술 스택 · 사용 라이브러리 요약

외부 대형 서버(PostgreSQL, Redis, FastAPI, React 등) 없이 **ROS 2 Jazzy + Python 표준 라이브러리 + 경량 수치/3D 라이브러리**로 구성되어 있습니다.

| 구분 | 구성 요소 / 라이브러리 | 용도 |
|---|---|---|
| **DB · 영속 저장** | `sqlite3` (SQLite3 WAL, Python 내장) | 주문(`orders`) · 블록별 단계(`order_steps`) · 중단 복구 상태 영속화 |
| **설정 · 로그** | `PyYAML` (`python3-yaml`), JSON / JSONL | `station.yaml`, `assembly_rules.json`, 감사/에러 로그 |
| **ROS 2 미들웨어** | `rclpy`, `lifecycle_msgs`, `action_msgs`, `tf2_ros`, `geometry_msgs`, `sensor_msgs`, `launch` / `launch_ros` | Lifecycle 노드, Action/Service/Topic, `/tf_static`, 통합 런치 |
| **커스텀 IDL** | `rosidl_default_generators` / `rosidl_default_runtime` | `hyeopdong_interfaces` (19개 `msg`/`srv`/`action`) |
| **두산 로봇 연동** | `dsr_msgs2`, `dsr_description2`, `m0609_rg2_bringup`, `xacro` | M0609 + RG2 드라이버 통신 및 URDF 모델 |
| **Python 백엔드** | `http.server` (`ThreadingHTTPServer`), `urllib.request` | `:8609` 운영자 HMI, `:8610` 고객 웹, SSE, 원격 `GatewayClient` |
| **수치 · 기하 연산** | `numpy`, `scipy` | FK, 좌표 변환(`BoardTransform`), 회전 행렬·거리 계산 |
| **데스크톱 GUI (옵션)** | `PyQt5`, `vtk` (`python3-vtk9`) | `monitor`를 `--web` 없이 데스크톱 앱으로 실행 시 |
| **웹 프론트엔드** | Vanilla HTML/CSS/ES Module JS, `Three.js` + `OrbitControls` (로컬 벤더), `EventSource`(SSE), `localStorage` | `:8609` 3D 뷰어·공정 관리 탭, `:8610` 블록 게임·실시간 관전 |
| **테스트** | `pytest`, `node` | Python 단위/통합 E2E 테스트, JS 문법·규칙 동등성 검증 |

---

## 데이터 · 설정 저장 위치

| 데이터 종류 | 기본 저장 경로 | 포맷 · 관리 주체 |
|---|---|---|
| **고객 게임 캔버스 임시 설계** | 브라우저 `localStorage['blockworld.mvp1']` | JSON (`block_world_game`) |
| **제출된 주문 JSON · 조립 계획 · 블록별 상태** | `~/.local/share/hyeopdong1/assembly_state.db` | SQLite3 WAL (`block_fsm_node` / `state_db.py`) |
| **현장 좌표 티칭 (보드·공급 레인·재파지대)** | 워크스페이스 루트 실행 시 `config/station.yaml`<br>(그 외 경로 실행 시 `~/m0609_station.yaml`) | YAML (`m0609_monitor` / `station_tf_node`) |
| **배치·치수 규칙 단일 원본** | `config/assembly_rules.json` | JSON (`assembly_planner`, `block_control`) |
| **HMI 녹화 · 메모 로그** | `~/m0609_logs/` | CSV / JSONL (`m0609_monitor` Recorder) |
| **고객 웹 도면 저장** | `db/data/` (JSON + SQLite) | `POST :8610/api/designs` (`db/tools/design_server.py` 로직 재사용) |
| **스크립트 모드 주문 사본** | `~/.local/share/hyeopdong1/script_orders/<주문ID>.json` | `skills:=script` |
| **외력 측정 CSV** | 저장소 루트 `force_measure_*.csv` (git 제외) | `block_world_game/tools/force_measure.py` |
| **아비터 에러 · 관절각 스냅샷 로그** | `~/m0609_logs/dsr_errors.jsonl` | JSONL (`m0609_arbiter` `--debug` 시) |

> **팁**: `station_tf_node`는 저장소 루트의 `config/station.yaml`을 기준으로 읽으므로, HMI에서 좌표를 티칭·저장할 때도 워크스페이스 루트에서 실행하는 것을 권장합니다.
