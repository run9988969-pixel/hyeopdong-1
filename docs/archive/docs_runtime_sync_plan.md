# 실행·환경 문서 ↔ 구현 정합성 점검 및 수정 설계

> **[완료·보관 — 2026-12-19]** 아래 D1~D15 중 코드 제거(N3)를 뺀 항목을 반영했다. 남은 항목: [work_status.md](../work_status.md) §3. 결정: station.yaml 커밋(수치·스킬 재조정 문구 명시) · `env_local.sh` 추적 · 레거시 문서/`legacy/` 삭제.

기준: `main` `b2d4f17` / 점검일 2026-12-19. 대상: `README.md`, `docs/README.md`, `docs/dev_guide.md`, `docs/hmi_overview.md`, `src/*/README.md`, `settings/net/README.md`, `docs/design/{node_topology,interface_spec}.md`

## 1. 점검 결과 (불일치 목록)

| # | 위치 | 문서 내용 | 실제 구현 | 심각도 |
|---|---|---|---|---|
| D1 | `README.md` 런치 옵션 표 | `mock`, `ns`, `*_host/port`, `pin` 등 11개 | `skills`(gateway/script), `script_dry`, `physics_mock` 3개 누락 (`cell_bringup.launch.py`). `skills:=script`는 본문에만 있고 표에 없음 | 중 |
| D2 | `README.md` 디렉터리 구조 | `hyeopdong_interfaces` "18종" | 실제 19종 (msg 4 · srv 13 · action 2, `GetOrderSteps` 추가). `dev_guide.md`, `interface_spec.md`도 18 | 중 |
| D3 | `README.md` 디렉터리 구조 | `db/`, `block_world/`, `bag/`, `log/` 없음 | `db/`(hyeopdong_db·schema·tools, `COLCON_IGNORE`), `block_world/` 존재. `db/tools/design_server.py`(:8613)는 이제 `:8610 /api/designs`가 대체(file:// 폴백만 유지) | 중 |
| D4 | `README.md` 개별 실행 | `monitor --node-name monitor_jsb  # 읽기 전용`, "데스크톱 창" 예시 | `--web` 없는 실행은 PyQt 창. 주석이 모호. `--enable-control` 유무로 읽기/제어 구분이 실제 기준 | 하 |
| D5 | `src/m0609_monitor/README.md` | "보기만 하는 화면… 움직이거나 멈추는 기능 없음", "비밀번호 없음", "기록은 실행 PC에서만" | 현재 `--enable-control`로 수동제어·E-STOP·공정·티칭·RBAC(PIN/Lease) 제공. 사실상 전면 개정 필요 | **상** |
| D6 | `docs/hmi_overview.md` | `--arbiter-url :8608`(레거시 HTTP) 병기, "웹 읽기 전용" 문구 혼재 | 아비터는 ROS 2 네이티브(`--use-ros2-arbiter`). `:8608`/`:8612`는 제거 대상 | 중 |
| D7 | `docs/architecture_comparison/current_http/*` | 현재 구조처럼 서술 (`:8608`, `:8612`) | 이미 과거(As-Is 이력) 문서. "현재"라는 표현이 오해 유발 | 중 |
| D8 | `docs/design/node_topology.md` | 서비스 폴링으로 외력, `:8613` 별도 서버, 18종 | RT 토픽 구독 + 서비스 폴링 자동 폴백(2s), `:8610 /api/designs`, 19종 | 중 |
| D9 | 메인 PC 환경 | 어디에도 없음 | 외력 RT 토픽은 `dsr_controller2.yaml`의 `use_rt_topic_pub: true`, `rt_timer_ms` 및 **탭 없는 YAML(공백 들여쓰기)** 이 필요. 수정 후 `install/` 반영 필요 (실제로 탭 때문에 장애) | **상** |
| D10 | 메인 PC 브링업 | "dsr_bringup2 연동"만 언급 | 실기 브링업 명령·launch 인자(`mode:=real host:=… model:=m0609`), 기동 순서(드라이버 → `cell_bringup`)가 없음 | **상** |
| D11 | `ArbiterStatus.msg` 변경 | 없음 | `tcp_pose_valid` 추가 → 메인 PC에서 pull 후 `colcon build --packages-select hyeopdong_interfaces` 필수. 이후 의존 패키지 재빌드 | 중 |
| D12 | `settings/net/README.md` | `env_local.sh` 표에 기재(Git 추적 O 계열) | `env_local.sh`가 **untracked** (`git status ??`) → 클론 후 파일 없음 | 중 |
| D13 | 테스트 실행법 | `m0609_monitor` README에만 `pytest` 한 줄 | 패키지별·전체 테스트 명령, 사전 빌드 요건(`hyeopdong_interfaces` 선빌드, ROS 소싱)이 한 곳에 없음. `client_web` 테스트는 `GetOrderSteps` 때문에 interfaces 재빌드 없으면 ImportError | 중 |
| D14 | 데이터 저장 경로 표 | `assembly_state.db`, `m0609_logs` 등 | `db/data/`(도면 JSON·SQLite), `~/.local/share/hyeopdong1/script_orders/`, `force_measure_*.csv`(저장소 루트 누수) 누락. 루트 CSV·`.bak`·`station.yaml`은 `.gitignore` 필요 | 하 |
| D15 | 의존성 | `package.xml`에 pip류 명시 없음 | `scipy/numpy/PyYAML/PyQt5/vtk`는 있음. 단 `client_web`은 `robot_gateway` 미의존(의도), `three.js`는 벤더 포함, `node`(JS 테스트)·`pytest`는 `package.xml` 밖 → 사전 설치 목록 필요 | 하 |

확인된 정합 항목: 6노드 구성(arbiter·station_tf·block_fsm·lifecycle·monitor·client_web), 포트 8609/8610, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 자동 설정, DB 경로, 주요 `ros2 run` 엔트리포인트 이름(`arbiter_node`, `block_fsm_node`, `station_tf_node`, `monitor`, `client_web_node`, `skill_test`).

## 2. 수정 방향 (설계)

### 원칙
1. **README = 실행 매뉴얼 단일 진입점**, `docs/` = 설계 근거. 실행 명령은 README에만 두고 설계 문서는 링크만 한다 (중복 제거 = 드리프트 방지).
2. **숫자·옵션은 생성 가능한 것은 자동 검증**: 인터페이스 개수와 런치 인자는 문서 갱신 누락을 테스트로 잡는다 (§4).
3. As-Is(HTTP) 문서는 삭제하지 않고 `[이력]` 배너로 격리.

### 문서별 변경안
| 파일 | 변경 |
|---|---|
| `README.md` | ① 구조도에 `db/`, `block_world/` 추가, 18→19 ② 런치 옵션 표에 `skills`, `script_dry`, `physics_mock` 추가 ③ **신규 "환경 구성" 섹션**: 2PC 구성(메인 PC=로봇 브링업+셀, 개발 PC=원격), 설치 의존성, 빌드 순서(`hyeopdong_interfaces` 먼저) ④ **신규 "실기 기동 순서"**: 드라이버 → RT 토픽 확인(`ros2 topic echo /rt_topic/external_tcp_force --once`) → `cell_bringup` → 접속 URL ⑤ **신규 "테스트 실행"**: 패키지별 명령 ⑥ 개별 실행 주석 정정(D4) |
| `src/m0609_monitor/README.md` | 전면 개정: 읽기 전용(`--web`) vs 제어(`--enable-control`) vs 데모 구분표, 인증(PIN/Lease) 요약, 외력 소스(RT 토픽 → 폴링 폴백), 기록 경로. "움직이지 않는다" 문구 삭제 |
| `docs/hmi_overview.md` | `:8608` 레거시 문단 삭제 → 이력 문서 링크, "읽기 전용" 문구를 모드 표로 통일 |
| `docs/dev_guide.md` | 19종, 데이터 경로 표(D14) 갱신, `.gitignore` 대상 명시 |
| `docs/design/node_topology.md`, `interface_spec.md` | 19종(`GetOrderSteps`, `tcp_pose_valid`), RT 토픽 2종, `:8610 /api/designs`, `:8613` → file:// 폴백으로 격하 |
| `docs/architecture_comparison/current_http/*` | 상단에 "이력(As-Is, 폐기)" 배너 |
| `docs/design/hardware_topology.md` | 메인 PC `dsr_controller2.yaml` RT 설정 + 탭 금지 + `install/` 반영 절차(D9) |
| `settings/net/` | `env_local.sh` 커밋 또는 README 표에서 제거 (결정 필요) |
| **신규** `docs/operations.md` | 메인 PC 체크리스트: ① pull ② interfaces 빌드 ③ yaml 검증(`python3 -c "import yaml;yaml.safe_load(open(...))"`) ④ 브링업 ⑤ 헬스 확인(HMI 상단 `웹서버/드라이버/토픽`). README에서 링크 |
| `.gitignore` | `force_measure_*.csv`, `config/*.bak_*`, `config/station*.yaml`(현장 로컬값 정책 확정 후) |

### 결정 필요 항목
- `config/station.yaml`, `lane_pivot.yaml` 등 현장 티칭값을 **커밋할지 로컬 전용(gitignore)** 으로 둘지 (FSM이 이 파일이 있으면 `robot_config.json` 대신 사용하므로 PC마다 동작이 달라짐).
- `arbiter_server.py`(레거시 HTTP, `setup.py` 엔트리 존재)와 `block_control`의 `fsm_server`를 제거할지 — 제거하면 문서의 `:8608/:8612` 언급을 전부 삭제 가능.
- `env_local.sh` 처리.

## 3. 작업 순서 (제안)
1. README(D1~D4) + `operations.md`(D9~D11) — 발표·시연에 직접 영향, 최우선
2. m0609_monitor README 개정(D5), hmi_overview(D6)
3. 설계 문서 18→19·RT·`/api/designs` 반영(D2·D8), As-Is 배너(D7)
4. `.gitignore`·`env_local.sh`·레거시 코드 정리(D12·D14, 결정 후)
5. 정합성 테스트 추가(§4)

## 4. 재발 방지 (경량)
`docs/tests`가 아닌 `src/block_control/test/test_docs_sync.py` 1개:
- `README.md`의 "N종" == `hyeopdong_interfaces/{msg,srv,action}` 파일 수
- README 런치 옵션 표의 이름 집합 ⊇ `cell_bringup.launch.py`의 `DeclareLaunchArgument` 이름
- README의 `ros2 run <pkg> <exe>` 의 exe가 각 `setup.py` `console_scripts`에 존재

## 5. 검증 방법
- 깨끗한 셸에서 README만 따라 `mock:=true` 기동 → `:8609`/`:8610` 응답 확인 (문서만으로 재현되는지)
- 메인 PC에서 `operations.md` 체크리스트를 순서대로 실행해 막히는 단계 수정
