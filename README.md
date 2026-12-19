# hyeopdong-1

두산 협동로봇(M0609 + RG2) 기반 블록 조립 자동화 프로젝트(ROS 2 Jazzy Overlay 워크스페이스).

> **작업 시작 전 참고**: 전체 문서 목차는 [docs/README.md](docs/README.md)에서 한눈에 볼 수 있습니다. 시스템 구조는 [docs/architecture.md](docs/architecture.md), 상세 설계·하드웨어/노드 관계도·인터페이스 명세는 [docs/design/](docs/README.md), 상황별 HMI 버튼 조작 흐름 및 PackML·안전 상태 전이는 [src/robot_gateway/README.md](src/robot_gateway/README.md)를 참고해 주세요.

## 디렉터리 구조

```text
hyeopdong-1/
├── config/                     # 공유 설정 (assembly_rules.json, 현장 티칭 station.yaml)
├── src/                        # ROS 2 Overlay 패키지 (colcon build 대상)
│   ├── hyeopdong_interfaces/   # 커스텀 ROS 2 IDL (msg 4 · srv 13 · action 2 = 19종)
│   ├── assembly_planner/       # 24x24 배치 규칙 검증 · 조립 순서 플래너 (순수 Python)
│   ├── robot_gateway/          # 단일 쓰기 아비터(m0609_arbiter_node) · PackML · Lease · GatewayClient
│   ├── block_control/          # 공정 FSM(block_fsm_node) · SQLite WAL · station_tf_node · 스킬 · 통합 런치
│   ├── m0609_monitor/          # 운영자용 3D/웹 HMI (:8609 — 모니터링, 수동제어, 티칭, 공정 관리 탭)
│   └── client_web/             # 고객용 웹 서버 (:8610 — 블록 게임 주문 제출 + /watch 실시간 관전 + /api/designs 도면 저장)
├── db/                         # 도면 DB 라이브러리(hyeopdong_db)·스키마·도구 (COLCON_IGNORE)
├── block_world/                # 블록 월드 게임 예제·실기 로봇 스크립트 자료
├── block_world_game/           # 블록 월드 3D 설계 게임 웹 자산 (client_web이 서빙, COLCON_IGNORE)
├── docs/                       # 설계 · 아키텍처 · 테스트 · 운영 가이드 (목차: docs/README.md)
│   ├── README.md               # 관점별 전체 문서 목차
│   ├── architecture.md         # 시스템 아키텍처
│   ├── dev_guide.md            # 기술 스택 · 데이터 저장 경로 · 개발 참고 메모
│   ├── guides/                 # 스킬 단위테스트 가이드 (skill_unit_testing_guide.md)
│   ├── architecture_detail/    # ROS 2 노드·런타임·상태 다이어그램 상세
│   ├── work_status.md          # 완료/진행/보류 작업 현황 (단일 진입점)
│   ├── operations.md           # 메인 PC 기동·환경 체크리스트
│   ├── archive/                # 완료된 계획·기록 문서
│   ├── design/                 # 상세 설계서 · ROS 2 전환 계획 · 인터페이스 명세
│   └── tests/                  # 단위 · 연결 테스트 기록 및 로그
├── settings/                   # COLCON_IGNORE
│   └── net/                    # DDS 환경 스크립트 (env_local.sh 로컬 격리 · env_client.sh 원격 · Discovery Server)
```

---

## 사전 준비 및 빌드 (처음 세팅 순서)

### 1) 필수 패키지 설치 (Ubuntu 24.04 + ROS 2 Jazzy 기준)

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-numpy python3-scipy python3-yaml python3-pytest \
  ros-jazzy-xacro

# (선택) 데스크톱 창(PyQt) 모니터 사용 시
sudo apt install -y python3-pyqt5 python3-vtk9

# (선택) JS 판정 동등성 테스트 실행 시
sudo apt install -y nodejs
```

### 2) 워크스페이스 배치 (두 폴더를 같은 상위 폴더에 나란히)

`ws_cobot_pjt`(두산 Underlay)와 `hyeopdong-1`(Overlay)을 **같은 상위 폴더(`~/workspace/`)** 안에 나란히 둡니다. 이 구조를 맞추면 `settings/net/*.sh`와 `sim/env.sh`가 상대 경로(`../ws_cobot_pjt/ws_dsr`)로 `ws_dsr`을 자동 탐지합니다 *(기존 `~/ws_cobot_pjt/ws_dsr`도 자동 폴백 지원)*.

```text
~/workspace/
├── ws_cobot_pjt/ws_dsr/   # 두산 M0609 + RG2 Underlay 워크스페이스 (선행 빌드 필요)
└── hyeopdong-1/           # 본 프로젝트 Overlay 워크스페이스
```

```bash
mkdir -p ~/workspace && cd ~/workspace
git clone https://github.com/run9988969-pixel/hyeopdong-1.git

# ws_dsr이 아직 빌드되지 않았다면 먼저 1회 빌드
cd ~/workspace/ws_cobot_pjt/ws_dsr
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

> **이미 빌드된 `ws_cobot_pjt`를 다른 경로에서 옮겼을 때**: ROS 2 `build/`·`install/`에는 이전 절대 경로가 박혀 있으므로, 폴더를 옮긴 뒤에는 `cd ~/workspace/ws_cobot_pjt/ws_dsr && rm -rf build install log && colcon build --symlink-install`로 한 번 clean rebuild 해야 합니다(`hyeopdong-1`도 재빌드).

### 3) `hyeopdong-1` Overlay 빌드

```bash
cd ~/workspace/hyeopdong-1
source /opt/ros/jazzy/setup.bash
source ../ws_cobot_pjt/ws_dsr/install/setup.bash

# 커스텀 인터페이스(.msg/.srv/.action)를 먼저 빌드한 뒤 전체 빌드
colcon build --symlink-install --packages-select hyeopdong_interfaces
colcon build --symlink-install
source install/setup.bash
```

### 4) 새 터미널을 열 때마다 환경 로드 (둘 중 하나 선택)

- **이 PC 한 대에서 실행할 때 (로컬 격리 · Mock 테스트 · 메인 PC 실기 권장)**:
  ```bash
  cd ~/workspace/hyeopdong-1
  source settings/net/env_local.sh   # ROS 2 Jazzy + ws_dsr + hyeopdong-1 + LOCALHOST 격리 일괄 로드
  ```
- **원격 개발 PC에서 메인 PC 브링업에 연결할 때 (멀티 PC Discovery Server)**:
  ```bash
  cd ~/workspace/hyeopdong-1
  source settings/net/env_client.sh && source install/setup.bash
  ```

메인 PC 실기 기동 체크리스트·외력 RT 토픽 설정·장애 대처는 [docs/operations.md](docs/operations.md)를 참고하세요.

---

## 통합 실행 (`ros2 launch` — 권장)

`cell_bringup.launch.py`가 **6개 노드**(`m0609_arbiter_node`, `station_tf_node`, `block_fsm_node`, `cell_lifecycle_manager`, `m0609_monitor`, `client_web_node`)를 한 번에 띄우고 수명주기를 자동 활성화합니다.

```bash
# Case 1) 로봇/드라이버 없이 전체 파이프라인 Mock 테스트 (터미널 1개)
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py mock:=true

# Case 2) 실기 또는 에뮬레이터 연동 실행 (터미널 2개)
# [터미널 1] 두산 로봇 드라이버 브링업
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345
#   (에뮬레이터는 mode:=virtual host:=127.0.0.1)

# [터미널 2] 셀 전체 기동
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py

# Case 3) 고객 웹 제외 + 운영자 HMI 로컬 전용
ros2 launch block_control cell_bringup.launch.py mock:=true enable_client_web:=false hmi_host:=127.0.0.1
```

### 스크립트 스킬 모드 `skills:=script` (12/16, 블록 월드 실기 알고리즘)

주문 조립을 `GatewaySkills` 대신 실기에서 맞춘 `block_world_game/robot/build_with_roof.py`로 합니다.
지붕 높은 쪽 손목 +180°, 지붕 앞뒤 다시 잡기·보정, 아래층에 닿으면 깊이 28 + 누름판, 받침 4/4 지붕 누름판,
3×2 짧은 면 다시 잡기·보정, 잡은 채로 끝까지 누르기, 9점 지도·레인 보정이 그대로 들어갑니다
(좌표·보정값 = `block_world_game/tools/robot_config.json`).

```bash
# 터미널 1: 두산 드라이버 (실기)
# 터미널 2: 셀 전체 (아비터 + HMI :8609 + FSM + 고객 게임 :8610)
cd ~/workspace/hyeopdong-1 && colcon build --symlink-install && source install/setup.bash
ros2 launch block_control cell_bringup.launch.py skills:=script

# 로봇 없이 전체 흐름 시험 (mock 이면 스크립트도 자동으로 --dry)
ros2 launch block_control cell_bringup.launch.py mock:=true skills:=script
```
- `:8610` 게임에서 도면 → 확인·주문: 게임이 정한 **순서·잡는 방향 그대로** 쓰고, `build_with_roof --dry` 로 끝까지 돌려 보고 `중단`이면 주문 거절
- `:8609` HMI 공정 탭에서 시작 → FSM 이 AUTO 권한을 잡고 `build_with_roof.py --start N` 을 띄움. 로그의 `===== 순서 N` / `순서 N 완료` 로 진행률 표시
- 스크립트 `중단: 레인 … 비었음` → **PAUSED_REFILL** (보충 후 재개 = 그 순서부터 다시), 그 밖 `중단` → ABORTED
- HMI E-STOP·AUTO 권한 해제 → 스크립트에 Ctrl+C(SIGINT) → ABORTED
- 주의: 이 모드의 스크립트는 아비터를 거치지 않고 DSR 을 직접 부릅니다 (아비터는 AUTO 권한·E-STOP 감시). 기본 `skills:=gateway` 는 그대로
- 주문 JSON 사본: `~/.local/share/hyeopdong1/script_orders/<주문ID>.json` (같은 것을 `python3 robot/build_with_roof.py <파일> --start N` 으로 손으로 이어 할 수 있음)

- 운영자 HMI: `http://localhost:8609` (같은 네트워크: `http://<메인PC IP>:8609`, PIN은 실행 터미널에 출력)
- 고객 웹 게임 / 관전: `http://localhost:8610` / `http://localhost:8610/watch`

### 런치 옵션 (`cell_bringup.launch.py`)

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `mock` | `false` | `true`면 드라이버 없이 아비터 내장 Mock 백엔드로 기동 (`false`면 `/dsr01/*` 실기·에뮬레이터 연동) |
| `ns` | `dsr01` | 로봇 네임스페이스 (`arbiter_node`, `m0609_monitor`에 전달) |
| `enable_client_web` | `true` | `false`면 고객 웹(`:8610`)을 띄우지 않음 |
| `hmi_host` | `0.0.0.0` | 운영자 HMI(`:8609`) 바인딩 주소 (`127.0.0.1`로 로컬 제한 가능) |
| `hmi_port` | `8609` | 운영자 HMI 포트 |
| `client_host` | `0.0.0.0` | 고객 웹(`:8610`) 바인딩 주소 |
| `client_port` | `8610` | 고객 웹 포트 |
| `pin` | `""` | 고정 작업자 PIN (미지정 시 4자리 자동 생성) |
| `admin_pin` | `""` | 고정 관리자(비상 회수) PIN (미지정 시 `9+<pin>`) |
| `dev_pin` | `""` | 원격 단위테스트용 `DEV` PIN (미지정 시 작업자 PIN 공용) |
| `skills` | `gateway` | `gateway`(GatewaySkills, 아비터 경유) / `script`(`block_world_game/robot/build_with_roof.py` 직접 실행 — 아래 참고) |
| `script_dry` | `false` | `skills:=script`에서 로봇 없이 `--dry`로 진행 (mock이면 자동 dry) |
| `physics_mock` | `false` | `mock:=true`와 함께: 힘·충돌 물리 주입 SIL 백엔드 ([설계](docs/design/mock_sil_design.md)) |
| `control_timeout` | `300.0` | HMI 브라우저 단절 후 제어권 유휴 반납 시간(초). **`0`이면 무제한(명시적 반납 · 관리자 회수 전용)** |

#### 네트워크 격리 · 멀티 PC 주의사항
- **로컬 격리(실운영 권장)**: `cell_bringup.launch.py`는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 자동 설정해 LAN 멀티캐스트 탐색을 차단합니다. 메인 PC 1대에서 `m0609_rg2_bringup`과 `cell_bringup.launch.py`를 함께 띄울 때 `ROS_DISCOVERY_SERVER`를 설정하지 않으면(Discovery Server 미사용) 외부 PC의 `/dsr01/*` 직접 접근이 완전히 차단되고 `:8609`/`:8610` 웹 관문만 열립니다.
- **원격 브링업 개발 테스트(`env_client.sh`)**: `settings/net/env_client.sh`를 source해 `ROS_DISCOVERY_SERVER`가 설정된 상태에서는 FastDDS가 `LOCALHOST`보다 Discovery Server를 우선하므로 메인 PC의 `m0609_rg2_bringup`에 원격 연결됩니다.
- **중복 기동 금지**: `env_client.sh`로 연결된 상태에서 메인 PC와 개발 PC 양쪽에 동시에 `cell_bringup.launch.py`(아비터·FSM)를 띄우면 같은 Discovery Server 위에서 노드/토픽이 충돌합니다. 원격 테스트 시 메인 PC에는 `m0609_rg2_bringup`만 실행하세요.

---

## 개별 노드 실행 (`ros2 run`)

디버깅이나 단일 노드 테스트 시 각 터미널에서 **먼저 환경 로드**를 한 뒤 아래 순서(1 → 5)로 실행합니다.

```bash
# 모든 새 터미널 공통 사전 실행
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
```

```bash
# 1) 아비터 (ROS 2 Native Lifecycle 노드 — 단독 실행 시 자동 활성화)
ros2 run robot_gateway arbiter_node --mock --ns dsr01                # 로봇 없이 Mock
ros2 run robot_gateway arbiter_node --ns dsr01                       # 실기/에뮬레이터

# 2) 좌표 TF · 설정 노드 (config/station.yaml → /tf_static, /cell/station/config)
ros2 run block_control station_tf_node

# 3) 조립 공정 FSM 노드 (단독 실행 시 자동 활성화)
ros2 run block_control block_fsm_node

# 4) 운영자 웹 HMI (:8609)
ros2 run m0609_monitor monitor --web --enable-control --use-ros2-arbiter --host 0.0.0.0 --port 8609
ros2 run m0609_monitor monitor --web --demo --enable-control --pin 1234   # 로봇 없는 데모 모드
ros2 run m0609_monitor monitor --web                                      # 읽기 전용(제어 API 403)

# (선택) 데스크톱 창(PyQt) 모니터 (--web 없음)
ros2 run m0609_monitor monitor --demo --enable-control
ros2 run m0609_monitor monitor --node-name monitor_jsb                    # 노드명 충돌 방지

# 5) 고객 웹 서버 (:8610)
ros2 run client_web client_web_node --port 8610
ros2 run client_web client_web_node --port 8610 --standalone              # ROS 없이 UI 단독 확인

# (선택) 스킬 단위테스트 CLI (상세 가이드: docs/guides/skill_unit_testing_guide.md)
ros2 run block_control skill_test --mock --step place,verify
ros2 run block_control skill_test --url http://<메인PC IP>:8609 --pin <PIN> --plan fixture.json --order 5 --step place,verify
```

---

## 테스트 실행

```bash
cd ~/workspace/hyeopdong-1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
source ../ws_cobot_pjt/ws_dsr/install/setup.bash
source install/setup.bash

QT_QPA_PLATFORM=offscreen python3 -m pytest \
  src/assembly_planner/test \
  src/robot_gateway/test \
  src/block_control/test \
  src/m0609_monitor/test \
  src/client_web/test \
  db/tests -q

node src/m0609_monitor/test/parity_runner.mjs      # JS 판정 로직 동등성 (필요 시)
```

주의: `client_web`/`block_control` 테스트는 `hyeopdong_interfaces`가 최신으로 빌드·source된 상태여야 한다.

---

## 현장 좌표 · 파라미터 주의

`config/station.yaml`은 팀 공유 기준 티칭값(보드 기준점·공급 레인·재파지대)이다. 이 값이 있으면 `station_tf_node`/FSM이 `block_world_game/tools/robot_config.json`보다 우선 사용한다. **기구·보드 위치가 달라졌다면 좌표 수치와 스킬 파라미터(파지 깊이·누름·보정값 등)를 현장에서 재조정해야 한다.** HMI 티칭 탭에서 저장하면 이 파일이 갱신된다. 다른 이름으로 저장한 스냅샷(`config/*_pivot.yaml`, `station_record.yaml`)과 측정 CSV(`force_measure_*.csv`)는 git에서 제외된다.
