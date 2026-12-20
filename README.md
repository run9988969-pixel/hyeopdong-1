# hyeopdong-1

두산 협동로봇(M0609 + OnRobot RG2) 기반 블록 조립 자동화 프로젝트 (**ROS 2 Jazzy Overlay 워크스페이스**).

> **문서 안내**: 전체 문서 목차는 [docs/README.md](docs/README.md), 현재 완료/남은 작업은 [docs/work_status.md](docs/work_status.md), 시스템 아키텍처는 [docs/architecture.md](docs/architecture.md), 메인 PC 실기 운영 체크리스트는 [docs/operations.md](docs/operations.md)를 참고하세요.

---

## 프로젝트 개요

사용자가 웹에서 24×24 보드 위에 블록 구조물을 설계해 주문하면, 시스템이 조립 순서·파지 방향을 계획하고 협동로봇이 공급 레인에서 블록을 집어 보드 위에 쌓아 조립합니다. 운영자는 HMI에서 진행 상황·예외(레인 소진, 끼움 실패, 비상정지)를 보고 안내에 따라 복구·재개합니다.

| 사용자 | 화면 | 주요 기능 |
|---|---|---|
| **사용자** | 고객 웹 (`:8610`) | 블록 설계 · 주문 제출 · 실시간 조립 관전(`/watch`) |
| **운영자** | 운영자 HMI (`:8609`) | 공정 진행·예외 알림 · 복구 안내 · 수동 제어 · 좌표 티칭 |
| **관리자** | 운영자 HMI (`:8609`, 관리자 권한) | 로봇 상태·외력 모니터링 · 진단 · 로그 기록 · 비상 회수 |

### 전체 작업 흐름 (플로우차트)

```mermaid
flowchart TD
    S1["1. 블록 설계<br/>고객 웹 (:8610) 24×24 보드 배치"] --> DDB["(선택) 도면 DB 저장<br/>POST /api/designs"]
    S1 --> S2["2. 규칙·경로 사전 검증<br/>/api/plan/check → 주문 제출 (QUEUED)"]
    S2 --> S3["3. 공정 시작 (운영자 HMI :8609)<br/>PIN/제어권 확인 → AUTO 권한 · 안전 홈 검증"]
    S3 --> S4["4. 블록 단위 반복 조립 (RUNNING)<br/>파지(PICKING) → 재파지(필요 시) → 이송 → 배치 → 누름·검증"]
    S4 --> DB[("매 단계 상태 DB 기록<br/>(assembly_state.db)")]
    S4 -. "실시간 관측" .-> OBS["HMI (:8609) 3D·RT 외력·로그<br/>고객 관전 (:8610/watch)"]
    S4 --> Q{"결과 분기"}
    Q -- "전 블록 완료" --> S5["5. 완성품 수거 대기<br/>(WAITING_PICKUP)"]
    S5 -- "운영자 수거 확인" --> S6(["완료 (DONE)"])
    Q -- "작업자 일시정지 (블록 경계)<br/>레인 소진 · 끼움 실패" --> P1["일시정지 (PAUSED)<br/>보충 · 확인 조치"]
    P1 -- "이어하기 (중단 지점부터)" --> S4
    Q -- "비상정지 · 안전정지 · 비정상 종료" --> A1["중단 (ABORTED)<br/>현재 블록 UNKNOWN_INTERRUPTED 기록"]
    A1 --> A2["안전 해제 · 홈 복귀<br/>+ 중단 블록 재시도(제거) / 건너뛰기(잔류)"]
    A2 -- "미해결 0건 → PAUSED" --> P1
```

*(오프라인 이미지: [docs/images/workflow_overview.png](docs/images/workflow_overview.png))*

### 시스템 설계 (아키텍처)

사용자 접점(웹) → 메인 PC 제어(ROS 2 노드, localhost 격리) → 로봇 작업장(하드웨어) 3단 구조입니다. 로봇을 움직이는 모든 명령은 **단일 제어 창구(`m0609_arbiter_node`) 한 곳**만 통과하고, 설계 도면은 **도면 DB(`block_world.db`)**에, 진행 상태는 **상태 DB(`assembly_state.db`)**에 저장되어 중단 후에도 이어서 작업할 수 있습니다.

```mermaid
flowchart TB
    subgraph EXT["1. 외부 클라이언트 (LAN / Wi-Fi)"]
        direction LR
        CUST["고객 브라우저"]
        OP["운영자 · 관리자 브라우저"]
    end

    subgraph PC["2. 메인 PC · ROS 2 Jazzy Overlay (hyeopdong-1 · LOCALHOST 격리)"]
        direction TB
        subgraph WEB["웹 게이트웨이"]
            direction LR
            CWEB["사용자 웹 (client_web_node :8610)<br/>3D 설계 · 주문 · /watch 관전 · /api/designs"]
            DDB[("도면 DB<br/>db/data/ block_world.db")]
            HMI["운영자 HMI (m0609_monitor :8609)<br/>RBAC · 3D · RT 외력 · 녹화 · 티칭"]
            CWEB -- "POST /api/designs" --> DDB
        end
        subgraph CORE["공정 · 계획 · 좌표 · 제어 중재"]
            direction LR
            PLAN["조립 계획<br/>(assembly_planner)"]
            FSM["공정 관리 (block_fsm_node)<br/>주문 큐 · 단계 실행 · 중단 복구"]
            SDB[("상태 DB<br/>assembly_state.db")]
            STN["좌표·TF<br/>(station_tf_node)"]
            LCM["수명주기<br/>(cell_lifecycle_manager)"]
            ARB["단일 제어 창구 (m0609_arbiter_node)<br/>PackML · Lease · Watchdog · E-STOP"]
            FSM -. "계획" .-> PLAN
            FSM --- SDB
            STN -- "/cell/station/config" --> FSM
            FSM -- "ExecuteMotion · lease" --> ARB
            LCM -. "활성화" .-> FSM
            LCM -. "활성화" .-> ARB
        end
    end

    subgraph HW["3. 로봇 작업장 · Underlay (/dsr01 · m0609_rg2_bringup)"]
        direction LR
        DSR["로봇 드라이버 (dsr_controller2)<br/>TCP :12345 (DRFL) · RT UDP · joint_states"]
        RG2["그리퍼 드라이버 (OnRobot RG2)<br/>Modbus TCP :502 · gripper_joint_states"]
        ROBOT["M0609 협동로봇 · RG2 그리퍼<br/>DRCF 제어기 · 물리 E-STOP (Safety I/O)"]
        DSR --- ROBOT
        RG2 --- ROBOT
    end

    CUST -- "HTTP / SSE :8610" --> CWEB
    OP -- "HTTP / SSE :8609 (RBAC)" --> HMI

    CWEB -- "submit_order · get_order_steps" --> FSM
    HMI -- "run_order · decision · cancel" --> FSM
    HMI -- "lease · estop · transition · jog" --> ARB
    HMI -- "save_calibration" --> STN

    ARB -- "독점 쓰기 (/dsr01/dsr_controller2/*)" --> DSR
    HMI -. "직결 읽기 (joint_states · /rt_topic 외력)" .-> DSR
    HMI -. "그리퍼 상태 읽기" .-> RG2

    style ARB fill:#fff1f2,stroke:#e11d48,stroke-width:2.5px
    style SDB fill:#ecfdf5,stroke:#059669,stroke-width:1.5px
    style DDB fill:#ecfdf5,stroke:#059669,stroke-width:1.5px
```

*(오프라인 이미지: [docs/images/system_architecture.png](docs/images/system_architecture.png))*

- 상세 설계: [docs/architecture.md](docs/architecture.md) · 노드·프로세스 관계도: [docs/design/node_topology.md](docs/design/node_topology.md) · 노드별 인터페이스(토픽/서비스/액션): [docs/design/interface_spec.md](docs/design/interface_spec.md) · 하드웨어·네트워크: [docs/design/hardware_topology.md](docs/design/hardware_topology.md)

### 주문 상태 흐름 및 중단 블록 복구

```mermaid
flowchart TD
    A(["주문 제출"]) --> B["QUEUED 대기"]
    B -- "시작 (안전 홈 확인)" --> C["RUNNING 조립 진행"]
    C -- "작업자 일시정지 (블록 경계)<br/>레인 소진 · 끼움 검증 실패" --> E["PAUSED 일시정지"]
    E -- "이어하기" --> C
    C -- "비상정지 · 안전정지 · 실패" --> H["ABORTED 중단<br/>(블록 UNKNOWN_INTERRUPTED 기록)"]
    H --> R{"작업자 중단 블록 판단"}
    R -- "다시 시도 (판에서 제거)" --> E
    R -- "건너뛰기 (판에 잔류)" --> E
    C -- "전 블록 완료" --> F["WAITING_PICKUP 완성품 수거 대기"]
    F -- "수거 확인" --> G(["DONE 완료"])
    B -- "취소" --> I(["CANCELLED"])
    E -- "취소" --> I
    C -- "취소" --> I
```

*(오프라인 이미지: [docs/images/order_lifecycle.png](docs/images/order_lifecycle.png))*

### 비상정지 · 안전정지 복구 흐름

```mermaid
flowchart TD
    A(["E-STOP · 안전정지 발생<br/>(정지는 제어권 없이 상시 가능)"]) --> B["아비터 즉시 급정지 · 힘제어 해제<br/>제어권 회수 → ABORTED"]
    B --> C{"정지 유형"}
    C -- "SW E-STOP<br/>(드라이버 STANDBY 정상)" --> D["운영자 제어권 획득<br/>→ 비상정지 해제 (IDLE)"]
    C -- "물리 E-STOP · 충돌 · 한계정지" --> E{"물리 버튼 눌림?"}
    E -- "예" --> F["현장 제어박스/TP 버튼 해제"]
    F --> E
    E -- "아니오" --> G["운영자 제어권 획득<br/>→ 안전정지·서보 리셋 → 수동 복구"]
    G --> H["탈출 조그 · 안전 홈 복귀<br/>→ 복구 종료 (IDLE)"]
    D --> I(["운영자 판단:<br/>중단 블록 복구 후 이어하기 / 취소"])
    H --> I
```

*(오프라인 이미지: [docs/images/estop_recovery.png](docs/images/estop_recovery.png))*

> 로봇 상태 전이(PackML/DsrState) 상세와 복구 방법별 분류는 [docs/architecture_detail/03_state_diagrams.md](docs/architecture_detail/03_state_diagrams.md), 정지·복구 시나리오는 [docs/design/stop_recovery_scenarios.md](docs/design/stop_recovery_scenarios.md)를 참고하세요.

---

## 개발 · 실행 환경

| 항목 | 내용 |
|---|---|
| 운영체제 | Ubuntu 24.04 LTS (x86_64) |
| 미들웨어 | ROS 2 Jazzy (`rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 격리, 기본 `ROS_DOMAIN_ID=140`) |
| 언어 | Python 3.12 (시스템 Python), 웹 프론트엔드는 Vanilla JS(ES Module) + Three.js(로컬 번들) |
| 빌드 | `colcon build --symlink-install` (Overlay: 본 저장소 / Underlay: 두산 드라이버 `ws_dsr`) |
| 데이터 저장 | SQLite3 WAL (`~/.local/share/hyeopdong1/assembly_state.db`), YAML/JSON 설정 |
| 로봇 드라이버 | [ahnisinc/cobot_rg2](https://github.com/ahnisinc/cobot_rg2) (`doosan-robot2`, `onrobot-ros2`, `m0609_rg2_bringup`) |
| 브라우저 | 최신 Chrome / Edge / Firefox (HMI `:8609`, 고객 웹 `:8610`) |

### 사용 장비

| 장비 | 모델 / 규격 | 비고 |
|---|---|---|
| 협동로봇 | Doosan Robotics **M0609** (6축, 가반하중 6 kg, 작업반경 900 mm, 반복정밀도 ±0.03 mm) | 제어기 DRCF `192.168.1.100:12345` (유선 직결) |
| 그리퍼 | **OnRobot RG2** + Compute Box (Modbus TCP `192.168.1.1:502`) | TCP `GripperDA_v2` (플랜지→TCP Z 208.4 mm) |
| 비상정지 | 제어박스 · 티칭펜던트(TP) 물리 E-STOP (제어기 Safety I/O 직결) + HMI 소프트웨어 E-STOP | 이중화 |
| 제어 PC | Ubuntu 24.04 PC (ROS 2 Jazzy, 로봇과 유선 LAN) | 아비터 · 공정 FSM · HMI · 고객 웹 서버 구동 |
| 작업장 구성 | 24×24 블록 베이스플레이트(피치 15.95 mm), 블록 공급 레인, 재파지(Regrasp) 지그, 누름판 | 좌표는 `config/station.yaml` (HMI 티칭) |
| 가상 제어기 (선택) | Docker `doosanrobot/dsr_emulator:3.0.1` | 로봇 없이 `mode:=virtual` 검증 (외력·그리퍼 미지원) |

### 의존성

- **Python 패키지**: [requirements.txt](requirements.txt) (`numpy`, `scipy`, `PyYAML`, `pymodbus==3.6.9`, `pytest`) — ROS 2 특성상 `apt`로 설치(아래 1-2 참고), `requirements.txt`는 목록·`pip` 대안용
- **ROS 2 / 시스템 패키지**: `ros-jazzy-desktop`, `ros-jazzy-xacro`, `ros-jazzy-ros2-control` 외 (아래 1-2에 설치 명령 포함)
- **두산 드라이버**: `ws_dsr` (아래 1-3에서 클론·빌드)

### 실행 순서 요약

1. 환경 세팅: `./scripts/setup.sh` (또는 아래 1단계 수동 설치) → 2. 새 터미널마다 `source settings/net/env_local.sh`
3. (실기) 터미널 1: `ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real ...` → 터미널 2: `ros2 launch block_control cell_bringup.launch.py`
4. (로봇 없이) `ros2 launch block_control cell_bringup.launch.py mock:=true`
5. 브라우저: 고객 웹 `http://localhost:8610`, 운영자 HMI `http://localhost:8609` — 자세한 단계는 아래 **1~3장**

---

## 0. 한눈에 보는 실행 모드 (내 상황에 맞는 것 선택)

| 목적 | 필요한 준비 | 실행 방법 |
|---|---|---|
| **A. 로봇 없이 전체 기능 체험 (Mock)** | 아래 **1~3단계** 설치·빌드 | `ros2 launch block_control cell_bringup.launch.py mock:=true` |
| **B. 실기 로봇 / 에뮬레이터 연동** | 아래 **1~3단계** + 로봇(또는 Docker) | 터미널 1: `bringup.launch.py` / 터미널 2: `cell_bringup.launch.py` |
| **C. 고객 웹 UI만 가볍게 보기** | Python 3만 (ROS 불필요) | `python3 src/client_web/client_web/web_server.py --port 8610 --standalone` |

---

## 1. 처음부터 환경 세팅 (Ubuntu 24.04 + ROS 2 Jazzy 기준)

> **빠른 자동 세팅**: ROS 2 Jazzy가 이미 설치되어 있다면 아래 블록을 그대로 복사해 1-2 ~ 1-3 과정을 한 번에 끝낼 수 있습니다. (`ws_dsr`가 이미 있으면 건너뛰고 `hyeopdong-1`만 빌드합니다.)
> ```bash
> mkdir -p ~/workspace && cd ~/workspace
> git clone https://github.com/run9988969-pixel/hyeopdong-1.git
> cd hyeopdong-1
> ./scripts/setup.sh
> ```
> *(옵션: `--ws-dsr <경로>` 기존 ws_dsr 지정 / `--skip-apt` 빌드만 / `--with-desktop` PyQt5·VTK 포함)*

> **왜 가상환경(`venv`)이 아니라 시스템 Python(`apt`)으로 설치하나요?**  
> ROS 2 Jazzy(`rclpy`, `dsr_msgs2` 등)는 Ubuntu 24.04의 **시스템 Python(`/usr/bin/python3`)**에 바인딩되어 있습니다. 일반 `venv`에서 실행하면 ROS 패키지를 불러오지 못하므로, 의존성은 `sudo apt install python3-*`로 시스템에 설치하는 것이 표준입니다. (`apt`에 없는 `pymodbus`만 `--user`로 설치합니다.)

### 1-1. ROS 2 Jazzy 확인 (미설치 시)

먼저 `/opt/ros/jazzy/setup.bash`가 있는지 확인합니다. 이미 있으면 **1-2**로 넘어가세요.

```bash
ls /opt/ros/jazzy/setup.bash
```

<details>
<summary>ROS 2 Jazzy가 아직 설치되지 않았다면 여기를 펼쳐 설치하세요</summary>

```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop
```
</details>

### 1-2. 필수 시스템 · Python 패키지 설치

- 필수 패키지 (두산 드라이버 `ws_dsr` + `hyeopdong-1` 공통):
```bash
sudo apt update && sudo apt install -y \
  git python3-pip python3-colcon-common-extensions \
  libpoco-dev \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-hardware-interface ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  python3-numpy python3-scipy python3-yaml python3-pytest
pip3 install --user --break-system-packages pymodbus==3.6.9
```
- *(선택)* 데스크톱 창(PyQt) 모니터 사용 시:
```bash
sudo apt install -y python3-pyqt5 python3-vtk9
```
- *(선택)* JS 판정 동등성 테스트 실행 시:
```bash
sudo apt install -y nodejs
```

### 1-3. 두산 드라이버(`ws_dsr`) + `hyeopdong-1` 다운로드 및 빌드

이 프로젝트는 **2단 워크스페이스** 구조입니다:
1. **Underlay (`ws_dsr`)**: 두산 M0609 로봇 + OnRobot RG2 드라이버 패키지 (`ahnisinc/cobot_rg2`)
2. **Overlay (`hyeopdong-1`)**: 본 프로젝트의 아비터·공정 FSM·HMI·고객 웹

두 폴더를 **같은 상위 폴더(예: `~/workspace/`)**에 나란히 두는 것을 권장합니다 *(다른 경로에 두어도 아래 2단계에서 경로 지정 가능)*.

```text
~/workspace/                      # 원하는 상위 폴더 이름 사용 가능
├── ws_cobot_pjt/ws_dsr/          # 두산 M0609 + RG2 Underlay
└── hyeopdong-1/                  # 본 프로젝트 Overlay
```

**① 두산 드라이버(`ws_dsr`) 클론 및 선행 빌드** *(이미 빌드된 `ws_dsr`가 있으면 건너뜀)*:
```bash
mkdir -p ~/workspace/ws_cobot_pjt/ws_dsr/src
cd ~/workspace/ws_cobot_pjt/ws_dsr/src
git clone https://github.com/ahnisinc/cobot_rg2.git .
cd ~/workspace/ws_cobot_pjt/ws_dsr
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

**② `hyeopdong-1` 클론 및 빌드**:
```bash
cd ~/workspace
git clone https://github.com/run9988969-pixel/hyeopdong-1.git
cd ~/workspace/hyeopdong-1
source /opt/ros/jazzy/setup.bash
source ../ws_cobot_pjt/ws_dsr/install/setup.bash
colcon build --symlink-install --packages-select hyeopdong_interfaces
colcon build --symlink-install
source install/setup.bash
```

> **이미 빌드된 `ws_cobot_pjt` 폴더를 다른 경로로 옮겼을 때**: ROS 2 `build/`·`install/`에는 이전 절대 경로가 남아 있으므로, 폴더를 옮긴 뒤에는 `cd <새경로>/ws_dsr && rm -rf build install log && colcon build --symlink-install`로 한 번 clean rebuild 해야 합니다(`hyeopdong-1`도 재빌드).

---

## 2. 새 터미널 환경 로드 · 네트워크 설정

새 터미널을 열 때마다 `hyeopdong-1` 폴더에서 **내 실행 환경(단일 PC vs 멀티 PC)**에 맞는 스크립트 1줄을 실행합니다.

### A. 단일 PC 실행 (권장 · Mock 테스트 / 메인 PC 실기)
이 PC 한 대에서만 실행합니다(`LOCALHOST` 격리 — `HYEOPDONG_SERVER_IP` 불필요).

```bash
cd ~/workspace/hyeopdong-1
source settings/net/env_local.sh
# ws_dsr을 다른 경로에 두었을 때만 옵션 추가:
# source settings/net/env_local.sh --ws-dsr <내_ws_dsr_절대경로>
```

### B. 멀티 PC 원격 개발 (메인 PC의 브링업에 노트북에서 연결)
메인 PC에서 Discovery Server를 켜 둔 상태에서, 개발 PC(노트북)가 메인 PC IP로 접속할 때 사용합니다.

```bash
# 1) 메인 PC에서 IP 확인: hostname -I
# 2) 개발 PC에서 연결:
cd ~/workspace/hyeopdong-1
source settings/net/env_client.sh --ip <메인PC_IP> && source install/setup.bash
```

### (선택) 매번 옵션 치기 귀찮을 때: `settings/net/local.env`에 저장
위 `--ws-dsr`, `--ip`, `--domain` 옵션을 매번 입력하지 않으려면 `settings/net/local.env`(Git 무시됨)에 필요한 줄만 적어 두면 `env_local.sh`·`env_client.sh`가 자동으로 읽어 갑니다.

```bash
cat <<'EOF' > settings/net/local.env
# 필요한 항목만 남기고 나머지는 지워도 됩니다
HYEOPDONG_WS_DSR="<내_ws_dsr_절대경로>"   # 기본 경로(../ws_cobot_pjt/ws_dsr)가 아닐 때
HYEOPDONG_SERVER_IP="<메인PC_IP>"         # 멀티 PC(B) 사용 시 메인 PC IP
HYEOPDONG_DOMAIN_ID="140"                 # 같은 네트워크에서 도메인 충돌 시 변경
HYEOPDONG_ROBOT_IP="192.168.1.100"        # 실기 로봇 제어기 IP (TP → 설정 → 네트워크)
EOF
```

*(전체 옵션 확인: `source settings/net/env_local.sh --help` 또는 [settings/net/README.md](settings/net/README.md))*

---

## 3. 통합 실행 (`ros2 launch` — 권장)

`cell_bringup.launch.py`가 **6개 노드**(`m0609_arbiter_node`, `station_tf_node`, `block_fsm_node`, `cell_lifecycle_manager`, `m0609_monitor`, `client_web_node`)를 한 번에 띄우고 수명주기를 자동 활성화합니다.

**Case 1) 로봇/드라이버 없이 전체 파이프라인 Mock 테스트** (터미널 1개):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py mock:=true
```

**Case 2) 실기 로봇 / 에뮬레이터 연동 실행** (터미널 2개):

> **브링업 사전 준비**: 아래 각 터미널의 첫 줄 `source settings/net/env_local.sh`가 ROS 2 Jazzy + `ws_dsr` + `hyeopdong-1` + `LOCALHOST` 격리를 한 번에 로드합니다 *(수동 로드 시 `source /opt/ros/jazzy/setup.bash && source ../ws_cobot_pjt/ws_dsr/install/setup.bash`)*.
> - **실기 최초 1회**: UDP 포트 권한 필요 — `sudo sysctl -w net.ipv4.ip_unprivileged_port_start=0`
> - **에뮬레이터 최초 1회**: Docker 설치 후 `cd ../ws_cobot_pjt/ws_dsr/src/doosan-robot2 && sudo ./install_emulator.sh`

- 터미널 1 — 두산 로봇 드라이버 브링업 (실기):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609
```

- 터미널 1 — 두산 에뮬레이터 사용 시 (Docker):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual host:=127.0.0.1 port:=12345 model:=m0609
```

- 터미널 2 — 셀 전체 기동 (실기·에뮬레이터 공통):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py
```

| 브링업 옵션 (`bringup.launch.py`) | 기본값 | 가능한 값 | 설명 |
|---|---|---|---|
| `mode` | `virtual` | `real` / `virtual` | `real`: 실물 로봇 연결 / `virtual`: Docker 가상 에뮬레이터 |
| `host` | `127.0.0.1` | IP 주소 | 로봇 제어기 IP (실기 기본 `192.168.1.100`, 가상 `127.0.0.1`) |
| `port` | `12345` | 포트 번호 | 두산 제어기 TCP 포트 (기본 `12345`) |
| `model` | `m0609` | `m0609` 등 | 두산 로봇 모델명 |

**Case 3) 고객 웹 제외 + 운영자 HMI 로컬 전용**:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py mock:=true enable_client_web:=false hmi_host:=127.0.0.1
```

### 실행 후 첫 동작 확인 (30초 체크)
1. **PIN 확인**: `cell_bringup.launch.py` 실행 터미널에 출력된 4자리 작업자 PIN 확인 *(고정하려면 `pin:=1234` 옵션 추가)*.
2. **고객 웹 (`http://localhost:8610`)**: 블록 배치 후 주문 제출 → `/watch`에서 실시간 관전 화면 확인.
3. **운영자 HMI (`http://localhost:8609`)**: 상단 `웹서버 / 드라이버 / 토픽` 표시가 녹색인지 확인 → 우측 **공정 관리** 탭에서 PIN 입력 후 주문 시작. *(같은 네트워크 다른 PC에서는 `localhost` 대신 `http://<실행PC_IP>:8609`)*

### 스크립트 스킬 모드 `skills:=script` (블록 월드 실기 알고리즘)

주문 조립을 `GatewaySkills` 대신 실기에서 맞춘 `block_world_game/robot/build_with_roof.py`로 실행합니다(좌표·보정값 = `block_world_game/tools/robot_config.json`).

- 실기 실행 (터미널 1에서 브링업 실행 후, 터미널 2에서 실행):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py skills:=script
```
- 로봇 없이 흐름 시험 (`mock:=true`이면 스크립트도 자동으로 `--dry`):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py mock:=true skills:=script
```
- `:8610` 주문 제출 시 `build_with_roof --dry`로 사전 검증 후 접수, `:8609` 공정 탭에서 시작
- 레인 비었음 → `PAUSED_REFILL` (보충 후 해당 순서부터 재개), HMI E-STOP·AUTO 해제 → `ABORTED`
- 주문 JSON 사본: `~/.local/share/hyeopdong1/script_orders/<주문ID>.json`

### 런치 옵션 (`cell_bringup.launch.py`)

옵션은 공백으로 구분해 **`옵션명:=값`** 형태로 뒤에 붙입니다. 여러 개를 조합할 수 있습니다.
```bash
ros2 launch block_control cell_bringup.launch.py mock:=true pin:=1234 control_timeout:=0
```

| 옵션 | 기본값 | 가능한 값 | 설명 |
|---|---|---|---|
| `mock` | `false` | `true` / `false` | `true`: 드라이버 없이 내장 Mock 백엔드 기동 / `false`: `/dsr01/*` 실기·에뮬레이터 연동 |
| `ns` | `dsr01` | 문자열 (예: `dsr01`) | 로봇 ROS 네임스페이스 (`arbiter_node`, `m0609_monitor`에 전달) |
| `enable_client_web` | `true` | `true` / `false` | `false`: 고객 웹(`:8610`)을 띄우지 않음 |
| `hmi_host` | `0.0.0.0` | `0.0.0.0` / `127.0.0.1` | 운영자 HMI(`:8609`) 바인딩 주소 (`127.0.0.1`은 로컬 PC 전용) |
| `hmi_port` | `8609` | 포트 번호 (`1024~65535`) | 운영자 HMI HTTP 포트 |
| `client_host` | `0.0.0.0` | `0.0.0.0` / `127.0.0.1` | 고객 웹(`:8610`) 바인딩 주소 |
| `client_port` | `8610` | 포트 번호 (`1024~65535`) | 고객 웹 HTTP 포트 |
| `pin` | `""` | 4자리 숫자 (예: `1234`) | 고정 작업자 PIN (비워 두면 실행마다 4자리 자동 생성) |
| `admin_pin` | `""` | 숫자 문자열 (예: `91234`) | 고정 관리자(비상 회수) PIN (비워 두면 `9+<pin>`) |
| `dev_pin` | `""` | 숫자 문자열 | 원격 단위테스트용 `DEV` PIN (비워 두면 작업자 PIN 공용) |
| `skills` | `gateway` | `gateway` / `script` | `gateway`: 아비터 경유 `GatewaySkills` / `script`: 실기 `build_with_roof.py` 직접 실행 |
| `script_dry` | `false` | `true` / `false` | `skills:=script`에서 로봇 없이 `--dry`로 진행 (`mock:=true`면 자동 적용) |
| `physics_mock` | `false` | `true` / `false` | `mock:=true`와 함께 사용: 힘·충돌 물리 주입 SIL 백엔드 ([설계](docs/design/mock_sil_design.md)) |
| `control_timeout` | `300.0` | `0` 또는 양수(초) | HMI 브라우저 단절 후 제어권 유휴 반납 시간 (`0`: 무제한, 명시적 반납·관리자 회수 전용) |

#### 네트워크 격리 · 멀티 PC 주의사항
- **로컬 격리(실운영 권장)**: `cell_bringup.launch.py`는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 자동 설정해 LAN 멀티캐스트 탐색을 차단합니다. 메인 PC 1대에서 `m0609_rg2_bringup`과 `cell_bringup.launch.py`를 함께 띄울 때 Discovery Server를 쓰지 않으면 외부 PC의 `/dsr01/*` 직접 접근이 차단되고 `:8609`/`:8610` 웹 관문만 열립니다.
- **원격 브링업 개발 테스트(`env_client.sh`)**: `ROS_DISCOVERY_SERVER`가 설정된 상태에서는 FastDDS가 `LOCALHOST`보다 Discovery Server를 우선하므로 메인 PC의 `m0609_rg2_bringup`에 원격 연결됩니다.
- **중복 기동 금지**: `env_client.sh`로 연결된 상태에서 메인 PC와 개발 PC 양쪽에 동시에 `cell_bringup.launch.py`를 띄우면 노드/토픽이 충돌합니다. 원격 테스트 시 메인 PC에는 `m0609_rg2_bringup`만 실행하세요.

---

## 4. 개별 노드 실행 (`ros2 run`)

디버깅이나 단일 노드 테스트 시 **새 터미널을 열어 각 블록을 그대로 복사·붙여넣기** 하면 됩니다(아래 순서 1 → 5).

**1) 아비터** (`LifecycleNode`, 단독 실행 시 자동 활성화):
- 로봇 없이 Mock:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run robot_gateway arbiter_node --mock --ns dsr01
```
- 실기 / 에뮬레이터:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run robot_gateway arbiter_node --ns dsr01
```

**2) 좌표 TF · 설정 노드** (`config/station.yaml` → `/tf_static`, `/cell/station/config`):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run block_control station_tf_node
```

**3) 조립 공정 FSM 노드** (단독 실행 시 자동 활성화):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run block_control block_fsm_node
```

**4) 운영자 웹 HMI (`:8609`)**:
- 운영 기본 (제어 + ROS 2 아비터):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run m0609_monitor monitor --web --enable-control --use-ros2-arbiter --host 0.0.0.0 --port 8609
```
- 로봇 없는 데모 모드:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run m0609_monitor monitor --web --demo --enable-control --pin 1234
```
- 읽기 전용 (제어 API 403):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run m0609_monitor monitor --web
```
- (선택) 데스크톱 창(PyQt) 모니터:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run m0609_monitor monitor --demo --enable-control
```

**5) 고객 웹 서버 (`:8610`)**:
- 기본 (ROS 연동):
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run client_web client_web_node --port 8610
```
- ROS 없이 UI 단독 확인:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run client_web client_web_node --port 8610 --standalone
```

**(선택) 스킬 단위테스트 CLI** (상세: [docs/guides/skill_unit_testing_guide.md](docs/guides/skill_unit_testing_guide.md)):
- Mock 테스트:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run block_control skill_test --mock --step place,verify
```
- 원격 HMI(`:8609`) 실기 테스트:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 run block_control skill_test --url http://<메인PC_IP>:8609 --pin <PIN> --plan fixture.json --order 5 --step place,verify
```

---

## 5. 테스트 실행

- 전체 Python 단위 · 통합 테스트:
```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
QT_QPA_PLATFORM=offscreen python3 -m pytest \
  src/assembly_planner/test \
  src/robot_gateway/test \
  src/block_control/test \
  src/m0609_monitor/test \
  src/client_web/test \
  db/tests -q
```
- *(선택)* JS 판정 로직 동등성 테스트 (`nodejs` 필요):
```bash
cd ~/workspace/hyeopdong-1
node src/m0609_monitor/test/parity_runner.mjs
```

주의: `client_web`/`block_control` 테스트는 `hyeopdong_interfaces`가 최신으로 빌드·source된 상태여야 합니다.

---

## 6. 디렉터리 구조 및 현장 좌표 주의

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
├── docs/                       # 설계 · 아키텍처 · 운영 · 테스트 문서 (목차: docs/README.md)
└── settings/net/               # DDS 환경 스크립트 (env_local.sh · env_client.sh · local.env 오버라이드)
```

- **현장 좌표(`config/station.yaml`) 주의**: 저장소의 `config/station.yaml`은 팀 공유 기준 티칭값입니다. 이 값이 있으면 `station_tf_node`/FSM이 `block_world_game/tools/robot_config.json`보다 우선 사용합니다. **기구·보드 위치가 달라졌다면 좌표 수치와 스킬 파라미터(파지 깊이·누름·보정값 등)를 현장에서 재조정해야 합니다.** HMI 티칭 탭에서 저장하면 이 파일이 갱신되며, 별도 스냅샷(`config/*_pivot.yaml`, `station_record.yaml`)과 측정 CSV(`force_measure_*.csv`)는 Git에서 제외됩니다.
- **실기 외력 RT 토픽 · 메인 PC 장애 대처**: [docs/operations.md](docs/operations.md) 참고.
