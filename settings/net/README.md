# hyeopdong-1 ROS 2 네트워크 설정 (`settings/net/`)

메인 PC 1대가 M0609 로봇과 유선 연결(`bringup`)을 담당하고, 개인 노트북들이 Wi-Fi를 통해 ROS 2(FastDDS Discovery Server)로 로봇을 제어하기 위한 프로젝트 전용 네트워크 스크립트입니다.

- **전역 설정(`~/.bashrc`, `~/.ros/`)을 건드리지 않고 현재 터미널 세션에만 적용**됩니다.
- FastDDS 프로필 XML은 `/tmp/fastdds_hyeopdong_*.xml`에 임시 생성되며, Wi-Fi 인터페이스만 바인딩해 유선·Docker·Tailscale 간섭을 차단합니다.

---

## 1. 전체 네트워크 구조

```text
[개인 노트북들] ◀── Wi-Fi (ROS 2 / FastDDS, UDP) ──▶ [메인 PC: bringup] ◀── 랜선 (두산 DRFL TCP, :12345) ──▶ [M0609 로봇]
```

- **Wi-Fi 구간**: ROS 2(FastDDS) 통신 전용 (`Discovery Server` 포트 기본 `11811`)
- **랜선 구간**: ROS 통신이 아닌 두산 로봇 전용 TCP 소켓(`192.168.1.100:12345` 등) 통신

---

## 2. 파일 구성

| 파일 | 역할 | Git 추적 |
| :--- | :--- | :---: |
| `common.env` | 팀 공통 기본값 (`DOMAIN_ID`, `SERVER_IP`, `PORT`, `SERVER_ID`, `ROBOT_IP`, `ws_dsr` 경로) | O |
| `local.env` | 내 PC 전용 오버라이드 설정 (필요 시 직접 생성) | X (`.gitignore`) |
| `_lib.sh` | 내부 공통 함수 (옵션 파싱, Wi-Fi 자동 탐지, XML 생성 등 — 직접 실행 X) | O |
| `run_discovery_server.sh` | **[메인 PC 터미널 1]** FastDDS Discovery Server 실행 | O |
| `env_server.sh` | **[메인 PC 터미널 2]** `bringup` 실행 전 서버 환경 로드 | O |
| `env_client.sh` | **[개인 노트북]** 제어 코드 실행 전 클라이언트 환경 로드 | O |
| `env_host_local.sh` | **[메인 PC]** 로컬 DDS 격리만 (Discovery Server 해제 + LOCALHOST 강제) | O |
| `env_local.sh` | **[로컬 실행 PC]** 로봇 랜선 직결 + 로컬 브링업 전체 환경 (DDS 격리 + 도메인 ID + 워크스페이스 로드) | O |

---

## 3. 서버(메인 PC) 설정 방법

### 터미널 1 — Discovery Server 실행
```bash
cd ~/workspace/hyeopdong-1
bash settings/net/run_discovery_server.sh
```
- **동작 및 설정되는 내용**:
  - 기존 `ROS_DISCOVERY_SERVER`, `ROS_SUPER_CLIENT`, `FASTRTPS_DEFAULT_PROFILES_FILE`, `ROS_LOCALHOST_ONLY` 해제.
  - 메인 PC의 활성 **Wi-Fi IP를 자동 탐지**(`/sys/class/net/*/wireless` 우선)해 `fastdds discovery` 서버 실행.
  - 실행 시 `Server ID`, `Bind IP:PORT`, 그리고 **클라이언트 노트북에 그대로 붙여넣을 명령어**를 출력.

### 터미널 2 — 서버 환경 로드 후 `bringup` 실행
```bash
cd ~/workspace/hyeopdong-1
source settings/net/env_server.sh

# 로봇 bringup 실행 (실제 로봇 IP에 맞게 host:= 조정)
# model은 런치 인자가 아니라 xacro에 m0609으로 고정됨 → command에 쓰지 않음
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345
```
- **현재 터미널에 설정되는 내용**:
  - `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
  - `ROS_DOMAIN_ID` (기본 `40`)
  - `ROS_DISCOVERY_SERVER` (`<자동탐지_Wi-Fi_IP>:<PORT>`, `server-id`만큼 앞 `;` 자동 패딩)
  - `ROS_SUPER_CLIENT=TRUE`, `ROS_LOCALHOST_ONLY` 해제
  - `FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_hyeopdong_server_<Wi-Fi_IP>.xml` (`127.0.0.1` + 본인 Wi-Fi IP만 허용 → 유선/Docker/Tailscale 제외)
  - `/opt/ros/jazzy` + `ws_dsr` + `dsr_common2/imp` `PYTHONPATH` 로드 (`--no-dsr`로 생략 가능)

---

## 4. 클라이언트(개인 노트북) 설정 방법

```bash
cd ~/workspace/hyeopdong-1
source settings/net/env_client.sh

# 메인 PC IP가 common.env와 다를 때 (서버 터미널 1에 출력된 명령 그대로 사용 가능)
source settings/net/env_client.sh --ip <메인PC_Wi-Fi_IP> --domain 40 --server-id 4
```

### 연결 확인 및 제어 실행
```bash
# 메인 PC의 서비스가 보이면 연결 성공
ros2 service list | grep move_stop

# 제어 코드 실행 예시
ros2 run rokey pick_place
```
- **현재 터미널에 설정되는 내용**:
  - `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
  - `ROS_DOMAIN_ID` (기본 `40`, 메인 PC `env_server.sh`와 반드시 일치해야 함)
  - `ROS_DISCOVERY_SERVER` (메인 PC IP:PORT + `server-id` 세미콜론 패딩)
  - `ROS_SUPER_CLIENT=TRUE`, `ROS_LOCALHOST_ONLY` 해제
  - `ip route get <메인PC_IP>`로 **메인 PC로 나가는 내 노트북 Wi-Fi IP 자동 탐지**
  - `FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_hyeopdong_client_<내_Wi-Fi_IP>.xml` (`127.0.0.1` + 내 Wi-Fi IP만 허용)
  - `/opt/ros/jazzy` + `ws_dsr` 로드 (`--no-dsr`로 생략 가능)
  - 메인 PC `ping` 도달 여부 자동 점검 (`--no-ping`으로 생략 가능)

---

## 5. IP / 도메인 ID / 서버 ID 커스터마이징

설정 적용 우선순위: **CLI 옵션 > `settings/net/local.env` > `settings/net/common.env`**

### 방법 A. 실행 시 CLI 옵션으로 덮어쓰기 (일회성)
```bash
bash settings/net/run_discovery_server.sh --ip 172.24.1.204 --port 11811 --server-id 4
source settings/net/env_server.sh --ip 172.24.1.204 --domain 55 --server-id 4
source settings/net/env_client.sh --ip 172.24.1.204 --domain 55 --server-id 4
```
- 주요 옵션: `--ip`, `--port`, `--domain`, `--server-id`, `--local-ip`, `--ws-dsr`, `--no-ping`, `--no-dsr`, `--help`

### 방법 B. `settings/net/local.env`에 내 PC 기본값 고정 (Git 미추적)
```bash
cat > settings/net/local.env <<'EOF'
HYEOPDONG_SERVER_IP="172.24.1.204"
HYEOPDONG_DOMAIN_ID="40"
HYEOPDONG_SERVER_ID="4"
HYEOPDONG_SERVER_PORT="11811"
EOF
```

---

## 6. 핵심 개념 및 주의사항

- **`Server ID` vs `ROS_DOMAIN_ID`**:
  - **`Server ID`**: Discovery Server가 여러 대일 때 각 서버를 구분하는 번호(0, 1, 2...). 메인 PC 1대만 쓸 때는 **`0` 고정**. (서버와 클라이언트의 `Server ID`가 다르면 연결 불가)
  - **`ROS_DOMAIN_ID`**: ROS 2 노드들이 같은 통신 그룹에서 대화하기 위한 방 번호. **메인 PC 터미널 2(`env_server.sh`)와 클라이언트(`env_client.sh`)가 반드시 같아야 함.**
- **통신이 안 될 때 점검 순서**:
  1. 클라이언트에서 `ping <메인PC_Wi-Fi_IP>` 통과 여부 확인 (안 되면 공용 Wi-Fi 클라이언트 격리 또는 방화벽 `sudo ufw status` 확인).
  2. 양쪽의 `ROS_DOMAIN_ID`, `ROS_DISCOVERY_SERVER`, `Server ID` 일치 여부 확인.
  3. 필요 시 `ros2 daemon stop && ros2 daemon start`로 데몬 재시작.
- **동시 제어 주의**: 여러 노트북에서 동시에 로봇 모션 스크립트를 실행하면 명령이 충돌하므로 한 번에 한 노트북만 제어 코드를 실행하세요.
