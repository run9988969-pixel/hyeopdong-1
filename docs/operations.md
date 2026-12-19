# 운영 가이드 — 메인 PC 기동 · 환경 체크리스트

대상: 실기(M0609 + RG2) 시연·테스트 담당. 개발 PC 빌드/테스트는 [../README.md](../README.md).

## 1. PC 구성

| PC | 역할 | 실행 |
|---|---|---|
| **메인 PC** (`ms04@172.24.1.204`) | 로봇 랜선 연결, 두산 드라이버 + 셀 노드 | `m0609_rg2_bringup` + `cell_bringup.launch.py` |
| 개발 PC | 코드 개발, mock 테스트, (선택) 원격 브링업 접속 | `mock:=true` 기동 또는 `settings/net/env_client.sh` |

환경 스크립트(`settings/net/`)는 현재 터미널에만 적용된다.
- `env_local.sh` — **로컬 격리**: Discovery Server 해제 + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + 도메인/워크스페이스 로드. 이 PC 한 대에서 드라이버와 셀을 함께 띄울 때 사용
- `env_host_local.sh` — DDS 격리만
- `env_server.sh`/`run_discovery_server.sh`/`env_client.sh` — 멀티 PC Discovery Server 모드 (원격 개발용)

## 2. 표준 디렉터리 배치 및 코드 반영 후 빌드 (메인 PC)

메인 PC와 개발 PC 모두 같은 상위 폴더(`~/workspace/`) 안에 `ws_cobot_pjt/`와 `hyeopdong-1/`을 나란히 둔다. `settings/net/*.sh`는 `../ws_cobot_pjt/ws_dsr`를 상대 경로로 자동 탐지한다 *(미이동 PC의 `~/ws_cobot_pjt/ws_dsr`도 자동 폴백)*.

```bash
cd ~/workspace/hyeopdong-1
git pull
source /opt/ros/jazzy/setup.bash && source ../ws_cobot_pjt/ws_dsr/install/setup.bash
colcon build --symlink-install --packages-select hyeopdong_interfaces   # .msg/.srv 변경 시 먼저
colcon build --symlink-install
source install/setup.bash
```

`ArbiterStatus.msg`(`tcp_pose_valid`), `GetOrderSteps.srv` 등 인터페이스가 바뀐 뒤에는 `hyeopdong_interfaces`를 먼저 다시 빌드하지 않으면 `client_web` 등이 `ImportError`로 뜨지 않는다.

> 기존 `~/ws_cobot_pjt`를 `~/workspace/ws_cobot_pjt`로 옮겼다면 `ws_dsr`의 `build/`·`install/`에 구 절대 경로가 남아 있으므로 `cd ~/workspace/ws_cobot_pjt/ws_dsr && rm -rf build install log && colcon build --symlink-install` 후 `hyeopdong-1`도 재빌드한다.

## 3. 외력 RT 토픽 설정 (`dsr_controller2.yaml`)

HMI 외력 그래프가 **모션 중에도 끊기지 않게** 하려면 드라이버가 RT 토픽을 발행해야 한다. (미설정이어도 서비스 폴링으로 자동 폴백되지만 모션 중 끊김)

파일: `../ws_cobot_pjt/ws_dsr/src/doosan-robot2/dsr_controller2/config/dsr_controller2.yaml` (`~/workspace/` 기준)

```yaml
use_rt_topic_pub: true
rt_timer_ms: 50
# external_tcp_force / external_joint_torque 항목이 활성화되어 있어야 함
```

주의:
1. **들어쓰기는 공백만** (탭 문자 금지 — YAML 파싱 실패로 토픽이 안 나옴. 2026-12-19 실제 장애)
2. 수정 후 `install/dsr_controller2/share/dsr_controller2/config/`에도 복사하거나 `colcon build`로 반영 (src만 고치면 적용 안 됨)
3. 검증:
   ```bash
   python3 -c "import yaml,sys;yaml.safe_load(open(sys.argv[1]))" <yaml경로>
   ros2 topic echo /rt_topic/external_tcp_force --once
   ```

## 4. 실기 기동 순서

```bash
# 터미널 1 — 두산 드라이버 (실기)
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345
#   에뮬레이터: mode:=virtual host:=127.0.0.1  (Docker dsr01_emulator 자동 기동)

# 터미널 2 — 셀 전체 (아비터 + FSM + HMI :8609 + 고객 웹 :8610)
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
ros2 launch block_control cell_bringup.launch.py            # skills:=gateway (기본)
# 실기 알고리즘 스크립트 모드: ... skills:=script
```

확인:
- HMI `http://<메인PC>:8609` 상단 `웹서버 / 드라이버 / 토픽` 표시가 모두 녹색
- 외력 그래프가 움직이면 RT 토픽 OK
- PIN은 `cell_bringup` 터미널에 출력 (고정하려면 `pin:=1234 admin_pin:=91234`)

> 중복 기동 금지: 메인 PC와 개발 PC에서 동시에 `cell_bringup`을 띄우지 않는다.

## 5. 현장 좌표(`config/station.yaml`) 관련

저장소의 `config/station.yaml`은 팀 공유 기준 티칭값이다. **공유 시점 이후 기구·보드 위치가 바뀌었다면 수치(보드 기준점, 레인, z)와 스킬 파라미터(깊이·누름·보정값)를 현장에서 다시 조정해야 한다.** HMI 티칭 탭에서 저장하면 워크스페이스 루트 `config/station.yaml`이 갱신되고(`station_tf_node`가 1초 주기로 재로드), 다른 파일명으로 저장한 스냅샷(`config/*_pivot.yaml`, `station_record.yaml`)은 `.gitignore` 대상이다.

## 6. 문제 해결 요약

| 증상 | 원인 | 조치 |
|---|---|---|
| 외력 그래프가 모션 중 끊김 | RT 토픽 미발행(폴링 폴백) | §3 |
| `ImportError: GetOrderSteps` 등 | interfaces 미재빌드 | §2 |
| `monitor` 즉시 종료 `skip_if` TypeError | 구버전 `ros_source.py` | `git pull` |
| HMI에 드라이버/토픽 회색 | 드라이버 미기동 또는 도메인/DDS 불일치 | `ros2 node list`, `ROS_DOMAIN_ID`·`env_*.sh` 확인 |
