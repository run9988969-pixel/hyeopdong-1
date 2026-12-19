# M0609 + RG2 모니터 / 운영자 HMI (`m0609_monitor`)

로봇 상태 모니터링과(옵션) 제어를 한 화면에서 제공하는 웹 HMI(`:8609`)와 데스크톱(PyQt) 모니터.
**읽기는 `dsr_controller2`에 직결**하고, **쓰기(모션·E-STOP·제어권)는 항상 아비터 노드(`/cell/arbiter/*`)를 거친다.**

## 실행 모드

| 명령 | 모드 | 설명 |
|---|---|---|
| `monitor --web` | 읽기 전용 웹 | 모든 제어 API가 403. 상태·3D·기록 보기 |
| `monitor --web --enable-control --use-ros2-arbiter` | 제어 웹 (운영 기본) | PIN·제어권(Lease)·RBAC 후 수동제어·티칭·공정·E-STOP. `cell_bringup.launch.py`가 이 모드로 기동 |
| `monitor --web --demo [--enable-control]` | 로봇 없는 데모 | 예시 데이터로 UI·티칭 확인 |
| `monitor [--demo]` | 데스크톱(PyQt5+VTK) | 로컬 보조용 |

```bash
cd ~/workspace/hyeopdong-1
colcon build --symlink-install --packages-select hyeopdong_interfaces m0609_monitor
source install/setup.bash

ros2 run m0609_monitor monitor --web --enable-control --use-ros2-arbiter --host 0.0.0.0 --port 8609
ros2 run m0609_monitor monitor --web --demo --enable-control --pin 1234
ros2 run m0609_monitor monitor --node-name monitor_jsb      # 다른 모니터와 노드명 충돌 방지
ros2 run m0609_monitor monitor --station-config config/station.yaml
```

접속: `http://localhost:8609` (같은 네트워크: `http://<실행 PC IP>:8609`). 제어 모드의 PIN은 실행 터미널에 출력되며 `--pin`/`--admin-pin`/`--dev-pin`으로 고정한다.
`--host`를 지정하지 않으면 로컬만 열린다. 읽기 전용 모드는 인증이 없으므로 외부에 열 때 주의.
창 모니터와 웹을 동시에 켜면 드라이버 조회가 두 배가 되므로 하나만 켠다.

## 화면 (탭)

모니터링(3D · TCP · 외력 · 관절) · 수동 제어 · 좌표 티칭 · 진단/시스템 · 공정 관리. 역할(viewer/operator/admin/dev)에 따라 보이는 항목과 제어 가능 범위가 달라진다 ([docs/hmi_overview.md](../../docs/hmi_overview.md)).

## 데이터 소스

| 데이터 | 소스 |
|---|---|
| 관절·그리퍼·알람·연결 | `/dsr01/joint_states`, `gripper_joint_states`, `error`, `robot_disconnection` 직결 구독 |
| **외력 (TCP/관절 토크)** | `/rt_topic/external_tcp_force`, `/rt_topic/external_joint_torque` (RT 토픽, 모션 중에도 갱신). 2초간 수신이 없으면 `GetToolForce`/`GetExternalTorque` 서비스 폴링으로 자동 폴백 — 드라이버 `use_rt_topic_pub: true` 설정은 [docs/operations.md](../../docs/operations.md) |
| 아비터/공정 상태 | `/cell/arbiter/status`, `/cell/fsm/status` |
| 쓰기 | `ros2_proxy`(Lease·E-STOP·transition·jog·execute_motion), `fsm_bridge`(주문·판정·RunOrder) |

## 설정

`config/monitor.yaml` — 폴링 주기, 외력 경고 기준(`warn_force_n`), 한계 거리 경고(`warn_margin_mm`), 로그 경로(`log_dir`), 폴링 주기(`poll_hz`). 저장 후 재실행하면 적용.

## 기록 (로그 저장)

우측 상단 **● 기록 시작/정지**. 기록마다 `~/m0609_logs/날짜_시각_메모/`가 생긴다.

| 파일 | 내용 |
|---|---|
| `data.csv` | 약 20 Hz — 시각, TCP, 관절, 외력, 관절별 외력 토크, 로봇 상태 |
| `events.csv` | 알람·상태 변화·메모(`level=memo`)·ROS 노드 켜짐/꺼짐(`level=node`) |
| `memo.txt` | 시작/기록 중 입력한 메모 |

ROS 노드 켜짐/꺼짐은 우측 **ROS 노드** 칸에도 표시된다(Discovery Server 연결 시 다른 PC 노드 포함).

## 기능 추가 (데스크톱 모니터)

파일을 넣으면 자동으로 나타난다. 패널은 `m0609_monitor/panels/`(`_template.py` 복사), 3D 표시는 `m0609_monitor/layers/`(`base_frame.py` 참고). `refresh(s)`의 `s`는 `core/state.py`의 `Snapshot`이며, 다른 토픽/서비스는 패널 `setup(source)`에서 `source.subscribe/poll`로 연결한다.

## 폴더 구조

```
m0609_monitor/
  app.py                 진입점(창/웹/데모 분기)   web_server.py, web_static/  웹 HMI(three.js 포함)
  core/                  ros_source(구독·폴링·RT) · state · cell_state(상태 해석) · command_client · robot(기구학)
  routes_*.py, rbac.py   HTTP 라우트 · 역할 필터   fsm_bridge.py  FSM 호출
  scene/ layers/ panels/ 데스크톱 3D·패널
```

## 알아둘 점

- 외력은 RT 토픽을 쓰면 `movej`/`movel` 중에도 갱신된다. RT 토픽이 없으면 서비스 폴링 폴백이라 모션 중 외력·상태가 끊길 수 있다(드라이버가 모션 완료까지 다른 서비스에 응답하지 않음).
- 구동 한계 거리는 팔 길이로 계산하며 자체 충돌·주변 장애물은 반영하지 않는다.
- 시뮬레이션(`--demo`, virtual)의 외력 값은 실제 외력이 아니다.
- 서비스 폴링은 조회마다 드라이버 터미널에 로그가 한 줄씩 남는다.

## 테스트

```bash
python3 -m pytest src/m0609_monitor/test -q      # 이 패키지
```
