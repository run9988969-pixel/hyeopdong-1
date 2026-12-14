# M0609 + RG2 모니터

로봇의 상태를 **보기만 하는** 화면입니다. 로봇을 움직이거나 멈추는 기능은 없습니다.

## 실행

```bash
cd ~/workspace/hyeopdong-1
colcon build --packages-select m0609_monitor --symlink-install
source install/setup.bash

ros2 run m0609_monitor monitor                                   # 로봇(또는 에뮬레이터)에 연결 (읽기 전용)
ros2 run m0609_monitor monitor --demo                            # 로봇 없이 예시 데이터로 화면·티칭 확인
ros2 run m0609_monitor monitor --node-name monitor_jsb           # 다른 모니터와 노드명 충돌 방지
ros2 run m0609_monitor monitor --enable-control                  # 상단 E-STOP 버튼 활성화
ros2 run m0609_monitor monitor --station-config config/station.yaml  # 티칭 좌표 저장 경로 지정
ros2 run m0609_monitor monitor --web                             # 브라우저로 보기 (--demo와 함께 쓸 수 있음)
```

로봇(에뮬레이터)은 평소처럼 다른 터미널에서 먼저 켭니다.

## 웹으로 보기

`--web`으로 실행한 뒤 브라우저에서 `http://localhost:8609`를 엽니다. 창으로 보는 모니터와 같은 값이 나옵니다.

- 처음에는 **실행한 PC에서만** 열립니다. 휴대폰 등 다른 기기에서도 보려면 `--host 0.0.0.0`을 붙이고 `http://<실행한 PC의 IP>:8609`로 접속합니다. 비밀번호가 없어 같은 네트워크의 누구나 볼 수 있습니다.
- 로봇을 움직이는 기능은 없습니다. 기록 시작/정지는 실행한 PC의 브라우저에서만 됩니다.
- 포트를 바꾸려면 `--port 번호`를 붙입니다.
- 창 모니터와 동시에 켜면 드라이버 조회가 두 배가 되므로 하나만 켜는 것이 좋습니다.

## 설정

`config/monitor.yaml`에서 외력 경고 기준, 한계 거리 경고 기준 등을 바꿉니다. 저장한 뒤 다시 실행하면 적용됩니다.

## 기록 (로그 저장)

오른쪽 위 **● 기록 시작**을 누르면 저장을 시작하고, 다시 누르면 멈춥니다. 기록마다 `~/m0609_logs/날짜_시각_메모/` 폴더가 생깁니다.

기록 버튼 왼쪽 칸에 **실행한 프로그램 이름**(예: `simple_move`)을 적고 시작하면 폴더 이름과 `memo.txt`에 남습니다. 기록 중에 칸에 적고 Enter를 누르면 그 시각에 메모가 추가됩니다. 저장 위치는 `config/monitor.yaml`의 `log_dir`에서 바꿉니다.

| 파일 | 내용 |
|---|---|
| `data.csv` | 약 20 Hz로 저장한 시각, TCP, 관절, 외력, 관절별 외력 토크, 로봇 상태 |
| `events.csv` | 알람과 상태 변화, 메모 (`level`이 `memo`), ROS 노드 켜짐/꺼짐 (`level`이 `node`) |
| `memo.txt` | 시작할 때와 기록 중에 적은 메모 |

### ROS 노드 기록

오른쪽의 **ROS 노드** 칸에 지금 보이는 노드와 켜짐/꺼짐이 나오고, 기록 중이면 `events.csv`에도 남습니다. 디스커버리 서버에 연결돼 있으면 **다른 PC에서 실행한 프로그램도** 보입니다.

- 남는 것은 파일 이름이 아니라 코드에서 정한 **노드 이름**입니다 (예: `simple_move` → `/dsr01/rokey_move`).
- 모니터와 같은 PC에서 방금 실행한 프로그램은 `(이 PC에서 실행: ros2 run rokey simple_move)`처럼 실행 명령도 붙습니다 (프로세스 목록에서 찾은 추정).
- 티칭 펜던트에서 돌린 DRL 프로그램, 아주 짧게 끝나는 `ros2 service call`은 잡히지 않습니다.
- 드라이버 노드처럼 '실행 중 프로그램'에서 뺄 노드는 `config/monitor.yaml`의 `system_nodes`에서 바꿉니다.

- 화면의 시계와 `time` 열은 같은 PC 시각입니다. 영상에 시계가 보이게 찍으면 로그와 맞출 수 있습니다.
- 외력과 상태는 **새 값이 없으면 빈칸**입니다. `force_age_s`는 그 외력 값을 받은 뒤 지난 시간(초)입니다.

## 기능 추가

파일을 넣으면 자동으로 나타납니다. 기존 코드는 고치지 않아도 됩니다.

| 추가할 것 | 넣을 곳 | 시작하는 방법 |
|---|---|---|
| 패널 | `m0609_monitor/panels/` | `_template.py`를 다른 이름으로 복사 |
| 3D 표시 | `m0609_monitor/layers/` | `base_frame.py` 참고 |

- `refresh(s)`의 `s`에 들어 있는 값은 `core/state.py`의 `Snapshot`에 정리되어 있습니다.
- 다른 토픽이나 서비스가 필요하면 패널의 `setup(source)`에서 `source.subscribe(...)` 또는 `source.poll(...)`을 부릅니다.
- 추가한 파일에 오류가 있어도 나머지 화면은 계속 동작하고, 오류 내용은 터미널에 나옵니다.

## 폴더 구조

```
m0609_monitor/
  app.py      창과 배치
  web_server.py, web_static/  브라우저로 보는 화면 (three.js 포함, MIT)
  theme.py    색
  widgets.py  막대, 그래프 부품
  core/       값 수신(ros_source), 상태 저장(state), 기구학 계산(robot), 자동 불러오기(plugin)
  scene/      3D 화면
  layers/     3D 표시 요소
  panels/     화면 패널
```

## 알아둘 점

- **`movej`/`movel`이 실행되는 동안 외력과 로봇 상태가 갱신되지 않습니다.** 드라이버가 동작이 끝날 때까지 다른 요청에 답하지 않기 때문입니다. 그동안 화면에는 "드라이버 응답 대기"가 나옵니다. 로봇 그림, TCP, 한계 거리는 계속 갱신됩니다.
  해결용 드라이버 수정안이 `optional/driver_monitor.patch`에 있습니다 (적용되지 않은 상태, 에뮬레이터에서만 시험함).
- 구동 한계 거리는 팔 길이로 계산합니다. 자체 충돌과 주변 장애물은 반영하지 않습니다.
- 시뮬레이션의 외력 값은 실제 외력이 아닙니다.
- 상태를 조회할 때마다 드라이버 터미널에 로그가 한 줄씩 남습니다.

## 시험

```bash
python3 -m pytest test
```
