# 관리자 HMI 연결 단위 테스트 기록: 운전 모드 전환 · 운전 속도

| 항목 | 내용 |
|---|---|
| 날짜 | 2026-12-14 |
| 브랜치 | `feat/admin-hmi` (`feat/web-hmi` `a60409e` 기준) |
| 대상 기능 | 수동/자동 운전 모드 전환, 운전 속도(1~100 %) 변경 |
| 환경 | Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12.3 · pytest 7.4.4 · gjs 1.80.2 |
| 결과 요약 | 자동 테스트 **35개 모두 통과** (게이트웨이 5 · 모니터 30) · 화면 JS 5개 문법 통과 · 결함 주입 3건 모두 검출 |
| 실제 로봇 | 모드 전환, 직접교시, 티칭 저장, 그리퍼, 자동 복귀 확인 (2026-12-14) · 나머지는 5장 |

원본 로그는 `docs/tests/logs/`에 있습니다.

---

## 1. 연결 구조와 시험 범위

명령은 아래 순서로 전달됩니다. 연결마다 무엇을 어떻게 시험했는지 2장에 정리했습니다.

```
브라우저 manual.js ─①→ web_server API ─②→ ControlGate(PIN 제어권)
                                  └─③→ CommandClient ─④→ RobotGateway(안전 검사·직렬화·감사 로그)
                                                              └─⑤→ Backend ─⑥→ 두산 드라이버 서비스
                                                                    (Mock / Doosan)
```

| 연결 | 시험 방법 | 상태 |
|---|---|---|
| ① 화면 → API | JS 문법 검사 + API 시험에서 정적 파일 응답 확인 | 문법만 확인, 화면 조작은 미실시 |
| ② API → 제어권 | HTTP 시험 (PIN 없이 요청 → 거부) | 통과 |
| ③ API → CommandClient | HTTP 시험 (실제 서버를 띄우고 요청) | 통과 |
| ④ CommandClient → Gateway | 게이트웨이 단위 시험 + HTTP 시험 | 통과 |
| ⑤ Gateway → Backend | Mock 백엔드로 단위 시험, 기본 백엔드 미지원 처리 시험 | 통과 |
| ⑥ Doosan 백엔드 → 드라이버 | 실제 로봇에서 HMI로 시험 (5장) | 모드 전환·그리퍼 확인, 나머지 진행 중 |

---

## 2. 연결별 테스트 과정과 결과

### ⑤ Gateway → Backend · ④ CommandClient → Gateway

파일: `src/robot_gateway/test/test_gateway.py`

#### T1. `test_gateway_robot_mode_and_speed`: 입력 검사와 상태 반영

과정
1. Mock 백엔드로 게이트웨이를 만든다.
2. 모드에 잘못된 값 `turbo`를 보낸다.
3. 로봇이 움직이는 중(`moving=True`)에 `manual`로 전환을 요청한다.
4. `manual`로 전환하고, 대문자 `AUTO`로 다시 자동 전환한다.
5. 속도에 `0`, `101`, `'fast'`를 보낸 뒤 `30`을 보낸다.
6. 감사 로그 맨 위 항목을 확인한다.

| 확인 항목 | 기대 | 결과 |
|---|---|---|
| 잘못된 모드 `turbo` | 거부 | ✅ 거부 |
| 움직이는 중 수동 전환 | 거부, 백엔드 모드는 `auto` 유지 | ✅ |
| `manual` → `AUTO` 전환 | 둘 다 성공, 대소문자 무관 | ✅ |
| 속도 `0` / `101` / `'fast'` | 모두 거부, 기억된 속도는 `None` 유지 | ✅ |
| 속도 `30` | 성공, 게이트웨이·백엔드 모두 30 | ✅ |
| 감사 로그 | 마지막 항목이 `set_speed` | ✅ |

#### T2. `test_gateway_speed_not_blocked_by_running_motion`: 동작 중 처리

과정
1. 조그 명령이 끝나지 않고 대기하는 백엔드를 만든다 (실제 로봇이 움직이는 상황을 흉내).
2. 다른 스레드에서 조그를 실행하고, 실행이 시작될 때까지 기다린다.
3. 조그가 실행 중인 상태에서 속도 20 %와 수동 모드 전환을 요청한다.

| 확인 항목 | 기대 | 결과 |
|---|---|---|
| 동작 중 속도 변경 | **바로 성공** (감속을 기다리게 하면 안 됨) | ✅ |
| 동작 중 모드 전환 | 거부 ("다른 동작 실행 중") | ✅ |

#### T3. `test_base_backend_reports_unsupported`: 기능이 없는 백엔드

과정: 모드·속도 기능을 구현하지 않은 최소 백엔드로 게이트웨이를 만들고 두 명령을 보낸다.

| 확인 항목 | 기대 | 결과 |
|---|---|---|
| 모드 전환, 속도 변경 | 오류로 멈추지 않고 "지원하지 않음"으로 실패 응답 | ✅ |
| 기억된 속도 | `None` 유지 | ✅ |

기존 시험 2개(`test_gateway_mock_operations_and_audit`, `test_gateway_estop_bypasses_motion_lock`)도 그대로 통과했습니다.

### ② API → 제어권 · ③ API → CommandClient (실제 HTTP)

파일: `src/m0609_monitor/test/test_web_hmi.py` 중 `test_web_hmi_api_auth_station_manual_and_estop`

과정
1. 데모 데이터 소스와 Mock 백엔드로 웹 서버를 실제로 띄운다 (임의 포트, 127.0.0.1).
2. PIN 없이 수동 명령을 보내 거부되는지 본다 (기존 시험 부분).
3. 작업자 PIN으로 제어권을 받아 토큰을 얻는다.
4. 아래 순서로 새 API를 호출한다.

| 순서 | 요청 | 기대 | 결과 |
|---|---|---|---|
| 1 | `POST /api/manual/speed` `{percent:150}` | 400 거부 | ✅ 400 |
| 2 | `POST /api/manual/speed` `{percent:40}` | 200, 상태 스트림 `operation.speed_pct` = 40 | ✅ |
| 3 | 데모 로봇을 움직이게 한 뒤 `robot_mode` `{mode:'manual'}` | 400 거부 (움직이는 중) | ✅ 400 |
| 4 | E-STOP으로 멈추고 0.6초 대기 후 `robot_mode` `{mode:'manual'}` | 200, 상태 스트림 `info.mode` = 0 | ✅ |
| 5 | `robot_mode` `{mode:'auto'}` | 200 | ✅ |
| 6 | `robot_mode` `{mode:'x'}` | 400 거부 | ✅ 400 |

기존 시험 부분(PIN 없을 때 403, 좌표 저장, 조그, 그리퍼, 홈, E-STOP, 안전정지 해제, 감사 로그)도 모두 통과했습니다. 모니터 패키지 전체 30개 시험 통과: `logs/m0609_monitor_pytest.log`

### ① 화면 → API

- 방법: 이 PC에 Node.js가 없어 GNOME JS 엔진(`gjs`)으로 문법만 검사했습니다. `import`/`export` 선언을 지우고 나머지를 파싱하는 방식입니다. 검사 스크립트: `logs/js_syntax_check.gjs.js`
- 결과: `app.js`, `scene.js`, `panels/control.js`, `panels/manual.js`, `panels/teach.js` 모두 통과
- 참고: 처음 돌렸을 때 `app.js`와 `scene.js`가 실패로 나왔는데, 검사 스크립트가 `import` 줄을 처리하지 못해서였습니다. 스크립트를 고친 뒤 통과했습니다. 코드 문제는 아니었습니다.
- 한계: 문법만 본 것입니다. 버튼 활성/비활성 같은 동작은 5장의 화면 확인이 필요합니다.

---

## 3. 결함 주입 시험 (테스트가 실제로 오류를 잡는지)

게이트웨이 안전 검사를 일부러 하나씩 망가뜨린 뒤 시험을 돌리고, 끝나면 원본으로 되돌렸습니다. 원본과 같은지는 `cmp`로 확인했습니다. 로그: `logs/fault_injection.log`

| 주입한 결함 | 잡아낸 시험 | 결과 |
|---|---|---|
| 움직이는 중 모드 전환 차단을 제거 | T1 | ✅ 실패로 검출 |
| 속도 1~100 % 범위 검사를 제거 | T1 | ✅ 실패로 검출 |
| 모드 전환을 동작 잠금 없이 실행 | T2 | ✅ 실패로 검출 |
| (원복 후) | 전체 | ✅ 5개 통과 |

---

## 4. 다시 돌리는 방법

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash     # dsr_msgs2

# 게이트웨이
cd ~/co_op_3_ws/hyeopdong-1/src/robot_gateway
python3 -m pytest -v test

# 모니터 (ROS Jazzy의 Python 3.12로 실행)
cd ~/co_op_3_ws/hyeopdong-1/src/m0609_monitor
PYTHONPATH=$PWD:$PWD/../robot_gateway:$PYTHONPATH /usr/bin/python3.12 -m pytest -v test
```

> 주의: 이 PC는 `python3`이 3.14라서 모니터 시험이 `ament_index_python` 모듈을 찾지 못하고 수집 단계에서 실패합니다. ROS Jazzy가 쓰는 `/usr/bin/python3.12`로 돌려야 합니다.

---

## 5. 실제 로봇 시험

실제 로봇(M0609 + RG2)에 HMI를 연결해 진행합니다. 결과가 빈 칸은 아직 하지 않은 항목입니다.

| # | 연결 | 과정 | 기대 | 결과 |
|---|---|---|---|---|
| R1 | ⑥ 모드 → 드라이버 | HMI에서 수동 모드 ↔ 자동 모드 전환 | 전환되고 HMI 표시가 따라 바뀜 | ✅ 12/14 자동↔수동 전환 확인 |
| R2 | ⑥ 직접교시 | 수동 모드에서 손목 직접교시 버튼을 누른 채 손으로 끌기 | 로봇이 손을 따라 움직임 | ✅ 12/14 확인 |
| R3 | 티칭 연결 | 수동 모드 상태에서 「좌표 티칭」 탭의 저장 버튼 누르기 | `station.yaml`에 현재 좌표 저장 | ✅ 12/14 11:30 HMI 저장 API(작업자 제어권)로 현재 TCP를 `p00`에 저장 → `config/station.yaml`에 같은 값 기록 확인. 시험 위치는 홈 자세(367.36, 3.76, 214.33)라 실제 원점 값 아님 |
| R4 | 모드 유지 | 수동 모드로 1분 동안 두기 | 드라이버가 스스로 자동으로 되돌리지 않음 (`dsr_controller2.cpp:3082` 확인용) | |
| R5 | ⑥ 자동 복귀 | 수동 → 자동 전환 후 이동 명령 | 정상 이동 | ✅ 12/14 감사 로그: 11:17:55 자동 전환 → 11:18:02 홈 복귀 완료 |
| R6 | ⑥ 속도 | 속도 30 % 적용 후 홈 복귀 | 평소보다 느리게 이동 | |
| R7 | ⑥ 동작 중 감속 | 홈 복귀 중에 속도 10 % 적용 | 동작 중 바로 느려짐 | |
| R8 | ① 화면 | 수동 모드일 때 조그·홈·후퇴 버튼 | 비활성(회색), 그리퍼는 활성 | |
| R9 | ① 화면 | 제어권 없이 모드·속도 버튼 | 모두 비활성 | |
| R10 | ⑥ 그리퍼 → 드라이버 | HMI에서 그리퍼 열기 / 닫기 | RG2가 열리고 닫힘 | ✅ 12/14 열기·닫기 확인 |

안전: R2와 R7은 한 사람이 펜던트 비상정지 버튼을 잡고 진행합니다.
