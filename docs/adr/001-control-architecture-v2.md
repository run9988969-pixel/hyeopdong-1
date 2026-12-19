# ADR-001: hyeopdong-1 제어·안전·MoveIt·HMI 아키텍처 v2.0 채택 과정 및 근거

> **문서 성격**: Architecture Decision Record (설계 의사결정 및 근거 기록)  
> **작성일**: 2026-12-15  
> **대상 문서**: [시스템 아키텍처 v2.0](../architecture.md) · [단위·통합 테스트 피라미드 가이드](../unit_test_guide.md) · [웹 분리·RBAC 계획](../web_plan.md)  
> **근거 소스**: `feat/web-hmi` (`651c91f`), `origin/feat/moveit-avoid` (`2c0f42b`), `ws_dsr` 두산 드라이버 소스 (`dsr_controller2.cpp`, `dsr_hw_interface2.cpp`), 2026-12-14 실기 테스트 기록


> **현행화 주의 (2026-12-19)**: 결정 근거(단일 쓰기 창구·실측)는 유효하나, 전송 수단은 로컬 HTTP(`:8608`)에서 ROS 2 `/cell/arbiter/*`로 바뀌었다. 현행 구조: [node_topology.md](../design/node_topology.md)

---

## 0. 아키텍처 진화 요약 (왜 v1.1에서 v2.0으로 전환했는가)

우리 시스템의 제어 아키텍처는 단계적 실기 검증을 거치며 세 번 진화했습니다.

1. **초기 단계 (v1.0 — 분산 스크립트 + 읽기 전용 모니터)**:
   - 팀원 각자가 FastDDS Discovery Server로 `/dsr01/*`에 직접 붙어 `movej`/`movel`을 호출하고, `m0609_monitor`는 3D 모니터링 전용으로 동작.
   - **한계**: 제어권 중재 없음, 비상 정지 후 다음 루프 차단 불가, 좌표 하드코딩.
2. **과도기 (v1.1 — 웹 HMI 내장 `robot_gateway` + 2단 E-STOP + HTTP API `651c91f`)**:
   - `robot_gateway`를 도입해 단일 쓰기 관문, 서버 E-STOP 래치(`423 Locked`), `AUTO/MANUAL` 중재, `station.yaml` v2, 통신 RTT 진단, 원격 개발용 HTTP `GatewayClient`까지 구현(`pytest` 46 passed).
   - **실기 검증 및 외부 산업용 기준 대조에서 드러난 4가지 구조적 한계**:
     - ① **실기 안전정지 데드락 사고 (2026-12-14 21:31:55)**: 외력 `66.2 N`으로 `SAFE_STOP`이 걸린 상태에서 `21:32:33` `[안전 홈 복귀]`(동기 `movel`)가 차단되지 않고 호출됨 → `dsr_controller2` 기본 `MutuallyExclusive` 콜백 그룹이 점유되어 이후 모든 `set_robot_control`, `set_robot_mode`, `move_line` 서비스가 타임아웃(상단 LED: `● 웹서버 초록 · ● 토픽 초록 101.8Hz · ● 드라이버 노랑 RTT —`). 오직 독립 스레드 `cb_group_`에 있는 `move_stop`만 응답.
     - ② **네트워크 경계 취약점**: Discovery Server 공유 상태에서는 외부 스크립트가 `robot_gateway`를 우회해 `/dsr01/*`를 직접 호출하는 것을 막을 수 없음.
     - ③ **게이트웨이 결합 & TTL 부재**: `RobotGateway`가 웹 HMI 프로세스 안에 묶여 있고, `acquire_auto_lease()`에 TTL/Heartbeat가 없어 원격 클라이언트 크래시 시 `AUTO` 상태가 영구 고착됨.
     - ④ **두산 드라이버 실측 함정**: 실제 `ws_dsr` 드라이버 소스를 확인한 결과 `dsr_controller2.cpp`의 자동 리셋 활성, `set_robot_control`의 무조건 `true` 반환, `dsr_hw_interface2.cpp`의 `real`(`servoj_rt`) vs `virtual`(`amovej`) 실행 분기를 확인.
3. **목표 구조 (v2.0 — 본 ADR의 결론)**:
   - 산업용 협동로봇 표준(ISO 10218, PackML, RBAC, 4단계 테스트 피라미드)에서 **구조적으로 합리적인 요소는 전면 채택**하되, **두산 드라이버 실측 특성과 24×24×7층 레고 조립 ROI에 맞지 않는 요소는 의도적으로 변형·단순화**했습니다.

---

## 1. 결정별 상세 과정 · 대안 비교 · 근거

### 결정 1: FastDDS Discovery Server 공유 → 호스트 PC `LOCALHOST` 격리 + HTTP/WS 게이트웨이 단일 진입

- **발단·문제**: 여러 팀원 PC가 FastDDS Discovery Server로 실물 로봇의 `/dsr01/*` 토픽·서비스를 공유하면, 누구든 테스트 스크립트나 MoveIt 데모를 잘못 실행할 때 `robot_gateway`를 우회해 실물 로봇에 직접 명령이 들어감. `NodeWatcher`는 이미 실행된 뒤에 사후 감지할 뿐 차단이 불가능함.
- **검토한 대안**:
  - *대안 A (기존 유지)*: Discovery Server 공유 + 팀원 구두 합의("게이트웨이만 쓰기") + `NodeWatcher` 감시.
  - *대안 B (채택)*: 로봇 직결 메인 PC 1대만 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`*(ROS 2 Jazzy 기준)*로 `/dsr01/*`를 로컬 루프백에 격리. 외부 PC·브라우저는 메인 PC 게이트웨이의 HTTP/WS API(`GatewayClient` / 웹 HMI)로만 통신.
  - *대안 C (부분 기각)*: 메인 PC 로컬 격리 + 외부 통신을 `rosbridge_server` + 커스텀 ROS 2 `arbiter_interfaces`(`.msg`/`.srv`/`.action`)로 통일.
- **채택 근거**:
  1. **인프라 레벨 강제**: 단일 제어권(Single Control Authority)은 개발자 규율이 아니라 네트워크 경계로 강제해야 사고가 0%가 됨.
  2. **Wi-Fi DDS 불안정 제거**: 교실/실험실 Wi-Fi에서 멀티 PC DDS 멀티캐스트/디스커버리는 패킷 손실과 데몬 꼬임이 잦음. ROS DDS는 메인 PC 유선/루프백 안에 가두고, 외부 노트북·브라우저는 TCP 기반 HTTP+SSE/WS로 붙는 편이 훨씬 안정적.
  3. **대안 C 대비 HTTP/JSON 우위**: 우리 팀에는 ROS 2가 없는 브라우저(`block_world_game`, 웹 HMI)와 순수 Python 테스트 스크립트가 공존하며, 이미 `651c91f`에서 무의존 `GatewayClient`와 `/api/gateway/*`를 구축 완료. CMake 메시지 패키지(`arbiter_interfaces`) 컴파일을 모든 팀원 PC에 강제하지 않아도 동일한 프로세스·네트워크 격리 효과를 얻음.

---

### 결정 2: `m0609_monitor` 내장 객체 → 독립 Arbiter 데몬(`m0609_arbiter`) + TTL/Heartbeat `LeaseManager`

- **발단·문제**:
  - 현재 `RobotGateway`는 `m0609_monitor`(`web_server.py`) 프로세스 내부 객체라 웹 UI를 재시작·수정하면 E-STOP 래치, 제어권, 감사 로그가 초기화됨.
  - `gateway.py:147-181`의 `acquire_auto_lease()`에 TTL이 없어, 원격 `GatewayClient`가 크래시하거나 네트워크가 끊기면 `op_mode='auto'`가 해제되지 않고 영구 고착됨.
  - 자동 조립(`AUTO`)과 개발자 단위테스트(`DEV`)가 구분되지 않아 단위테스트 권한 정책이 모호함.
- **검토한 대안**:
  - *대안 A*: `m0609_monitor` 안에 둔 채 TTL만 추가.
  - *대안 B (채택)*: `robot_gateway` 코어를 독립 데몬(`m0609_arbiter`)으로 분리하고, TTL + 주기적 Heartbeat 기반 `LeaseManager`(`AUTO` / `DEV` / `HMI_MANUAL`) 도입.
- **채택 근거**:
  1. **장애 격리 및 RBAC 우회 차단**: 웹 프론트/백엔드나 `block_fsm`이 재기동하더라도 최하단 `m0609_arbiter`는 살아 남아 E-STOP 래치와 수동 복구를 유지함. 동시에 `m0609_arbiter`는 **`127.0.0.1:8608` 로컬 루프백 전용**으로 바인딩해 외부 단말(브라우저·`GatewayClient`)이 반드시 `:8609` RBAC 관문을 거치도록 강제.
  2. **단일 제어권 토큰(Single Authority Token)**: `ControlGate`(PIN·역할 인증)와 `LeaseManager`(점유·TTL)가 이중 토큰으로 충돌하지 않도록 인증 통과 시 `LeaseManager`가 단일 `X-Control-Token`을 발급(`HMI_MANUAL`/`AUTO`/`DEV`).
  3. **자동 안전 정지 (Fail-Safe on Disconnect)**: `AUTO`(5~10초) · `DEV`(10~30초) Lease가 Heartbeat 끊김으로 만료되면 Arbiter가 즉시 `MoveStop(SLOW)` + `HELD`로 전이시켜 제어 주체 없는 로봇 방치를 방지.

---

### 결정 3: 단순 불리언 래치 → PackML 복구 상태머신 + `Assembly State DB (RETRY / SKIP)`

- **발단·문제**:
  - 기존 `_estop_latched` + `_op_mode` 불리언 조합은 "하드웨어/드라이버가 `SAFE_STOP`에 빠졌을 때 게이트웨이가 자동으로 모션을 잠그는 전이"가 없었음 → 2026-12-14 `21:31:55` 외력 `SAFE_STOP` 직후 `21:32:33` `[안전 홈 복귀]`가 그대로 실행돼 드라이버 데드락 유발.
  - 레고 조립 도중 E-STOP이 발생했을 때 로봇을 바로 재개하면, 이미 꽂힌 블록 위에 중복 조립하거나 빈 그리퍼로 조립을 시도하는 작업 데이터 불일치가 발생.
- **채택 근거 (ISO 10218 / PackML 표준 반영)**:
  1. **허용 전이 테이블(`ALLOWED_TRANSITIONS`) 강제**: `ABORTING → ABORTED → CLEARING → MANUAL_RECOVERY → IDLE → EXECUTE / HELD`로 상태 전이를 닫아, 어떤 안전 정지(`SAFE_STOP/OFF/STOP2/OFF2/E_STOP`)에서도 즉시 모든 Lease를 회수하고 모션 명령을 `423 Locked`로 차단.
  2. **물리 E-STOP 우선 + 그리퍼 Fail-Hold**: 웹 HMI 정지 버튼은 통신 지연·프리징 한계가 있으므로 소프트웨어 제어 정지/래치로 명시하고, 물리 안전은 Safety I/O 직결 E-STOP에 의존. 정지 시 RG2 DO 1/2를 유지해 블록 낙하 방지.
  3. **자동 재기동 원천 차단 + State DB 원자성**: `ABORTED` 시 진행 중 블록을 `UNKNOWN_INTERRUPTED`로 기록하고, `MANUAL_RECOVERY`에서 **① Safe Home 도달 + ② 운영자의 `RETRY`/`SKIP` 확정 + ③ `PlanningScene` 재동기화**를 모두 통과해야만 `IDLE`로 복귀하며, 이후 별도 `START` 버튼으로만 `EXECUTE` 재개.

---

### 결정 4: 두산 드라이버(`doosan-robot2`) 실측 4대 함정 대응 — 비동기 모션(`amovel`/`amovej`) + 상태 검증

단순히 이론상 `MultiThreadedExecutor`만 적용해서는 어제 발생한 실기 데드락이 해결되지 않습니다. 실제 `ws_dsr` 드라이버 소스를 직접 읽어 아래 4가지 실측 사실을 확보하고 설계에 반영했습니다.

| 실측 위치 (Primary Source) | 확인된 드라이버 실제 동작 | v2.0 필수 대응 |
|---|---|---|
| `dsr_controller2.cpp:2413-2435` | `motion/move_stop`만 독립 `cb_group_`에 있고, `move_line`/`move_joint`/`get_robot_state`/`set_robot_control`/`set_robot_mode`/`change_operation_speed`/`servo_off`/`jog`가 **모두 기본 `MutuallyExclusive` 콜백 그룹**에 묶여 있음 | ① Arbiter 노드에 `MultiThreadedExecutor` + 콜백 그룹 분리 적용 ② **드라이버 모션 호출을 비동기 `sync_type=1`(`amovel`/`amovej`/`amovesj`, `dsr_controller2.cpp:443-465`) + `check_motion` 폴링으로 전환**해 드라이버 콜백 그룹 블로킹 원천 제거 (`set_speed` 3초 타임아웃 문제도 동시 해결) |
| `dsr_controller2.cpp:409-414` | `set_robot_control_cb`가 `Drfl->set_robot_control()` 반환값을 무시하고 **무조건 `res->success = true`** 반환 | `CLEARING` · `RESET_RECOVERY` 성공 여부를 `res.success`로 판단하지 않고 **호출 후 `GetRobotState` 폴링으로 실제 `STANDBY`/`RECOVERY` 전이 확인** |
| `dsr_controller2.cpp:3056-3098` & `monitor.yaml:20-22` | `OnMonitoringStateCB` 내부 자동 리셋 활성(`SAFE_STOP` 등) + `get_robot_state` 호출마다 드라이버 터미널 로그 출력 | ① 드라이버 자동 리셋 비활성화(패치) 점검 ② 평시 폴링은 `2~5 Hz` 유지하되 **푸시 토픽 `/dsr01/error`(안전 제어기 `group=5`/치명 `level=3`) 및 `/dsr01/robot_disconnection` 수신 즉시 `ABORTING` 트리거**로 이중화해 로그 폭주와 폴링 누락 동시 해결 |
| 두산 제어기 실기 특성 (`SetRobotMode`) | `ROBOT_MODE_MANUAL(0)`은 직접교시(손 조작) 모드라 PC 원격 모션과 제약이 다름 | 복구 중 자동 재기동 차단은 `SetRobotMode(MANUAL)` 강제가 아니라 **Arbiter `PackMLState.MANUAL_RECOVERY`(AUTO/DEV Lease 거부)**로 보장하고, 직접교시는 운영자가 명시 선택 시에만 전환 |

---

### 결정 5: 듀얼 수동 조그 — 정밀 스텝 조그 유지 + Hold-to-Run 연속 조그(250 ms Watchdog) 추가

- **발단·문제**: 기존 `step_jog`(±50 mm, 5~100 mm/s)는 0.5~5 mm 정밀 티칭에는 안전하고 정확하지만, 큰 거리 이동이나 충돌 후 빠른 탈출 시 클릭을 반복해야 하는 불편함이 있음. 반대로 연속 조그만 쓰면 레고 스터드 정밀 티칭이 어렵고, 웹/Wi-Fi 단절 시 로봇이 멈추지 않고 계속 움직이는 치명적 위험이 생김.
- **채택 근거**:
  - **정밀 스텝 조그(`step_jog`) + 연속 Hold-to-Run 조그(`motion/jog`, TCP ≤ 250 mm/s 상한)** 두 모드를 공존시킴.
  - 연속 조그는 브라우저가 50~100 ms 주기로 하트비트를 보내고, Arbiter 20 Hz 타이머가 **250 ms 이상 패킷 단절 시 즉시 `Jog(speed=0)` 전송**하는 Watchdog을 의무화.
  - 특히 `dsr_controller2.cpp:2429`에서 `motion/jog`는 기본 콜백 그룹이므로, `jog(speed=0)` 응답 지연 시 독립 스레드 `motion/move_stop`을 폴백으로 호출하도록 안전망 이중화.

---

### 결정 6: MoveIt 2 통합 — `dsr_moveit_controller` 스위칭 기각, 상주 Plan-only + ROI 2단 폴백 채택

아키텍처 검토 중 가장 큰 갈림길이었던 MoveIt 2 실행 방식을 실제 드라이버 코드와 공정 ROI로 판단했습니다.

- **검토한 대안**:
  - *대안 A (기각 — 산업용 범용 정석)*: `dsr_moveit_controller`(`JointTrajectoryController`)로 MoveIt 궤적을 직접 실행하고, 비상 정지·수동 복구·힘제어 구간마다 `controller_manager/switch_controller`로 단방향 토글(`activate`/`deactivate`).
  - *대안 B (부분 보완 — 팀원 `feat/moveit-avoid` 현행)*: 매 블록마다 Plan-only `move_group`을 서브프로세스로 띄워 RRTConnect 계산 후 `robot_gateway`의 `MoveSplineJoint`로 실행.
  - *대안 C (채택)*: **호스트 PC에 상주 Plan-only `move_group` 1개 유지 + 실행은 `robot_gateway → dsr_controller2` 단일 파이프 고정 + ROI 기반 2단 폴백(기본 `safe_z` 상공 경유 & `PlanningScene` 검증 → 충돌 시에만 `OMPL + MoveSplineJoint`) + 복구 시 `State DB ↔ PlanningScene` 재동기화**.
- **대안 A 기각 및 대안 C 채택 근거**:
  1. **두산 `DRHWInterface::write()`의 SIL/HIL 실행 엔진 불일치 (`dsr_hw_interface2.cpp:458-561`)**:
     - `mode:=real`: 100 Hz RT 스트림 `servoj_rt(pos, vel, acc=0, servo_time=dt*20)` + 주기 지터(`[0.3x, 1.5x]`) 이탈 시 틱 스킵.
     - `mode:=virtual`: RT 미지원으로 매 틱 `amovej(pos, 70, 70)` 호출.
     - 즉 `dsr_moveit_controller`를 쓰면 **가상(`sodvir`)에서 통과한 궤적이 실물(`servoj_rt`)에서 다르게 동작하거나 진동·안전정지가 날 위험**이 큼. 반면 `dsr_controller2` 단일 파이프는 가상·실물 모두 동일한 DRCF 내부 보간기를 타므로 SIL/HIL 일치도가 훨씬 높음.
  2. **매 블록 힘·순응제어 특성**: 레고 압입 체결 시 매 블록마다 `TaskComplianceCtrl` + `SetDesiredForce`를 사용하므로, 40블록 모델이면 `dsr_moveit_controller`를 80회 껐다 켜야 함. 전환 직전 완전 정지(`STANDBY`)·엔코더 수렴이 한 번이라도 어긋나면 급발진(Snap-back) 사고로 직결됨. 단일 파이프는 스위칭 0회로 Snap-back을 원천 제거.
  3. **ROI 현실 체크 (24×24 보드, 최대 7층 133 mm)**:
     - 대부분 운반은 동적 `safe_z`(현재 최고층 + 여유) 상공 경유 + 수직 승하강만으로 충돌이 발생하지 않으며, MoveIt의 가장 큰 실익은 **160 mm 폭 그리퍼 하우징·손가락 충돌 검사 및 지붕/3×2 손목 회전 IK·관절한계 사전 검증(`PlanningScene`)**에 있음.
     - 반면 팀원 `feat/moveit-avoid`(`avoid_path.py`)가 이미 "직선 우선 시도 → 막혔을 때만 RRTConnect 5회 최단 경로"를 구현해 두었으므로, 이를 **조건부 2단 폴백**으로 통합하면 개발 리스크는 최소화하면서 기존 자산을 100% 활용 가능.
  4. **유연한 퇴로 확보**: `RobotBackend` 추상 인터페이스 뒤에 `move_joint_path`가 숨어 있으므로, 추후 실물 테스트에서 `MoveSplineJoint` 경유점 간 스플라인 이탈이 허용 오차를 넘는다고 실측되면 상위 FSM/Planner 수정 없이 백엔드만 `dsr_moveit_controller` 단방향 토글로 교체 가능.

---

### 결정 7: 3역할 RBAC (`User` / `Operator` / `Admin`) + 웹 2분할(`:8609`, `:8610`)

- **발단·문제**:
  - 기존 `:8609` HMI는 `/api/stream`이 관전자(`viewer`)에게도 토크·외력·노드·감사 로그를 모두 노출하고, `ControlGate.verify()`가 `operator`와 `admin` 쓰기 권한을 구분하지 않으며, `routes_station.py:57-68`의 `/api/station` 저장이 인증 없이 통과됨.
  - 사용자·운영자·관리자 UI를 별도 앱 3개로 쪼개면 프론트엔드 유지보수 비용이 과도하게 증가.
- **채택 근거**:
  1. **2개 앱 + 3역할 RBAC 필터링**: 외부 고객용(`:8610`, 제어 API 물리적 미노출)과 현장용(`:8609`, 로그인 역할에 따라 `viewer`/`operator`/`admin` Read 필드와 Write 버튼 차등 노출)으로 분리하는 것이 보안 경계와 유지보수성의 최적 균형.
  2. **Write 도메인 분리 이유**: 작업 명령(시작/일시정지/`RETRY`/`SKIP`)은 `block_fsm`으로 보내고, 안전·수동·제어권 명령(E-STOP/`CLEAR_FAULT`/조그/그리퍼/강제 회수)은 **`m0609_arbiter`에 직결**해야 상위 `block_fsm`이나 `moveit_planner`가 예외로 죽은 비상 상황에서도 운영자가 로봇을 안전하게 수동 탈출시킬 수 있음.
  3. **민감 설정의 관리자 격리**: `station.yaml` 캘리브레이션 저장, `DEV` 단위테스트 모드 허용, 규칙/속도 파라미터 변경은 `admin` 역할로 한정해 오조작으로 인한 전체 작업장 좌표 오염 방지.

---

### 결정 8: 로보틱스 4단계 테스트 피라미드(`L1~L4`) 및 가상(`sodvir`) vs 실물 검증 경계

- **발단·문제**: 실물 로봇 1대를 공유하면서 `SAFE_STOP`·Watchdog·권한 오류를 매번 실물에서 실험하는 것은 위험하고 느림. 반면 Docker 가상모드(`sodvir`)만으로 모든 물리 이슈를 잡을 수도 없음.
- **가상 vs 실물 실제 차이 정리 (`dsr_hw_interface2.cpp`, `m0609_rg2_bringup` 실측)**:
  - **동일한 영역**: `dsr_controller2` 모션/제어 서비스 보간, 콜백 그룹 블로킹 특성, Arbiter·Lease·PackML·HTTP API·MoveIt Plan-only 흐름 → **L3(`sodvir`)에서 신뢰 가능**.
  - **다른 영역**: ① RT 스트림(`servoj_rt` vs `amovej`, 관절 속도 100 Hz), ② 물리 외력/토크(`0` 고정)·충돌 정지 유발·힘제어 반력, ③ 실물 RG2 Modbus 그리퍼 파지/간섭 및 물리 E-STOP 버튼 → **L2 결함 주입 + L4 실물로 보완 필수**.
- **채택 근거 (권장 모델)**:
  - Core 로직을 ROS 노드에서 분리(Humble Object)해 **L1 순수 단위 테스트(`pytest`) + L2 결함 주입 통합 테스트(`SAFE_STOP`/`SAFE_OFF2`/250 ms Watchdog/Lease 만료 주입)**로 논리·안전 버그를 빠르게 사전 점검하고, **L3(`sodvir`)**로 두산 드라이버 호환성 E2E를 확인하는 흐름을 권장합니다.
  - 다만 **경로 계획과 파지·압입 체결처럼 작업 성격이 다르고 물리 환경 검증이 중요한 항목은 실물 환경(L4) 테스트를 우선·병행할 수 있도록 강제 규약이 아닌 권장 가이드**로 운용합니다.

---

## 2. 현재 코드(`feat/web-hmi` `651c91f`) 확인된 결함 및 To-Be 전환 항목

v2.0 구현 착수 시 반드시 함께 해결해야 할 현행 코드 확인 결함 및 통합 항목입니다.

| 구분 | 파일 / 위치 | 현재 상태 (As-Is) | v2.0 조치 |
|---|---|---|---|
| **동시성 버그** | `src/m0609_monitor/m0609_monitor/core/state.py:321-326` | `self._track.append()`·순회가 `self._lock` 바깥에 있어 20 Hz 루프와 HTTP 스레드 동시 호출 시 `deque mutated during iteration` 위험 | `with self._lock:` 내부로 이동 |
| **콜백 블로킹** | `src/robot_gateway/robot_gateway/backends/doosan_backend.py` & `gateway.py:183-195` | `sync_type=0` 동기 모션 호출로 `dsr_controller2` 기본 콜백 그룹 점유 (`set_speed`·`get_robot_state`·`reset_safety` 타임아웃 유발) | `sync_type=1`(`amovel`/`amovej`/`amovesj`) + `check_motion` 폴링 + `MultiThreadedExecutor` 전환 |
| **안전정지 리셋 누락** | `doosan_backend.py:124-132` & `panels/manual/safety.js` | `STATE_SAFE_OFF(3)`만 분기, `8/9/10/6` 상태 처리·`set_safe_stop_reset_type(0)`·`GetRobotState` 재확인 누락 | PackML `CLEARING`/`MANUAL_RECOVERY` 매핑 및 `GetRobotState` 전이 검증 구현 |
| **TTL 부재** | `src/robot_gateway/robot_gateway/gateway.py:147-181` | `acquire_auto_lease()` 무제한 점유 (크래시 시 고착) | `LeaseManager` TTL + Heartbeat + 만료 시 `HELD` 정지 |
| **RBAC 구멍** | `control_gate.py:145-156`, `routes_station.py:57-68`, `hub.py` | `/api/stream` 전체 노출, `verify()` 역할 미구분, `/api/station` 무인증 저장 | `viewer`/`operator`/`admin` Read 필터링 + Write 역할 검사 강제 |
| **경로 API 통합** | `feat/web-hmi` vs `origin/feat/moveit-avoid` | `move_joint_path` vs `follow_joint_path` + `check_joint_path` + `current_joints()` 이원화 | `check_joint_path`(관절 범위·20° 스텝·2° 출발 오차)를 `move_joint_path`에 통합, `follow_joint_path` 호환 별칭 유지 |
