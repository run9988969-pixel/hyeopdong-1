# 보류/대기 작업 메모 (작업 필요 항목 기록)

> 작성: 2026-12-17 E2E 분석 세션에서 "작업 필요" 항목 기록 요청 받아 작성.
> 기존 결함 후속 항목(W6·W7·W11·D1~D10·E1·C1~C4)은 `group_bc_defect_followup_plan.md`가 추적 — 여기서는 **신규 논의 항목**만 기록.

## N1. 수동 제어 로그 가시성 개선 (2026-12-17 E2E 분석 중 논의)

### 배경 / 진단 결과
E2E 실행 중 수동 제어(조그) 로그가 `jog_hold:start/stop`만 표시되고 "로봇이 실제로 무엇을 하는지"가 안 보인다는 지적. 코드 확인 결과:

| 표시 위치 | 현재 조그 기록 | 한계 |
|---|---|---|
| audit 로그(admin) | `jog_hold:start`/`stop` + 메시지 | **축(axis)·속도·방향·ref 파라미터 미포함** (`gateway.py:_record`는 clock/owner/action/ok/message만) |
| 실시간 로그·명령 채널 | `recent_cmds` 기반 | **조그가 `_run_serialized` 미경유**라 `active_cmd`/`recent_cmds` 미갱신 → 명령 채널·상단 명령 바에 **안 뜸** |
| 상단 명령 바 | `active_cmd`/`recent_cmds` (모션 명령만) | 조그 미표시 |

대조: FSM 하위 상태(PICKING/VERIFYING 등)는 SSE(`cell_state.fsm`+`process.substep`)로 **여러 탭 실시간 확인 정상** — 이는 개선 대상 아님.

### 개선 항목 (설계 합의 후 착수 — 미구현)
- **L1**: 조그 로그에 파라미터 추가 — 예 `jog_hold:start Z+ 20%` (축·방향·속도). `gateway.py:jog_hold`의 `_record` 호출에 axis/ref/speed_pct 전달.
- **L2**: 조그를 상단 명령 바/실시간 로그 명령 채널에 표시 (또는 수동 제어 전용 상태 표시). 현재 조그는 `_run_serialized`를 안 거쳐 미표시.
- **L3**: 수동 제어 중 로봇 실제 상태 로그 — 축별 위치/속도 변화, 조그 중 실시간 피드백.
- **L4**: audit 엔트리에 명령 파라미터(target/vel/axis 등) 기록 — 감사 추적 강화.

### 관련 파일 (착수 시)
- `src/robot_gateway/robot_gateway/gateway.py` (`jog_hold` :673, `_record` :157, `_run_serialized` :575)
- `src/m0609_monitor/m0609_monitor/web_static/app.js` (live-cmd-bar :291, refreshLiveLog :405)
- `src/m0609_monitor/m0609_monitor/web_static/index.html` (live-cmd-bar :59, live-log :64)

### 상태
- **설계 합의 필요** (신규 기능 — 임 구현 금지). 우선순위/범위 미정.

## N2. E2E 검증 미완 (이전 세션 이월)
- 조립 E2E 1회 실행: 칸 #1 압입 힘 타임아웃(좌표 데이터 불일치) → ABORTED/UNKNOWN_INTERRUPTED. **상태 전이 로직 자체는 정상**.
- 검증할 시나리오(A 일시정지/재개, B CancelGoal, C 중단 복구, D preflight, E HELD/lease, F E-STOP)는 정의됨 — **리빌드(`7e96379`) 후 진행 필요**.
- 현재 build는 `142d247`(v3만) — P0/P1/P2(W5 등) 미반영.

## N3. 아키텍처 단순화 방향 (2026-12-17 확정 — 구체 설계는 별도 세션)

### 확정 방향: **Stage 2 (슬림 ROS 2)**
- Gemini 대화(두산 로봇팔 제어 아키텍처.pdf)의 3단계 안 검토 결과, **Stage 2 채택**.
- **4노드 골격 유지**: arbiter(안전·Lease) + fsm(공정) + monitor(:8609) + client_web(:8610). 코드 ~50–55% 감축 예상.
- **제거 대상(실존 확인됨)**: PyQt5 데스크톱 앱(`app.py·widgets.py·theme.py`), 중복 스킬(`DoosanSkills`/`SimSkills`/`SafeZTransport`), 레거시 HTTP 데몬(`arbiter_server.py` :8608), 노드 경계 중복(`ros2_proxy`/`ros2_adapter`), interfaces 슬림화(18종→12~16종), MoveIt 잔재(`path_safety`·`controller_user` 분기 — **미연동이라 참조만 제거**).

### Stage 3(단일 프로세스) 기각 사유
- **Safety regression**: 웹 HMI 재시작 시 아비터 E-STOP 래치가 함께 재기동 → "HMI 재시작해도 안전 상태 유지" 현재 설계 포기. 실기 환경에서 위험.
- ROS 2 생태계(RViz·ros2 bag·추후 비전/MoveIt 노드) 손실.

### MoveIt "이후 사용" 호환
- MoveIt는 현재 **미연동**(import 0건). Stage 2가 MoveIt 참조만 제거하므로 향후 MoveIt는 슬림 ROS 2 위에 **신규 노드로 추가** 가능 — 단순화와 충돌 없음. Stage 2가 오히려 확장에도 유리.

### 상태
- **방향만 확정. 구체 설계(제거 목록·점진 로드맵·Stage 1→2 분리)는 별도 세션에서 작성.**
- 점진 권장: Stage 1(레거시 HTTP+중복 스킬+PyQt5 제거, 최저 리스크) → Stage 2(노드 통합+interfaces 슬림).

## N4. station.yaml 좌표 교시 후속 (2026-12-18 점 분석 세션)

### 배경
사용자가 12-17 ~20:25에 교시한 `config/station.yaml`(18개 점) 분석 결과. E2E 실패 원인(좌표 데이터) 수정의 전제 조건.

### 확인된 사실 (코드 대조 검증 완료)
1. **보드 변환 검증 통과**: p00/p_x/p_y 직각도 89.997°, 오른손, det=+1. 모서리 span 381.2mm÷24셀=15.88mm ≈ pitch 15.95 (24셀 보드 정합). 보드 기준점은 **적용 가능**.
2. **🚨 레인 메타 버그 (치명)**: feeder 9개 점의 메타가 전부 `2x2/red`(교시 도구 기본값, `station_config.py:75`). 노트에는 서로 다른 레인(지붕/2\*3/2\*2 × 빨/파/노)임이 적혀 있음. `station_loader._extract_lanes_map`은 `{type}/{color}` 키로 병합 → **9개가 `2x2/red` 하나로 뭉개지고 마지막(lane_9=노랑 자리)만 남음**, 나머지 8키는 robot_config 구값 폴백.
   - 수정: 메타를 노트대로 지정 — lane_1=slope/red, 2=slope/blue, 3=slope/yellow, 4=3x2/red, 5=3x2/blue, 6=3x2/yellow, 7=2x2/red, 8=2x2/blue, 9=2x2/yellow.
3. **z 관행 차이**: 교시 레인 z가 robot_config 구 pick보다 **+19~+28mm**. x,y는 구값과 정합(측면 Δ 1.8~9.3mm) → 평면 교시는 신뢰, z 관행만 확인 필요. 추정: 교시=빨판 블록 윗면 접촉(트레이≈보드 높이), 구값=다른 관행.
4. 경미: ① `top_z_range [5,25]` 전 레인 동일 — slope 윗면(28.5~32.8mm) 초과 가능성 ② id `pt_1` 중복(custom+regrasp, 로더는 group으로 구분라 비파괴) ③ p_xy는 4점 교시이나 실제 변환은 3점만 사용 ④ pt_1 custom ≈ press_jig.pose_base(Δ~3mm) 중복 여부 ⑤ regrasp 방향 구값과 대폭 상이(신 102/180/133 vs 구 17/-179/47).

### 사용자 확인 대기 (분석 리포트 질문 1~6)
1. 레인 노트가 진짜 의도인지(→ 메타 수정) 2. 교시 시 빨판 블록 윗면 접촉 여부·의도 파지 높이 3. 보드 모서리 관행(끝 vs 셀 중심) 4. 듀플로/레고 스펙 시트 존재 여부 5. pt_1 custom↔press_jig 중복·계획기 사용 여부 6. regrasp 방향 변경 의도.

### 상태
- **확인 후 메타/z 수정 → 적용 → E2E 재실행(N2 연동)**. 미확인 상태 적용 금지.
- 분석 상세: 2026-12-18 세션 리포트(점별 base/셀좌표 표 포함).

## N5. 정지 원인 정의 + 로그/UI 가시성 보강 (2026-12-18 사용자 요청)

### 배경
공정이 **비상정지/중지됐을 때 "어떤 원인으로 정지됐는지"**가 시스템적으로 정의·표시되지 않음. HMI 동작·인터페이스(ROS 메시지 정의 포함)层面的 보강 필요. 플로우차트 ③ 검증 중 확인된 사실: abort 트리거가 물리 버튼뿐 아니라 여러 경로임이 코드상 실재하나, UI/로그에서는 구분이 안 보임.

### 범위 (설계 논의 후 착수 — 미구현)
1. **정지 원인 분류 목록(taxonomy) 정의** — 현재 코드상 실재하는 트리거:
   | 원인 | 감지 경로 | 현재 식별자 |
   |---|---|---|
   | 물리 E-STOP 버튼 | GetRobotState 폴링 | DsrState=6 |
   | 안전 회로(세이프도어 등) | 동일 폴링 | DsrState=3/5/9/10 |
   | 안전 알람 | `/dsr01/error` (group=5 또는 level≥3) | `on_safety_alarm` |
   | 드라이버 연결 끊김 | `/dsr01/robot_disconnection` | `on_disconnected` |
   | SW 정지 명령 (HMI estop/servo_off) | 명령 직접 호출 | `gateway.estop/servo_off` |
   | 조그 워치독·lease 회수·fault inject 등 | 게이트웨이 내부 | `_reset_jog_wd` 등 |
2. **ROS 메시지/인터페이스 정의**: 정지 원인의 발생·전파·해제 메시지를 노드 간 표준화(arbiter→monitor→HMI). 현재 `abort_reason` 문자열에 뭉뚱그림 → 구조화(cause code + detail + timestamp) 검토.
3. **HMI UI**: 현재 정지 원인 표시(상시 배너/상태 패널), 정지 이력 타임라인(발생→복구), 트리거별 복구 절차 안내 차이(물리 버튼 해제 vs 알람 해소).
4. **로그**: 정지 원인 구조화 기록(audit + 실시간 로그), N1의 L1~L4(명령 파라미터 기록)와 통합 설계.

### 관련
- `packml.py` ABORT_TRIGGER_STATES(:22), `trigger_abort`(:83), `on_dsr_state`(:106)
- `gateway.py` `on_robot_state_sample`(:210), `on_safety_alarm`, `on_disconnected`, `_record`
- N1(L1~L4 로깅), `group_bc_defect_followup_plan.md` W6(로그 키 불일치)·W8, flowchart ③(물리 E-STOP 복구 — 발표자료에선 "계층별 상태"에서 다룸, `docs/guides/notion_ppt_workguide.md` §2.2)

### 상태
- **사용자 요청으로 기록. 설계 합의 필요 — 임 구현 금지.** N1(L1~L4)과 함께 우선순위 논의 권장.

## 참고: 현재 git 상태 (2026-12-17 fetch 기준)
- 워킹트리: `142d247` **detached** (백그라운드 baseline 테스트 잔여). 피처 브랜치 tip `7e96379`(미push).
- `origin/main` 신규 17커밋(block_world 수정) 유입 — 로컬 main과 diverge(로컬 4 ahead / origin 17 behind).
- 백그라운드 pytest 2건(465597·470732) 1시간+ sleeping — DDS hang 정황, 종료 승인 필요.