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

## 참고: 현재 git 상태 (2026-12-17 fetch 기준)
- 워킹트리: `142d247` **detached** (백그라운드 baseline 테스트 잔여). 피처 브랜치 tip `7e96379`(미push).
- `origin/main` 신규 17커밋(block_world 수정) 유입 — 로컬 main과 diverge(로컬 4 ahead / origin 17 behind).
- 백그라운드 pytest 2건(465597·470732) 1시간+ sleeping — DDS hang 정황, 종료 승인 필요.