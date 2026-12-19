# 보류/대기 작업 메모 (작업 필요 항목 기록)

> **최신 현황 단일 진입점**: [../work_status.md](../work_status.md) — 이 문서는 2026-12-17~18 논의 당시의 배경·분석 근거 기록입니다. 이후 **N6(origin/main 분기 통합·19종 IDL·`/api/designs`)은 병합 완료**, **N8(외력 읽기 끊김)은 RT 토픽 구독으로 해소**되었습니다(`main@b2d4f17`).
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
공정이 **비상정지/중지됐을 때 "어떤 원인으로 정지됐는지"**가 시스템적으로 정의·표시되지 않음. HMI 동작·인터페이스(ROS 메시지 정의 포함) 차원의 보강 필요. 플로우차트 ③ 검증 중 확인된 사실: abort 트리거가 물리 버튼뿐 아니라 여러 경로임이 코드상 실재하나, UI/로그에서는 구분이 안 보임.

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

## N6. origin/main(팀 공유본) ↔ 현재 브랜치 분기 통합 (2026-12-18 분석)

### 배경
`feat/group-bc-state-authority`(HEAD `250690e`)와 팀 공유 `origin/main`(`1135040`)이 공통 조상 `12a3e4a` 이후 **서로 다른 방향으로 분기**. 리팩터링 전 통합 방향 결정 필요. (당장 merge 실행 금지 — 아래 후속 작업 참조)

### 분기 요약
| | 현재 브랜치 (HEAD) | 팀 origin/main |
|---|---|---|
| 공통 조상 이후 | 29커밋 (+5,247/-598, 62파일) | 17커밋 (+56,251/-70, 107파일) |
| 작업 방향 | 상태 권한·안전/Lease·아비터/PackML 강화 | 도면 저장 DB·3D 관전·block_world 실기 튜닝 |

### 팀(origin/main)에만 있는 것
1. **`db/` 패키지 신규** (`hyeopdong_db`): designs·orders·step_events + design_server.py. **orders/brick_steps는 state_db.py와 같은 구조 + `design_id`·`planner_version` 2칸**. orders.py 독스트링: "작업 본체는 아직 state_db.py — **2단계에서 state_db.py를 이 파일로 옮길 예정**". → **상태 저장 계층 마이그레이션 계획**.
2. **`GetOrderSteps.srv` 신규**: 읽기 전용 `/cell/fsm/get_order_steps` (관전 화면이 블록 쌓이는 모습 그릴 때). → 인터페이스 **19종** (현재 브랜치는 18종).
3. **client_web 3D 관전**: watch3d.js(+549)·robot_model·scene_geometry·scene_tracker·three.js 메시·OrbitControls.
4. **block_world 실기 튜닝**: build_run.py(+304)·robot_config.json 레인 보정·이동여유 30→50mm·hover_test.

### 현재 브랜치(HEAD)에만 있는 것
1. `cell_state.py`(+571) HMI 상태 권한 모듈 + parity 픽스처(+1,138)·test_cell_state.
2. 안전/Lease 수정 (test_safety_lease_fixes·arbiter_node +109·packml·doosan_backend).
3. FSM 상태 권한 (block_fsm.py +112).
4. HMI 공정 탭 (routes_process +72·web_static panels·app.js).

### ⚠️ 핵심 쟁점: 상태 저장 계층 방향성 충돌
- **팀 방향**: `db/hyeopdong_db` 패키지로 수렴 — 도면(designs) 저장 + **step_events(append-only 상태 변경 이력 로그)** + (2단계) state_db.py 흡수.
- **현재 방향**: `state_db.py`(StateDB)를 상태 권한 본체로 강화 + `cell_state.py`(HMI 상태 권한).
- → **리팩터링 전 어느 쪽 기준 통합할지 결정 필요**. 팀의 `step_events`는 현재 StateDB에 없음( brick_steps는 마지막 상태만 유지).

### merge 관점
- `block_fsm_node.py`: 양쪽 다 수정 — 현재 cancel/finalize 로직, 팀 GetOrderSteps 서비스. **서로 다른 영역**이라 merge 대체로 깔끔하나 확인 필요.
- `hyeopdong_interfaces/`: 현재 ArbiterStatus.msg(+1, tcp_pose_valid), 팀 GetOrderSteps.srv+CMakeLists. 파일 달라 충돌 낮음 — 합치면 19종.
- **진짜 쟁점은 코드 merge가 아니라 `db/` vs `StateDB` 아키텍처 결정**.

### 후속 작업 (합의 후 착수 — 당장 실행 금지)
- **(a)** 팀 main 통합(merge) 시도 + 충돌 보고. **코드 merge는 별도 합의 후**.
- **(b)** 노션 「인터페이스 계약」에 GetOrderSteps 반영 (18→19종).
- **(c)** 아래 「시나리오 상태정보 표」를 노션 「정지/복구 시나리오」/플로우차트 페이지 + 문서(`stop_recovery_scenarios.md` 등)에 반영.
- **(d)** `db/` vs `StateDB` 통합 방향 정리 문서화 (아키텍처 결정 — 리팩터링 전 필수).

### 시나리오 상태정보 표 (착수 시 반영 — 3축: order.status(DB) · step.status/substep(DB) · FSM state(메모리))

**A. 정상 조립 (happy path)**
| 시점 | order | step | FSM(메모리) |
|---|---|---|---|
| 제출 | QUEUED | PENDING | IDLE |
| 시작 | RUNNING | PENDING | PLANNING |
| 각 단계 | RUNNING | IN_PROGRESS | PICKING→TRANSPORT→PLACING→VERIFYING |
| 단계 완료 | RUNNING | COMPLETED | (다음 단계) |
| 전부 완료 | WAITING_PICKUP | COMPLETED | WAITING_PICKUP |
| 수거 확인 | DONE | — | IDLE |

**B. 일시정지: 레인 비음(REFILL)**
| 시점 | order | step | FSM |
|---|---|---|---|
| PICKING 중 레인 빔 | PAUSED | PENDING(substep IDLE) | PAUSED_REFILL |
| (HOLD·Lease 반납) | PAUSED | PENDING | PAUSED_REFILL |
| 보충 후 REFILL_DONE | PAUSED | PENDING | IDLE |
| 재개(RunOrder) | RUNNING | IN_PROGRESS | (같은 단계부터) |

**C. 일시정지: 끼움 확인 실패(VERIFY)**
| 시점 | order | step | FSM |
|---|---|---|---|
| VERIFYING 실패 | PAUSED | PENDING(substep VERIFYING) | PAUSED_VERIFY |
| VERIFY_RETRY | PAUSED | PENDING(VERIFYING) | IDLE |
| VERIFY_SKIP | PAUSED | SKIPPED | IDLE |

**D. 중단 복구(크래시/E-STOP)**
| 시점 | order | step | FSM |
|---|---|---|---|
| 크래시 후 재기동 | RUNNING→ABORTED | IN_PROGRESS→UNKNOWN_INTERRUPTED | ABORTED("복구 필요") |
| RETRY(그리퍼 확인) | — | PENDING(attempts+1) | — |
| SKIP | — | SKIPPED | — |
| 미해결 0 되면 | ABORTED→PAUSED | — | IDLE |

**E. 취소**
| 시점 | order | step | FSM |
|---|---|---|---|
| cancel_order | CANCELLED | IN_PROGRESS/INTERRUPTED→SKIPPED | IDLE |

**불변식**: `UNKNOWN_INTERRUPTED` 잔존 시 `db_synced=True` 보고 금지 → 재개 차단(`block_fsm.py:169`). 재기동 시 `recover_on_startup`: IN_PROGRESS→UNKNOWN_INTERRUPTED, RUNNING→ABORTED.

### 상태
- **분석만 완료. 작업 (a)~(d)는 합의 후 착수 — 당장 실행 금지.**
- 특히 (d) `db/` vs `StateDB` 통합 방향은 **아키텍처 결정** — 리팩터링 전 필수.
- 상세 분석: 2026-12-18 세션(git 분기 + 코드 대조).

## N7. 발표 PDF(블록월드_발표_1218_수정) 대조에서 나온 신규 후속 항목 (2026-12-18)

> N6에 이미 있는 항목(GetOrderSteps·`db/`·3D 관전·merge)은 제외하고, **대조로 새로 발견된 항목만** 기록.

### 신규 발견 (N6에 없음)
1. **발표 PDF의 실행 모델 불일치 (가장 중요)** — PDF 부록 ⑤⑥은 FSM이 `build_with_roof.py`를 **자식 프로세스로 띄우고 stdout을 파싱**하는 모델("===== 순서 N/M")을 기술. 그러나 현재 브랜치 `block_fsm.py`는 **스킬을 in-process 실행**(subprocess 없음, `skills.pick/transport/place` 직접 호출). `build_with_roof.py`는 `block_world_game/robot/`에 존재하나 block_fsm이 띄우지 않음. → **발표 자료가 현재 코드와 근본적으로 다른 아키텍처를 기술** — 발표 전 정정 또는 "발표가 대표하는 시스템" 결정 필요.
2. **발표 PDF가 팀 origin/main 기준으로 작성됨** — get_order_steps·`:8613` 도면 DB·3D 관전 SSE은 팀 main 전용(N6 참조). 발표 자료 자체의 기준 브랜치를 명시하거나 현재 브랜치 기준으로 재작성 필요.
3. **아비터 HTTP(:8608) 정체 명확화** — `:8608`(arbiter_server.py)은 **레거시/과도기**, 최종은 **ROS 2 네이티브 아비터 노드**(`cell_bringup.launch.py`가 `arbiter_node` 실행, `ros2_migration_plan.md:12,15`가 `:8608/:8612` ROS 2 전환 명시). 발표·문서에서 "레거시 vs 최종" 구분 서술 필요.
4. **쓰기/읽기 경계 다이어그램 프로토타입** — 로컬에 생성(`/tmp/opencode/drawio/arch_overview_v6_write_read.drawio` + `arch_v6_write_read.png`). 쓰기(빨간 실선·단일 관문)/읽기(초록 점선·dsr_io 형제 노드) 구분 + 아비터 내부(RobotGateway·RobotBackend) + DDS LOCALHOST 격리 명시. → **v5 최종본 통합 vs 별도 페이지 vs 보류** 결정 필요.

### 후속 작업 (합의 후 착수 — 당장 실행 금지)
- **(e)** 발표 PDF 정정: 실행 모델(스크립트 자식 vs in-process 스킬) + 기준 브랜치(팀 main vs 현재) 명시/재작성.
- **(f)** 아비터 `:8608` 레거시 vs ROS 2 최종 구분 서술을 문서·발표에 반영.
- **(g)** 쓰기/읽기 경계 프로토타입의 최종 반영 위치 결정(v5 아키텍처 다이어그램 통합 / 노션 별도 페이지 / 로컬 보존).

### 상태
- **분석만 완료. 작업 (e)~(g)는 합의 후 착수 — 당장 실행 금지.**
- 상세 분석: 2026-12-18 세션(PDF pdftotext 대조 + 코드 검증).

## N8. 외력 읽기 경로 파편화 + "집계 릴레이 레이어" 설계 쟁점 (2026-12-18)

> "이동 중 외력 끊김" 경합 분석(동기 `movel`이 드라이버 단일 콜백그룹 점유)에서 파생된 구조 쟁점. 코드 대조 + ADR 001 근거.

### 발견 1: 외력 경로가 세 주체·두 서비스로 파편화
| 주체 | 외력 소스 | 서비스 | 용도 |
|---|---|---|---|
| block_world (조립 스크립트) | `D.get_tool_force()[2]` (`block_world_game/robot/build_run.py:633`) | **GetToolForce** | 힘제어(누르기)+Abort 판정 |
| HMI 모니터 | `GetToolForce` + `GetExternalTorque` 폴링 (`ros_source.py:100,102`) | **서비스 2종** | 표시·기록 (읽기전용) |
| 아비터 | 하드코딩 `[0]*6` (`arbiter_node.py:209`) | 없음 | **외력 미사용** |

- 아비터 `[0]*6`는 **문서화된 한계**(`node_topology.md:112`: "외력·토크 `0` 고정, 물리 충돌 없음", 최종은 실제 토크센서 피드백). 아비터 안전 감시는 드라이버 `RobotError` 알람 + `robot_disconnection` + `GetRobotState`(2Hz) 기반.
- `GetToolForce`(공구 힘) vs `GetExternalTorque`(관절 외력 토크)는 **의미가 다른 물리량** — 구분 없이 혼용 중.

### 발견 2: 경합의 실제 원인 — ADR 001이 이미 명시
- ADR 001(`:79`,`:148`): `dsr_controller2`는 `move_stop`만 독립 `cb_group_`, 나머지는 기본 `MutuallyExclusive` 그룹. **동기 `sync_type=0` 모션이 그룹 점유** → `get_robot_state`/`set_speed` 등 타임아웃.
- ADR 해법: **비동기 `sync_type=1`(amovel)+`check_motion` 폴링+`MultiThreadedExecutor`**. 아비터(`doosan_backend._exec_async_motion`)는 이미 적용.
- 그러나 **block_world(스크립트 모드)는 드라이버에 직접 동기 `D.movel` 호출**(`build_run.py:512`) → 아비터 경유가 아니라 ADR 해법의 적용 밖 → 경합 유발. (스크립트 모드는 과도기; 최종 ROS 2 네이티브는 아비터 Action 경유.)

### 구조 쟁점: "집계 릴레이 레이어"가 필요한가? → **순수 릴레이는 비권장**
- **dsr_controller2가 이미 데이터의 단일 공급원.** 구독-재발신 릴레이는 데이터를 바꾸지 않고 "단일 공급원" 성질도 바꾸지 못함 → 층만 하나 추가.
- LOCALHOST 격리(ADR 결정1)는 **외부 PC의 게이트웨이 우회(쓰기) 차단**용 네트워크 레이어 격리. **내부 읽기 릴레이를 요구하지 않음** — 도메인 내 노드는 드라이버 토픽 직접 구독 가능.
- 읽기 전용을 릴레이로 우회: 안전상 문제 없음(쓰기 게이트와 무관), 다만 hop 1개(지연·트래픽) 추가. 저속 외력이면 미미하나 불필요 오버헤드.
- 실무 일반: 네트워크 격리는 오버헤드 거의 없어 적용; 읽기 텔레메트리 릴레이 우회는 보통 직접 구독. 클라이언트-하드웨어 분리는 **쓰기/제어(안전)** 목적.

### 결론·권고 (합의 후 착수)
- **경합 해소**: (1) 아비터 경로 = 비동기 amovel(이미 적용). (2) block_world 스크립트 경로의 동기 `movel` = 비동기 전환 또는 "과도기 한계"로 기록. (3) HMI 외력 표시 = 드라이버 RT 토픽 직접 구독 전환(서비스 폴링 → 토픽, `use_rt_topic_pub: true`+외력 키).
- **집계 릴레이 레이어는 옵션**: dsr_io 확장을 통한 읽기 집계는 "일관성·정규화" 이득이 있을 때만. 순수 릴레이는 비권장.
- **아비터 외력 감시 도입**(최종 설계)은 별건 — 도입 시 dsr_io 또는 직접 구독으로 읽기.

### 합의 필요한 결정 (구현 시 확인)
1. 경합 해소 방식: 드라이버 RT 토픽 직접 구독 vs 집계 릴레이.
2. block_world 동기 `movel`: 비동기 전환 vs 과도기 허용.
3. 외력 정규 표현: ToolForce vs ExternalTorque vs 둘 다(타입 구분).
4. 아비터 외력 감시 도입 여부(최종) vs 드라이버 RobotError 의존 유지.

### 상태
- **분석만 완료. 작업은 합의 후 착수 — 당장 실행 금지.**
- 상세 분석: 2026-12-18 세션(외력 끊김 경합 분석 + ADR 001 대조 + 메인 PC 실행 코드 검증).

## 참고: 현재 git 상태 (2026-12-17 fetch 기준)
- 워킹트리: `142d247` **detached** (백그라운드 baseline 테스트 잔여). 피처 브랜치 tip `7e96379`(미push).
- `origin/main` 신규 17커밋(block_world 수정) 유입 — 로컬 main과 diverge(로컬 4 ahead / origin 17 behind).
- 백그라운드 pytest 2건(465597·470732) 1시간+ sleeping — DDS hang 정황, 종료 승인 필요.