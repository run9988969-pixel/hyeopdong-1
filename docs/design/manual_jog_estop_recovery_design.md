# 수동 조그 신뢰성 · 안전정지 복구 설계 제안 (Design Proposal)

> 작성: 2026-12-17 E2E 분석 세션 후속 — 수동 조그 홀드모드 문제 + 물리 E-STOP/드라이버 끊김 복구 논의 정리.
> 상태: **설계 합의 대기** (합의 전 구현 금지). 추가 제안은 §5에 이어 적음.

---

## 1. 배경

- E2E 실행 중 수동 제어(조그)가 키를 짧 눌렀는데도 끊기지 않고 계속 움직인 사례.
- 물리 E-STOP(안전정지 버튼) 발생 시 소프트웨어로 해결되지 않고, 드라이버 수준 연결이 끊겨 브링업 재시작이 필요한 사례.
- 두 사례 모두 "정지/복신의 신뢰성" 문제 → 설계 합의 필요.

---

## 2. 주제 1 — 수동 조그 홀드모드 정지 신뢰성

### 2.1 현상
연속(Hold-to-Run) 모드에서 키를 짧 눌렀는데 로봇이 정지하지 않고 계속 움직임.

### 2.2 메커니즘 (코드 확인 결과)
- 백엔드 `jog`는 **연속 속도 명령** (`doosan_backend.py:646`) — `speed=0` 정지 명령 전까지 계속 이동.
- 정지 경로는 둘:
  1. **브라우저 `keyup` → `stopHold()` → 정지 패킷** (`jog.js:335-339`)
  2. **서버 250ms 워치독** — 하트비트 250ms 미수신 시 정지 (`watchdog.py` / `gateway.py:298`)
- 조그 중 클라이언트는 **80ms마다 하트비트** (`jog.js:177-183` `setInterval`).

### 2.3 구조적 결함
> **워치독이 클라이언트 자기 하트비트로 먹인다.**

80ms interval이 `keyup → stopHold()` 없이 계속 돌면 → 하트비트가 계속 나가서 → 250ms 워치독이 영 작동 안 함 → **로봇 무한정 이동**. 워치독은 "클라이언트가 전송을 멈춘" 상황 대비용이라, interval이 살아있는 상황은 못 막음.

### 2.4 `keyup → stopHold` 실패 후보 (가능성순)
| 후보 | 내용 |
|---|---|
| `e.key` 불일치 | keydown/keyup 사이 `e.key`가 달라지면(한글 IME·포커스 이동) `KEY_MAP[k]` undefined → `stopHold` 스킵, interval 계속iam运行 |
| Space(E-STOP) 무시 | 포커스가 텍스트 입력창이면 `if (inText && !e.ctrlKey) return` (`jog.js:273`) → Space로 정지/E-STOP 둘 다 안 됨 |
| 모드 변경 | keydown과 keyup 사이 모드가 바뀌면 `isHoldMode()` false |

### 2.5 해결 제안 (합의 후 착수)
| 제안 | 내용 |
|---|---|
| **클라 최대 홀드 시간** | N초간 keydown 갱신 없으면 자동 정지 — keyup 유실해도 무한运行 방지 |
| **keyup 견고화** | `e.code`(물리 키, IME 무관)로 누른 키 추적 + `holdActive` 있으면 아무 keyup에도 정지 |
| **Space E-STOP 상시 활성** | 텍스트 입력창에서도 Space 무시 안 하게 (또는 별도 전역 정지 키) |

### 2.6 관련 파일
- `src/m0609_monitor/m0609_monitor/web_static/panels/manual/jog.js` (keyup :335, startHold :165, stopHold :186, Space :271)
- `src/robot_gateway/robot_gateway/watchdog.py` (250ms 워치독)
- `src/robot_gateway/robot_gateway/gateway.py` (`jog_hold` :673, `tick_watchdog` :274)
- `src/robot_gateway/robot_gateway/backends/doosan_backend.py` (`jog` :646, `jog_stop` :664)

### 2.7 상태
**설계 합의 대기.** (로그 가시성 개선 L1~L4는 `pending_work_notes.md` N1 참조 — 별건)

---

## 3. 주제 2 — 물리 E-STOP · 드라이버 끊김 복구

### 3.1 시나리오
물리적 이유(안전정지 버튼)로 로봇에 안전정지 → 드라이버-제어기 연결 끊김 → 소프트웨어적으로 해결 안 됨 → 브링업 재시작 필요.

### 3.2 현재 코드에 이미 있는 것
| 단계 | 현재 구현 | 상태 |
|---|---|---|
| **끊김 감지** | `/dsr01/robot_disconnection` 푸시 → `on_disconnected` → 즉시 ABORT + `driver_unresponsive=True` (`gateway.py:260`) | ✓ 구현됨 |
| **생존 감지** | 새 `dsr_state` 샘플 도착 시 `driver_unresponsive=False` 자동 해제 (`packml.py:106-110` `on_dsr_state`) | ✓ 부분 구현 |
| **복구 플로우** | ABORTED → CLEAR_FAULT(**물리 E-STOP 해제 필수**) → CLEARING → MANUAL_RECOVERY → 탈출 조그+safe_home+db/scene sync → EXIT_RECOVERY → IDLE | ✓ 구현(전부 운영자 게이트) |

### 3.3 제안 내용
"브링업의 생존이 감지되면 연결이 끊길 당시의 상태로 복구."

### 3.4 검토 의견
**동의:**
- 진단이 맞음: 물리 E-STOP → 드라이버 끊김 → SW가 물리 E-STOP 못 풀음 → 브링업 재시작/수 개입 필요.
- 끊김·재연결 **감지**는 필요하고 실제로 이미 일부 존재(§3.2 생존 감지).

**반박 — "끊길 당시 상태로 자동 복구(모션)"는 안전상 위험:**
1. 물리 E-STOP은 **안전 이벤트**. ISO 13850/10218은 수동 리셋 + 별도 재가동 동작 요구 → 자동 재개는 위반.
2. 복구 시점 **로봇 물리 상태 불확실**: 위치 이탈, 워크피스(블록) 변형/파손, 컨트롤러 폴트. 당시 상태와 같다고 가정 금지.
3. 현재 게이트(물리 E-STOP 해제, `safe_home_ok`, db/scene sync, 탈출 조그)는 **의도적 안전장치** — 자동 복구는 안전 후퇴.

### 3.5 더 안전한 설계 제안
| 단계 | 제안 | 자동화 |
|---|---|---|
| 1. 끊김 감지 | 기존 `on_disconnected` → ABORT | ✓ 기존 |
| 2. **생존 감지 강화** | 드라이버 재응답 시 운영자에게 "브링업 복구됨, 복구 가능" **알림** | ✓ 자동 OK |
| 3. **상태 재검증** | 재연결 후 로봇 실제 상태(위치·DsrState·E-STOP·폴트)를 **다시 읽음** — 당시 상태 가정 금지 | ✓ 자동 OK |
| 4. **공정 컨텍스트 보존** | 주문/블록/단계 컨텍스트(`interrupted_block` 기존) 보존 → 운영자 재입력 생략 | ✓ 자동 OK(편의) |
| 5. **모션 재개** | **운영자 게이트 유지** — 기존 CLEAR_FAULT → MANUAL_RECOVERY → EXIT_RECOVERY → START_AUTO | ✗ 자동 금지 |

> **핵심 원칙:** 시스템은 *감지와 준비*는 자동화하되, *모션 재개*는 항상 운영자 확인 + 안전 검증을 통과해야 한다.

### 3.6 SW E-STOP vs 물리 E-STOP 구분
| | SW E-STOP (`/api/estop`) | 물리 E-STOP (버튼) |
|---|---|---|
| 경로 | `gateway.estop` → DR_QSTOP | 컨트롤러 서보 차단 |
| 복구 | SW 래치 해제(`clear_soft_latch`→IDLE) | 물리 버튼 해제 + 드라이버 재연결 + 운영자 복구 플로우 |
| 자동 복구 | 가능(조건부) | **불가(안전 규정)** |

### 3.7 확인 필요한 것
"브링업을 다시 켜야 한다"가:
- (a) **두산 드라이버가 물리 E-STOP 해제 후에도 제어기에 자동 재연결 못 하는 것**, 또는
- (b) **브링업 프로세스 자체가 죽는 것**

→ "생존 감지"의 의미가 달라짐(드라이버 재연결 감지 vs 브링업 프로세스 재시작 감지). 드라이버는 메인 PC(ws_dsr `~/workspace/ws_cobot_pjt/ws_dsr`)에 있어 **실측 확인 필요**.

### 3.8 관련 파일
- `src/robot_gateway/robot_gateway/gateway.py` (`on_disconnected` :260, `on_driver_unresponsive` :233)
- `src/robot_gateway/robot_gateway/packml.py` (`mark_driver_unresponsive` :100, `on_dsr_state` :106, 복구 게이트 :140-262)
- `src/robot_gateway/robot_gateway/backends/doosan_backend.py` (`estop` :525, 물리 E-STOP 안내 :573)

### 3.9 상태
**설계 합의 대기.** 방향 동의하되 "당시 상태 자동 복구"는 공정 컨텍스트(편의)로 한정, 모션 재개는 운영자 게이트 유지.

### 3.10 안전정지 예방 — 힘 제한 순응과 계층 가드 (외력을 받기 전에 예방)

> 원칙: **복구 전 예방이 기본.** 안전정지가 걸린 뒤 복구하는 것이 아니라, 동작 중에 힘을 제한해 안전정지를 유발할 외력을 **받기 전에** 막는다.

#### 팀 스크립트에 이미 예방 있음 (확인됨)
`block_world_game/robot/build_run.py`가 "외력 받기 전에 힘을 제한하는 순응 제어"를 이미 기본 적용:

| 예방 장치 | 코드 |
|---|---|
| 힘 제한 누르기 | `PRESS_STEPS=[20,25,30,35]N` 단계적, `LANE_PUSH/TH=8/6N`, `TOUCH_PUSH/TH=15/10N`, `SLIDE_PUSH=5N` |
| 순응 제어(강체 아닌 양보) | `task_compliance_ctrl(STX_HARD/SLIDE/SOFT)` + `set_desired_force` + `check_force_condition` 루프 |
| 타임아웃·허용오차 중단 | `timeout`(10s), `LANE_Z_TOL=10mm`(Z오차 중단), `HOLD_SLIP=3mm`(미끄럼 정지), `safe_release`+`Abort` |
| 안전 이송 높이 | `SAFE_MIN_U=120mm`, `SAFE_ABOVE_TOP=40mm` — 이송 중 충돌 회피 |
| 옆 힘 상한 | `slide_to(force_limit_n=5N)` — 옆 힘 초과 시 정지 (`doosan_backend.py:1298` 실제 검사) |

#### 구멍 3가지
| 구멍 | 현황 | 위험 |
|---|---|---|
| **① 힘 값이 대부분 '가정'** | `build_run.py`에 **'가정' 18곳** — `LANE_PUSH`·`HOLD_PRESS_STEPS`·`PRESS_RETRY`·`CENTER_PRESS` 등 미측정 | 가정이 실제 한계 초과 → 안전정지 재트리거 또는 손상 |
| **② 게이트웨이/HMI 하드 상한 없음** | `force_control`이 `f_target`/`stiffness` 그대로 통과(clamp 없음), `force_down`도 호출자 값. `slide_to`만 force_limit 검사 | 스크립트 버그·오염 값이 넘어가도 아래단에서 못 막음 |
| **③ HMI 반려는 '상태'만, '힘/속도'는 안 봄** | `check_start_preflight`는 상태(safe_home/db_synced) 검사. `routes_manual`은 vel 기본값(30)뿐, 속도 clamp·reach 검사 없음 | 수동 조작 시 과도 속도·범위 밖 동작을 HMI가 못 막음 |

#### 예방은 계층화 (defense in depth)
| 레이어 | 역할 | 현황 | 할 일 |
|---|---|---|---|
| **1. 스크립트(주력)** | 접촉 작업 힘 제한 순응 제어 | ✅ 있음 | **힘 값 실측 보정**(가정→측정) |
| **2. 게이트웨이(세이프티 넷)** | 힘/속도/강성 **하드 상한** 강제 — 스크립트 초과 요청도 clamp/반려 | ❌ 약음(slide_to만) | `force_control`/`force_down`에 **max force·stiffness clamp** |
| **3. HMI(운영자 가드)** | 명백히 위험한 **수동 조작** 반려 | 부분적 | 수동 조그 **속도 clamp**, **reach/FK 검사**, 힘 작업 한도 |

#### 역할 분담 — "HMI에서 반려해야 하나?"
- **자동 공정(FSM/스크립트)**: 힘 제한은 **모션 레이어(스크립트 + 게이트웨이 상한)**. HMI가 각 모션 미중재.
- **수동 조작(운영자 조그/힘)**: HMI가 **속도 clamp·reach 검사·명백히 범위 밖 반려**.
- **주문 시작 preflight**: 상태 유효성(기존) + 선택적으로 **좌표/도달 가능성** 검사 추가.
- 즉 **"힘 제한"은 모션 레이어, "명백히 위험한 조작 반려"는 HMI 레이어** — 역할 다름.

#### E2E 실패로 검증
E2E 실패("force_down 접촉 타임아웃 35N, 10s")가 이를 보여줌:
- 팀 스크립트가 **예방 제대로** — 강체 누르지 않고 35N으로 누르다 타임아웃에 **중단**(안전정지 대신 Abort).
- 근본 원인은 **좌표 데이터**(블록 미끼움 → 힘 임계 미달 → 타임아웃).
- 즉 **힘 예방은 작동**, 구멍은 **좌표 검증**(잘못된 위치에 누름) + **힘 값 보정**(가정).

#### 상태
**설계 합의 대기.** 예방 방향 옳고 팀 스크립트가 핵심 이미 보유. ①힘 값 보정 ②게이트웨이 clamp ③HMI 가드 — 각각 별도 상세화 필요.

---

## 4. 종합 판단

| 주제 | 방향 | 모션 자동 재개 |
|---|---|---|
| 조그 홀드 정지 신뢰성 | keyup 유실 방지(클라 최대 홀드·견고화) | 해당 없음(정지 신뢰성) |
| 물리 E-STOP 복구 | 감지·준비·컨텍스트 보존 자동화 | **불가 — 운영자 게이트** |
| 안전정지 예방(§3.10) | 힘 제한 순응(스크립트) + 게이트웨이 상한 + HMI 가드 | 예방이 기본(외력을 받기 전에) |

---

## 5. 추가 제안 (대기 — 사용자가 이어 적음)

> (비어 있음 — 추가 제안 Reception)

---

## 6. 변경 이력
- 2026-12-17: 초안 작성 (주제 1 조그 홀드, 주제 2 물리 E-STOP 복구).
- 2026-12-18: §3.10 안전정지 예방 추가 — 팀 스크립트 힘 순응 제어 확인, 구멍 3(힘 값 '가정'·게이트웨이 상한 부재·HMI 가드 약음), 계층화 예방(스크립트+게이트웨이+HMI), 역할 분담. §4 종합 판단 표에 예방 행 추가.