# robot_gateway

로봇 기종과 무관하게 **단일 쓰기 관문 · PackML 안전 상태 머신 · 단일 제어권(Lease) · 250 ms 조그 Watchdog · 비동기 모션 제어 · 감사 로그**를 제공하는 ROS 2 Python 패키지입니다.

- **독립 안전 중재 데몬 (`m0609_arbiter`)**: `ros2 run robot_gateway arbiter_node` (ROS 2 `/cell/arbiter/*`, LOCALHOST DDS)
- **백엔드 교체 구조**: `RobotBackend` 추상 인터페이스 아래 `DoosanBackend`(실기 `dsr_msgs2` 비동기 서비스)와 `MockBackend` / `FaultInjectableMockBackend`(로봇 없는 PC 테스트용)를 교체해 사용합니다.
- **관련 문서**: [전체 시스템 아키텍처](../../docs/architecture.md) · [v2 상세 설계서](../../docs/design/v2_detailed_design.md) · [통합 인터페이스 명세](../../docs/design/interface_spec.md)

---

## 1. 상황별 웹 HMI 버튼 조작 흐름도 (PackML · DsrState 연동)

**현재 상황 → 눌러야 할 버튼(노드) → PackML / 제어기 상태 변화 → 다음 복구 버튼** 순서로 한눈에 볼 수 있게 정리한 운영 흐름도입니다.

```mermaid
flowchart LR
    classDef sit fill:#242a30,stroke:#6c7883,color:#eceff0
    classDef btn fill:#1f4b7a,stroke:#58a6ff,color:#ffffff,stroke-width:2px
    classDef danger fill:#7a1f24,stroke:#ff7374,color:#ffffff,stroke-width:2px
    classDef warn fill:#5c4514,stroke:#e0a020,color:#fff3cc,stroke-width:2px
    classDef st fill:#19281d,stroke:#5fd376,color:#d7f7de

    subgraph S1["시나리오 1 · 평소 수동 조작 및 티칭 (IDLE)"]
        A0["상황: IDLE + 제어권 획득 (PC 원격제어)"]:::sit
        A1(["체크: 수동 제어 활성화 ON"]):::btn
        A2(["버튼: 스텝 조그 / Hold-to-Run 조그 / +50mm 수직 후퇴 / 그리퍼"]):::btn
        A3["상태: IDLE 유지 (홈 이탈 시 safe_home_ok=false 경고 표시)"]:::st
        A4(["버튼: 안전 홈 복귀 (자동 공정 전 필수)"]):::btn
        A0 --> A1 --> A2 --> A3 --> A4
    end

    subgraph S2["시나리오 2 · 손으로 직접 위치 맞추기 (직접교시)"]
        B0["상황: 로봇 정지 + 수동 제어 활성화 ON"]:::sit
        B1(["버튼: 직접교시 (손 조작)"]):::warn
        B2["상태: 노랑 배너 · DsrState=TEACHING(4) (PC 조그·홈 잠금)"]:::warn
        B3(["버튼: PC 원격제어"]):::btn
        B4["결과: DsrState=STANDBY(1) · PC 조그·홈·자동 제어 복귀"]:::st
        B0 --> B1 --> B2 --> B3 --> B4
    end

    subgraph S3["시나리오 3 · 오동작 · 충돌 직전 — 1단계 급정지 (권장)"]
        C0["상황: 이동 중 이상 · 충돌 직전 (체크박스 불필요)"]:::sit
        C1(["상단 버튼: E-STOP"]):::danger
        C2["상태: PackML=ABORTED · 서보 ON 급정지 + 힘/순응 해제 + AUTO/DEV 회수"]:::danger
        C3(["버튼: 비상정지 해제 (원인 확인 후 · 드라이버 정상 시)"]):::btn
        C4["결과: PackML=IDLE 복귀 → 바로 수직 후퇴 · 조그 가능"]:::st
        C0 --> C1 --> C2 --> C3 --> C4
    end

    subgraph S4["시나리오 4 · 충돌 안전정지(5) 또는 서보 차단 SS1(3) 복구"]
        D0a["상황 A: 충돌 · 외력 초과 (SAFE_STOP=5)"]:::sit
        D0b["상황 B: 외부 스크립트까지 강제 차단 필요"]:::sit
        D1(["버튼: 서보 차단 (SS1)"]):::danger
        D2["상태: PackML=ABORTED · 서보 정지 또는 OFF (SAFE_STOP=5 / SAFE_OFF=3)"]:::danger
        D3(["버튼: 안전정지 · 서보 리셋 (장애물 제거 후)"]):::btn
        D4["상태: CLEARING → MANUAL_RECOVERY (서보 ON · 수동 후퇴/홈 가능)"]:::warn
        D5(["버튼: 복구 종료 (IDLE)"]):::btn
        D6["결과: PackML=IDLE (공정 중단 시 홈+DB+Scene 동기화 후 통과)"]:::st
        D0a --> D2
        D0b --> D1 --> D2
        D2 --> D3 --> D4 --> D5 --> D6
    end

    subgraph S5["시나리오 5 · 한계 위반 (SAFE_STOP2=9 / SAFE_OFF2=10) 탈출"]
        E0["상황: 관절 · 작업영역 · 속도 한계 위반 (DsrState=9 또는 10)"]:::sit
        E1["상태: PackML=ABORTED (일반 모션 차단)"]:::danger
        E2(["버튼: 안전정지 · 서보 리셋"]):::btn
        E3["상태: DsrState=RECOVERY(8) + MANUAL_RECOVERY (탈출 조그·후퇴만 허용)"]:::warn
        E4(["버튼: 수동 조그 / +50mm 수직 후퇴로 한계 영역 탈출"]):::btn
        E5(["버튼: 복구 종료 (IDLE)"]):::btn
        E6["결과: 제어기 RESET_RECOVERY(7) → STANDBY(1) + PackML=IDLE"]:::st
        E0 --> E1 --> E2 --> E3 --> E4 --> E5 --> E6
    end

    subgraph S6["시나리오 6 · 물리 비상정지 버튼 눌림 (EMERGENCY_STOP=6)"]
        F0["상황: 제어박스 · 티칭펜던트 빨간 E-STOP 눌림 (DsrState=6)"]:::sit
        F1["상태: PackML=ABORTED (SW 리셋 버튼은 409 거부)"]:::danger
        F2(["현장 조치: 물리 E-STOP 버튼 돌려서 해제 (→ SAFE_OFF=3)"]):::warn
        F3(["버튼: 안전정지 · 서보 리셋"]):::btn
        F4(["버튼: 복구 종료 (IDLE)"]):::btn
        F5["결과: STANDBY(1) + PackML=IDLE"]:::st
        F0 --> F1 --> F2 --> F3 --> F4 --> F5
    end

    subgraph S7["시나리오 7 · 자동 공정 실행 · 일시정지 · 재개 (EXECUTE / HELD)"]
        G0["상황: PackML=IDLE + STANDBY(1) + safe_home_ok + db/scene_synced"]:::sit
        G1(["공정 시작: START_AUTO (AUTO Lease 획득)"]):::btn
        G2["상태: PackML=EXECUTE (HMI 수동 조그 423 잠금)"]:::st
        G3(["일시정지: HOLD 또는 AUTO Lease 만료"]):::warn
        G4["상태: PackML=HELD (감속 정지 + 힘/순응 해제)"]:::warn
        G5(["재개/종료: RESUME → EXECUTE 또는 STOP_AUTO → IDLE"]):::btn
        G0 --> G1 --> G2 --> G3 --> G4 --> G5
    end
```

### 버튼별 활성 조건 · 내부 동작 · 사용 상황

| 버튼 / 조작 | 활성화(클릭 가능) 조건 | 누르면 일어나는 동작 (PackML · DRCF) | 사용자가 쓰는 상황 |
|---|---|---|---|
| **상단 `■ E-STOP`** | 제어권 보유 **또는** 메인 PC 로컬 *(체크박스 불필요, 이동 중 즉시 가능)* | `abort_epoch += 1` → `move_stop(DR_QSTOP)` 급정지 → 힘/순응 역순 해제 → `AUTO/DEV` Lease 회수 → **`ABORTED`** *(서보 ON 유지)* | 조그·자동 동작 중 **즉시 멈추고 바로 수동 후퇴/복구**해야 할 때 (가장 먼저 누르는 기본 비상정지) |
| **`비상정지 해제`** | 제어권 보유 + **`ABORTED` 잠금 상태** *(드라이버 정상일 때만 통과)* | `clear_soft_latch()`: 드라이버가 정상이면 `ABORTED → IDLE` 전환 *(안전정지/서보OFF 중이면 `409`로 리셋 안내)* | `■ E-STOP` 후 원인을 확인했고, 서보 재기동 없이 바로 수직 후퇴·조그로 복구하려 할 때 |
| **`안전정지·서보 리셋`** | 제어권 보유 *(안전정지 `3/5/9/10` 시 빨강 강조, `6`은 물리 해제 선행 필요)* | `CLEAR_FAULT` → **`CLEARING`**: `DsrState`별 `SetRobotControl(2/3/4/5)` 전송 + 10 Hz `GetRobotState` 전이 검증 → **`MANUAL_RECOVERY`** | 충돌/외력(`5`), 서보차단(`3`), 한계위반(`9/10`), 물리 E-STOP 해제 후 **서보를 다시 켜고 복구 모드로 들어갈 때** |
| **`✓ 복구 종료 (IDLE)`** | 제어권 보유 + **`MANUAL_RECOVERY` 또는 `RECOVERY(8)`** 상태에서만 표시 | `EXIT_RECOVERY`: `RECOVERY(8)`이면 `SetRobotControl(7)` 실행해 `STANDBY(1)` 확인 → **`IDLE`** 복귀 *(공정 중단 시 `safe_home_ok && db_synced && scene_synced` 서버 자동 검증)* | 안전정지 리셋 후 수동 후퇴/홈 복구(및 한계 영역 탈출)를 마치고 정상 대기(`IDLE`)로 돌아갈 때 |
| **`⚡ 서보 차단 (SS1)`** | 제어권 보유 *(체크박스 불필요, 이동 중·E-STOP 중에도 가능)* | `move_stop(DR_QSTOP)` 직후 `servo_off(SS1)` → **모터 전원 OFF(`SAFE_OFF=3`)** + **`ABORTED`** | 위험도가 크거나, 게이트웨이 밖 **외부 스크립트까지 제어기 단에서 완전히 막아야 할 때** |
| **`↑ +50mm 수직 후퇴`** | 제어권 + `[수동 제어 활성화]` + E-STOP 해제 + `PC 원격제어` *(RECOVERY(8)에서도 허용)* | 현재 위치에서 Base `+Z`로 50 mm 저속 상승 (`amovel`) | 블록·판 근처에 닿아 있거나 끼였을 때 위로 먼저 빼낼 때 |
| **`⌂ 안전 홈 복귀`** | 제어권 + `[수동 제어 활성화]` + E-STOP 해제 + `PC 원격제어` *(홈 미복귀 시 강조)* | `Z < 120 mm`면 수직 후퇴 후 절대 관절각 `[0, 0, 90, 0, 90, 0]`으로 이동 (`safe_home_ok=true` 충족) | 작업 중단·티칭·복구 후 자동 공정(`START_AUTO`) 진입 전 안전한 기본 자세로 되돌릴 때 |
| **조그 (`스텝` / `연속 Hold`)** | 제어권 + `[수동 제어 활성화]` + E-STOP 해제 + `PC 원격제어` *(RECOVERY(8)에서도 탈출 허용)* | 스텝: 1클릭 1스텝 `amovel` / 연속: 누르는 동안 80 ms 하트비트 `motion/jog` 전송 (버튼 놓거나 **250 ms 끊기면 자동 급정지**) | 티칭 위치 미세 조정 또는 `RECOVERY(8)` 한계 영역 탈출 시 |
| **`직접교시` / `PC 원격제어`** | 제어권 + `[수동 제어 활성화]` + 정지 상태(`moving=false`) | `set_robot_mode(0: manual / 1: auto)` 전환 (직접교시 중 PC 조그·홈 자동 잠금) | 손목 버튼으로 팔을 직접 끌어 위치를 맞추거나, 끝난 뒤 PC 제어로 복귀할 때 |

---

## 2. PackML 전체 상태 머신 전이 다이어그램 (개발자·설계 참고)

`src/robot_gateway/robot_gateway/packml.py`의 7개 PackML 상태(`IDLE`, `EXECUTE`, `HELD`, `ABORTING`, `ABORTED`, `CLEARING`, `MANUAL_RECOVERY`)와 서버 내부 안전 가드 전이 규격입니다.

```mermaid
stateDiagram-v2
    [*] --> IDLE : 브링업 완료 (DsrState=STANDBY(1))

    IDLE --> EXECUTE : START_AUTO (STANDBY + AUTO Lease + safe_home_ok + db_synced + scene_synced)
    EXECUTE --> HELD : HOLD 또는 AUTO Lease 만료 (MoveStop SLOW + 힘/순응 해제)
    HELD --> EXECUTE : RESUME (STANDBY + AUTO Lease)
    EXECUTE --> IDLE : FINISH / STOP_AUTO (정지 확인 + AUTO Lease 반납)
    HELD --> IDLE : STOP_AUTO (정지 확인 + AUTO Lease 반납)

    IDLE --> MANUAL_RECOVERY : ENTER_MANUAL (정지 + STANDBY/TEACHING/RECOVERY)
    HELD --> MANUAL_RECOVERY : ENTER_MANUAL (정지 + STANDBY/TEACHING/RECOVERY)
    MANUAL_RECOVERY --> IDLE : EXIT_RECOVERY (RECOVERY면 RESET_RECOVERY(7) 후 STANDBY 확인)

    state "비상 정지 · 안전 복구 경로 (최우선)" as SAFETY {
        ABORTING : 즉시 정지 처리 (abort_epoch++ · MoveStop · 힘/순응 해제 · AUTO/DEV 회수)
        ABORTED : 안전 래치 잠금 (모든 모션 423 차단)
        CLEARING : SetRobotControl(2/3/4/5) 전송 + 10Hz GetRobotState 검증
    }

    IDLE --> ABORTING : SOFT_STOP / SERVO_OFF / HW Fault(3,5,6,9,10) / /dsr01/error
    EXECUTE --> ABORTING : SOFT_STOP / SERVO_OFF / HW Fault (db/scene/home_ok=false)
    HELD --> ABORTING : SOFT_STOP / SERVO_OFF / HW Fault
    MANUAL_RECOVERY --> ABORTING : SOFT_STOP / SERVO_OFF / HW Fault

    ABORTING --> ABORTED : 정지 · 해제 완료
    ABORTED --> IDLE : 비상정지 해제 (드라이버 정상 시 SW 래치 해제)
    ABORTED --> CLEARING : CLEAR_FAULT (DsrState != EMERGENCY_STOP(6))
    CLEARING --> MANUAL_RECOVERY : 리셋 성공 (STANDBY(1) 또는 RECOVERY(8) 도달)
    CLEARING --> ABORTED : 리셋 실패 또는 타임아웃
```

### 핵심 안전 불변식 (구현 기준)
- **안전 가드 서버 신뢰 경계**: `POST /api/transition`은 `safe_home_ok`, `db_synced`, `scene_synced`를 클라이언트 입력으로 받지 않습니다. `safe_home_ok`는 Arbiter가 실시간 관절각 `q`와 `HOME_JOINTS_DEG=[0,0,90,0,90,0]`의 절대 오차 `≤ 2.0°`(J6 360° 감김 방지)로 직접 계산하며, `db_synced`/`scene_synced`는 ROS 2 서비스 `/cell/arbiter/sync_status`(내부 ROS 2 전용; 구 `127.0.0.1:8608/internal/sync_status`)에서만 갱신됩니다.
- **비공정 E-STOP 불변식**: 활성 자동 공정(`EXECUTE` 또는 `interrupted_block != null`) 중 발생한 E-STOP만 `db_synced`/`scene_synced`를 `false`로 내립니다. 수동 티칭 중 E-STOP은 `true`를 유지하며, `IDLE`과 `MANUAL_RECOVERY` 모두에서 `안전 홈 복귀`를 허용해 상태 교착을 방지합니다.
- **정지 우선 · 힘제어 잔류 차단**: `ABORTING`/`HOLD`/Lease 만료 시 항상 `MoveStop(DR_QSTOP/SLOW)`(0 ms)을 먼저 실행한 뒤, `release_force → release_compliance_ctrl` 역순 Best-Effort 해제(0.8 s 타임아웃)를 수행합니다. 리셋 성공 직후에도 잔류 플래그가 있으면 방어적으로 한 번 더 정리합니다.

---

## 3. 두산 `DsrState` 리셋 매트릭스 및 `dsr_msgs2` API 정리

### `DsrState` 코드별 `CLEAR_FAULT` (`reset_safety`) 처리

| `DsrState` 코드 | 의미 | `CLEAR_FAULT` 실행 시퀀스 | 도달 목표 상태 |
|---:|---|---|---|
| `6` (`EMERGENCY_STOP`) | 물리 E-STOP 눌림 | **즉시 `409` 거부** (현장에서 물리 버튼 먼저 해제 필요) | 해제 후 `3` 또는 `5` |
| `5` (`SAFE_STOP`) | 충돌·외력 안전정지(SS2) | `SetSafeStopResetType(0)` → `SetRobotControl(2)` | `STANDBY(1)` |
| `3` (`SAFE_OFF`) | 서보 전원 꺼짐(SS1/STO) | `SetRobotControl(3)` | `STANDBY(1)` |
| `9` (`SAFE_STOP2`) | 한계 위반 안전정지 | `SetRobotControl(4)` | `RECOVERY(8)` *(또는 `1`)* |
| `10` (`SAFE_OFF2`) | 한계 위반 서보 OFF | `SetRobotControl(5)` | `RECOVERY(8)` *(또는 `1`)* |
| `8` (`RECOVERY`) | 복구 모드 (탈출 조그만 허용) | 한계 탈출 후 `[✓ 복구 종료]` → `SetRobotControl(7)` | `STANDBY(1)` |

### `dsr_controller2` 서비스 · 콜백 그룹 정리 (v2 비동기 구조)

| ROS 2 서비스 (`dsr_controller2/...`) | 역할 | `robot_gateway` 콜백 그룹 | 우리 시스템 활용 |
|---|---|---|---|
| **`motion/move_stop`** (`MoveStop`) | 급정지(`1: DR_QSTOP`) / 감속정지(`2: DR_SSTO`) | `safety_cb_group` *(드라이버 독립 `cb_group_`)* | **1단계 E-STOP · Watchdog 정지 핵심 API** |
| **`motion/move_line` · `move_joint` · `move_spline_joint`** | `sync_type=1` 비동기 모션(`amovel`/`amovej`/`amovesj`) | `io_cb_group` *(Reentrant)* | 수동 후퇴/홈/조그 · 자동 경로 실행 (`10 Hz check_motion` + ZYZ 측지각 검증) |
| **`motion/jog`** (`Jog`) | 연속 속도 조그 (정지 시 `speed=0`) | `io_cb_group` | Hold-to-Run 연속 조그 (`250 ms` Watchdog + `100 ms` 정지 실패 시 `MoveStop` 폴백) |
| **`system/set_robot_control`** (`SetRobotControl`) | `2: SAFE_STOP` · `3: SAFE_OFF` · `4/5/7: RECOVERY` | `io_cb_group` | **`[안전정지·서보 리셋]` · `[✓ 복구 종료]`** |
| **`system/set_safe_stop_reset_type`** | 안전정지 리셋 시 `0: 프로그램 정지` 지정 | `io_cb_group` | `SAFE_STOP(5)` 리셋 직전 호출 |
| **`system/servo_off`** (`ServoOff`) | `1: QUICK(SS1)` 서보 전원 차단 | `io_cb_group` | **2단계 하드 차단(SS1)** (`move_stop` 선행) |
| **`system/get_robot_state`** (`GetRobotState`) | 현재 `DsrState` 코드 조회 | `safety_cb_group` / `io_cb_group` | 평시 2~5 Hz 감시 · `CLEARING` 시 10 Hz 전이 검증 |
| **`force/task_compliance_ctrl` · `set_desired_force` · `release_*`** | 순응·힘제어 활성화 및 역순 해제 | `io_cb_group` | 압입·와이글 제어 및 비상/일시정지 시 Force Leak 차단 |
