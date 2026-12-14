# robot_gateway

로봇 기종과 무관하게 **단일 쓰기 관문 · 비상정지 래치 · 안전 한계 · 모드 중재 · 감사 로그**를 제공하는 ROS 2 Python 패키지입니다.

- **백엔드 교체 구조**: `RobotBackend` 추상 인터페이스 아래 `DoosanBackend`(실기 `dsr_msgs2` 서비스)와 `MockBackend`(로봇 없는 PC 테스트용)를 교체해 사용합니다.
- **관련 문서**: [전체 시스템 아키텍처](../../docs/architecture.md)

---

## 1. 웹 HMI 버튼 조작 흐름 및 사용 조건 가이드

**상황 → 눌러야 할 버튼(노드) → 바뀌는 상태 → 복구 버튼** 순서로 한눈에 볼 수 있게 정리한 흐름도입니다.

```mermaid
flowchart LR
    classDef sit fill:#242a30,stroke:#6c7883,color:#eceff0
    classDef btn fill:#1f4b7a,stroke:#58a6ff,color:#ffffff,stroke-width:2px
    classDef danger fill:#7a1f24,stroke:#ff7374,color:#ffffff,stroke-width:2px
    classDef warn fill:#5c4514,stroke:#e0a020,color:#fff3cc,stroke-width:2px
    classDef st fill:#19281d,stroke:#5fd376,color:#d7f7de

    subgraph S1["시나리오 1 · 평소 수동 조작 및 안전 이동"]
        A0["상황: 제어권 획득 완료 (PC 원격제어)"]:::sit
        A1(["체크: 수동 제어 활성화 ON"]):::btn
        A2(["버튼: +50mm 수직 후퇴 / 안전 홈 복귀 / 스텝 조그 / 그리퍼"]):::btn
        A3["결과: 저속 1클릭 1스텝 이동 · 안전 후퇴 후 홈 복귀"]:::st
        A0 --> A1 --> A2 --> A3
    end

    subgraph S2["시나리오 2 · 손으로 직접 위치 맞추기 (직접교시)"]
        B0["상황: 로봇 정지 상태 + 수동 제어 활성화 ON"]:::sit
        B1(["버튼: 직접교시 (손 조작)"]):::warn
        B2["상태: 노랑 배너 · 손목 버튼으로 손 조작 가능 (PC 조그 자동 잠금)"]:::warn
        B3(["버튼: PC 원격제어"]):::btn
        B4["결과: PC 조그 · 홈 · 자동 제어 복귀"]:::st
        B0 --> B1 --> B2 --> B3 --> B4
    end

    subgraph S3["시나리오 3 · 오동작 · 충돌 직전 (1단계 급정지 · 권장)"]
        C0["상황: 이동 중 이상 · 충돌 직전 (체크박스 불필요)"]:::sit
        C1(["상단 버튼: E-STOP"]):::danger
        C2["상태: 빨강 배너 · 서보 ON 급정지 + 서버 잠금 (후속 명령 423 차단)"]:::danger
        C3(["버튼: 비상정지 해제 (원인 확인 후)"]):::btn
        C4["결과: 잠금 해제 → 바로 수직 후퇴 · 조그 복구 가능"]:::st
        C0 --> C1 --> C2 --> C3 --> C4
    end

    subgraph S4["시나리오 4 · 충돌 안전정지 또는 외부 스크립트 강제 차단"]
        D0a["상황 A: 충돌 · 외력 초과 (제어기 SAFE_STOP)"]:::sit
        D0b["상황 B: 외부 프로세스까지 강제 차단 필요"]:::sit
        D1(["버튼: 서보 차단 (SS1)"]):::danger
        D2["상태: 빨강 배너 · 안전정지 또는 모터 전원 OFF (STATE_SAFE_OFF)"]:::danger
        D3(["버튼: 안전정지 · 서보 리셋 (장애물 제거 후)"]):::btn
        D4["결과: 서보 ON · STANDBY 복귀 + 서버 잠금 해제"]:::st
        D0a --> D2
        D0b --> D1 --> D2
        D2 --> D3 --> D4
    end
```

### 버튼별 활성 조건 · 동작 · 사용 상황

| 버튼 | 활성화(클릭 가능) 조건 | 누르면 일어나는 동작 | 사용자가 쓰는 상황 |
|---|---|---|---|
| **상단 `■ E-STOP`** | 제어권 보유 **또는** 메인 PC 로컬 *(체크박스 불필요, 이동 중에도 즉시 가능)* | `move_stop(DR_QSTOP)` 급정지 + 힘/순응 해제 + **서버 E-STOP 잠금**(서보 ON 유지, 체크박스 자동 해제) | 조그·자동 동작 중 **즉시 멈추고 바로 수동 후퇴/복구**해야 할 때 (가장 먼저 누르는 기본 비상정지) |
| **`비상정지 해제`** | 제어권 보유 + **E-STOP 잠금 상태일 때만** 활성 *(체크박스 불필요)* | 서버 E-STOP 잠금만 해제 (로봇은 움직이지 않음) | `■ E-STOP` 후 원인을 확인했고, 이제 수직 후퇴·조그로 로봇을 빼려 할 때 |
| **`안전정지·서보 리셋`** | 제어권 보유 *(체크박스 불필요, 안전정지/서보OFF 시 빨강 강조)* | 로봇 상태에 따라 `SetRobotControl(2: SAFE_STOP)` 또는 `(3: SAFE_OFF)` 전송 → `STANDBY` 복귀 + 서버 잠금 함께 해제 | 충돌/외력 초과로 **제어기가 안전정지에 걸렸거나**, **`⚡ 서보 차단` 후 서보를 다시 켤 때** |
| **`⚡ 서보 차단 (SS1)`** | 제어권 보유 *(체크박스 불필요, 이동 중·E-STOP 중에도 가능)* | `move_stop` 직후 `servo_off(SS1)` 전송 → **모터 전원 OFF(`STATE_SAFE_OFF`)** + 서버 잠금 | 위험도가 크거나, 게이트웨이 밖 **외부 테스트 스크립트까지 제어기 단에서 완전히 막아야 할 때** |
| **`↑ +50mm 수직 후퇴`** | 제어권 + `[수동 제어 활성화]` 체크 + E-STOP 해제 + `PC 원격제어` 모드 | 현재 위치에서 Base `+Z`로 50 mm 저속 상승 | 블록·판 근처에 닿아 있거나 끼였을 때, 충돌 없이 위로 먼저 빼낼 때 |
| **`⌂ 안전 홈 복귀`** | 제어권 + `[수동 제어 활성화]` 체크 + E-STOP 해제 + `PC 원격제어` 모드 | 현재 `Z < 120 mm`면 자동으로 수직 후퇴한 뒤 관절 홈 `[0,0,90,0,90,0]`으로 이동 | 작업 중단·복구 후 로봇을 안전한 기본 자세로 되돌릴 때 |
| **`직접교시 (손 조작)`** | 제어권 + `[수동 제어 활성화]` 체크 + **로봇 정지 중** + 현재 `PC 원격제어` | 제어기를 수동 모드(`mode=0`)로 전환 → 손목 직접교시 버튼 활성, **PC 조그·후퇴·홈 잠금** | 로봇 팔을 손으로 직접 끌어서 위치를 맞추거나 티칭할 때 |
| **`PC 원격제어`** | 제어권 + `[수동 제어 활성화]` 체크 + 현재 `직접교시` | 제어기를 자동 원격 모드(`mode=1`)로 복귀 → PC 조그·후퇴·홈 다시 허용 | 직접교시를 끝내고 다시 PC 웹 HMI나 자동 제어로 움직일 때 |

---

## 2. 내부 안전 · 제어 상태 전이 다이어그램 (개발자 참고)

```mermaid
stateDiagram-v2
    [*] --> PC_REMOTE_IDLE : 브링업 완료 (STATE_STANDBY · 서보 ON)

    state "정상 운전 (서보 ON)" as NORMAL {
        PC_REMOTE_IDLE : PC 원격 대기 (STANDBY · mode=1)
        AUTO_RUNNING : 자동 조립 실행 중 (op_mode=auto · FSM)
        MANUAL_JOG : HMI 수동 조그 · 후퇴 · 홈 (1개 직렬)
        DIRECT_TEACH : 직접교시 · 손 조작 (mode=0 · PC 조그 차단)

        PC_REMOTE_IDLE --> AUTO_RUNNING : acquire_auto_lease()
        AUTO_RUNNING --> PC_REMOTE_IDLE : release_auto_lease() / 완료

        PC_REMOTE_IDLE --> MANUAL_JOG : step_jog · retract_z · move_home
        MANUAL_JOG --> PC_REMOTE_IDLE : 이동 완료

        PC_REMOTE_IDLE --> DIRECT_TEACH : set_robot_mode('manual') (정지 시만 허용)
        DIRECT_TEACH --> PC_REMOTE_IDLE : set_robot_mode('auto')
    }

    state "정지 · 안전 잠금 상태" as STOPPED {
        ESTOP_LATCHED : 1단계 E-STOP 잠금 (서보 ON · STANDBY · 서버 423 차단)
        SAFE_STOP : 드라이버 안전정지 (STATE_SAFE_STOP=5 · 서보 ON)
        SERVO_OFF : 2단계 서보 차단 · SS1 (STATE_SAFE_OFF=3 · 모터 전원 OFF)
    }

    %% 1단계 E-STOP (모든 정상 상태에서 최우선 끼어들기, AUTO 권한 즉시 회수)
    NORMAL --> ESTOP_LATCHED : ■ E-STOP — move_stop(DR_QSTOP) + 서버 래치
    ESTOP_LATCHED --> PC_REMOTE_IDLE : [비상정지 해제] clear_estop() → 바로 수동 복구/재개 가능

    %% 충돌 · 안전 위반 (제어기 자동 진입)
    NORMAL --> SAFE_STOP : 충돌 · 외력 · 한계 위반 (제어기 SS2)
    SAFE_STOP --> PC_REMOTE_IDLE : [안전정지·서보 리셋] SetRobotControl(2: SAFE_STOP)

    %% 2단계 서보 차단 (하드 차단 — 외부 프로세스까지 제어기 단 원천 거부)
    NORMAL --> SERVO_OFF : ⚡ 서보 차단(SS1) — move_stop → servo_off(QUICK)
    ESTOP_LATCHED --> SERVO_OFF : ⚡ 서보 차단(SS1) (추가 하드 차단)
    SAFE_STOP --> SERVO_OFF : 물리 비상정지 / STO·SS1 위반
    SERVO_OFF --> PC_REMOTE_IDLE : [안전정지·서보 리셋] SetRobotControl(3: SAFE_OFF)
```

### 상태별 현장 동작 · 복구 요약
- **1단계 `■ E-STOP` (권장 기본 정지 — 장애 해제 후 태스크 재개용)**:
  - 서보를 끄지 않고 `move_stop(DR_QSTOP)`으로 즉시 멈춘 뒤 서버 래치(`_estop_latched = True`)로 후속 모션과 FSM 다음 스텝을 막습니다.
  - 원인 확인 후 **`[비상정지 해제]`**를 누르면 서보 재기동 없이 곧바로 **수직 후퇴·수동 조그·직접교시**로 장애를 해제하고 멈췄던 블록부터 태스크를 재개할 수 있습니다.
- **2단계 `⚡ 서보 차단 (SS1)` (개발·비상 하드 차단용)**:
  - 서보 전원 자체가 꺼지므로(`STATE_SAFE_OFF`) PC 수동 조그를 바로 할 수 없습니다.
  - 평소 공정 복구용이 아니라, **게이트웨이 밖 외부 프로세스(단위테스트 스크립트 등)가 제어기를 직접 치는 상황을 강제 차단**하거나 물리적 전원 차단이 꼭 필요할 때만 사용합니다.
- **직접교시 (`mode=0`)**:
  - 로봇이 정지(`moving=False`)한 상태에서만 진입 가능하며, 손목의 직접교시 버튼으로 손 조작이 가능합니다. 직접교시 중에는 PC 조그·홈 명령이 차단됩니다.

---

## 3. 두산 ROS 2 (`dsr_msgs2`) 정지 · 일시정지 · 안전 복구 API 정리

`dsr_controller2.cpp` 기준으로 사용 가능한 관련 서비스와 콜백 그룹(동기 모션 중 끼어들기 가능 여부) 비교입니다.

| ROS 2 서비스 (`dsr_controller2/...`) | 역할 | 서보 유지 | 동기 `movel` 중 즉시 끼어들기 | 우리 시스템 활용 |
|---|---|---:|---:|---|
| **`motion/move_stop`** (`MoveStop`) | 급정지(`1: DR_QSTOP`, Cat 2) / 감속정지(`2: DR_SSTO`) | ✅ ON | ✅ **가능 (유일한 독립 `cb_group_`)** | **1단계 E-STOP 핵심 API** |
| **`motion/move_pause`** / **`move_resume`** | 진행 중인 모션을 일시정지 후 같은 경로로 재개 | ✅ ON | ❌ 기본 콜백 그룹 *(비동기 `amove` 중에만 동작)* | 향후 `amove` 기반 확장 시 참고 |
| **`system/set_robot_control`** (`SetRobotControl`) | `2: SAFE_STOP` · `3: SAFE_OFF` · `4/5/7: RECOVERY` 리셋 | 복구 시 ON | ❌ 기본 콜백 그룹 (정지 후 호출) | **`[안전정지·서보 리셋]` API** |
| **`system/servo_off`** (`ServoOff`) | `1: QUICK(SS1)` / `0: QUICK_STO(STO)` 서보 전원 차단 | ❌ OFF | ❌ 기본 콜백 그룹 → **`move_stop` 선행 필수** | **2단계 하드 차단(SS1)** |
| **`system/set_safe_stop_reset_type`** | 안전정지 리셋 시 `0: 프로그램 정지` / `1: 재개` 선택 | — | ❌ 기본 콜백 그룹 | DRL 태스크용 (ROS 파이썬 미사용) |
| **`system/set_safety_mode`** (`SetSafetyMode`) | `MANUAL / AUTONOMOUS / RECOVERY / BACKDRIVE` 전환 | 모드별 상이 | ❌ 기본 콜백 그룹 | 특수 복구 확장 시 참고 |
| **`drl/drl_pause` · `drl_resume` · `drl_stop`** | 제어기 내부 DRL 스크립트 일시정지/재개/정지 | — | ❌ 기본 콜백 그룹 | DRL 전용 (미사용) |

> **참고**: `dsr_controller2`에서 동기 `movel`/`movej` 실행 중 즉시 끼어들 수 있는 서비스는 **`motion/move_stop`뿐**입니다. 따라서 즉각 정지는 `move_stop(DR_QSTOP)`으로 처리하고, 태스크 단위의 일시정지·장애 해제·같은 블록 재개는 상위 `robot_gateway`(래치)와 `block_fsm`이 함께 관리합니다.
