# hyeopdong-1 웹 HMI · 사용자 웹 구성 계획 (초안)

> **상태**: 검토용 임시 계획 (팀원이 테스트 중인 맵·게임·DB 코드가 push되면 데이터 형식과 연동 방식을 맞춰 조정)  
> **기준 브랜치**: `feat/web-hmi`

---

## 1. 작업자 HMI vs 사용자 웹 분리 원칙

작업자용 제어 화면과 일반 사용자(고객/관전자)용 현황 화면은 **접속 포트(또는 실행 PC) 자체를 분리**해 보안 경계와 역할을 명확히 나눕니다.

| 구분 | 작업자용 웹 HMI (구현 중) | 사용자용 조립 현황 웹 (예정) |
| :--- | :--- | :--- |
| **접속 주소 (예시)** | `http://<메인PC_IP>:8609` | `http://<서버_IP>:8610` *(별도 포트 또는 별도 PC 실행)* |
| **대상** | 현장 작업자 · 관리자 · 개발자 | 주문 고객 · 일반 관전자 · 시연 화면 |
| **권한** | 보기 기본 + PIN 제어권 획득 시 쓰기 허용 | **100% 읽기 전용** (제어 API 자체 미노출) |
| **주요 화면** | 고정 3D + 모니터링 / 수동 제어·복구 / 좌표 티칭 탭 *(추후 공정 운영 탭)* | 주문번호·진행률 + 3D 로봇/잡고 있는 블록 + 24×24×3층 조립 맵 |

---

## 2. 임시 디렉터리 구조 (향후 확장안)

```text
hyeopdong-1/
├── docs/
│   └── web_plan.md                 # 이 문서 (웹 구조·인터페이스 초안)
├── settings/net/                   # 멀티 PC FastDDS 네트워크 설정
├── legacy/drl/                     # 초기 DRL 실습 코드 보관
└── src/
    ├── robot_gateway/              # [3단계 완료] 범용 쓰기 관문 (Doosan/Mock 백엔드, E-STOP, 조그, 그리퍼, 감사 로그)
    ├── m0609_monitor/              # [2~3단계 완료] 작업자용 웹 HMI (:8609)
    │   └── m0609_monitor/
    │       ├── core/               # state, ros_source, demo_source, control_gate, command_client, station_config
    │       └── web_static/
    │           ├── app.js, scene.js
    │           └── panels/         # control.js, manual.js, teach.js (+ 추후 process.js)
    ├── client_web/                 # [예정 · 별도 포트 :8610 또는 별도 PC] 사용자용 조립 현황 웹
    │   ├── server.py               # 주문(DB/Mock) + 진행 상태 + 로봇 3D 자세만 읽기 전용 중계
    │   └── static/
    │       ├── index.html          # 주문 배너 + 3D 디지털 트윈 + 24×24×3층 맵
    │       ├── map_view.js         # 2D 층별 격자 맵 (팀원 맵 구현 반영 예정)
    │       └── twin_scene.js       # Three.js 로봇 + TCP 부착 블록 + 판 위 블록 렌더링
    └── block_control/              # [4단계 예정] 공정 FSM + Assembly/Motion Planner + OrderAdapter
```

---

## 3. 모듈 간 최소 데이터 계약 초안 (임시)

게임·DB 및 공정 제어가 완성되기 전에도 사용자 웹을 Mock으로 먼저 개발할 수 있도록 아래 2종 데이터 형식을 기준으로 삼습니다.

### ① 주문 & 설계 (`Order`)
```json
{
  "order_id": "ORD-001",
  "status": "ASSEMBLING",
  "shipping": { "name": "홍길동" },
  "grid": { "width": 24, "height": 24, "max_layers": 3 },
  "blocks": [
    { "id": 0, "layer": 1, "x": 5, "y": 5, "type": "3x2", "color": "red", "rot": 0 }
  ]
}
```

### ② 실시간 조립 진행 (`AssemblyProgress`)
```json
{
  "order_id": "ORD-001",
  "fsm_state": "PLACING",
  "completed_ids": [0],
  "active_id": 1,
  "holding_block": { "type": "2x2", "color": "blue" },
  "failed_id": null,
  "queue_count": 2
}
```

- `holding_block`이 있을 때 사용자 웹의 3D 뷰가 TCP 끝에 해당 블록을 붙여 이동 표시하고, 배치 완료 시 `completed_ids`에 추가해 판 위 격자 위치에 고정합니다.

---

## 4. 다음 작업 체크리스트

1. **팀원 맵·게임/DB 코드 push 확인 후 인터페이스 맞추기** (`Order` / `AssemblyProgress` 필드 정합성 확인)
2. **작업자 HMI 티칭 패널 일반화** (`name / group / pose / meta` 범용 점 저장 구조로 리팩터링)
3. **사용자 웹(`src/client_web/`, `:8610`) Mock 프로토타입 구현** (주문 배너 + 2D 층별 맵 + 3D 로봇/블록 디지털 트윈)
4. **3단계 수동 제어 실기 단독 검증** (팀원 제어 코드 정지 확인 후 공중 저속 `1/5mm` 조그 · 그리퍼 · 홈 복귀 테스트)
5. **4단계 `block_control` 통합** (기존 `pick_place`/`pick32`/`line5`를 `robot_gateway` 위로 통합 + FSM + Planners)
