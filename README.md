# hyeopdong-1

두산 협동로봇(M0609 + RG2) 기반 블록 조립 자동화 프로젝트(ROS 2 Jazzy Overlay 워크스페이스).

> **작업 시작 전 참고**: 전체 문서 목차는 [docs/README.md](docs/README.md)에서 한눈에 볼 수 있습니다. 시스템 구조는 [docs/architecture.md](docs/architecture.md), 상세 설계·하드웨어/노드 관계도·인터페이스 명세는 [docs/design/](docs/README.md), 상황별 HMI 버튼 조작 흐름 및 PackML·안전 상태 전이는 [src/robot_gateway/README.md](src/robot_gateway/README.md)를 참고해 주세요.

## 디렉터리 구조

```text
hyeopdong-1/
├── src/                        # ROS 2 Overlay 패키지 (colcon build 대상)
│   ├── robot_gateway/          # 범용 쓰기·안전 관문 (상태 변이·API 정리: src/robot_gateway/README.md)
│   └── m0609_monitor/          # 작업자용 3D/웹 HMI (:8609 — 모니터링, 수동 제어·복구, 좌표 티칭, PIN 제어권)
├── block_world_game/           # 블록 월드: 3D 설계 게임(웹) + 게임 JSON → 실제 로봇 조립 (COLCON_IGNORE)
├── docs/                       # 설계·관계도·인터페이스·테스트 문서 (목차: docs/README.md)
│   ├── README.md               # 관점별 전체 문서 목차
│   ├── architecture.md         # 시스템 5계층 아키텍처 (To-Be v2.0)
│   ├── web_plan.md             # 작업자 HMI(:8609) vs 사용자 웹(:8610) · RBAC 계획
│   ├── unit_test_guide.md      # 권장 테스트 피라미드(L1~L4) · SkillRunner/GatewayClient 가이드
│   ├── dev_guide.md            # 팀원·에이전트 개발·테스트·기록 참고 메모
│   ├── adr/                    # 아키텍처 의사결정 기록 (ADR-001)
│   ├── design/                 # 상세 설계서 · 하드웨어/노드 관계도 · 통합 인터페이스 명세
│   └── tests/                  # 단위·연결 테스트 기록 및 로그
├── settings/                   # COLCON_IGNORE
│   └── net/                    # 멀티 PC FastDDS Discovery Server 네트워크 스크립트
└── legacy/                     # COLCON_IGNORE
    ├── drl/                    # 초기 DART-Platform DRL 실습 코드 보관
    └── scripts/                # 초기 단위 조립 프로토타입 (pick_place.py, pick32.py, line5.py)
```

*(향후 `config/` 공유 설정, `src/assembly_planner/`, `src/block_control/`, `src/client_web/` 패키지는 [docs/architecture.md](docs/architecture.md)의 경계에 맞춰 추가됩니다.)*

## 빌드 및 실행

```bash
# 1) Underlay(ws_dsr) 및 네트워크 환경 로드 (경로: net/ -> settings/net/)
source settings/net/env_client.sh

# 2) Overlay 빌드 (src/ 아래 ROS 2 패키지만 빌드)
cd ~/workspace/hyeopdong-1
colcon build --symlink-install
source install/setup.bash

# 3) 작업자용 웹 HMI 실행 (메인 권장 — http://localhost:8609)
ros2 run m0609_monitor monitor --web --demo --enable-control --pin 1234   # 로봇 없이 데모·제어 테스트
ros2 run m0609_monitor monitor --web --host 0.0.0.0 --enable-control      # 메인 PC 실행 (터미널에 PIN 출력)

# 4) 데스크톱 창(PyQt) 실행
ros2 run m0609_monitor monitor --demo --enable-control                    # 데모 테스트
ros2 run m0609_monitor monitor --node-name monitor_jsb                    # 읽기 전용 (노드명 분리)

# 5) 블록 월드 설계 게임 실행 (http://localhost:8000)
cd block_world_game && python3 -m http.server 8000

# 6) 게임에서 저장한 JSON을 실제 로봇으로 조립 (bringup 후. 자세한 내용은 block_world_game/README.md)
cd block_world_game && python3 robot/build_run.py ~/Downloads/작품.json --dry   # 먼저 동작 목록만 확인
```

## 테스트

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
source install/setup.bash
QT_QPA_PLATFORM=offscreen python3 -m pytest src/robot_gateway/test src/m0609_monitor/test -v
```
