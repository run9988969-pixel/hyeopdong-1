# hyeopdong-1

두산 협동로봇(M0609 + RG2) 기반 블록 조립 자동화 프로젝트(ROS 2 Overlay 워크스페이스).

## 디렉터리 구조

```text
hyeopdong-1/
├── src/
│   ├── robot_gateway/      # 범용 쓰기 관문 (Doosan/Mock 백엔드, E-STOP, 안전 복구, 스텝 조그, 그리퍼, 모드/속도, 감사 로그)
│   └── m0609_monitor/      # 3D/웹 HMI (고정 3D + 모니터링/수동 제어·복구/좌표 티칭 탭 + PIN 우선순위 제어권)
├── block_world_game/       # 블록 월드 설계 게임 (웹, 단일 HTML — JSON 도면 내보내기)
├── settings/
│   └── net/                # 멀티 PC FastDDS Discovery Server 네트워크 스크립트
├── legacy/
│   └── drl/                # 초기 DART-Platform DRL 실습 코드 보관
└── pick_place.py / pick32.py / line5.py   # 단위 조립 테스트 원본 (향후 제어 패키지 통합 예정)
```

## 빌드 및 실행

```bash
# 1) Underlay(ws_dsr) 및 네트워크 환경 로드
source settings/net/env_client.sh

# 2) Overlay 빌드
cd ~/workspace/hyeopdong-1
colcon build --symlink-install
source install/setup.bash

# 3) 웹 HMI 실행 (메인 권장 — http://localhost:8609)
ros2 run m0609_monitor monitor --web --demo --enable-control --pin 1234   # 로봇 없이 웹 티칭·E-STOP 테스트
ros2 run m0609_monitor monitor --web --host 0.0.0.0 --enable-control      # 메인 PC 실행 (터미널에 4자리 PIN 출력)

# 4) 데스크톱 창(PyQt) 실행
ros2 run m0609_monitor monitor --demo --enable-control                    # 데모 테스트
ros2 run m0609_monitor monitor --node-name monitor_jsb                    # 읽기 전용 (노드명 분리)

# 5) 블록 월드 설계 게임 실행 (http://localhost:8000)
cd block_world_game && python3 -m http.server 8000
```
