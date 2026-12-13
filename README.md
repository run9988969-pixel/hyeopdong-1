# hyeopdong-1

두산 협동로봇(M0609 + RG2) 기반 블록 조립 자동화 프로젝트(ROS 2 Overlay 워크스페이스).

## 디렉터리 구조

```text
hyeopdong-1/
├── src/
│   └── m0609_monitor/      # 3D/웹 상태 모니터 + 좌표 티칭 패널 + E-STOP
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

# 3) HMI / 모니터 실행
ros2 run m0609_monitor monitor --demo                          # 로봇 없이 화면·티칭 패널 테스트
ros2 run m0609_monitor monitor --node-name monitor_jsb         # 읽기 전용 (다른 모니터와 노드명 분리)
ros2 run m0609_monitor monitor --enable-control --node-name hmi_main  # E-STOP 제어 활성화
```
