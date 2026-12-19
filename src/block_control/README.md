# block_control

두산 M0609 + RG2 블록 조립 공정의 **FSM · 좌표 TF · 스킬 실행 · SQLite 상태 영속화 · 통합 런치**를 담당하는 ROS 2 패키지.

전체 빌드·실행 절차는 루트 [README.md](../../README.md), 인터페이스 상세는 [docs/design/interface_spec.md](../../docs/design/interface_spec.md)를 참고하세요.

## 주요 구성

| 모듈 / 파일 | 역할 |
|---|---|
| `launch/cell_bringup.launch.py` | 셀 전체 6개 노드(`m0609_arbiter_node`, `station_tf_node`, `block_fsm_node`, `cell_lifecycle_manager`, `m0609_monitor`, `client_web_node`) 통합 기동 |
| `block_fsm_node.py` · `block_fsm.py` | 주문 큐 → 블록별 단계 FSM(`LifecycleNode`). `/cell/fsm/*` 서비스·`RunOrder` 액션·`FsmStatus` 발행 |
| `station_tf_node.py` · `station_loader.py` | `config/station.yaml` → `/tf_static`·`/cell/station/config`(TRANSIENT_LOCAL) 배포, 1초 주기 재로드 |
| `cell_lifecycle_manager.py` | Lifecycle 노드(`m0609_arbiter_node`, `block_fsm_node`) 자동 활성화 |
| `state_db.py` | SQLite WAL(`~/.local/share/hyeopdong1/assembly_state.db`) 주문·블록 단계·중단 복구(`RETRY`/`SKIP`) 영속화 |
| `ros2_adapter.py` · `gateway_skills.py` | 아비터(`/cell/arbiter/*`) 경유 조립 스킬(`skills:=gateway` 기본 모드) |
| `script_skills.py` | 실기 조립 알고리즘(`block_world_game/robot/build_with_roof.py`) 실행 래퍼(`skills:=script` 모드) |
| `runner.py` · `skills.py` · `transport.py` · `scene_plan.py` | 스킬 러너, `MockSkills`/`SimSkills`/`DoosanSkills`, 안전 높이·A* 경로 계획 |
| `skill_test_cli.py` · `cli.py` | 스킬 단위테스트 CLI (`ros2 run block_control skill_test`, 상세: [skill_unit_testing_guide.md](../../docs/guides/skill_unit_testing_guide.md)) |

## 실행 요약

```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh

# 통합 실행 (권장)
ros2 launch block_control cell_bringup.launch.py mock:=true        # 로봇 없이 Mock
ros2 launch block_control cell_bringup.launch.py                   # 실기/에뮬레이터 (gateway 스킬)
ros2 launch block_control cell_bringup.launch.py skills:=script    # 실기 스크립트 모드

# 개별 노드 실행
ros2 run block_control station_tf_node
ros2 run block_control block_fsm_node

# 스킬 단위테스트 CLI
ros2 run block_control skill_test --mock --step place,verify
```

## 테스트

```bash
cd ~/workspace/hyeopdong-1 && source settings/net/env_local.sh
python3 -m pytest src/block_control/test -q
```
