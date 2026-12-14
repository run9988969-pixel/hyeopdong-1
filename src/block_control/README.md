# block_control (임시)

[docs/unit_test_guide.md](../../docs/unit_test_guide.md)의 공통 실행 틀(`SkillRunner`, Mini FSM, `AssemblySkills`)을 **임시로** 구현한 거예요. 나중에 팀 통합 코드와 합칠 때 바뀔 수 있어요.

- 아직 colcon 패키지가 아니에요(`package.xml` 없음). 저장소 루트에서 파이썬 파일로 바로 실행해요.
- 실로봇 쓰기 명령은 전부 `robot_gateway`로 보내요. 시작할 때 AUTO 권한을 받고(owner `block_skill_runner`), 단계마다 E-STOP 잠금을 확인해요.

## 구성

| 파일 | 내용 |
|---|---|
| `block_control/skills.py` | `AssemblySkills`(pick, transport, place, press_and_verify)와 결과 `SkillResult`(ok/refill/verify_fail/abort) |
| | `MockSkills`: 로봇 없이 동작하고, 실패를 일부러 넣을 수 있어요 |
| | `SimSkills`: 로봇 없이 동작하되, 운반만 실제 MoveIt으로 계획해요 |
| | `DoosanSkills`: 실로봇. **운반만 구현**했어요(놓인 블록 회피, `block_world_game/robot/avoid_path.py`). 집기·놓기·누르기는 "미구현"으로 멈춰요. 팀원 `BrickPlacement`를 연결할 자리예요 |
| `block_control/runner.py` | `SkillRunner`: 블록마다 PICKING → PLACING(운반, 놓기) → VERIFYING. 레인이 비면 `PAUSED_REFILL`, 끼움에 실패하면 `PAUSED_VERIFY`, 그 밖의 문제는 `ABORTED`. 진행 상태는 `AssemblyProgress` 형식으로 내보내요 |
| `block_control/cli.py` | 실행 진입점 `run_plan`, `test_skill` |
| `examples/` | `one_block.json`, `two_block.json` (샘플 집의 앞 1, 2개) |
| `test/test_runner.py` | FSM 시험 7개 |

## 실행

ROS와 워크스페이스를 source한 다음, 저장소 루트에서 실행해요.

```bash
C=src/block_control/block_control/cli.py
python3 $C run_plan --plan src/block_control/examples/one_block.json --mock            # 로봇 없이
python3 $C run_plan --plan block_world_game/examples/sample-house.json --mock --mock-fail pick:3:refill
python3 $C run_plan --plan block_world_game/examples/sample-house.json --sim --upto 10  # 운반만 실제 MoveIt
python3 $C run_plan --plan 작품.json --mock --start 3                                    # 같은 블록부터 재개
python3 $C test_skill --skill transport --plan 작품.json --order 2 --station config/station.yaml --empty   # 실로봇 (start 입력)
```

`--progress 파일`을 주면 진행 상태(`AssemblyProgress`)를 JSON 한 줄씩 저장해요. 나중에 HMI에 연결하려고 둔 거예요.

## 확인 (12/14, 로봇 없이)

- `test/test_runner.py` 7개 통과: 정상 완료와 권한 반납, 보충 대기 후 재개, 끼움 실패 대기, 운반에 놓인 블록 전달, 실행 중 E-STOP, 다른 소유자의 권한, 스킬 오류
- `--sim`: 3×2 3층 쌓기 3/3 완료, 샘플 집 앞 10개 완료

## 합칠 때 할 일

- `DoosanSkills`의 pick, place, press_and_verify에 팀원 `BrickPlacement`를 연결해야 해요. 이때 게이트웨이에 힘제어·순응제어·movel 채널이 필요해요.
- colcon 패키지로 바꾸고, `BoardCoordinateMapper`와 `assembly_planner`(architecture.md 4층·2층)로 나눠야 해요.
- HMI에 `AssemblyProgress`를 보내고, 시작·재개 버튼을 연결해야 해요.
