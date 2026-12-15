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
| | `DoosanSkills`: 실로봇. `block_world_game/robot/block_motions.py`(build_run과 같은 동작)를 그대로 써요. 집기(판 안 출입점 경유) → 운반(안전 높이) → 흔들어 놓기 → 눌러 끼우고 확인. 레인이 비면 REFILL, 끼움 실패면 VERIFY_FAIL. `--moveit`이면 운반만 MoveIt (보류 중) |
| `block_control/runner.py` | `SkillRunner`: 블록마다 PICKING → PLACING(운반, 놓기) → VERIFYING. 레인이 비면 `PAUSED_REFILL`, 끼움에 실패하면 `PAUSED_VERIFY`, 그 밖의 문제는 `ABORTED`. 진행 상태는 `AssemblyProgress` 형식으로 내보내요 |
| `block_control/cli.py` | 실행 진입점 `run_plan`, `test_skill` |
| `examples/` | `one_block.json`, `two_block.json` (샘플 집의 앞 1, 2개) |
| `test/test_runner.py` | FSM 시험 7개 |

## 실행

ROS와 워크스페이스를 source한 다음, 저장소 루트에서 실행해요.

```bash
C=src/block_control/block_control/cli.py
python3 $C run_plan --plan src/block_control/examples/one_block.json --mock            # 로봇 없이
python3 $C run_plan --plan block_world_game/examples/sample-house.json --dry            # 실로봇 스킬 동작 목록 + 경로 검사 (로봇 없이)
python3 $C run_plan --plan block_world_game/examples/l-shape.json --upto 1              # 실로봇 첫 블록 ('start' 입력)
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

## 블록 이동 스킬 (12/15)

- 동작 코드는 `block_world_game/robot/block_motions.py` 한 곳에 있고, `build_run.py`와 `DoosanSkills`가 같이 써요.
- 안전 높이: 도면을 받으면 도면 전체 최고 윗면 + 80 mm (최소 판 위 120 mm)로 한 번 정해요.
- 레인: 위로 높이 못 올려서, 50 mm만 들고 판 가장자리 60 mm 안쪽 출입점까지 수평으로 나와서 올려요.
- 게이트웨이에 힘 제어가 없어서 동작은 DSR_ROBOT2를 직접 부르고, 게이트웨이는 AUTO 권한과 단계마다 E-STOP 확인에 써요.
- `--dry`: sample-house 42개 DONE, 경로 검사 문제 0건 (도달 범위·특이점·관절 튐).
- 아직: '방향 바꾸기 자리'(plan_build 결과) 미사용, 실로봇 미시험.
