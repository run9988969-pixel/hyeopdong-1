# 듀플로 집 조립 (M0609 + RG2)

도면(CSV) 순서대로 사람이 브릭을 픽업 자리에 하나씩 주면, 로봇이 집어서 조립판에 꽂는다.

## 구성

| 파일 | 하는 일 |
|---|---|
| `block_print/planner.py` | 도면 CSV → 놓는 순서 CSV·PNG (`도면/*_순서.csv`) |
| `rokey/house_feed.py` | 순서 CSV 읽기, 사람에게 다음 브릭 안내 |
| `rokey/brick_placement.py` | 2×2·2×3 놓기 모듈: 돌기 맞춤 → 진동 누름 → 높이 검사 → 당겨보기, 다시 잡기·빈 칸 확인 |
| `rokey/house_build.py` | 좌표계 생성·검증, 픽업, 배치, 실패 브릭 폐기 후 재시도, 홈 복귀 |
| `rokey/stack_test.py` | 새 24×24 판에서 2×2·2×3 각 2층 시험 (A~E 실측점으로 좌표계) |

`rokey/`는 `~/ws_cobot_pjt/ws_dsr/src/rokey/rokey/`에, `block_print/`는 `~/co_op_3_ws/block_print/`에 두고 쓴다.

## 실행

```bash
sod                                   # source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
cd ~/ws_cobot_pjt/ws_dsr/src/rokey
python3 -m rokey.stack_test --setup-frame                    # 좌표계 생성·검증, 번호 확인
python3 -m rokey.stack_test 2x2 --offset-xy 0.5 0 --temp-reject --execute --frame-id <번호>
python3 -m rokey.house_build 3 --temp-reject --execute       # 3번 속 빈 집
```

| 옵션 | 뜻 |
|---|---|
| `--frame-id N` | 이미 만든 좌표계 재사용. 원점·축이 다르면 홈으로 보내고 종료 |
| `--temp-reject` | 실패 브릭을 픽업 자리 옆 판 바깥(판 -Y 100 mm)에 버리고 한 번 재시도 |
| `--reject-pose X Y Z A B C` | 폐기 위치를 베이스 기준으로 직접 지정 |
| `--offset-xy DX DY`, `--offset-z DZ` | 판 기준 놓는 위치 보정 (mm) |
| `--insert wiggle\|spiral` | 돌기 맞춤 방식. 기본 흔들기(pick32와 같음), 나선은 시험용 |

## 주의

- 코드로 만든 사용자 좌표계는 컨트롤러 재연결 때 지워진다. 원점이 (0,0,0)으로 나오면 `--setup-frame`부터 다시.
- 조립판이 눌리면 휜다(5 N당 0.6~0.9 mm). 판 아래를 받치기 전에는 `PLATEAU_CHECK`를 켜지 않는다.
