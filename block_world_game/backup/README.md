# backup

수정 전 파일 모음 (`<원본>.pre_<수정이름>.<확장자>`). 실기에서 수정이 나빠졌을 때 되돌리는 용도입니다.

| 파일 | 어떤 수정 전 (2026-12-15) |
|---|---|
| build_run.pre_roofgrip.py | 지붕 잡은 채로 누르기 추가 |
| build_run.pre_lanemargin.py | 레인 접근 여유 10 → 30 mm |
| robot_config.pre_roofred.json | 빨강 지붕 레인 Z 42.25 → 55.64 |
| build_run.pre_falsetouch.py | 힘 센서 오검출 막기 |
| build_run.pre_roof30.py | 지붕 누르기 20 → 30 N |
| build_run.pre_fzbias.py | 직전 외력만큼 기준 올리기 |
| build_run.pre_wiggleargs.py | 흔들기 힘·크기 인자 |
| test_roof_regrasp.pre_method1.py | 첫 버전 (돌기 위에 얹고 놓은 뒤 누르기로 바꾸기 전) |
| test_roof_regrasp.pre_noenter.py | Enter 없애기 |
| test_roof_regrasp.pre_depth30.py | 다시 잡기 깊이 28 → 30 |
| test_roof_regrasp.pre_midgrip.py | 중간 높이 잡고 누르기 |
| test_roof_regrasp.pre_seat.py | 잡은 채로 살짝 꽂기 |
| test_roof_regrasp.pre_order2.py | 흔들며 꽂기 + 평평/집어서/평평 |
| test_roof_regrasp.pre_order3.py | 집어서/평평/집어서 (현재 순서) |
| robot_config.pre_roofyb.json | 노랑 지붕 레인 Z 45.11 → 55.27 (실측), 파랑 43.75 → 55.4 (가정) |
| build_run.pre_neighbor.py, test_roof_regrasp.pre_neighbor.py, build_with_roof.pre_neighbor.py, test_roof_three.pre_neighbor.py | 옆 블록 있을 때 비켜 내려가기·회전만 흔들기·걸리면 다시 시도 |
| build_run.pre_slide.py, test_roof_regrasp.pre_slide.py | 옆 블록 있으면 6 mm 비켜 내려가 밀어 넣기 |
| build_run.pre_search.py, test_roof_regrasp.pre_search.py | 이웃 없는 축만 흔들기(판 좌표)·실패 시 ±1·±2 mm 옮겨 다시 |
| teach_user_frame.pre_map.py, build_run.pre_map.py, build_with_roof.pre_map.py | 9점 보정 지도 추가 전 |
| robot_config.pre_mapfix.json, build_run.pre_mapguard.py, teach_user_frame.pre_mapguard.py | 보정 지도 y=0·y=22 줄 바로잡기, 5 mm 안전장치 전 |
| build_run.pre_centerpress.py | 가운데 먼저 누르고 네 귀퉁이 대각 순서 전 |
| build_run.pre_dropthenpress.py | 못 맞물리면 그 자리에서 놓고 누르기 전 |
| build_run.pre_calibbase.py | 판 높이 측정을 층 높이(base_mm) 반영 전 |
| build_run.pre_nosearch.py | 옮겨 가며 흔들기 끄기 전 |
| build_run.pre_pressall.py | 한 칸 실패해도 나머지 누르고 전체·재시도 누르기 전 |
| lane_probe.pre_menu.py | 레인 보정 도구 1~9 메뉴 전 |
| robot_config.pre_laneoff.json, build_run/build_with_roof/test_roof_three/test_roof_regrasp.pre_laneoff.py | 레인별 놓기 보정(place_off) 넣기 전 |
| build_run/build_with_roof/test_roof_three/test_roof_regrasp.pre_path.py, README.pre_path.md | 경로 계획(path_plan) 연결·검사기(plan_build.py, run_plan.sh) 삭제 전. 삭제한 두 파일은 git 기록(04619b4)에 있음 |
| path_plan.pre_rg2.py, build_run.pre_rg2.py, README.pre_rg2.md | 그리퍼 모양을 RG2 도면 치수(몸통 65×36, 손가락 끝 81 mm 위·링크 팔·손가락 7×20)로 바꾸기 전. build_run 은 놓기 직전 검사를 끼운 자리·비킨 자리 둘 다 보게 바꾸기 전 |
| convert_to_robot/build_run/test_roof_regrasp/build_with_roof/test_roof_three.pre_support.py, README.pre_support.md | 받침 칸 계산(설계도에서 아래 블록이 받치는 칸만 누르기)·가운데 누르기를 누를 칸 가운데로·지붕 ①③ 잡은 채로 누르기 빼기 전 |
| robot_config.pre_y32x1.json | 3×2 노랑 레인 놓기 보정 X +1 mm (1.04 → 2.04) 전 |
| build_run.pre_hold.py, test_roof_regrasp.pre_hold.py | 걸친 블록·지붕을 놓기 전에 잡은 채로 누르기(25→30→35 N, 끝까지 끼운 높이 1 mm 안) 넣기 전 |
| convert_to_robot.pre_weak.py, build_run.pre_weak.py | 받침 약한 블록(걸침·지붕 위)을 ±0.5 mm 회전 없이 흔들며 놓고, 잡은 채로 끼울 때도 흔들기 전 |
| build_with_roof.pre_highside.py, README.pre_highside.md | 지붕 높은 쪽 방향 판단(필요하면 손목 +180°) 넣기 전 |
| test_roof_regrasp.pre_roofweak.py | 받침 약한 지붕도 ±0.5 mm 회전 없이 흔들며 꽂고 잡은 채로 끼울 때도 흔들기 전 |
| robot_config.pre_bluey2.json | 파랑 지붕 레인 놓기 보정: 6번(손목 +180°) 지붕이 로봇 +Y 2 mm 더 가도록 Y 2.97 → 0.97 전 |
| build_run.pre_wrist.py | 손목이 크게 바뀌는 이동을 제자리 조인트 6 회전 + 자세 고정 직선 이동으로 나누기 전 |
| README.pre_wrist.md | 손목 나눠 돌리기 설명 넣기 전 |
| robot_config.pre_bluexy1.json | 파랑 지붕 레인 놓기 보정: 6번(손목 +180°)이 로봇 +X 1, +Y 1 mm 더 가도록 user_at_c (5.04, 0.97) → (4.04, −0.03) 전 |
| build_run.pre_flipoff.py | 레인 보정에 손목 +180° 전용 값(flip) 읽기 넣기 전 |
| robot_config.pre_flipoff.json | 파랑 지붕 보정을 손목 그대로 / +180° 두 값으로 나누기 전 (하나를 돌려 쓰던 (4.04, −0.03)) |
| README.pre_flipoff.md | 손목 방향별 레인 보정 설명 넣기 전 |
| build_run.pre_fkinfix.py | fkin/ikin 결과(배열)를 -1 과 비교하다 ValueError 나던 것 고치기 전 |
| build_run.pre_fkintype.py | fkin 에 ikin 결과(배열)를 그대로 넣어 DR_Error → rclpy 종료되던 것 고치기 전 |
| build_run.pre_movej.py | 조인트 6 방향을 범위 가운데 쪽으로 고르기 + 손목 크게 도는 레인→판 이동을 관절 이동(movej)으로 바꾸기 전 |
| robot_config.pre_flipy2.json | 파랑 지붕 flip(6번) 보정 Y +0.03 → +2.03 전 |
| README.pre_movej.md | 관절 이동 설명 넣기 전 |
| build_run.pre_slowj.py | 손목 돌리기·관절 이동 속도/가속 30/30 → 20/10 낮추기 전 |
| README.pre_slowj.md | 위 설명 바꾸기 전 |
| build_run.pre_yawfix.py | 손목 돌릴 각도를 C 값 차이로 구해 못 찾던 것 + ikin 엉뚱한 해(관절 1000°대)로 도달 확인이 멈추던 것 고치기 전 |
| robot_config.pre_redflip.json | 빨강 지붕 flip(손목 +180°) 보정 넣기 전: 6번 로봇 +X 1, +Y 5 |
| build_run.pre_turnabove.py | 손목 큰 회전을 출발점(레인 위)에서 하고 관절 이동으로 가던 것 → 놓을 자리 위 공중에서 돌리기로 바꾸기 전 |
| README.pre_turnabove.md | 위 설명 바꾸기 전 |
| robot_config.pre_yellowflip.json | 노랑 지붕 flip(손목 +180°) 보정 넣기 전: 6번 로봇 +X 1, +Y 5 |
| build_run.pre_roofmovej.py | 지붕 든 채 레인→판 이동을 관절 이동(movej)으로 바꾸기 전 |
| README.pre_roofmovej.md | 위 설명 넣기 전 |
| build_run.pre_touchfix.py | 판 높이 터치에 레인 보정이 섞여 돌기 가장자리를 짚던 것 + 간섭 검사 높이 기준 맞추기 전 |
| README.pre_touchfix.md | 위 설명 넣기 전 |
| test_roof_regrasp.pre_touchfix.py | 지붕 간섭 검사 높이를 설계 기준으로 맞추기 전 |
| robot_config.pre_r32x1.json | 3x2 빨강 레인 보정 로봇 +X 1 mm 전 (5번 실기) |
| robot_config.pre_b32x1.json | 3x2 파랑 레인 보정 로봇 +X 1 mm 전 (5번 실기) |
| robot_config.pre_b32x2.json | 3x2 파랑 레인 보정 로봇 +X 2 mm 더 하기 전 (5번 실기, 3.06 → 5.06) |
| build_run.pre_bridge.py | 가운데 누르기를 받침 덩어리별로 나누기(다리) + 손목 각도별 레인 보정(by_c) 읽기 전 |
| robot_config.pre_bridge.json | x 잡기 지붕 추정 보정(by_c) 넣기 전 |
| README.pre_bridge.md | 위 설명 넣기 전 |
| build_with_roof.pre_jig.py | 받침 4/4 지붕 누름판 누르기 넣기 전 |
| test_roof_regrasp.pre_jig.py | place_on_studs 에 평평한 면 누르기 끄기(flat) 넣기 전 |
| robot_config.pre_jig.json | press_jig 설정 넣기 전 |
| README.pre_jig.md | 누름판 설명 넣기 전 |
| build_with_roof.pre_rgoff.py | 앞뒤 다시 잡은 지붕 놓기 보정(regrasp_station.place_off) 넣기 전 |
| robot_config.pre_rgoff.json | 위 보정값(로봇 +X 2) 넣기 전 |
| press_jig.pre_placexy.py | 누름판 자리를 놓기 보정 뺀 설계 자리 → 블록 놓은 TCP 자리로 바꾸기 전 |
| build_with_roof.pre_rglane.py | 앞뒤 다시 잡은 지붕도 레인 보정(옆면과 같은 값) 쓰게 바꾸기 전 |
| robot_config.pre_rglane.json | regrasp_station.place_off (+2, 0) 지우기 전 |
| press_jig.pre_wiggle.py | 누름판 흔들며 누르기 넣기 전 |
| press_jig.pre_jigoff.py | 누름판 자리를 놓은 TCP → 설계 + 보정 지도 + 누름판 보정으로 바꾸기 전 |
| build_run.pre_jigoff.py | wiggle_place 에 강성(stx) 인자 넣기 전 |
| robot_config.pre_jigoff.json | press_jig.place_off (+0.8, +2.1 @C120.4) 넣기 전 |
| robot_config.pre_jigx5.json | 누름판 보정 x −5 전 |
| press_jig.pre_jiglane.py | 누름판 보정 = 그 색 지붕 레인 보정(누름판 손목 각도) + 미세 보정 으로 바꾸기 전 |
| robot_config.pre_jiglane.json | press_jig.place_off 를 미세 보정 (−0.18, +1.12) 로 바꾸기 전 |
| build_with_roof.pre_rgoff2.py | 앞뒤 다시 잡은 지붕 전용 보정(slope/<색>.regrasp_off) 넣기 전 |
| robot_config.pre_rgoff2.json | slope/red.regrasp_off (−2.50, +4.16) 넣기 전 |
| robot_config.pre_rgoffby.json | slope/blue·yellow regrasp_off 넣기 전 |
| lane_probe.pre_rot3x2.py | 3×2 돌려 놓기(회전 90 = grip x, 손목 C 30.3) 측정 넣기 전 |
| regrasp_probe.pre_3x2.py | 3×2 짧은 면 다시 잡기 측정 넣기 전 |
| index.pre_pull.html | 12/16 feat/block-world-slope 의 게임(MRV 순서·DB 저장) 가져오기 전 |
| index.pre_short3x2.html | 가져온 게임에 3×2 짧은 면 잡기 넣기 전 |
| convert_to_robot.pre_short3x2.py | 3×2 짧은 면 grip 거부(로봇 코드 넣기 전 안전장치) 넣기 전 |
| ws_game_index.pre_short3x2.html | ws_cobot_pjt/block_world/game/index.html (12/14 사본) 덮어쓰기 전 |
| build_with_roof.pre_short3x2.py | 3×2 짧은 면 다시 잡기(방향 바꾸기 자리) 넣기 전 |
| robot_config.pre_short3x2.json | 3x2/<색>.regrasp_off 넣기 전 |
| convert_to_robot.pre_short3x2b.py | 짧은 면 3×2 거부를 build_with_roof 에서 풀기 전 |
| index.pre_roofdeep.html | 앞뒤 잡기 지붕 손가락이 아래층 튀어나온 블록에 닿는 것 막기 전 |
| test_roof_regrasp.pre_hitxy.py | 지붕 내리기 간섭 검사를 보정 뺀 블록 자리 기준으로 바꾸기 전 |
| index.roofdeep_reverted.html | 12/16 되돌린 지붕 앞뒤 잡기 간섭 규칙이 들어 있던 게임 (사용자 요청으로 되돌림, 참고용) |
| roof-on-3x2-overhang-frontback.pre_hitside.json | 앞뒤 손가락을 튀어나온 블록 쪽으로 바꾸기 전 (회전 0, 손가락 ±Y) |
| test_roof_regrasp.pre_nohit.py | 간섭 검사 건너뛰기 시험(hit_check=False) 넣기 전 |
| build_with_roof.pre_nohit.py | --no-hit-check 넣기 전 |
| build_with_roof.pre_rgflip.py | 앞뒤 다시 잡은 지붕 높은 쪽 판단(손목 +rot 보정) 고치기 전 — 회전 270 에서 180° 반대로 놓임 |
| regrasp_probe.pre_rgflip.py | 위와 같은 수정 전 |
| test_roof_regrasp.pre_shallow.py | 손가락이 아래층에 닿는 지붕: 살짝 꽂고 놓기(잡은 채 누르기 건너뜀) 넣기 전 |
| build_with_roof.pre_shallow.py | 위 경우 다시 잡는 깊이 28·--press-only 넣기 전 |
| robot_config.pre_r32x2b.json | 3x2 빨강 긴 면 레인 보정 x +2 전 |
| robot_config.pre_r32xm1.json | 3x2 빨강 긴 면 레인 보정 x −1 전 |
| robot_config.pre_r32xp1c.json | 3x2 빨강 긴 면 레인 보정 x +1 전 |
| build_run.pre_holdall.py | 모든 3×2·2×2 놓기 전에 잡은 채로 흔들며 끝까지 누르기 넣기 전 |
| robot_config.pre_r32xm1b.json | 3x2 빨강 긴 면 레인 보정 x −1 전 (5.24 → 4.24) |
| index.pre_roofside.html | 지붕 잡기 후보를 [양옆, 앞뒤] 순서로 바꾸기 전 (전엔 항상 ['y','x']) |
| build_run.pre_holdlow.py | 일반 3×2·2×2 잡은 채 누르기 힘 25→30→35 를 20→25→30 으로 낮추기 전 (12/16 4번째 블록 힘 초과 안전 정지) |
| build_run.pre_gapfit.py | 양옆이 다 막힌 칸(비킴 0)도 밀어 넣기 경로로 틈 안까지 위치 제어로 내려가던 것 고치기 전 (12/17 2x2 노랑 걸림 안전 정지) |
| robot_config.pre_b22xp1.json | 2x2 파랑 레인 보정 X +1 (1.05 → 2.05) 전 (12/17) |
| build_run.pre_gapaxis.py | 양옆 막힌 틈에서 열린 축(±1.5)·회전(±1°)으로 흔들던 것을 막힌 축 ±0.5 로 바꾸기 전 (12/17) |
| build_run.pre_fastpress.py | 가운데+양끝 누르기(통과하면 귀퉁이 생략)·공중 이동 속도(빈 손 200·든 손 130)·경유점 연결·레인 들기 10 mm만 천천히 넣기 전 (12/17) |
| robot_config.pre_y32yp05.json | 3x2 노랑 레인 보정 Y +0.5 (3.00 → 3.50) 전 (12/17) |
| build_run.pre_laneopen.py | 레인 블록 짚은 뒤 그리퍼 여는 높이 +2.5 → +10 mm 전 (12/17 집기 중 안전 정지) |
| robot_config.pre_reset1217.json | 12/17 보정값(2x2 파랑 X+1, 3x2 노랑 Y+0.5) 되돌리기 전 |
| robot_config.pre_readd1217.json | 12/17 보정 다시 넣기(2x2 파랑 X+0.5, 3x2 노랑 Y+0.5) 전 = main 과 같음 |
| robot_config.pre_b22xp05b.json | 2x2 파랑 X +0.5 한 번 더 (1.55 → 2.05) 전 (12/17) |
| robot_config.pre_y22xp1.json | 2x2 노랑 X +1 (-1.98 → -0.98) 전 (12/17) |
| robot_config.pre_y22c30yp05.json | 2x2 노랑 손목 C 30.3(90° 돌려 넣기) 전용 보정 by_c 추가(Y +0.5) 전 (12/17) |
| robot_config.pre_y22baseyp05.json | 2x2 노랑 C 30.3 전용 보정 지우고 기본(C -59.7) Y +0.5 (3.01 → 3.51) 하기 전 (12/17) |
| robot_config.pre_y22baseyp05b.json | 2x2 노랑 기본 Y +0.5 한 번 더 (3.51 → 4.01) 전 (12/17) |
| robot_config.pre_y22baseyp1.json | 2x2 노랑 기본 Y +1 (4.01 → 5.01) 전 (12/17) |
| robot_config.pre_y22fixc30.json | 2x2 노랑 기본을 main 값으로 되돌리고 C 30.3 전용 Y +1 넣기 전 (12/17, 기본 Y 추가가 90° 블록에서 X 로 들어가던 것 바로잡기) |
| robot_config.pre_y22c30yp05b.json | 2x2 노랑 C 30.3(90° 돌려 넣기) 로봇 Y +0.5 (1.98 → 2.48) 전 (12/17) |
| robot_config.pre_y22basemove.json | 2x2 노랑 Y +0.5 를 C 30.3 에서 빼고 기본(C -59.7)으로 옮기기 전 (12/17) |
| robot_config.pre_y22reset.json | 2x2 노랑 Y 추가(기본 +0.5, C 30.3 +1) 모두 지우기 전 (12/17) |
| robot_config.pre_y22baseyp05c.json | 2x2 노랑 기본(C -59.7) 로봇 Y +0.5 (3.01 → 3.51) 전 (12/17) |
| robot_config.pre_y22c30final.json | 2x2 노랑 기본 Y +0.5 빼고 C 30.3(돌려 넣기) 전용 절대 Y +0.5 넣기 전 (12/17) |
| robot_config.pre_y22c30yp05d.json | 2x2 노랑 돌려 넣기(C 30.3) 절대 Y +0.5 더 (1.48 → 1.98) 전 (12/17) |
| robot_config.pre_y22c30xm05.json | 2x2 노랑 돌려 넣기(C 30.3) 절대 X -0.5 (3.01 → 2.51) 전 (12/17) |
| robot_config.pre_y32c30yp1.json | 3x2 노랑 돌려 넣기(C 30.3) 전용 보정 추가, 절대 Y +1 (-2.04 → -1.04) 전 (12/17) |
| robot_config.pre_y32c30yp05.json | 3x2 노랑 돌려 넣기(C 30.3) 절대 Y +0.5 더 (-1.04 → -0.54) 전 (12/17) |
| robot_config.pre_y32c30yp05b.json | 3x2 노랑 돌려 넣기(C 30.3) 절대 Y +0.5 더 (-0.54 → -0.04) 전 (12/17) |
- `robot_config.pre_b22xp05c.json` — 12/17 파랑 2x2 로봇 X +0.5 (2.05 → 2.55) 전
- `robot_config.pre_y32ym05.json` — 12/17 노랑 3x2 기본(C −59.7) 로봇 Y −0.5 (3.50 → 3.00) 전
- `robot_config.pre_y22xm05.json` — 12/17 노랑 2x2 기본(C −59.7) 로봇 X −0.5 (−0.98 → −1.48) 전
- `robot_config.pre_y22center.json` — 12/17 노랑 2x2 잡는 위치 가운데로 옮기기 (pick XY 235.35,-258.04 → 232.89,-259.61, 놓기 보정 → 고정 0.0,+0.5) 전
- `build_run.pre_lanepush12.py` — 12/17 레인 누르기 8/6 N, 0.3 s → 12/9 N, 0.5 s 전
- `build_run.pre_gapslide.py` — 12/17 양옆 막힌 틈: 위에서 흔들며 내려가기 → 열린 축 틈 밖에 내려가 옆으로 밀어 넣기(걸리면 막힌 축 0.25 mm 씩) 전
- `robot_config.pre_r32xp1.json` — 12/17 빨강 3x2 기본(C −59.7) 로봇 X +1 (4.24 → 5.24), C 30.3 은 by_c 로 고정 전
- `robot_config.pre_r32xm2.json` — 12/17 빨강 3x2 기본(C −59.7) 로봇 X −2 (5.24 → 3.24) 전
- `robot_config.pre_r32xm05.json` — 12/17 빨강 3x2 기본(C −59.7) 로봇 X −0.5 (3.24 → 2.74) 전
- `robot_config.pre_r32c30.json` — 12/17 빨강 3x2 90° 돌려 넣기(C 30.3, 22·23번) X −1, Y +1 (2.98,−4.24 → 1.98,−3.24) 전
- `build_run.pre_gapclear5.py` — 12/17 틈 밖 내려가는 여유 GAP_CLEAR 2 → 5 mm 전
- `block_world_local_1214/` — 12/17 pull 전 로컬 루트 block_world/ (git 미추적, 12/14 복사본) 옮겨 둠. GitHub 에 팀원 block_world/ 가 생겨서
- `robot_config.pre_r32c30yp3.json` — 12/17 빨강 3x2 90° 돌려 넣기(C 30.3) 로봇 Y +3 (−3.24 → −0.24) 전
- `robot_config.pre_r22c30yp05.json` — 12/17 빨강 2x2 90° 돌려 넣기(C 30.3) by_c 새로 (돌린 값 + 로봇 Y +0.5) 전
- `robot_config.pre_r22c30yp1.json` — 12/17 빨강 2x2 90° 돌려 넣기(C 30.3) 로봇 Y +1 (−1.53 → −0.53) 전
- `build_run.pre_gapnoforce.py` — 12/17 틈으로 밀 때 0 N 힘 제어 → 힘 제어 없이 위아래 단단히(STX_GAP_SLIDE), 밀고 난 뒤 X·Y ±0.5 흔들기, 높이 로그 전 (순서 24 3.6 mm 떠오름)
- `robot_config.pre_y32c30xm1.json` — 12/17 노랑 3x2 90° 돌려 넣기(C 30.3) 로봇 X −1 (3.50 → 2.50) 전
- `robot_config.pre_y32c30xm1b.json` — 12/17 노랑 3x2 90° 돌려 넣기(C 30.3) 로봇 X −1 더 (2.50 → 1.50) 전
- `robot_config.pre_slopeblue_rg149xp1.json` — 12/17 파랑 지붕 앞뒤 다시 잡기 보정에 C −149.7 전용(by_c) 값 (−3.00, −2.00) 추가 전 (순서 13, 로봇 X +1)
- `build_run.pre_gapsteps15.py` — 12/17 틈으로 다시 밀기 막힌 축 범위 ±1.0 → ±1.5 mm (0.25 mm씩) 늘리기 전
- `robot_config.pre_y32basexm1.json` — 12/17 노랑 3x2 기본(C −59.7) 로봇 X −1 (2.04 → 1.04, 15번) 전
- `build_run.pre_gapinside.py` — 12/17 틈 밀기 판정 3가지(기준 힘을 순응 제어 뒤에 재기, 틈 안에서 멈추면 열린 축으로만 다시, 막힌 축은 틈 밖에서만 옮기기) 고치기 전 (16번)
- `robot_config.pre_y22basexp1.json` — 12/17 노랑 2x2 기본(C −59.7) 로봇 X +1 (0.0 → 1.0, 21번) 전
- `path_plan.pre_clear50.py` — 12/17 이동 여유 CLEAR 30 → 50 mm 전 (46번 전 치고 지나감)
- `build_run.pre_clear50.py` — 12/17 잰 판이 설정보다 높으면 이동 높이에 그 차이 더하기 전
- `robot_config.pre_slopeyellow_rg149xp2.json` — 12/18 노랑 지붕 앞뒤 다시 잡기 손목 C −149.7(순서 12) by_c 로봇 X +2 넣기 전
- `build_run.pre_platesave.py`, `build_with_roof.pre_platesave.py` — 12/18 판 높이 저장·이어 하기 때 저장값 쓰기 (plate_init, --recalib) 넣기 전
- `robot_config.pre_slopeyellow_rg149yp2.json` — 12/18 노랑 지붕 앞뒤 다시 잡기 C −149.7(순서 12) by_c 로봇 Y +2 (−1.47 → +0.53) 전
- `test_roof_regrasp.pre_seatmin05.py` — 12/18 옆 블록 있는 지붕: 흔들며 꽂기 0.5 mm 넘게 꽂혔으면 놓고 누르기로 이어 가기(SEAT_MIN_OK) 넣기 전 (12번 0.71 mm에서 중단)
- `robot_config.pre_slopeblue_rg149xp2.json` — 12/18 파랑 지붕 앞뒤 다시 잡기 C −149.7(순서 13) by_c 로봇 X +2 (−3.00 → −1.00) 전
- `robot_config.pre_y22lane_move.json` — 12/18 노랑 2x2 레인을 지붕 레인 옆(685.38, −111.22, 49.21, A 32.88 B −179.97 C −26.75)으로 옮기고 놓기 보정을 고정 오차 (0.0, +0.5)만 남기기 전
- `test_roof_regrasp.pre_jigloose.py` — 12/18 누름판 지붕(받침 4/4)·옆 블록 있음: 돌기 윗면 + 1.0 mm 안에 얹혔으면 잡은 채 누르기 건너뛰고 놓은 뒤 누름판(SEAT_JIG_LOOSE) 넣기 전 (12번 두 번째 실패, 0.37 mm)
- `build_run.pre_32recenter.py` — 12/18 3×2 누르기를 가운데 → 네 귀퉁이 → 가운데로, 귀퉁이 높이 판정은 마지막 가운데 누르기 뒤 덜 들어간 칸만 다시 하기 전
- `build_run.pre_press30.py` — 12/18 놓은 뒤 누르기 최대 힘 낮추기 전 (양끝·귀퉁이 35 → 30 N, 전체 35 → 30 N, 덜 들어간 칸 35·40·45 → 35 N). 양끝 누르기 35 N 중 로봇 안전 정지(ABORTED)
