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
