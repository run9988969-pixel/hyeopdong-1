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
