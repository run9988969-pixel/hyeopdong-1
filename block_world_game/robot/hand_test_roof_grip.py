#!/usr/bin/env python3
"""지붕 앞뒤 잡기 손 시험 (방향 바꾸기 자리에서, 단계마다 Enter).

레인에서는 지붕 옆면을 잡지만, 옆에 지붕이 이미 있으면 앞뒤(높은 쪽 벽 + 경사 쪽)를 잡아야 함.
경사 쪽 세로 벽은 바닥에서 10 mm 미만이라 손가락 끝을 바닥 근처(약 5 mm)에 두고 낮게 잡음.
이 시험은 그렇게 잡았을 때 들어 올려도 기울지 않는지, 잡은 채로 누를 때 미끄러지지 않는지 봄.

순서
  1. 방향 바꾸기 자리 위로 가서 손목을 --rot 만큼 돌리고 그리퍼를 엶 → 사람이 지붕을 놓음
  2. 닫은 손가락으로 지붕 윗면(돌기)을 힘 제어로 터치해 높이 측정
  3. 손가락 끝이 (윗면 − 돌기 − --depth) 가 되게 내려가 잡음
  4. --lift mm 천천히 들어 올려 멈춤 → 기울기 눈으로 확인
  5. 다시 내려놓고 잡은 채로 --press N 누르기 → 잡은 높이보다 얼마나 더 내려갔는지 (미끄러짐) 출력
  6. 놓고 올라감

예)  python3 robot/hand_test_roof_grip.py --dry
     python3 robot/hand_test_roof_grip.py --depth 23.5 --rot 90 --press 15
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import (ROOT, Abort, DryRobot, DsrRobot, vertical_abc, STUD_H,   # noqa: E402
                       V_SLOW, V_CREEP, LANE_PUSH, LANE_TH, MIN_TRAVEL)

ROOF_H = 28.5        # 지붕 몸통 높이 (돌기 제외) - 레인 측정으로 거의 맞음 확인 (12/15)
SAFE_Z = 170.0       # 자리 위 안전 높이 (베이스 z)
TOUCH_START = 30.0   # 예상 윗면 + 이만큼에서 힘 제어 시작
MIN_TIP_ABOVE_BOTTOM = 3.0   # 손가락 끝이 블록 바닥보다 이만큼은 위여야 함 (자리 바닥에 안 닿게)


def main():
    ap = argparse.ArgumentParser(description='지붕 앞뒤 낮게 잡기 손 시험 (방향 바꾸기 자리)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--depth', type=float, default=23.5,
                    help='잡는 깊이: 지붕 몸통 윗면에서 손가락 끝까지 mm (기본 23.5 = 바닥에서 5 mm, 가정)')
    ap.add_argument('--rot', type=float, default=90.0,
                    help='자리 교시 자세에서 손목을 더 돌릴 각도 (기본 90 = 옆면 대신 앞뒤). 손목 범위 넘으면 -90')
    ap.add_argument('--lift', type=float, default=30.0, help='잡고 들어 올릴 높이 mm (기본 30)')
    ap.add_argument('--press', type=float, default=15.0, help='다시 놓고 잡은 채로 누를 힘 N (기본 15, 0 이면 생략)')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    s = cfg['regrasp_station']['pose']
    g0 = cfg['grasp_from_top_mm']
    tip = cfg.get('finger_tip_below_tcp_mm', 0.0)
    abc = vertical_abc(s, a.rot)
    x, y, gz = s[0], s[1], s[2]
    # 자리 Z 는 13.5 깊이로 잡는 높이로 교시됨 (가정, 3×2 기준) → 바닥 = gz + g0 − 19, 지붕 돌기 윗면 = 바닥 + 28.5 + 4.5
    bottom_est = gz + g0 - 19.0
    exp_top = bottom_est + ROOF_H + STUD_H + tip
    tip_above = ROOF_H - a.depth
    print(f'방향 바꾸기 자리 ({x:.2f}, {y:.2f}), 손목 {a.rot:+g}° → 툴 C {abc[2]:.2f}')
    print(f'잡는 깊이 {a.depth} mm (손가락 끝이 지붕 바닥에서 {tip_above:.1f} mm 위, 가정 높이 {ROOF_H})')
    print(f'예상 돌기 윗면 z={exp_top:.2f} (가정: 자리 Z 는 3×2 를 {g0} 깊이로 잡는 높이) → 힘 제어로 실제 높이 잼')
    if tip_above < MIN_TIP_ABOVE_BOTTOM:
        sys.exit(f'중단: 손가락 끝이 바닥에서 {tip_above:.1f} mm → 자리 바닥에 닿음 (--depth 줄이기)')

    step = (lambda msg: None) if a.dry else (lambda msg: input(f'\n▶ {msg} (Enter) '))
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')
    rb = DryRobot() if a.dry else DsrRobot(cfg)
    try:
        rb.move([x, y, SAFE_Z, *abc], 'base', V_SLOW, '자리 위 (손목 돌린 자세)')
        rb.release()
        step('손가락 방향을 보고, 손가락이 지붕 앞뒤(높은 쪽 벽 · 경사 쪽)를 잡도록 지붕을 자리에 놓으세요')
        rb.grip()
        rb.move([x, y, exp_top + TOUCH_START, *abc], 'base', V_CREEP, '터치 시작 높이')
        z = rb.force_down('base', LANE_PUSH, LANE_TH, hold=0.3, label='지붕 윗면 터치', timeout=30.0,
                          min_travel=MIN_TRAVEL)
        top = exp_top if z is None else z
        if z is not None:
            rb.log(f'돌기 윗면 z={z:.2f} (예상 {exp_top:.2f}, 차이 {z - exp_top:+.2f}) → 지붕 바닥 z={z - STUD_H - tip - ROOF_H:.2f} (가정 높이)')
        grip_z = top - tip - STUD_H - a.depth
        rb.log(f'잡는 높이 z={grip_z:.2f} (돌기 윗면 − {STUD_H} − {a.depth})')
        rb.move([x, y, top + 2.5, *abc], 'base', V_CREEP, '살짝 올라감')
        rb.release()
        step(f'손가락을 열었어요. 이제 {grip_z:.2f} 까지 내려가 잡습니다')
        rb.move([x, y, grip_z, *abc], 'base', V_CREEP, '잡는 높이')
        rb.grip()
        step(f'잡았어요. 손가락이 낮은 쪽 세로 벽에 걸렸는지 보세요. {a.lift:g} mm 들어 올립니다')
        rb.move([x, y, grip_z + a.lift, *abc], 'base', V_CREEP, '들어 올리기')
        step('들어 올린 상태: 지붕이 기울거나 돌아갔는지 확인하세요. 확인 후 다시 내려놓습니다')
        rb.move([x, y, grip_z + 1.0, *abc], 'base', V_CREEP, '다시 내려놓기 (1 mm 위)')
        if a.press > 0:
            z0 = rb.cur_z('base')
            z1 = rb.force_down('base', a.press, a.press * 0.75, hold=1.0, label=f'잡은 채로 누르기 {a.press} N')
            if z0 is not None and z1 is not None:
                rb.log(f'잡은 채로 누르기: z {z0:.2f} → {z1:.2f}, 잡은 높이보다 {grip_z - z1:+.2f} mm 더 내려감 '
                       f'(1 mm 넘으면 손가락 사이로 미끄러진 것)')
            step('누른 뒤 지붕이 기울었는지 확인하세요. 그리퍼를 엽니다')
        rb.release()
        rb.move([x, y, SAFE_Z, *abc], 'base', V_SLOW, '자리 위로')
        rb.log('손 시험 끝')
    except Abort as e:
        print(f'중단: {e}')
    except KeyboardInterrupt:
        print('사용자 중단')
    finally:
        rb.close()


if __name__ == '__main__':
    main()
