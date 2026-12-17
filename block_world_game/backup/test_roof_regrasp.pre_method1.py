#!/usr/bin/env python3
"""지붕 블록 단위 시험: 레인 옆면 잡기 → 방향 바꾸기 자리에서 손목 90° 돌려 앞뒤 낮게 다시 잡기 → 판에 놓기.

지붕을 옆으로 나란히 놓을 때는 옆면을 잡을 수 없어 앞뒤(높은 쪽 벽 + 경사 쪽 아래 세로 벽)를 잡아야 함.
레인에서는 옆면만 잡히므로 방향 바꾸기 자리에서 90° 바꿔 잡고, 경사 쪽 세로 벽이 10 mm 미만이라
손가락 끝이 바닥에서 약 5.5 mm 되게 낮게 잡음 (--depth 23.0, 가정). 판에 놓을 때 옆 칸 돌기(4.5 mm)보다 1 mm 위.

단계 (기본: 단계마다 Enter, --auto 이면 한 번에)
  0. 판 높이 측정 (build_run 과 같음)
  1. 레인에서 옆면 잡기 (build_run 과 같음: 윗면 터치 → 윗면 − 13.5)
  2. 방향 바꾸기 자리에 힘 제어로 내려놓기 (자리 높이는 가정이라 닿을 때까지 내려감)
  3. 올라가서 손목 --rot 돌리고, 윗면 다시 터치 → 윗면 − --depth 로 앞뒤 잡기 → 들어 올려 멈춤
  4. 판에 놓기: 툴 C 를 원래 계획 C − --rot 로 (블록 방향은 그대로), 흔들며 놓기 → 잡은 채로 --press N → 평평한 면 누르기

예)  python3 robot/test_roof_regrasp.py --dry
     python3 robot/test_roof_regrasp.py
     python3 robot/test_roof_regrasp.py --depth 22 --press 20 --auto
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import (ROOT, Abort, DryRobot, DsrRobot, Builder, convert, validate,   # noqa: E402
                       vertical_abc, wrap180, STUD_H, V_SLOW, V_CREEP,
                       LANE_PUSH, LANE_TH, LANE_ABOVE, LANE_LIFT, MIN_TRAVEL, PRESS_LIFT)

DEFAULT_JSON = ROOT / 'examples/one-roof-red.json'
PUT_PUSH, PUT_TH = 8.0, 6.0        # 자리에 내려놓을 때 힘 (잡은 채로 바닥에 닿는 것 감지)
PUT_START = 15.0                   # 예상 바닥 접촉 + 이만큼에서 힘 제어 시작
MIN_TIP_ABOVE_BOTTOM = STUD_H + 0.5   # 손가락 끝이 블록 바닥보다 이만큼은 위: 판에 놓을 때 옆 칸 돌기(4.5)에 안 닿게


def regrasp_90(b, t, rot, depth, pause):
    """방향 바꾸기 자리: 내려놓고 손목 rot 돌려 앞뒤를 depth 깊이로 다시 잡음. 잡은 깊이(depth) 반환."""
    rb, cfg = b.rb, b.cfg
    s = cfg['regrasp_station']['pose']
    x, y, gz = s[0], s[1], s[2]
    h = t['height_mm']
    a0, a1 = vertical_abc(s), vertical_abc(s, rot)
    safe_b = max(gz + LANE_LIFT + h, b.O_z + b.safe_u())
    # 자리 Z 는 3×2 를 13.5 깊이로 잡는 높이로 교시 (가정) → 자리 바닥 = gz + 13.5 − 19
    floor_est = gz + b.g - 19.0
    put_exp = floor_est + (h - b.g)              # 13.5 로 잡은 지붕 바닥이 자리에 닿을 때 TCP
    rb.log(f'방향 바꾸기 자리 ({x:.2f}, {y:.2f}) — 바닥 추정 {floor_est:.2f} (가정), 손목 {rot:+g}°, 다시 잡는 깊이 {depth}')
    pause('2단계: 방향 바꾸기 자리에 내려놓기')
    rb.move([x, y, safe_b, *a0], 'base', V_SLOW, '자리 위')
    rb.move([x, y, put_exp + PUT_START, *a0], 'base', V_CREEP, '내려놓기 시작 높이')
    z_put = rb.force_down('base', PUT_PUSH, PUT_TH, hold=0.3, label='자리에 내려놓기', timeout=30.0,
                          min_travel=MIN_TRAVEL)
    if z_put is not None:
        rb.log(f'자리 바닥 닿음 TCP z={z_put:.2f} (예상 {put_exp:.2f}, 차이 {z_put - put_exp:+.2f}) '
               f'→ 자리 바닥 z={z_put - (h - b.g):.2f}')
    rb.release()
    top_exp = (z_put if z_put is not None else put_exp) + b.g + STUD_H + b.tip   # 놓인 지붕 돌기 윗면
    rb.move([x, y, top_exp + LANE_ABOVE, *a0], 'base', V_CREEP, '물러나기')
    pause(f'3단계: 손목 {rot:+g}° 돌려 앞뒤 다시 잡기')
    rb.move([x, y, top_exp + LANE_ABOVE, *a1], 'base', V_SLOW, f'손목 {rot:+g}°')
    rb.grip()
    rb.move([x, y, top_exp + 15.0, *a1], 'base', V_CREEP, '윗면 터치 시작')
    z = rb.force_down('base', LANE_PUSH, LANE_TH, hold=0.3, label='지붕 윗면 다시 터치', timeout=30.0,
                      min_travel=MIN_TRAVEL)
    top = top_exp if z is None else z
    if z is not None:
        rb.log(f'돌기 윗면 z={z:.2f} (예상 {top_exp:.2f}, 차이 {z - top_exp:+.2f})')
    grip_z = top - b.tip - STUD_H - depth
    rb.log(f'다시 잡는 높이 z={grip_z:.2f} (돌기 윗면 − {STUD_H} − {depth}, 손가락 끝이 바닥에서 {h - depth:.1f} mm)')
    rb.move([x, y, top + PRESS_LIFT, *a1], 'base', V_CREEP, '살짝 올라감')
    rb.release()
    rb.move([x, y, grip_z, *a1], 'base', V_CREEP, '다시 잡는 높이')
    rb.grip()
    rb.move([x, y, grip_z + LANE_LIFT, *a1], 'base', V_CREEP, '들어 올리기')
    pause('들어 올린 상태: 지붕이 기울거나 돌아갔는지 확인')
    rb.move([x, y, safe_b, *a1], 'base', V_SLOW, '자리 위로')
    return depth


def main():
    ap = argparse.ArgumentParser(description='지붕: 레인 → 방향 바꾸기 자리 90° 다시 잡기 → 판 놓기 단위 시험')
    ap.add_argument('game_json', nargs='?', default=str(DEFAULT_JSON), help='지붕 1개 JSON (기본 one-roof-red.json)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--rot', type=float, default=90.0, help='자리에서 손목 추가 회전 (기본 90, 손목 범위 넘으면 -90)')
    ap.add_argument('--depth', type=float, default=23.0,
                    help='다시 잡는 깊이: 몸통 윗면에서 손가락 끝까지 mm (기본 23.0 = 바닥에서 5.5 mm, 옆 칸 돌기와 1 mm 여유, 가정)')
    ap.add_argument('--press', type=float, default=15.0,
                    help='판에 놓고 잡은 채로 누르는 힘 N (기본 15: 앞뒤 낮게 잡으면 접촉이 약해서 낮춤, 0 이면 생략)')
    ap.add_argument('--dx', type=float, help='놓기 오프셋 x (사용자 mm)')
    ap.add_argument('--dy', type=float, help='놓기 오프셋 y (사용자 mm)')
    ap.add_argument('--auto', action='store_true', help='단계마다 멈추지 않고 한 번에 진행')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    data = json.loads(Path(a.game_json).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, _, _ = convert(data, cfg)
    if len(tasks) != 1 or tasks[0]['type'] != 'slope':
        sys.exit('지붕 블록 1개짜리 JSON 을 주세요 (예: examples/one-roof-red.json)')
    t = tasks[0]
    if not t.get('pick'):
        sys.exit(f"레인 좌표 없음: {t['type']}/{t['color']}")
    if t['height_mm'] - a.depth < MIN_TIP_ABOVE_BOTTOM:
        sys.exit(f"중단: 손가락 끝이 바닥에서 {t['height_mm'] - a.depth:.1f} mm → 판에 놓을 때 옆 칸 돌기({STUD_H} mm)에 닿음 (--depth 줄이기)")
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))
    C_plan = t['place'][5]
    C = wrap180(C_plan - a.rot)        # 손목을 rot 돌려 다시 잡았으므로, 같은 방향으로 놓으려면 툴 C 를 rot 만큼 반대로
    print(f"지붕 {t['color']} 레인 {t['lane']} → 판 ({t['place'][0]:.2f}, {t['place'][1]:.2f}) · {'드라이런' if a.dry else '실제 로봇'}")
    print(f"툴 C: 계획 {C_plan:.2f} (옆면 잡기) → 다시 잡은 뒤 {C:.2f} (앞뒤 잡기, 손목 {a.rot:+g}°)")
    print(f"다시 잡는 깊이 {a.depth} · 잡은 채로 누르기 {a.press} N · 오프셋 dx={dx:+.2f} dy={dy:+.2f}")
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 레인 블록, 방향 바꾸기 자리·판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, dx=dx, dy=dy, roof_press=a.press)
    stop = a.dry or a.auto
    pause = (lambda m: None) if stop else (lambda m: input(f'\n▶ {m} (Enter, Ctrl+C 중단) '))
    try:
        pause('0단계: 판 높이 측정')
        b.calibrate(t)
        pause('1단계: 레인에서 옆면 잡기')
        b.pick_lane(t)
        g = regrasp_90(b, t, a.rot, a.depth, pause)
        pause('4단계: 판에 놓기 (앞뒤 잡은 상태)')
        b.place(t, C, g)
        rb.log('시험 끝: 놓인 지붕의 높은 쪽 방향, 낮은 쪽이 판에 붙었는지 확인')
    except Abort as e:
        print(f'중단: {e}')
        sys.exit(1)
    except KeyboardInterrupt:
        print('Ctrl+C 중단')
        if not a.dry:
            try:
                rb.stop_motion()
            except Exception:
                pass
        sys.exit(1)
    finally:
        rb.close()


if __name__ == '__main__':
    main()
