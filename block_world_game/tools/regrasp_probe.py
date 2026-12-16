#!/usr/bin/env python3
"""방향 바꾸기 자리에서 다시 잡은 블록 놓기 보정값 찾기 (12/16).

지붕: 옆면 → 손목 90° → 앞뒤 다시 잡기.  3×2: 긴 면 → 손목 90° → 짧은 면 다시 잡기(설치 가능한 곳 늘리기용).

실제 조립(build_with_roof)과 똑같이 레인에서 지붕을 옆면으로 집어 → 방향 바꾸기 자리에서 손목 90° 돌려
앞뒤로 다시 잡고 → 판 위 칸 바로 위(블록 바닥이 판 돌기 윗면보다 --gap mm 위)에서 멈춘다. 놓지 않는다.
멈추는 자리는 설계 + 보정 지도뿐(레인 보정 없음) → 옮긴 만큼이 이 잡기 방식의 놓기 보정값 전체.
그다음은 lane_probe 와 같음: 수동 모드에서 펜던트 조그로 맞춰 끼워 보고 Enter → 옮긴 만큼 출력·기록
(tools/lane_probe_log.jsonl, 'mode': 'regrasp'). 설정 파일은 바꾸지 않는다.

  python3 tools/regrasp_probe.py                 ← 빨강, 칸 (11, 10), 회전 0 (높은 쪽 −Y, roof-jig-frontback 과 같음)
  python3 tools/regrasp_probe.py slope/yellow --rot 180
  python3 tools/regrasp_probe.py 3x2/red        ← 3×2 짧은 면, 칸 (10, 11) 회전 0 (긴 쪽 X) → 손목 C 30.3 (grip x)
  python3 tools/regrasp_probe.py 3x2/blue --rot 90   ← 회전 90 (긴 쪽 Y) → 손목 C −59.7 (grip y)
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'robot'))
sys.path.insert(0, str(ROOT / 'tools'))

from build_run import (DsrRobot, DryRobot, Builder, Abort, convert, apply_place_map,  # noqa: E402
                       STUD_H, V_SLOW, V_CREEP, wrap180)
from test_roof_regrasp import regrasp_90, STUD_CLEAR  # noqa: E402
from build_with_roof import roof_wrist_rg, roof_side_axis  # noqa: E402
from lane_probe import set_mode, read_pos, tool_xy, HOME_J, HOME_V, LOG, MODE_MANUAL, MODE_AUTO  # noqa: E402


def make_task(cfg, lane, a):
    typ, color = lane.split('/')
    if typ not in ('slope', '3x2'):
        raise Abort('지붕(slope/<색>)·3×2(3x2/<색>) 레인만')
    gx, gy = a.cell or ((11, 10) if typ == 'slope' else (10, 11))
    if typ == 'slope':
        if a.rot not in (0, 180):
            raise Abort('지붕은 회전 0·180 만 (앞뒤 다시 잡기가 되는 회전)')
        w, d, grip = 2, 2, 'y'
    else:
        if a.rot not in (0, 90):
            raise Abort('3×2 는 회전 0·90')
        # 12/16 짧은 면 잡기: 긴 쪽이 X(회전 0)면 짧은 면 = ±X 면 → grip x, 회전 90 이면 grip y
        w, d, grip = (3, 2, 'x') if a.rot == 0 else (2, 3, 'y')
    press = [[gx + i, gy + j] for i in range(w) for j in range(d)]
    blk = {'order': 1, 'id': 1, 'type': typ, 'color': color, 'x': gx, 'y': gy, 'layer': 1, 'base_mm': 0,
           'rotation': a.rot, 'grip': grip, 'press': press}
    game = {'version': 1, 'robot_ready': True, 'ungrippable': [], 'violations': [],
            'board': {'cols': 24, 'rows': 24, 'pitch_mm': cfg['pitch_mm'], 'layer_mm': 19, 'max_layer': 7, 'max_top_mm': 133},
            'blocks': [blk]}
    tasks, _, _ = convert(game, cfg)
    t = tasks[0]
    if not a.no_map:
        apply_place_map(tasks, cfg)
    return t, blk


def probe(rb, b, cfg, lane, a):
    t, blk = make_task(cfg, lane, a)
    X, Y = t['place'][0], t['place'][1]
    roof = t['type'] == 'slope'
    if roof:
        # 다시 잡은 뒤 손목 = 옆면 축 C − 90 (build_with_roof 와 같음), 높은 쪽이 반대면 +180°
        C, f = roof_wrist_rg(t, wrap180(cfg['grip_c_deg'][roof_side_axis(blk)] - a.turn), a.turn)
        what = f"높은 쪽 {t.get('roof_high_side')}, 앞뒤 다시 잡기"
    else:
        C, f = t['place'][5], False           # 짧은 면 축의 손목 (grip_c_deg)
        what = f"긴 쪽 {'X' if a.rot == 0 else 'Y'}, 짧은 면 다시 잡기 (grip {blk['grip']})"
    depth = a.depth if a.depth is not None else (30.0 if roof else b.g)
    print(f"레인 {lane} (레인 {t['lane']}) → 칸 ({blk['x']}, {blk['y']}) 회전 {a.rot}° {what} → 사용자 좌표 ({X:.2f}, {Y:.2f}) "
          f"손목 C {C:.1f}" + (' (높은 쪽 맞추려고 +180°)' if f else '') + f", 다시 잡는 깊이 {depth:g}")
    print('멈추는 자리 = 설계 + 보정 지도 (레인 보정 없음) → 옮긴 만큼이 다시 잡은 블록 놓기 보정값')
    b.pick_lane(t)
    g = regrasp_90(b, t, a.turn, depth, lambda m: None)
    h = t['height_mm']
    plate = cfg['plate_top_z']
    z_seat = plate + h - g                                   # 끝까지 끼웠을 때 TCP
    gap = max(a.gap, STUD_CLEAR + b.tip - (h - g))           # 손가락 끝이 블록 바닥보다 아래면 그만큼 더 위 (place_on_studs 와 같음)
    z_hover = z_seat + STUD_H + gap
    rb.log(f'다시 잡은 깊이 {g:.2f} mm → 끝까지 끼우면 TCP z={z_seat:.2f}, 멈출 높이 z={z_hover:.2f} '
           f'(블록 바닥이 돌기보다 {gap:.2f} mm 위' + (f', 손가락 끝이 블록 바닥보다 아래라 --gap {a.gap:g} 대신' if gap > a.gap else '') + ')')
    b.go_user(X, Y, C, held=t, g=g, label='기준 칸 위')     # 실제 조립과 같은 이동(장애물 높이·공중 손목 돌리기)
    rb.move([X, Y, z_hover + 10.0, 0, 180, C], 'user', V_SLOW, '접근')
    rb.move([X, Y, z_hover, 0, 180, C], 'user', V_CREEP, '돌기 바로 위 (놓지 않음)')
    u0 = read_pos(rb, 'user', a.dry, [X, Y, z_hover, 0, 180, C])
    b0 = read_pos(rb, 'base', a.dry, [0, 0, 0, 0, 0, 0])
    print(f'\n멈춘 자리  user {u0[:3]}  base {b0[:3]}')

    if not set_mode(rb, MODE_MANUAL, a.dry):
        input('  수동 모드로 못 바꿈 → 펜던트에서 수동 모드로 바꾼 뒤 Enter ')
    print('\n▶ 펜던트 조그로 X·Y 를 1 mm 씩 옮겨 보며 돌기에 맞추고, 직접 내려서 끼워 보세요.')
    print('  그리퍼는 잡은 채로 두세요. 맞는 자리에서(끼운 상태 또는 끼우기 직전) Enter')
    while True:
        input('  맞췄으면 Enter ')
        u1 = read_pos(rb, 'user', a.dry, [X + 1.0, Y - 2.0, z_seat + 0.3, 0, 180, C])
        b1 = read_pos(rb, 'base', a.dry, [1.0, -2.0, -5.2, 0, 0, 0])
        du = [u1[i] - u0[i] for i in range(3)]
        db = [b1[i] - b0[i] for i in range(3)]
        tx, ty = tool_xy(du[0], du[1], C)
        lo = (cfg['lanes'].get(lane) or {}).get('place_off')
        print(f"\n=== {lane} {'앞뒤' if roof else '짧은 면'} 다시 잡기 놓기 보정값 (멈춘 자리에서 옮긴 만큼) ===")
        print(f'  사용자 좌표  dx {du[0]:+.2f}  dy {du[1]:+.2f}   (z {u1[2]:.2f}, 끝까지 끼운 계산 {z_seat:.2f}, 차이 {u1[2] - z_seat:+.2f})')
        print(f'  로봇 베이스  dX {db[0]:+.2f}  dY {db[1]:+.2f}  dZ {db[2]:+.2f}')
        print(f'  툴 기준      툴X {tx:+.2f}  툴Y {ty:+.2f}   (C {C:.1f})')
        if lo:
            print(f"  참고: 지금 쓰는 레인 보정 (C {lo.get('c_deg')}) 사용자 {lo.get('user_at_c')}")
        if abs(du[0]) > 8 or abs(du[1]) > 8:
            print('  ⚠ 8 mm 넘게 옮김 → 다른 칸에 맞춘 건 아닌지 확인')
        if input("저장 = Enter, 다시 맞추고 읽기 = r : ").strip().lower() != 'r':
            break
    rec = {'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'mode': 'regrasp', 'lane': lane, 'cell': [blk['x'], blk['y']],
           'grip': blk['grip'],
           'rot': a.rot, 'turn': a.turn, 'C': C, 'gap': gap, 'map': not a.no_map, 'grip_depth': round(g, 2),
           'user_start': u0, 'user_end': u1, 'du': [round(v, 2) for v in du], 'dbase': [round(v, 2) for v in db],
           'dtool': [round(tx, 2), round(ty, 2)], 'z_seat_calc': round(z_seat, 2), 'dry': a.dry}
    with open(LOG, 'a') as fp:
        fp.write(json.dumps(rec, ensure_ascii=False) + '\n')
    print(f'  기록: {LOG.relative_to(ROOT)} (설정 파일은 안 바꿈)')

    if input('\n그리퍼를 열까요? (Enter = 예 — 블록은 그 자리에 둠, n = 잡은 채로) ').strip().lower() != 'n':
        try:
            rb.release()
        except Exception as e:
            print(f'  그리퍼 열기 실패 ({e}) → 펜던트에서 열기')
    input('\n로봇을 손으로 블록에서 조금 위로 올린 뒤 Enter (자동 모드로 바꾸고 홈으로 감) ')
    if not set_mode(rb, MODE_AUTO, a.dry):
        input('  자동 모드로 못 바꿈 → 펜던트에서 자동 모드로 바꾼 뒤 Enter ')
    if input('홈으로 갈까요? (Enter = 예, n = 그대로) ').strip().lower() != 'n':
        rb.log(f'홈 자세로 (관절 {HOME_J})')
        if not a.dry:
            from DR_common2 import posj
            rb.D.movej(posj(*HOME_J), v=HOME_V, a=HOME_V)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('lane', nargs='?', default='slope/red', help='지붕 레인 (기본 slope/red)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--cell', type=int, nargs=2, metavar=('GX', 'GY'), help='블록 왼쪽 아래 칸 (기본 지붕 11 10, 3×2 10 11)')
    ap.add_argument('--rot', type=int, choices=[0, 90, 180], default=0,
                    help='회전. 지붕 0 = 높은 쪽 −Y, 180 = +Y. 3×2 0 = 긴 쪽 X(grip x), 90 = 긴 쪽 Y(grip y)')
    ap.add_argument('--turn', type=float, default=90.0, help='방향 바꾸기 자리에서 손목 회전 (기본 90, build_with_roof --rot 와 같음)')
    ap.add_argument('--depth', type=float, help='다시 잡는 깊이 (기본 지붕 30 = build_with_roof 와 같음, 3×2 13.5)')
    ap.add_argument('--gap', type=float, default=1.0, help='멈출 때 블록 바닥 − 판 돌기 윗면 mm (기본 1)')
    ap.add_argument('--no-map', action='store_true', help='9점 보정 지도를 쓰지 않음')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만')
    a = ap.parse_args()
    cfg = json.load(open(a.config))
    if a.lane not in cfg['lanes']:
        sys.exit(f'레인 {a.lane} 없음')
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 판 위 칸 주변·방향 바꾸기 자리를 비우고, 레인 블록·비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')
    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, roof_press=0.0)
    try:
        probe(rb, b, cfg, a.lane, a)
    except Abort as e:
        print(f'중단: {e}')
        sys.exit(1)
    except KeyboardInterrupt:
        print('Ctrl+C 중단')
        sys.exit(1)
    finally:
        rb.close()


if __name__ == '__main__':
    main()
