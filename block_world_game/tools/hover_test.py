#!/usr/bin/env python3
"""꽂기 직전 위치 확인 시험 (12/17). 레인 보정 없이 블록을 집어, 놓을 자리마다 돌기 1 mm 위에서 멈춘다.

레인에서 블록 하나를 실제 조립과 똑같이 집는다(윗면 터치 → 잡기 → 들어 올림).
그다음 게임 JSON 에서 고른 블록(기본: 3x2 빨강)이 놓일 자리마다 차례로 가서,
블록 바닥이 판 돌기 윗면보다 --gap mm(기본 1) 위인 높이에서 --hold 초(기본 2) 멈춘다.
꽂지 않고 다시 올라가 다음 자리로 간다. 블록은 끝까지 잡고 있다.

  · 레인 놓기 보정(place_off · by_c)은 넣지 않는다 (보정 없는 위치 확인용)
  · 9점 보정 지도(place_map)도 기본은 넣지 않는다. --map 이면 넣는다
  · 높이는 판 윗면 설정값(robot_config plate_top_z) 기준. --calib 이면 첫 자리 판 돌기를 짚어 잰다
  · 다른 블록은 판에 없다고 본다 (판을 비우고 할 것). 설계가 2층 이상이어도 기본은 판 돌기 1 mm 위(1층)에서 멈춤.
    --keep-layer 이면 설계 층 높이에서 멈춤
  · 멈출 때마다 사용자·베이스 좌표를 출력하고 tools/hover_test_log.jsonl 에 남긴다

  python3 tools/hover_test.py <게임.json> --dry          ← 로봇 없이 동작 목록
  python3 tools/hover_test.py <게임.json>                 ← 3x2 빨강 자리 전부
  python3 tools/hover_test.py <게임.json> --orders 18 22  ← 그 순서 자리만
  python3 tools/hover_test.py <게임.json> --type 2x2 --color yellow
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
                       STUD_H, V_SLOW, V_CREEP)

LOG = ROOT / 'tools' / 'hover_test_log.jsonl'


def read_pos(rb, frame, dry, fake):
    if dry:
        return [round(float(x), 2) for x in fake]
    D = rb.D
    pos, _ = D.get_current_posx(ref=D.DR_BASE if frame == 'base' else rb.USER)
    return [round(float(x), 2) for x in pos]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('game_json', help='게임에서 내보낸 JSON (주문 파일도 됨)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--type', default='3x2', choices=['2x2', '3x2'], help='블록 종류 (기본 3x2)')
    ap.add_argument('--color', default='red', choices=['red', 'blue', 'yellow'], help='색 (기본 red)')
    ap.add_argument('--orders', type=int, nargs='+', help='이 순서 자리만 (기본: 그 종류·색 전부)')
    ap.add_argument('--gap', type=float, default=1.0, help='멈출 때 블록 바닥 − 판 돌기 윗면 mm (기본 1)')
    ap.add_argument('--hold', type=float, default=2.0, help='자리마다 멈추는 시간 s (기본 2)')
    ap.add_argument('--map', action='store_true', help='9점 보정 지도(place_map)를 넣음 (기본: 안 넣음)')
    ap.add_argument('--keep-layer', action='store_true', help='설계 층 높이에서 멈춤 (기본: 층과 상관없이 판 돌기 위 = 1층)')
    ap.add_argument('--calib', action='store_true', help='첫 자리 판 돌기를 짚어 판 높이를 잼 (기본: 설정값)')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만')
    a = ap.parse_args()

    cfg = json.load(open(a.config))
    game = json.load(open(a.game_json))
    tasks, _, _ = convert(game, cfg)
    if a.map:
        apply_place_map(tasks, cfg)
    # 레인 놓기 보정(apply_lane_off)은 일부러 부르지 않음 → 보정 없는 자리
    sel = [t for t in tasks if t['type'] == a.type and t['color'] == a.color and (not a.orders or t['order'] in a.orders)]
    if not sel:
        sys.exit(f'{a.type} {a.color} 블록이 없음' + (f' (순서 {a.orders})' if a.orders else ''))
    lane = sel[0]['lane']

    print(f"{a.type} {a.color} (레인 {lane}) 하나를 집어 {len(sel)}곳에서 블록 바닥이 돌기 {a.gap:g} mm 위일 때 {a.hold:g} s 멈춤")
    print('레인 놓기 보정: 넣지 않음 · 9점 보정 지도: ' + ('넣음' if a.map else '넣지 않음') +
          ' · 판 높이: ' + ('첫 자리 돌기 터치' if a.calib else f"설정값 {cfg['plate_top_z']}") +
          ' · 멈춤 높이: ' + ('설계 층' if a.keep_layer else '판 돌기 위 (1층)'))
    for t in sel:
        X, Y, _, _, _, C = t['place']
        gb = next((q for q in game['blocks'] if q['order'] == t['order']), {})
        print(f"  순서 {t['order']:>2}: 게임 칸 ({gb.get('x')}, {gb.get('y')}) 층 {gb.get('layer')} 회전 {gb.get('rotation')} "
              f"grip {t['grip']} → 사용자 ({X:.2f}, {Y:.2f}) 손목 C {C:.1f}")
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 판 위를 비우고(꽂지 않지만 1 mm 위까지 내려감), 레인 블록·비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, roof_press=0.0)
    recs, g = [], None
    try:
        if a.calib:
            b.calibrate(sel[0])
        g_meas = b.pick_lane(sel[0])                 # 실제 조립과 같은 집기
        g = g_meas if g_meas is not None else b.g
        plate = (b.contact0 - STUD_H - b.tip) if b.contact0 is not None else cfg['plate_top_z']
        for i, t in enumerate(sel, 1):
            X, Y, _, _, _, C = t['place']
            base = t['base_mm'] if a.keep_layer else 0.0             # 기본: 판 위(1층)에서 확인
            z_seat = plate + base + t['height_mm'] - g              # 끝까지 끼웠을 때 TCP
            z_hover = z_seat + STUD_H + a.gap                       # 블록 바닥 = 돌기 윗면 + gap
            rb.log(f"[{i}/{len(sel)}] 순서 {t['order']} 자리: 끝까지 끼우면 TCP z={z_seat:.2f} → 멈출 높이 z={z_hover:.2f}")
            su = b.go_user(X, Y, C, held=t, g=g, label=f"순서 {t['order']} 자리 위")
            rb.move([X, Y, z_hover + 10.0, 0, 180, C], 'user', V_SLOW, '접근')
            rb.move([X, Y, z_hover, 0, 180, C], 'user', V_CREEP, f'돌기 {a.gap:g} mm 위 (꽂지 않음)')
            u = read_pos(rb, 'user', a.dry, [X, Y, z_hover, 0, 180, C])
            bp = read_pos(rb, 'base', a.dry, [0, 0, 0, 0, 0, 0])
            rb.log(f'  멈춤 {a.hold:g} s — user {u[:3]} C {u[5]:.2f} · base {bp[:3]}')
            if not a.dry:
                time.sleep(a.hold)
            recs.append({'order': t['order'], 'user': u, 'base': bp, 'C': C, 'z_seat_calc': round(z_seat, 2)})
            rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW, '올라감')
        # 블록은 잡은 채로 끝. 레인으로 못 돌려놓아서(뒤 블록이 이미 앞으로 옴) 사람이 받음
        last = sel[-1]['place']
        print('\n자리 확인 끝. 블록을 잡고 있습니다.')
        if a.dry:
            rb.log('그리퍼 열기 (사람이 블록 받은 뒤)')
        else:
            input('블록을 손으로 받칠 준비가 되면 Enter (그리퍼 열림) ')
            rb.release()
            rb.log(f'블록 놓음 (사용자 ({last[0]:.2f}, {last[1]:.2f}) 위 이동 높이)')
    except (Abort, KeyboardInterrupt) as e:
        print(f'\n중단: {e} (블록은 그리퍼에 잡혀 있을 수 있음)')
    finally:
        if recs:
            with open(LOG, 'a') as f:
                f.write(json.dumps({'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'json': str(a.game_json),
                                    'type': a.type, 'color': a.color, 'gap': a.gap, 'map': a.map,
                                    'calib': a.calib, 'grip_depth': g and round(g, 2), 'points': recs, 'dry': a.dry},
                                   ensure_ascii=False) + '\n')
            print(f'기록: {LOG.relative_to(ROOT)}')
        rb.close()


if __name__ == '__main__':
    main()
