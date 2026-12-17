#!/usr/bin/env python3
"""레인별 놓기 보정값 직접 찾기 (12/15).

레인 하나에서 블록을 실제 조립과 똑같이 집어, 판 위 기준 칸 바로 위
(블록 바닥이 판 돌기 윗면보다 --gap mm 위)에서 멈춘다. 놓지는 않는다.
그다음 수동 모드로 바꾸고, 사람이 펜던트 조그로 X·Y 를 1 mm 씩 옮겨 보며
맞춰 내려 끼운다. Enter 를 누르면 처음 멈춘 자리에서 얼마나 옮겼는지
(= 이 레인의 놓기 보정값)를 사용자 좌표계·로봇 베이스·툴 기준으로 출력하고
tools/lane_probe_log.jsonl 에 한 줄 덧붙인다. 설정 파일은 바꾸지 않는다.

  python3 tools/lane_probe.py            ← 메뉴: 1~9 누르면 그 레인에서 집어 옴, q 끝
  python3 tools/lane_probe.py slope/yellow   ← 레인 하나만
  python3 tools/lane_probe.py --list
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'robot'))
sys.path.insert(0, str(ROOT / 'tools'))

from build_run import (DsrRobot, DryRobot, Builder, Abort, convert, apply_place_map,  # noqa: E402
                       STUD_H, V_SLOW, V_CREEP, lane_off_user, lane_off_entry)

HOME_J = (0.0, 0.0, 90.0, 0.0, 90.0, 0.0)      # robot_gateway HOME_JOINTS_DEG 와 같음
HOME_V = 20.0
MODE_MANUAL, MODE_AUTO = 0, 1
LOG = ROOT / 'tools' / 'lane_probe_log.jsonl'
DEFAULT_CELL = {'2x2': (11, 11), '3x2': (10, 11), 'slope': (11, 11)}   # 판 한가운데 근처 (왼쪽 아래 칸)
DEFAULT_ROT = {'2x2': 0, '3x2': 0, 'slope': 90}                     # 실제 조립(mixed-roof-7)과 같은 방향, grip y


def set_mode(rb, mode, dry):
    name = '수동' if mode == MODE_MANUAL else '자동'
    if dry:
        rb.log(f'로봇 모드 → {name}')
        return True
    D = rb.D
    try:
        ret = D.set_robot_mode(mode)
        D.wait(0.5)
        now = D.get_robot_mode()
    except Exception as e:
        print(f'  모드 전환 오류: {e}')
        return False
    print(f'  로봇 모드 → {name}: 응답 {ret}, 지금 모드 {now}')
    return ret == 0 and now == mode


def read_pos(rb, frame, dry, fake):
    if dry:
        return list(fake)
    D = rb.D
    pos, _ = D.get_current_posx(ref=D.DR_BASE if frame == 'base' else rb.USER)
    return [round(float(x), 2) for x in pos]


def tool_xy(dx, dy, C):
    """사용자 좌표계 (dx, dy) → 툴 X·Y 성분. 툴 자세 (0, 180, C): 툴 X = (−cosC, sinC), 툴 Y = (sinC, cosC)"""
    c, s = math.cos(math.radians(C)), math.sin(math.radians(C))
    return -c * dx + s * dy, s * dx + c * dy


def make_task(cfg, lane, a):
    """레인 이름 → 판 가운데 칸에 놓는 한 블록 작업 (실제 조립과 같은 변환·보정 지도)"""
    if lane not in cfg['lanes'] or not cfg['lanes'][lane].get('pick'):
        raise Abort(f'레인 {lane} 없음 또는 집기 좌표 없음 (--list 로 확인)')
    typ, color = lane.split('/')
    gx, gy = a.cell or DEFAULT_CELL[typ]
    rot = DEFAULT_ROT[typ] if a.rot is None else a.rot
    if typ == 'slope' and rot not in (90, 270):
        raise Abort('지붕은 회전 90 또는 270 만 (grip y = 옆면 잡기, 실제 조립과 같은 집기)')
    w, h = (3, 2) if typ == '3x2' else (2, 2)
    if rot in (90, 270):
        w, h = h, w
    press = [[gx + i, gy + j] for i in range(w) for j in range(h)]
    # 12/16 게임 규칙(index.html gripCands): 3×2 는 긴 쪽이 x(회전 0)면 grip y, 돌려 놓으면(회전 90) grip x → 손목 C 가 90° 다름
    grip = 'x' if typ == '3x2' and rot in (90, 270) else 'y'
    game = {'version': 1, 'robot_ready': True, 'ungrippable': [], 'violations': [],
            'board': {'cols': 24, 'rows': 24, 'pitch_mm': cfg['pitch_mm'], 'layer_mm': 19, 'max_layer': 7, 'max_top_mm': 133},
            'blocks': [{'order': 1, 'id': 1, 'type': typ, 'color': color, 'x': gx, 'y': gy, 'layer': 1, 'base_mm': 0,
                        'rotation': rot, 'grip': grip, 'press': press}]}
    tasks, _, _ = convert(game, cfg)
    t = tasks[0]
    if not a.no_map:
        apply_place_map(tasks, cfg)
    X, Y, _, _, _, C = t['place']

    return t, typ, gx, gy, rot, X, Y, C, grip


def probe(rb, b, cfg, lane, a):
    """한 레인: 집기 → 돌기 바로 위 → 수동으로 맞추기 → 기록 → 자동·홈"""
    t, typ, gx, gy, rot, X, Y, C, grip = make_task(cfg, lane, a)
    print(f"레인 {lane} (레인 {t['lane']}) → 게임 칸 ({gx}, {gy}) 회전 {rot}° grip {grip}, 사용자 좌표 ({X:.2f}, {Y:.2f}) C {C:.1f}")
    lo = cfg['lanes'][lane].get('place_off')
    if lo:
        e = lane_off_entry(lo, C)
        ux, uy = lane_off_user(lo, C)
        how = '기본값을 손목만큼 돌린 값' if e is lo and abs(((C - lo.get('c_deg', C) + 180) % 360) - 180) > 1 else \
              ('추정' if e.get('estimate') else '실측')
        print(f"  지금 이 손목 각도에서 쓰는 레인 보정: 사용자 ({ux:+.2f}, {uy:+.2f}) ({how})")
    print(f"블록 바닥이 판 돌기보다 {a.gap:g} mm 위에서 멈춤 → 놓지 않음. 그다음 수동 모드에서 직접 맞춰 끼우기")
    g_meas = b.pick_lane(t)                      # 실제 조립과 같은 집기 (윗면 터치 → 잡기 → 들어 올림)
    g = g_meas if g_meas is not None else b.g
    hgt = cfg['block_height_mm'][typ]
    plate = cfg['plate_top_z']
    z_seat = plate + hgt - g                     # 끝까지 끼웠을 때 TCP
    z_hover = z_seat + STUD_H + a.gap            # 블록 바닥이 돌기 윗면 + gap
    rb.log(f'잡은 깊이 {g:.2f} mm → 끝까지 끼우면 TCP z={z_seat:.2f}, 멈출 높이 z={z_hover:.2f} (판 윗면 설정 {plate})')
    rb.move([X, Y, b.safe_u(), 0, 180, C], 'user', V_SLOW, '기준 칸 위')
    rb.move([X, Y, z_hover + 10.0, 0, 180, C], 'user', V_SLOW, '접근')
    rb.move([X, Y, z_hover, 0, 180, C], 'user', V_CREEP, '돌기 바로 위 (놓지 않음)')
    u0 = read_pos(rb, 'user', a.dry, [X, Y, z_hover, 0, 180, C])
    b0 = read_pos(rb, 'base', a.dry, [0, 0, 0, 0, 0, 0])
    print(f'\n멈춘 자리  user {u0[:3]}  base {b0[:3]}')

    if not set_mode(rb, MODE_MANUAL, a.dry):
        input('  수동 모드로 못 바꿈 → 펜던트에서 수동 모드로 바꾼 뒤 Enter ')
    print('\n▶ 펜던트 조그(사용자 좌표 또는 베이스)로 X·Y 를 1 mm 씩 옮겨 보며 돌기에 맞추고, 직접 내려서 끼워 보세요.')
    print('  그리퍼는 잡은 채로 두세요. 맞는 자리에서(끼운 상태 또는 끼우기 직전) Enter')
    while True:
        input('  맞췄으면 Enter ')
        u1 = read_pos(rb, 'user', a.dry, [X + 1.0, Y - 2.0, z_seat + 0.3, 0, 180, C])
        b1 = read_pos(rb, 'base', a.dry, [1.0, -2.0, -5.2, 0, 0, 0])
        du = [u1[i] - u0[i] for i in range(3)]
        db = [b1[i] - b0[i] for i in range(3)]
        tx, ty = tool_xy(du[0], du[1], C)
        print(f'\n=== {lane} 놓기 보정값 (멈춘 자리에서 옮긴 만큼) ===')
        print(f'  사용자 좌표  dx {du[0]:+.2f}  dy {du[1]:+.2f}   (z {u1[2]:.2f}, 끝까지 끼운 계산 {z_seat:.2f}, 차이 {u1[2] - z_seat:+.2f})')
        print(f'  로봇 베이스  dX {db[0]:+.2f}  dY {db[1]:+.2f}  dZ {db[2]:+.2f}')
        print(f'  툴 기준      툴X {tx:+.2f}  툴Y {ty:+.2f}   (C {C:.1f}; 회전이 달라도 이 값이 같은지 볼 것)')
        if abs(du[0]) > 5 or abs(du[1]) > 5:
            print('  ⚠ 5 mm 넘게 옮김 → 다른 칸에 맞춘 건 아닌지 확인')
        k = input("저장 = Enter, 다시 맞추고 읽기 = r : ").strip().lower()
        if k != 'r':
            break
    rec = {'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'lane': lane, 'cell': [gx, gy], 'rot': rot, 'grip': grip, 'C': C,
           'gap': a.gap, 'map': not a.no_map, 'grip_depth': round(g, 2), 'user_start': u0, 'user_end': u1,
           'du': [round(v, 2) for v in du], 'dbase': [round(v, 2) for v in db],
           'dtool': [round(tx, 2), round(ty, 2)], 'z_seat_calc': round(z_seat, 2), 'dry': a.dry}
    with open(LOG, 'a') as f:
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')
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


def lane_menu(cfg):
    """레인 번호 → 이름 (집기 좌표 있는 것만)"""
    return {str(v['lane']): k for k, v in sorted(cfg['lanes'].items(), key=lambda kv: kv[1]['lane']) if v.get('pick')}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('lane', nargs='?', help='레인 이름 (예: 2x2/red, 3x2/yellow, slope/yellow)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--cell', type=int, nargs=2, metavar=('GX', 'GY'), help='블록 왼쪽 아래 게임 칸 (기본: 판 가운데)')
    ap.add_argument('--rot', type=int, choices=[0, 90, 180, 270], help='블록 회전 (기본: 2×2·3×2 0, 지붕 90 — 실제 조립과 같음)')
    ap.add_argument('--gap', type=float, default=1.0, help='멈출 때 블록 바닥 − 판 돌기 윗면 mm (기본 1)')
    ap.add_argument('--no-map', action='store_true', help='9점 보정 지도를 쓰지 않음')
    ap.add_argument('--list', action='store_true', help='레인 목록만 출력')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만')
    a = ap.parse_args()

    cfg = json.load(open(a.config))
    if a.list:
        for k, v in cfg['lanes'].items():
            print(f"  {k:13} 레인 {v['lane']}  집기 {v.get('pick')}")
        if a.list:
            return
    if a.lane and a.lane not in cfg['lanes']:
        sys.exit(f'레인 {a.lane} 없음 (--list 로 확인)')
    menu = lane_menu(cfg)
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 판 위 가운데 칸 주변을 비우고, 레인 블록·비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')
    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, roof_press=0.0)
    try:
        if a.lane:
            probe(rb, b, cfg, a.lane, a)
            return
        while True:
            print('\n=== 레인 고르기 (집어서 판 가운데 돌기 바로 위로) ===')
            for n, k in menu.items():
                print(f'  {n}  {k}')
            k = input('번호 (q = 끝): ').strip().lower()
            if k in ('q', 'quit', 'exit'):
                break
            if k not in menu:
                print('  1~9 중 하나')
                continue
            if not a.dry and input(f'  {menu[k]} 레인에 블록 있고 판 가운데 비었으면 Enter (n = 취소) ').strip().lower() == 'n':
                continue
            try:
                probe(rb, b, cfg, menu[k], a)
            except Abort as e:
                print(f'  중단: {e} → 메뉴로')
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
