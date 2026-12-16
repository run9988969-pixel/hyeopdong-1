#!/usr/bin/env python3
"""지붕 누름판(누름 지그) — 12/16

받침이 4/4칸 다 있는 지붕은 놓은 뒤 누름판을 집어 와서 지붕 전체를 눌러 끝까지 끼움.
(일부만 받쳐진 지붕은 지렛대처럼 기울 수 있어서 지금처럼 평평한 면 중 받쳐진 칸만 누름)

설정 robot_config.json "press_jig" (도면 1_slope_pusher_rg2, 값은 가정 포함):
  pose_base          누름판 잡는 자리 교시 (베이스 x y z a b c)
  low_side_base_deg  그 자리에서 누름판 긴 쪽(경사 쪽 = 지붕 낮은 쪽에 대는 쪽)의 베이스 방향 (−Y = −90)
  below_tcp_mm       잡은 누름판이 TCP 아래로 나오는 길이 (30.7)
  flat_below_tcp_mm  누름판 평면(돌기 구멍 쪽)이 TCP 아래 (12.0) → 지붕 윗면(roof_top_mm 28.5)에 닿음
  steps              누르는 힘 N (25 → 30 → 35)
순서: 누름판 자리 위 → 열고 내려가 잡기 → 들어 올림 → 지붕 가운데 위(긴 쪽을 지붕 낮은 쪽으로) →
     힘 제어로 누름(끝까지 끼운 TCP = 지붕 바닥 + 28.5 + 12.0) → 누름판 자리에 돌려놓기
"""
from build_run import (Abort, PRESS_HOLD, STUD_H, STX_HARD, lane_off_entry, lane_off_user, V_CREEP, V_SLOW, tool_yaw, vertical_abc, wrap180)

SIDE_DEG = {'+X': 0.0, '+Y': 90.0, '-X': 180.0, '-Y': -90.0}
JIG_ABOVE = 50.0      # 누름판 자리 위 대기 높이 (잡는 높이 + , mm)
JIG_SLOW = 15.0       # 이만큼 위부터 천천히
PRESS_START = 10.0    # 누름판 평면이 지붕 윗면보다 이만큼 위에서 힘 제어 시작
TOL_UP, TOL_DOWN = 1.0, 3.0   # 끝까지 끼운 높이 판정 (위 · 아래 허용, mm)
JIG_WIGGLE_AMP = [1.0, 1.0, 0.0, 0.0, 0.0, 1.0]   # 12/16 누름판 흔들기 크기 (판 X·Y mm, 회전 °) (가정)
JIG_WIGGLE_TIMEOUT = 6.0      # 흔들며 누르기 최대 시간 (s)


def jig_cfg(cfg):
    return cfg.get('press_jig')


def use_jig(t, cfg, enabled=True):
    """지붕이고 받침이 다 있으면(4/4칸) 누름판으로 누름"""
    sup = t.get('support')
    return bool(enabled and jig_cfg(cfg) and t['type'] == 'slope' and sup and sup[0] >= sup[1])


def jig_c(cfg, user_yaw, high_side):
    """지붕 높은 쪽(+X/+Y/−X/−Y)에 맞춰, 누름판 긴 쪽이 지붕 낮은 쪽으로 가게 하는 손목 C (사용자 좌표)"""
    j = jig_cfg(cfg)
    rel = wrap180(j['low_side_base_deg'] - tool_yaw(j['pose_base'][3:6]))   # 툴 x 기준 긴 쪽 각도
    low_u = wrap180(SIDE_DEG[high_side] + 180.0)
    return round(wrap180(180.0 - wrap180(low_u - rel)), 2)


def held_jig(b):
    """경로·간섭 검사용: 잡은 누름판을 TCP 아래로 below_tcp_mm 나온 2×2 상자로 봄"""
    j = jig_cfg(b.cfg)
    return {'type': '2x2', 'size_cells': [2, 2], 'height_mm': b.g + j['below_tcp_mm']}, b.g


def pick_jig(b):
    rb, j = b.rb, jig_cfg(b.cfg)
    p = j['pose_base']
    abc = vertical_abc(p)
    rb.log(f'누름판 집기: 자리 ({p[0]:.2f}, {p[1]:.2f}) 잡는 높이 {p[2]:.2f}')
    b.go_base(p[0], p[1], abc, p[2] + JIG_ABOVE, label='누름판 자리 위')
    rb.release()
    rb.move([p[0], p[1], p[2] + JIG_SLOW, *abc], 'base', V_SLOW, '누름판 잡기 시작 높이')
    rb.move([p[0], p[1], p[2], *abc], 'base', V_CREEP, '누름판 잡는 높이')
    rb.grip()
    rb.move([p[0], p[1], p[2] + JIG_ABOVE, *abc], 'base', V_CREEP, '누름판 들어 올리기')


def return_jig(b):
    rb, j = b.rb, jig_cfg(b.cfg)
    p = j['pose_base']
    abc = vertical_abc(p)
    held, g = held_jig(b)
    b.go_base(p[0], p[1], abc, p[2] + JIG_ABOVE, held=held, g=g, label='누름판 자리 위 (돌려놓기)')
    rb.move([p[0], p[1], p[2] + JIG_SLOW, *abc], 'base', V_SLOW, '누름판 내려놓기 시작 높이')
    rb.move([p[0], p[1], p[2], *abc], 'base', V_CREEP, '누름판 내려놓는 높이')
    rb.release()
    rb.move([p[0], p[1], p[2] + JIG_ABOVE, *abc], 'base', V_SLOW, '누름판 놓고 올라가기')
    rb.log('누름판 돌려놓음')


def jig_press(b, t, pause=lambda m: None):
    """놓인 지붕 t 를 누름판으로 누름. 끝까지 끼웠으면 True (못 미쳐도 멈추지 않고 경고)"""
    rb, cfg, j = b.rb, b.cfg, jig_cfg(b.cfg)
    hs = t.get('roof_high_side')
    if hs not in SIDE_DEG:
        raise Abort(f"순서 {t['order']}: 지붕 높은 쪽을 모름 → 누름판 방향을 못 정함")
    C = jig_c(cfg, rb.user_yaw, hs)
    # 12/16 실측: 놓은 TCP(레인 보정 포함)로 가면 누름판이 경사에 걸려 −4.3, −1.9 mm 밀림 → 지붕은 설계 자리에 있음.
    # 누름판 자리 = 설계 + 보정 지도 (레인 보정 뺌) + 누름판 보정(press_jig.place_off, 손목 C 에 맞게 돌림)
    # 12/16 사용자 결정: 누름판 보정 = 그 색 지붕 레인 보정 중 누름판 손목 C 값(flip·by_c 포함) + 미세 보정 place_off
    # (손목 따라 도는 손 안 치우침은 뒤집히고, 판·좌표계처럼 늘 같은 오차는 남음 → X 는 반전처럼, Y 는 그대로처럼 보임)
    ldx, ldy = t.get('lane_d', (0.0, 0.0))
    lo = (cfg['lanes'].get(f"slope/{t['color']}") or {}).get('place_off')
    rdx, rdy = lane_off_user(lo, C) if lo else (0.0, 0.0)
    est = ' (추정)' if lo and lane_off_entry(lo, C).get('estimate') else ''
    fdx, fdy = lane_off_user(j['place_off'], C) if j.get('place_off') else (0.0, 0.0)
    jdx, jdy = rdx + fdx, rdy + fdy
    X, Y = t['place'][0] - ldx + jdx + b.dx, t['place'][1] - ldy + jdy + b.dy
    plate = (b.contact0 - STUD_H - b.tip) if b.contact0 is not None else cfg['plate_top_z']
    floor = plate + t['base_mm']
    exp = floor + j['roof_top_mm'] + j['flat_below_tcp_mm']           # 끝까지 끼웠을 때 TCP
    start = exp + PRESS_START
    rb.log(f'누름판 자리: 놓은 TCP − 놓기 레인 보정 ({ldx:+.2f}, {ldy:+.2f}) + 누름판 손목 C {C:.1f} 레인 보정 '
           f'({rdx:+.2f}, {rdy:+.2f}){est} + 미세 보정 ({fdx:+.2f}, {fdy:+.2f})')
    rb.log(f"누름판 누르기: 받침 {t['support'][0]}/{t['support'][1]}칸, 높은 쪽 {hs} → 누름판 손목 C {C:.1f}, "
           f"지붕 가운데 ({X:.2f}, {Y:.2f}), 끝까지 끼우면 TCP z={exp:.2f}")
    pause('누름판 집기')
    pick_jig(b)
    held, g = held_jig(b)
    su = b.go_user(X, Y, C, held=held, g=g, label='누름판 지붕 위')
    rb.move([X, Y, start + 15.0, 0, 180, C], 'user', V_SLOW, '누름판 접근')
    rb.move([X, Y, start, 0, 180, C], 'user', V_CREEP, '누름판 누르기 시작 높이')
    ok, z = False, None
    steps = j.get('steps', [25.0, 30.0, 35.0])
    # 12/16 흔들며 누르기: 누름판 돌기 구멍이 지붕 돌기에 맞게 자리 잡으며 첫 힘으로 내려감 → 이어서 힘 단계로 누름
    amp = j.get('wiggle_amp', JIG_WIGGLE_AMP)
    if amp:
        wt = j.get('wiggle_timeout', JIG_WIGGLE_TIMEOUT)
        w = rb.wiggle_place(exp + TOL_UP, push=steps[0], amp=amp, timeout=wt, ref='user', stx=STX_HARD)
        rb.log('누름판 흔들며 누르기: ' + ('끝까지 높이 도달' if w else f'{wt:g} s 안에 못 감') + ' → 힘 단계로 이어서 누름')
    for f in steps:
        z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'누름판 {f:g} N')
        if z is None:
            ok = True
            break
        d = z - exp
        if -TOL_DOWN <= d <= TOL_UP:
            rb.log(f'누름판 {f:g} N: z={z:.2f} (끝까지 {exp:.2f}, 차이 {d:+.2f}) → 끼움 확인')
            ok = True
            break
        if d < -TOL_DOWN:
            rb.log(f'⚠ 누름판 {f:g} N: z={z:.2f} 가 끝까지 높이 {exp:.2f} 보다 {-d:.2f} mm 낮음 → 누름판이 비켜 내려간 듯, 더 안 누름')
            break
        more = f != steps[-1]
        rb.log(f'누름판 {f:g} N: z={z:.2f} (끝까지 {exp:.2f}, 차이 {d:+.2f})' + (' → 부족, 힘 올림' if more else ' ⚠ 끼움 높이 못 미침'))
    rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW, '누름판 들어 올리기')
    return_jig(b)     # 중간에 멈추면(Abort) 누름판은 잡은 채로 둠 — 사람이 확인
    return ok
