#!/usr/bin/env python3
"""게임 JSON 조립 (지붕은 새 놓기 방식) — 2026-12-15

build_run.py 와 같은 순서로 쌓되, 지붕(slope)만 test_roof_regrasp.py 의 놓기를 씀:
  흔들며 살짝 꽂기 → 놓기 → 평평한 면 중 받쳐진 칸만 누르기 (12/16: ①·③ 잡은 채로 누르기 뺌)
2×2·3×2 는 build_run 과 똑같음 (흔들며 놓기 → 누를 칸 20→35 N).

지붕 잡는 면:
  - 게임 grip 이 옆면(삼각형 면) 축이면: 레인에서 잡은 그대로 놓음 (정상)
    rotation 0·180 → 옆면 축 x,  rotation 90·270 → 옆면 축 y
  - 앞뒤(뒷면·경사면) 축이면: 방향 바꾸기 자리에서 손목 --rot 돌려 앞뒤를 --depth 로 다시 잡고 놓음
  높은 쪽 방향(12/16): 레인에서 잡은 그대로면 높은 쪽 방향이 손목 C 로 정해짐 → 설계도와 반대면 놓을 때 손목 +180°.
    기준(가정, 12/16 실기): y축 잡기 C −59.7 이면 높은 쪽 = 사용자 +X (게임 +x, rotation 90).
    → y축: 90° 그대로, 270° 는 +180° / x축(C 30.3): 0° 그대로, 180° 는 +180°. 앞뒤 다시 잡기도 같은 방향을 유지함.

예)  python3 robot/build_with_roof.py examples/mixed-roof-7.json --dry
     python3 robot/build_with_roof.py examples/mixed-roof-7.json --start 6     # 6번(지붕)부터
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import plate_init, apply_place_map, apply_lane_off, lane_off_user, shift_task, path_check, ROOT, Abort, DryRobot, DsrRobot, Builder, convert, validate, wrap180, STUD_H  # noqa: E402
from press_jig import use_jig, jig_press, jig_c  # noqa: E402
from convert_to_robot import short_3x2  # noqa: E402  (build_run 이 tools 경로를 넣음)
from test_roof_regrasp import (regrasp_90, place_on_studs, SEAT_PUSH, MIN_TIP_ABOVE_BOTTOM,  # noqa: E402
                               FLAT_PRESS, FLAT_STEPS, flat_press)


# 12/16 지붕 높은 쪽 기준 (가정: 노랑 mixed-roof-7·파랑 special-1 실기). 세 레인 모두 같은 방향으로 놓였다고 봄
ROOF_REF_C = -59.7          # 이 손목 C(사용자 좌표계)로 레인에서 잡은 그대로 놓으면
ROOF_REF_HIGH = 0.0         # 높은 쪽이 사용자 +X (각도, 사용자 좌표계)
SIDE_DEG = {'+X': 0.0, '+Y': 90.0, '-X': 180.0, '-Y': -90.0}


def roof_high_deg(C):
    """레인에서 잡은 방향을 유지한 채 손목 C 로 놓을 때 높은 쪽 방향 (사용자 좌표계 각도).
    툴 x 방향 = 180 − C 라서 C 가 늘면 블록은 반대로 돎"""
    return wrap180(ROOF_REF_HIGH - (C - ROOF_REF_C))


def roof_wrist(t, C):
    """설계도 높은 쪽(roof_high_side)과 반대면 손목 +180°. 반환 (C, 뒤집었는지)"""
    want = SIDE_DEG.get(t.get('roof_high_side'))
    if want is None or abs(wrap180(want - roof_high_deg(C))) <= 90.0:
        return C, False
    return round(wrap180(C + 180.0), 3), True


def roof_wrist_rg(t, C, rot):
    """방향 바꾸기 자리에서 손목 rot 돌려 다시 잡은 지붕의 높은 쪽 맞추기 (12/16 실기: 회전 270 이 180° 반대로 놓임).
    다시 잡으면 손이 블록에 대해 rot 만큼 돌아 있으므로, 레인에서 잡은 그대로였다면의 손목 = C + rot 로 판단
    (회전 0 실기(C −59.7 → 높은 쪽 −Y)와 맞는 부호). 반환 (C, 뒤집었는지)"""
    c_eq, f = roof_wrist(t, wrap180(C + rot))
    return round(wrap180(c_eq - rot), 3), f


def rg_low_hit(bd, t, depth):
    """앞뒤 다시 잡기를 depth 로 하면 끝까지 꽂을 때 손가락이 닿고, 흔들기 시작 높이(손가락 끝이 돌기 위)에선 안 닿는지
    (= 손가락 밑에 아래층 블록이 튀어나옴). 판단은 설계 자리(보정 전) · 지금 판 높이 기준 (12/16)"""
    from test_roof_regrasp import STUD_CLEAR
    h = t['height_mm']
    plate = (bd.contact0 - STUD_H - bd.tip) if bd.contact0 is not None else bd.cfg['plate_top_z']
    floor = plate + t['base_mm']
    gap = max(0.5, STUD_CLEAR + bd.tip - (h - depth))
    x, y = t['place'][0] - t.get('lane_d', (0, 0))[0], t['place'][1] - t.get('lane_d', (0, 0))[1]
    axis = t.get('grip', 'y')                 # 다시 잡은 뒤 손가락 축 = 게임 grip
    full = bd.scene.descent_hits(t, x, y, floor + h - depth - bd.plate_shift(), axis)
    start = bd.scene.descent_hits(t, x, y, floor + STUD_H + gap + (h - depth) - bd.plate_shift(), axis)
    return bool(full) and not start


def roof_side_axis(block):
    """지붕 옆면(삼각형 면)을 잡는 손가락 축. 높은 쪽이 ±y(rot 0·180)면 옆면은 ±x 면"""
    return 'x' if block['rotation'] in (0, 180) else 'y'


def regrasp_off(cfg, t):
    """방향 바꾸기 자리에서 다시 잡은 블록의 놓기 보정 lanes.<종류>/<색>.regrasp_off. 없으면 같은 종류 다른 색 실측값(추정)"""
    lanes = cfg['lanes']
    ro = (lanes.get(f"{t['type']}/{t['color']}") or {}).get('regrasp_off')
    if ro:
        return ro, ''
    for k, v in lanes.items():
        if k.startswith(t['type'] + '/') and v.get('regrasp_off'):
            return v['regrasp_off'], f' (추정: {k} 실측값)'
    return None, ''


def main():
    ap = argparse.ArgumentParser(description='게임 JSON → 로봇 조립 (지붕은 흔들며 꽂기 + 집어서/평평/집어서)')
    ap.add_argument('game_json', help='게임에서 내보낸 JSON')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--start', type=int, default=1, help='이 순서부터 (앞 블록은 이미 놓였다고 봄)')
    ap.add_argument('--upto', type=int, help='이 순서까지만')
    ap.add_argument('--rot', type=float, default=90.0, help='지붕 앞뒤 다시 잡기 손목 각도')
    ap.add_argument('--depth', type=float, default=30.0, help='지붕 앞뒤 다시 잡기 깊이')
    ap.add_argument('--mid-depth', type=float, default=13.5, help='지붕 집어서 누르기 깊이')
    ap.add_argument('--seat', type=float, default=SEAT_PUSH, help='지붕 흔들며 살짝 꽂는 힘 N')
    ap.add_argument('--gap', type=float, default=0.5, help='지붕 흔들기 시작: 블록 바닥 − 돌기 윗면 mm')
    ap.add_argument('--dx', type=float)
    ap.add_argument('--dy', type=float)
    ap.add_argument('--no-map', action='store_true', help='9점 보정 지도(place_map)를 쓰지 않음')
    ap.add_argument('--no-lane-off', action='store_true', help='레인별 놓기 보정(place_off)을 쓰지 않음')
    ap.add_argument('--no-path-check', action='store_true', help='실행 전 경로·그리퍼 간섭 검사를 건너뜀')
    ap.add_argument('--no-calib', action='store_true', help='판 높이 측정 건너뜀 (지붕 높이 판정도 약해짐)')
    ap.add_argument('--recalib', action='store_true', help='이어 하기(--start>1)여도 저장된 판 높이를 쓰지 않고 다시 잼')
    ap.add_argument('--shallow-depth', type=float, default=28.0,
                    help='앞뒤 잡기 지붕인데 깊이 --depth 면 손가락이 아래층 블록에 닿을 때 쓰는 다시 잡기 깊이 (기본 28, 12/16 실기)')
    ap.add_argument('--press-only', action='store_true',
                    help='지붕이 이미 판에 살짝 꽂혀 있음 → 집지 않고 누르기(누름판·평평한 면)만 (--start·--upto 로 순서 지정)')
    ap.add_argument('--no-hit-check', action='store_true',
                    help='지붕 내려놓기 간섭 검사를 건너뛰고 흔들며 꽂기까지만 하고 멈춤 (실제로 닿는지 보는 단위 시험용)')
    ap.add_argument('--no-jig', action='store_true', help='받침 4/4칸 지붕도 누름판 대신 평평한 면만 누름')
    ap.add_argument('--step', action='store_true', help='블록마다 Enter')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    data = json.loads(Path(a.game_json).read_text(encoding='utf-8'))
    errs = validate(data, allow_short3x2=True)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, _, _ = convert(data, cfg)
    if not a.no_map:
        apply_place_map(tasks, cfg)
    missing = sorted({f"{t['type']}/{t['color']}" for t in tasks if not t.get('pick')})
    if missing:
        sys.exit('레인 좌표가 없는 블록: ' + ', '.join(missing))
    blocks = {b['order']: b for b in data['blocks']}
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))
    run = [t for t in tasks if t['order'] >= a.start and (a.upto is None or t['order'] <= a.upto)]

    def roof_mode(t):
        return '정상' if blocks[t['order']]['grip'] == roof_side_axis(blocks[t['order']]) else '앞뒤 다시 잡기'

    flipped = set()
    for t in tasks:     # 12/16 레인 보정·누르기·간섭 검사가 바뀐 손목 기준이 되도록 먼저 정함 (앞뒤 다시 잡기는 실행 때)
        if t['type'] == 'slope' and roof_mode(t) == '정상':
            t['place'][5], f = roof_wrist(t, t['place'][5])
            if f:
                flipped.add(t['order'])

    short3 = {t['order'] for t in tasks if short_3x2(blocks[t['order']])}   # 12/16 3×2 짧은 면 (방향 바꾸기 자리 다시 잡기)
    if not a.no_lane_off:
        apply_lane_off(tasks, cfg, skip={t['order'] for t in tasks if t['type'] == 'slope' and roof_mode(t) != '정상'} | short3)
        for t in tasks:     # 짧은 면 3×2: 레인 보정 대신 다시 잡기 보정 (손목 C = 짧은 면 축, 실행 전에 정해짐)
            if t['order'] in short3:
                ro, src = regrasp_off(cfg, t)
                if ro:
                    rdx, rdy = lane_off_user(ro, t['place'][5])
                    shift_task(t, rdx, rdy)
                    t['lane_d'] = (round(rdx, 2), round(rdy, 2))
                    t['rg_note'] = f"다시 잡기 보정 ({rdx:+.2f}, {rdy:+.2f}){src}"

    if any(t['type'] == 'slope' and roof_mode(t) != '정상' for t in run) and \
            cfg['block_height_mm']['slope'] - a.depth < MIN_TIP_ABOVE_BOTTOM:
        sys.exit('--depth 가 너무 깊음 (방향 바꾸기 자리 바닥에 손가락이 닿음)')
    print(f"블록 {len(run)}개 실행 예정 (전체 {len(tasks)}) · {'드라이런' if a.dry else '실제 로봇'} · "
          f"오프셋 dx={dx:+.2f} dy={dy:+.2f}")
    for t in run:
        b = blocks[t['order']]
        extra = ''
        if t['order'] in short3:
            extra = (f" 회전 {b['rotation']}° · 3×2 짧은 면 (방향 바꾸기 자리에서 손목 {a.rot:+g}° 다시 잡기) · 손목 C {t['place'][5]:.1f}"
                     + (f" · {t['rg_note']}" if t.get('rg_note') else ''))
        if t['type'] == 'slope':
            extra = f" 회전 {b['rotation']}° 높은 쪽 {t.get('roof_high_side')} · 지붕 {roof_mode(t)}"
            if roof_mode(t) == '정상':
                extra += f" · 손목 C {t['place'][5]:.1f}" + (' (높은 쪽 맞추려고 +180°)' if t['order'] in flipped else '')
            else:
                c_rg, f = roof_wrist_rg(t, wrap180(cfg['grip_c_deg'][roof_side_axis(b)] - a.rot), a.rot)
                extra += f" · 다시 잡은 뒤 손목 C {c_rg:.1f}" + (' (높은 쪽 맞추려고 +180°)' if f else '')
        print(f"  {t['order']:>3} {t['type']:5} {t['color']:6} 레인 {t['lane']}  {b['layer']}층  "
              f"놓기 ({t['place'][0]:.2f}, {t['place'][1]:.2f}, {t['place'][2]:.2f}) grip {b['grip']}{extra}")
    if any(t['type'] == 'slope' for t in run):
        print(f"  지붕 놓기: 흔들며 꽂기 {a.seat:g} N → 놓고 평평한 면(받쳐진 칸만) "
              f"{'→'.join(f'{f:g}' for f in FLAT_STEPS)} N")
        jt = [t for t in run if use_jig(t, cfg, not a.no_jig)]
        if jt:
            js = '→'.join(f'{f:g}' for f in cfg['press_jig'].get('steps', []))
            print(f"  누름판 (받침 4/4칸 지붕): 순서 {[t['order'] for t in jt]} — 평평한 면 대신 누름판 {js} N"
                  + ''.join(f"\n      순서 {t['order']}: 높은 쪽 {t.get('roof_high_side')} → 누름판 손목 C "
                            f"{jig_c(cfg, 0.0, t['roof_high_side'])}" for t in jt))
    if not a.no_path_check and not path_check(tasks, cfg, a.start):
        sys.exit('경로 검사 실패 → 설계도(잡는 방향·순서)를 고치거나 --no-path-check')
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 레인 블록, 판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    bd = Builder(rb, cfg, step=a.step and not a.dry, dx=dx, dy=dy, roof_press=0.0)
    for t in tasks:
        if t['order'] < a.start:
            bd.mark_placed(t)
    nop = lambda m: None  # noqa: E731
    done = []
    try:
        if a.press_only:     # 터치 자리에 이미 지붕이 있음 → 판 높이 측정 안 함 (설정 판 높이로 판단)
            rb.log('--press-only: 판 높이 측정 건너뜀 (그 자리에 지붕이 이미 있음)')
        else:
            plate_init(bd, a, run, cfg, a.dry)
        for t in run:
            bd.pause(f"순서 {t['order']} {t['type']} {t['color']}")
            rb.log(f"===== 순서 {t['order']}/{len(tasks)} {t['type']} {t['color']} =====")
            if a.press_only:     # 12/16 이미 살짝 꽂힌 지붕을 위에서 누르기만
                if t['type'] != 'slope':
                    rb.log(f"--press-only: 순서 {t['order']} {t['type']} 은 이미 놓였다고 봄")
                    bd.mark_placed(t)
                    done.append(t['order'])
                    continue
                bd.mark_placed(t)
                if use_jig(t, cfg, not a.no_jig):
                    jig_press(bd, t, nop)
                else:
                    Cp = t['place'][5]
                    flat_press(bd, t, Cp, a.gap, FLAT_STEPS, None, '평평한 면 (누르기만)', abort=False, escalate=True)
                done.append(t['order'])
                rb.log(f"순서 {t['order']} 완료 (누르기만)")
                continue
            g_meas = bd.pick_lane(t)
            if t['order'] in short3:
                # 12/16 레일에서 긴 면을 잡아 옴 → 방향 바꾸기 자리에 내려놓고 손목 돌려 짧은 면을 13.5 깊이로 다시 잡음 (regrasp_probe 와 같음)
                rb.log(f"3×2 짧은 면: 방향 바꾸기 자리에서 다시 잡기 → 손목 C {t['place'][5]:.1f}" + (f" · {t['rg_note']}" if t.get('rg_note') else ''))
                g = regrasp_90(bd, t, a.rot, bd.g, nop)
                bd.place(t, t['place'][5], g)
            elif t['type'] != 'slope':
                bd.place(t, t['place'][5], g_meas)
            else:
                if roof_mode(t) == '정상':
                    g, C = (g_meas if g_meas is not None else bd.g), t['place'][5]
                    if t['order'] in flipped:
                        rb.log(f"지붕 높은 쪽 {t.get('roof_high_side')} 맞추려고 손목 +180° → C {C:.1f}")
                else:
                    # 게임 grip 이 앞뒤 축 → 옆면으로 잡아 온 것을 손목 rot 돌려 다시 잡음.
                    # 툴 C = 옆면 축 C − rot (test_roof_regrasp 와 같은 관계, 높은 쪽 방향 유지)
                    dep = a.depth
                    if rg_low_hit(bd, t, a.depth):   # 12/16 손가락이 아래층 블록에 닿음 → 조금 위를 잡음 (살짝 꽂고 위에서 누름)
                        dep = a.shallow_depth
                        rb.log(f'앞뒤 잡기 손가락이 아래층 블록에 닿음 → 다시 잡는 깊이 {a.depth:g} → {dep:g}')
                    g = regrasp_90(bd, t, a.rot, dep, nop)
                    C = wrap180(cfg['grip_c_deg'][roof_side_axis(blocks[t['order']])] - a.rot)
                    C, f = roof_wrist_rg(t, C, a.rot)     # 12/16 높은 쪽이 설계도와 반대면 손목 +180° (다시 잡은 만큼 보정)
                    if f:
                        rb.log(f"지붕 높은 쪽 {t.get('roof_high_side')} 맞추려고 손목 +180° → C {C:.1f}")
                    # 12/16 실측(regrasp_probe): 다시 잡으면 손 안 위치가 바뀜 → 앞뒤 전용 보정 slope/<색>.regrasp_off.
                    # 그 색 값이 없으면 다른 색의 실측값을 씀(추정)
                    ro, src = regrasp_off(cfg, t)
                    if ro and not a.no_lane_off:
                        rdx, rdy = lane_off_user(ro, C)
                        shift_task(t, rdx, rdy)
                        t['lane_d'] = (round(rdx, 2), round(rdy, 2))
                        rb.log(f'앞뒤 다시 잡은 지붕 놓기 보정 ({rdx:+.2f}, {rdy:+.2f}) (손목 C {C:.1f}){src}')
                jig = use_jig(t, cfg, not a.no_jig)
                place_on_studs(bd, t, C, g, a.gap, a.mid_depth, a.seat, nop, flat=not jig, hit_check=not a.no_hit_check)
                bd.mark_placed(t)
                if jig:
                    jig_press(bd, t, nop)
            done.append(t['order'])
            rb.log(f"순서 {t['order']} 완료")
        rb.log('조립 완료')
    except Abort as e:
        print(f"중단: {e}  (끝낸 순서: {', '.join(map(str, done)) or '없음'} → 이어서 하려면 --start {done[-1] + 1 if done else a.start})")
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
