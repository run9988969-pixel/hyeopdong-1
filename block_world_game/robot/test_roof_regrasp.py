#!/usr/bin/env python3
"""지붕 블록 단위 시험: 레인 옆면 잡기 → 방향 바꾸기 자리에서 손목 90° 돌려 앞뒤 낮게 다시 잡기 → 판에 놓기.

지붕을 옆으로 나란히 놓을 때는 옆면을 잡을 수 없어 앞뒤(높은 쪽 벽 + 경사 쪽 아래 세로 벽)를 잡아야 함.
레인에서는 옆면만 잡히므로 방향 바꾸기 자리에서 90° 바꿔 잡고, 경사 쪽 세로 벽이 10 mm 미만이라
경사면을 피하려면 손가락 끝이 바닥 바로 위(0.5 mm)까지 내려가야 함 (--depth 28.0, 12/15 시험: 23.0 은 경사면 하단을 잡음).
이렇게 낮게 잡으면 판에 끝까지 끼울 때 손가락이 옆 칸 판 돌기(4.5 mm)에 닿으므로, 판에서는
돌기 바로 위에 얹어 놓고 그리퍼를 연 뒤 닫은 손가락으로 평평한 면을 눌러 끼움 (1번 방법).

단계 (기본: 한 번에 진행, --step 이면 단계마다 Enter)
  0. 판 높이 측정 (build_run 과 같음)
  1. 레인에서 옆면 잡기 (build_run 과 같음: 윗면 터치 → 윗면 − 13.5)
  2. 방향 바꾸기 자리에 힘 제어로 내려놓기 (자리 높이는 가정이라 닿을 때까지 내려감)
  3. 올라가서 손목 --rot 돌리고, 윗면 다시 터치 → 윗면 − --depth 로 앞뒤 잡기 → 들어 올려 멈춤
  4. 판 돌기 위에서 흔들며 살짝 꽂기: 툴 C 를 원래 계획 C − --rot 로 (블록 방향은 그대로). 블록 바닥이 돌기 윗면 + --gap
     높이에서 잡은 채로 --seat N + 작은 흔들기(±1 mm, ±1.5°)로 돌기 윗면 − 1 mm 까지 내려가 꽂고 그리퍼를 엶
  5. 잡은 채로 끼우기 (12/16): 손을 놓기 전에 처음 잡은 그대로 25 → 30 → 35 N, 끝까지 끼운 높이 1 mm 안이면 멈춤
     (예전 ① 중간 높이 다시 잡고 누르기는 뺌)
  6. ② 평평한 면 누르기: 닫은 손가락으로 돌기 줄 칸 중 받쳐진 칸(설계도 계산)만 25 → 30 → 35 N, 끼움 높이 확인 (못 미치면 ⚠)
  7. (12/16 뺌) ③ 다시 잡고 누르기 — 지붕 누르개가 생기면 대신함

예)  python3 robot/test_roof_regrasp.py --dry
     python3 robot/test_roof_regrasp.py
     python3 robot/test_roof_regrasp.py --depth 27.5 --step
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import (apply_place_map, WEAK_AMP, SLIDE_SHIFT, SIDE_SHIFT, SLIDE_LIFT, ROOT, Abort, DryRobot, DsrRobot, Builder, convert, validate,   # noqa: E402
                       vertical_abc, wrap180, STUD_H, V_FAST, V_SLOW, V_CREEP,
                       LANE_PUSH, LANE_TH, LANE_ABOVE, LANE_LIFT, MIN_TRAVEL, PRESS_LIFT,
                       PRESS_HOLD, TOL_UP, TOL_DOWN)

DEFAULT_JSON = ROOT / 'examples/one-roof-red.json'
PUT_PUSH, PUT_TH = 8.0, 6.0        # 자리에 내려놓을 때 힘 (잡은 채로 바닥에 닿는 것 감지)
PUT_START = 15.0                   # 예상 바닥 접촉 + 이만큼에서 힘 제어 시작
MIN_TIP_ABOVE_BOTTOM = -3.0       # 손가락 끝 − 지붕 바닥 (가정 높이 28.5 기준). 12/15 28.0 에서도 놓쳐서 30.0 → 가정 높이로는 바닥보다 1.5 아래지만 실제로 들어감. 3 mm 넘게 아래면 막음
STUD_CLEAR = 1.0                   # 판에 얹을 때 손가락 끝이 옆 칸 돌기 윗면보다 이만큼은 위
FLAT_PRESS = 25.0                  # 5단계: 평평한 면(돌기 줄)을 한 번 눌러 높은 쪽 끼우기
MID_PRESS_STEPS = [25.0, 30.0, 35.0]   # (12/16 부터 안 씀) 중간 높이에서 앞뒤 잡고 누르는 힘
FLAT_STEPS = [25.0, 30.0, 35.0]        # 12/16: 평평한 면(받쳐진 돌기 줄)만 누르기, 끼움 높이까지 힘을 올림
SEAT_AMP = [1.0, 1.0, 0.0, 0.0, 0.0, 1.5]   # 흔들며 꽂기 크기 (mm, mm, -, -, -, °): 손가락이 옆 칸 돌기에 스칠 수 있어 2×2(1.5, 2°)보다 작게 (가정)
SEAT_INSERT = 1.0                  # 흔들며 꽂기 목표: 블록 바닥이 돌기 윗면보다 이만큼 아래
SEAT_MIN_OK = 0.5                  # 12/18 옆 블록 있는 자리: 목표(1.0)에 못 가도 이만큼 넘게 꽂혔으면 돌기는 맞은 것 → 놓고 누르기로 끼움 (12번 0.71 mm에서 멈춤, 가정)
SEAT_JIG_LOOSE = 1.0               # 12/18 누름판 지붕(받침 4/4)·옆 블록 있음: 블록 바닥이 돌기 윗면 + 이만큼 안이면 돌기 위에 얹힌 것 → 놓고 누름판 (12번 두 번 모두 TCP −2.4에서 멈춤, 손가락 끝 간섭 추정, 가정)
SEAT_TIMEOUT = 5.0
SEAT_PUSH = 12.0                   # 4단계: 잡은 채로 힘 제어로 내려가 돌기에 살짝 꽂는 힘 (12/15 떨어뜨리는 문제)
SEAT_MAX_DOWN = 8.0                # 얹는 높이에서 이만큼 넘게 내려가면 중단 (블록이 빠졌거나 미끄러짐)
MID_SLIP = 2.0                     # 6단계: 목표보다 이만큼 더 내려가면 손가락이 미끄러진 것


def flat_press(b, t, C, gap, steps, exp, label, abort, escalate=False):
    """닫은 손가락으로 돌기 줄(평평한 면) 칸을 누름. 돌기 윗면 접촉 높이 목록 반환.
    abort=True 이면 steps 를 올려 가며 exp(끼웠을 때 접촉)에 들어올 때까지 누르고, 안 되면 중단."""
    rb = b.rb
    tops = []
    rb.grip()
    for i, (px, py, top) in enumerate(t['press']):
        px, py = px + b.dx, py + b.dy
        start = top + STUD_H + b.tip + gap + 10.0     # 덜 끼워졌을 수 있어 gap 만큼 여유
        rb.move([px, py, start, 0, 180, C], 'user', V_SLOW, f'{label} 칸 {i + 1}')
        ok, z = False, None
        for f in steps:
            z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'{label} {f:g} N')
            if z is None or exp is None or exp - TOL_DOWN <= z <= exp + TOL_UP:
                ok = True
            msg = f'{label} 칸 {i + 1}: {f:g} N z=' + ('?' if z is None else f'{z:.2f}')
            if z is not None and exp is not None:
                msg += f' (끼웠을 때 {exp:.2f}, 차이 {z - exp:+.2f})'
            more = not ok and (abort or escalate) and f != steps[-1]
            rb.log(msg + (' → 부족, 힘 올림' if more else ('' if ok else ' ⚠ 끼움 높이 못 미침')))
            if not more:
                break
        if z is not None:
            tops.append(z)
        rb.move([px, py, start, 0, 180, C], 'user', V_SLOW)
        if abort and not ok:
            raise Abort(f'{label} 칸 {i + 1} 끼움 실패 ({steps[-1]:g} N 에도 목표 높이 안 됨)')
    return tops


def place_on_studs(b, t, C, g, gap, mid_depth, seat=SEAT_PUSH, pause=lambda m: None, flat=True, hit_check=True):
    """낮게 잡은 지붕: 돌기 위로 내려가 잡은 채로 흔들며 살짝 꽂고 놓음 →
    → 잡은 그대로 25 → 30 → 35 N 눌러 끝까지 끼우기(12/16) → 놓고 ② 평평한 면 중 받쳐진 칸만 25 → 30 → 35 N 누르기"""
    rb = b.rb
    X, Y = t['place'][0] + b.dx, t['place'][1] + b.dy
    h = t['height_mm']
    plate = (b.contact0 - STUD_H - b.tip) if b.contact0 is not None else b.cfg['plate_top_z']
    floor = plate + t['base_mm']                  # 블록이 놓일 면 (1층이면 판 윗면)
    stud_top = floor + STUD_H                     # 아래 돌기 윗면
    gap = max(gap, STUD_CLEAR + b.tip - (h - g))  # 손가락 끝이 블록 바닥보다 아래면 그만큼 더 높이 얹음
    bottom = stud_top + gap                       # 내려갈 블록 바닥 높이 (흔들기 시작)
    Z = bottom + (h - g)                          # 그때 TCP (= 손가락 끝)
    tip_clear = Z - b.tip - stud_top
    rb.log(f'판 돌기 위로: 돌기 윗면 {stud_top:.2f}, 블록 바닥 {bottom:.2f}, TCP z={Z:.2f} '
           f'(손가락 끝이 돌기보다 {tip_clear:.2f} mm 위)')
    if tip_clear < STUD_CLEAR - 1e-6:
        raise Abort(f'손가락 끝이 돌기보다 {tip_clear:.2f} mm 위뿐 (최소 {STUD_CLEAR}) → --gap 늘리기')
    gy = b.cfg['grip_c_deg']['y']
    axis = 'y' if abs(((C - gy + 90) % 180) - 90) < 45 else 'x'     # 지금 손목이 잡고 있는 면 (다시 잡으면 바뀜)
    # 12/16 손가락은 블록을 물고 있으므로 블록이 실제로 놓일 자리(놓기 보정 뺀 자리) 기준으로 검사.
    # TCP(보정 포함)로 검사하면 다시 잡기 보정(예: Y +4.16)만큼 손가락이 옆 블록 쪽으로 밀린 것처럼 보여 잘못 멈춤
    ldx, ldy = t.get('lane_d', (0.0, 0.0))
    hits = b.scene.descent_hits(t, X - ldx, Y - ldy, floor + h - g - b.plate_shift(), axis)   # 끝까지 꽂았을 때 그리퍼 간섭 (설정 판 높이 기준)
    hit_probe = shallow = False
    if hits:
        # 12/16 끝까지 꽂으면 손가락이 닿지만 흔들기 시작 높이(손가락 끝이 돌기 위)에서는 안 닿음
        #  = 손가락 밑 아래층 블록(튀어나온 칸) → 살짝 꽂고 놓은 뒤 위에서 누름(누름판·평평한 면). 실기: 깊이 28 로 1.3 mm 꽂힘
        hits_start = b.scene.descent_hits(t, X - ldx, Y - ldy, Z - b.plate_shift(), axis)
        if not hits_start:
            shallow = True
            hits = []
            rb.log(f"손가락이 아래층 블록에 닿음 (끝까지 꽂으면 {'; '.join(b.scene.descent_hits(t, X - ldx, Y - ldy, floor + h - g - b.plate_shift(), axis))}) "
                   f"→ 흔들며 살짝 꽂고 놓은 뒤 위에서 눌러 끼움 (잡은 채로 누르기 건너뜀)")
    if hits:
        if hit_check:
            raise Abort(f"순서 {t['order']} 지붕: 내려가면 그리퍼가 닿음 — {'; '.join(hits)} (블록은 잡혀 있음)")
        # 12/16 --no-hit-check 단위 시험: 실제로 닿는지 보려고 흔들며 꽂기(작은 힘)까지만 하고 놓고 멈춤. 누르기는 안 함
        hit_probe = True
        rb.log(f"⚠ 간섭 검사 건너뜀 (--no-hit-check): 계산상 닿음 — {'; '.join(hits)} → 흔들며 꽂기 {seat:g} N 까지만 하고 멈춤")
    above = bottom + h + STUD_H + b.tip + 10.0    # 얹힌 블록 돌기 위 10 mm (손가락을 여닫는 높이)
    sx, sy, nb_amp, msg = b.side_shift(t, SLIDE_SHIFT / SIDE_SHIFT)   # 같은 층 옆 블록 (12/15)
    # 12/16 받침 약한 지붕(일부만 받쳐짐·지붕 위): 크게 흔들거나 돌리면 안 들어감 → 판 X·Y ±0.5 mm, 회전 없이
    sup = t.get('support')
    weak = (sup is not None and sup[0] < sup[1]) or bool(t.get('on_roof'))
    if weak:
        nb_amp = WEAK_AMP if nb_amp is None else [WEAK_AMP[0] if nb_amp[0] else 0.0, WEAK_AMP[1] if nb_amp[1] else 0.0,
                                                  0.0, 0.0, 0.0, 0.0]
        rb.log(f"받침 약한 지붕 → 판 X ±{nb_amp[0]:g} Y ±{nb_amp[1]:g} mm, 회전 없이 흔들며 꽂고 잡은 채로 끼울 때도 흔듦")
    z_ok = (stud_top - SEAT_INSERT) + (h - g)          # 블록 바닥이 돌기 윗면 − SEAT_INSERT 가 되는 TCP
    if not msg:
        su = b.go_user(X, Y, C, held=t, g=g, label='놓을 자리 위')
        rb.move([X, Y, Z + 40.0, 0, 180, C], 'user', V_SLOW, '접근')
        rb.move([X, Y, Z + 6.0, 0, 180, C], 'user', V_SLOW)
        rb.move([X, Y, Z, 0, 180, C], 'user', V_CREEP, '흔들기 시작 높이')
    else:
        # 옆 블록이 있으면: 반대로 비켜 돌기 바로 위까지 내려가 → 이웃 쪽으로 밀어 자리 잡기 → 흔들며 꽂기
        rb.log(msg.replace('비켜 내려감', '비켜 내려가 밀어 넣음'))
        Zs = stud_top + max(gap, SLIDE_LIFT) + (h - g)
        su = b.go_user(X + sx, Y + sy, C, held=t, g=g, label='놓을 자리 위 (비킴)')
        rb.move([X + sx, Y + sy, Zs + 40.0, 0, 180, C], 'user', V_SLOW, '접근')
        rb.move([X + sx, Y + sy, Zs + 6.0, 0, 180, C], 'user', V_SLOW)
        rb.move([X + sx, Y + sy, Zs, 0, 180, C], 'user', V_CREEP, '밀기 시작 높이 (돌기 바로 위)')
        x0, y0 = b.slide_in(t, X, Y, Zs, C, sx, sy)
    if seat > 0:
        # 수직으로만 꽂으면 돌기에 어긋나게 닿아 위치 오차 → 잡은 채로 작게 흔들며 내려가 살짝 꽂음
        if nb_amp is None:
            ok = rb.wiggle_place(z_ok, push=seat, amp=SEAT_AMP, timeout=SEAT_TIMEOUT)
        elif not msg:       # 12/16 받침 약한 지붕, 옆 블록 없음: 작게 판 X·Y 로만
            ok = rb.wiggle_place(z_ok, push=seat, amp=nb_amp, timeout=SEAT_TIMEOUT, ref='user')
        else:
            ok = (rb.wiggle_place(z_ok, push=seat, amp=nb_amp, timeout=SEAT_TIMEOUT, ref='user') or
                  b.seat_search(t, x0, y0, stud_top - STUD_H + (h - g), z_ok, C, nb_amp, push=seat))
        if not ok:
            if not msg:
                rb.log(f'⚠ 흔들며 꽂기: {SEAT_TIMEOUT:g} s 안에 목표 높이 못 감 → 그 자리에서 놓음')
            else:
                zc = rb.cur_z('user')
                ins = None if zc is None else stud_top - (zc - (h - g))    # 블록 바닥이 돌기 윗면 아래로 들어간 깊이
                if ins is not None and not flat and ins >= -SEAT_JIG_LOOSE:
                    # 누름판으로 누를 지붕: 잡은 채 더 눌러도 손가락이 막힐 수 있음 → 잡은 채 누르기 건너뛰고 놓은 뒤 누름판
                    rb.log(f'⚠ 흔들며 꽂기: 목표 {SEAT_INSERT:g} mm 에 못 감 (꽂힌 깊이 {ins:+.2f} mm, z={zc:.2f}, 목표 ≤ {z_ok:.2f}) '
                           f'→ 돌기 위에 얹힘 (돌기 윗면 + {SEAT_JIG_LOOSE:g} mm 안), 잡은 채 누르기 건너뛰고 놓은 뒤 누름판으로 끼움')
                    shallow = True
                elif ins is not None and ins >= SEAT_MIN_OK:
                    rb.log(f'⚠ 흔들며 꽂기: 목표 {SEAT_INSERT:g} mm 에 못 가고 {ins:.2f} mm 꽂힘 (z={zc:.2f}, 목표 ≤ {z_ok:.2f}) '
                           f'→ {SEAT_MIN_OK:g} mm 넘게 꽂혀 돌기는 맞음, 그대로 이어서 눌러 끼움')
                else:
                    rb.move([X, Y, Z + 40.0, 0, 180, C], 'user', V_CREEP, '들어 올림 (블록 잡은 채)')
                    raise Abort(f"순서 {t['order']} 지붕: 밀어 넣은 뒤에도 못 내려감 (z={zc}, 목표 ≤ {z_ok:.2f}, "
                                f"꽂힌 깊이 {'?' if ins is None else f'{ins:.2f}'} < {SEAT_MIN_OK:g} mm) → 블록은 그리퍼에 잡혀 있음")
        zs = rb.cur_z('user')
        if zs is not None:
            down = Z - zs
            rb.log(f'흔들며 살짝 꽂기: z {Z:.2f} → {zs:.2f} ({down:.2f} mm 내려감, '
                   f'블록 바닥이 돌기 윗면 기준 {bottom - down - stud_top:+.2f})')
            if down > SEAT_MAX_DOWN:
                rb.release()
                rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW)
                raise Abort(f'흔들며 꽂기에서 {down:.1f} mm 내려감 (> {SEAT_MAX_DOWN}) → 블록이 손가락에서 빠졌는지 확인')
    if hit_probe:
        zc = rb.cur_z('user')
        rb.log(f"간섭 시험 결과: 흔들며 꽂기 목표 z ≤ {z_ok:.2f}, 지금 z=" + ('?' if zc is None else f'{zc:.2f}')
               + ('' if zc is None else f" ({zc - z_ok:+.2f} mm" + (', 목표까지 못 내려감 → 손가락이 닿은 것으로 보임)' if zc > z_ok + 0.5 else ', 목표까지 내려감)')))
        rb.release()
        rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW, '놓고 올라감 (간섭 시험)')
        raise Abort(f"순서 {t['order']} 지붕: 간섭 시험 끝 (--no-hit-check, 누르기 안 함) → 지붕·손가락 자리 확인")
    # 12/16 1 mm 만 꽂고 놓으면 걸친 지붕이 경사 쪽으로 넘어짐 → 잡은 그대로 끝까지 눌러 끼운 뒤 놓음
    # (손가락이 아래층에 닿는 경우는 잡은 채로 못 누름 → 놓고 위에서 누름)
    if not shallow:
        b.hold_press(t, floor + h - g, '지붕 ', amp=nb_amp if weak else None)
    rb.release()
    rb.move([X, Y, above, 0, 180, C], 'user', V_CREEP, '물러나기 (블록 위로)')
    exp = (b.contact0 + t['base_mm'] + h) if b.contact0 is not None else None     # 끼웠을 때 돌기 윗면 접촉
    body_top = (zs + g) if seat > 0 and zs is not None else (bottom + h)            # 지금 몸통 윗면 추정

    # 12/16: 잡은 채로 가운데 누르기(①·③)는 밑이 빈 쪽까지 누르므로 뺌 → 평평한 면 중 받쳐진 칸(press)만 누름
    sup = t.get('support')
    if sup and sup[0] < sup[1]:
        rb.log(f"밑이 비어 있는 지붕: 받침 {sup[0]}/{sup[1]}칸 → 받쳐진 평평한 칸만 누름")
    if not flat:    # 12/16 받침 4/4칸 지붕은 놓은 뒤 누름판으로 누름 (press_jig.jig_press)
        rb.log('평평한 면 누르기 대신 누름판으로 누름 (받침 다 있음)')
        rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
        return
    pause('② 평평한 면 누르기')
    flat_press(b, t, C, gap, FLAT_STEPS, exp, '평평한 면 ②', abort=False, escalate=True)
    rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)


def grip_press(b, t, C, X, Y, above, body_top, floor, mid_depth, steps, tag, final):
    """중간 높이(몸통 윗면 − mid_depth)에서 앞뒤를 잡고 steps 힘으로 누름. 가운데 TCP 높이로 끼움 판단.
    미끄러지면 항상 중단, final=True 이면 마지막 힘에도 목표보다 높을 때 중단."""
    rb = b.rb
    h = t['height_mm']
    gz = body_top - mid_depth
    exp_mid = floor + h - mid_depth
    rb.log(f'{tag} 중간 높이 잡기: 몸통 윗면 {body_top:.2f} − {mid_depth} → TCP z={gz:.2f} '
           f'(끝까지 끼우면 {exp_mid:.2f}, 손가락 끝이 블록 바닥에서 {h - mid_depth:.1f} mm)')
    rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW, '가운데 위')
    rb.release()
    rb.move([X, Y, gz, 0, 180, C], 'user', V_CREEP, '중간 높이')
    rb.grip()
    ok = False
    for f in steps:
        z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'{tag} 잡은 채로 누르기 {f:g} N')
        if z is None:
            ok = True
            break
        d = z - exp_mid
        if d < -MID_SLIP:
            rb.release()
            rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW)
            raise Abort(f'{tag} 잡은 채로 누르기 {f:g} N: 목표보다 {-d:.2f} mm 더 내려감 → 손가락이 블록에서 미끄러짐 (--mid-depth 조정)')
        if d <= TOL_UP:
            rb.log(f'{tag} 끼움 확인 (가운데): {f:g} N z={z:.2f} (목표 {exp_mid:.2f}, 차이 {d:+.2f})')
            ok = True
            break
        rb.log(f'{tag} {f:g} N 부족: z={z:.2f} 목표 {exp_mid:.2f} (차이 {d:+.2f}, 낮은 쪽이 아직 들림)')
    rb.release()
    rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW, '물러나기')
    if final and not ok:
        raise Abort(f'{tag} {steps[-1]:g} N 에도 가운데 높이가 목표보다 높음 → 낮은 쪽이 덜 꽂힘')
    return ok


def regrasp_90(b, t, rot, depth, pause):
    """방향 바꾸기 자리: 내려놓고 손목 rot 돌려 앞뒤를 depth 깊이로 다시 잡음. 잡은 깊이(depth) 반환."""
    rb, cfg = b.rb, b.cfg
    s = cfg['regrasp_station']['pose']
    x, y, gz = s[0], s[1], s[2]
    h = t['height_mm']
    a0, a1 = vertical_abc(s), vertical_abc(s, rot)
    # 자리 Z 는 3×2 를 13.5 깊이로 잡는 높이로 교시 (가정) → 자리 바닥 = gz + 13.5 − 19
    floor_est = gz + b.g - 19.0
    put_exp = floor_est + (h - b.g)              # 13.5 로 잡은 지붕 바닥이 자리에 닿을 때 TCP
    rb.log(f'방향 바꾸기 자리 ({x:.2f}, {y:.2f}) — 바닥 추정 {floor_est:.2f} (가정), 손목 {rot:+g}°, 다시 잡는 깊이 {depth}')
    pause('2단계: 방향 바꾸기 자리에 내려놓기')
    safe_b = b.go_base(x, y, a0, gz + LANE_LIFT + h, held=t, label='자리 위')   # 장애물 피하는 높이 (12/16)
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
    tx, ty = t['place'][0] + b.dx, t['place'][1] + b.dy
    rb.move([x, y, max(safe_b, b.lift_for(x, y, t, depth, tx, ty)), *a1], 'base', V_SLOW, '자리 위로')
    return depth


def main():
    ap = argparse.ArgumentParser(description='지붕: 레인 → 방향 바꾸기 자리 90° 다시 잡기 → 판 놓기 단위 시험')
    ap.add_argument('game_json', nargs='?', default=str(DEFAULT_JSON), help='지붕 1개 JSON (기본 one-roof-red.json)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--rot', type=float, default=90.0, help='자리에서 손목 추가 회전 (기본 90, 손목 범위 넘으면 -90)')
    ap.add_argument('--depth', type=float, default=30.0,
                    help='다시 잡는 깊이: 몸통 윗면에서 손가락 끝까지 mm (기본 30.0, 12/15 23.0→28.0→30.0 실기 조정)')
    ap.add_argument('--mid-depth', type=float, default=13.5,
                    help='6단계 중간 높이 잡기 깊이: 몸통 윗면에서 손가락 끝까지 mm (기본 13.5 = 바닥에서 15 mm)')
    ap.add_argument('--seat', type=float, default=SEAT_PUSH,
                    help=f'판에 얹을 때 잡은 채로 힘 제어로 내려가 살짝 꽂는 힘 N (기본 {SEAT_PUSH:g}, 0 이면 예전처럼 그 높이에서 놓음)')
    ap.add_argument('--gap', type=float, default=0.5,
                    help='판에 얹을 때 블록 바닥과 아래 돌기 윗면 사이 mm (기본 0.5 → 손가락 끝이 돌기보다 1 mm 위)')
    ap.add_argument('--dx', type=float, help='놓기 오프셋 x (사용자 mm)')
    ap.add_argument('--dy', type=float, help='놓기 오프셋 y (사용자 mm)')
    ap.add_argument('--step', action='store_true', help='단계마다 Enter 를 기다림 (기본: 한 번에 진행)')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    data = json.loads(Path(a.game_json).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, _, _ = convert(data, cfg)
    apply_place_map(tasks, cfg)
    # 레인별 놓기 보정(place_off)은 안 씀: 이 시험은 늘 앞뒤 다시 잡기라 손 안 위치가 바뀜
    if len(tasks) != 1 or tasks[0]['type'] != 'slope':
        sys.exit('지붕 블록 1개짜리 JSON 을 주세요 (예: examples/one-roof-red.json)')
    t = tasks[0]
    if not t.get('pick'):
        sys.exit(f"레인 좌표 없음: {t['type']}/{t['color']}")
    if t['height_mm'] - a.depth < MIN_TIP_ABOVE_BOTTOM:
        sys.exit(f"중단: 손가락 끝이 바닥에서 {t['height_mm'] - a.depth:.1f} mm → 방향 바꾸기 자리 바닥에 닿음 (--depth 줄이기)")
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))
    C_plan = t['place'][5]
    C = wrap180(C_plan - a.rot)        # 손목을 rot 돌려 다시 잡았으므로, 같은 방향으로 놓으려면 툴 C 를 rot 만큼 반대로
    print(f"지붕 {t['color']} 레인 {t['lane']} → 판 ({t['place'][0]:.2f}, {t['place'][1]:.2f}) · {'드라이런' if a.dry else '실제 로봇'}")
    print(f"툴 C: 계획 {C_plan:.2f} (옆면 잡기) → 다시 잡은 뒤 {C:.2f} (앞뒤 잡기, 손목 {a.rot:+g}°)")
    print(f"다시 잡는 깊이 {a.depth} (손가락 끝이 바닥에서 {t['height_mm'] - a.depth:.1f} mm) · 돌기 위 얹기 간격 {a.gap} · "
          f"평평한 면(받쳐진 칸만) {'→'.join(f'{f:g}' for f in FLAT_STEPS)} N · 오프셋 dx={dx:+.2f} dy={dy:+.2f}")
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 레인 블록, 방향 바꾸기 자리·판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, dx=dx, dy=dy, roof_press=0.0)
    no_pause = a.dry or not a.step
    pause = (lambda m: None) if no_pause else (lambda m: input(f'\n▶ {m} (Enter, Ctrl+C 중단) '))
    try:
        pause('0단계: 판 높이 측정')
        b.calibrate(t)
        pause('1단계: 레인에서 옆면 잡기')
        b.pick_lane(t)
        g = regrasp_90(b, t, a.rot, a.depth, pause)
        pause('4단계: 판 돌기 위에 얹고 그리퍼 열기')
        place_on_studs(b, t, C, g, a.gap, a.mid_depth, a.seat, pause)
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
