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
  4. 판 돌기 위에 얹기: 툴 C 를 원래 계획 C − --rot 로 (블록 방향은 그대로). 블록 바닥이 돌기 윗면 + --gap 높이에서
     잡은 채로 --seat N 힘 제어로 내려가 돌기에 닿고 살짝 꽂은 뒤 그리퍼를 엶 (12/15 추가, 떨어뜨리지 않게).
     예전 설명: 블록 바닥이 돌기 윗면 + --gap 까지만
     내려가 그리퍼를 엶 (흔들기 없음, 손가락 끝은 돌기보다 1 mm 위)
  5. 평평한 면 누르기: 닫은 손가락으로 돌기 줄 칸을 25 N 으로 한 번씩 눌러 높은 쪽 끼우기
  6. 중간 높이 잡고 누르기: 윗면 − --mid-depth(13.5) 에서 앞뒤(뒷면 + 경사면)를 잡고 25 → 30 → 35 N.
     가운데 TCP 높이로 끝까지 끼워졌는지 확인 (낮은 쪽이 들리면 가운데가 높게 나옴)

예)  python3 robot/test_roof_regrasp.py --dry
     python3 robot/test_roof_regrasp.py
     python3 robot/test_roof_regrasp.py --depth 27.5 --step
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import (ROOT, Abort, DryRobot, DsrRobot, Builder, convert, validate,   # noqa: E402
                       vertical_abc, wrap180, STUD_H, V_FAST, V_SLOW, V_CREEP,
                       LANE_PUSH, LANE_TH, LANE_ABOVE, LANE_LIFT, MIN_TRAVEL, PRESS_LIFT,
                       PRESS_HOLD, TOL_UP, TOL_DOWN)

DEFAULT_JSON = ROOT / 'examples/one-roof-red.json'
PUT_PUSH, PUT_TH = 8.0, 6.0        # 자리에 내려놓을 때 힘 (잡은 채로 바닥에 닿는 것 감지)
PUT_START = 15.0                   # 예상 바닥 접촉 + 이만큼에서 힘 제어 시작
MIN_TIP_ABOVE_BOTTOM = -3.0       # 손가락 끝 − 지붕 바닥 (가정 높이 28.5 기준). 12/15 28.0 에서도 놓쳐서 30.0 → 가정 높이로는 바닥보다 1.5 아래지만 실제로 들어감. 3 mm 넘게 아래면 막음
STUD_CLEAR = 1.0                   # 판에 얹을 때 손가락 끝이 옆 칸 돌기 윗면보다 이만큼은 위
FLAT_PRESS = 25.0                  # 5단계: 평평한 면(돌기 줄)을 한 번 눌러 높은 쪽 끼우기
MID_PRESS_STEPS = [25.0, 30.0, 35.0]   # 6단계: 중간 높이에서 앞뒤 잡고 누르는 힘
SEAT_PUSH = 12.0                   # 4단계: 잡은 채로 힘 제어로 내려가 돌기에 살짝 꽂는 힘 (12/15 떨어뜨리는 문제)
SEAT_MAX_DOWN = 8.0                # 얹는 높이에서 이만큼 넘게 내려가면 중단 (블록이 빠졌거나 미끄러짐)
MID_SLIP = 2.0                     # 6단계: 목표보다 이만큼 더 내려가면 손가락이 미끄러진 것


def place_on_studs(b, t, C, g, gap, mid_depth, seat=SEAT_PUSH, pause=lambda m: None):
    """낮게 잡은 지붕을 판 돌기 위에 얹고 → 평평한 면을 눌러 높은 쪽을 끼우고 →
    중간 높이에서 앞뒤(뒷면 벽 + 경사면)를 잡은 채로 눌러 낮은 쪽까지 끼움 (12/15 A 방법).
    평평한 면만 누르면 낮은 쪽이 들린 채 남음 → 가운데를 잡고 누르면 경사 쪽 손가락이 쐐기처럼 낮은 쪽을 밀어 넣음."""
    rb = b.rb
    X, Y = t['place'][0] + b.dx, t['place'][1] + b.dy
    h = t['height_mm']
    plate = (b.contact0 - STUD_H - b.tip) if b.contact0 is not None else b.cfg['plate_top_z']
    floor = plate + t['base_mm']                  # 블록이 놓일 면 (1층이면 판 윗면)
    stud_top = floor + STUD_H                     # 아래 돌기 윗면
    gap = max(gap, STUD_CLEAR + b.tip - (h - g))  # 손가락 끝이 블록 바닥보다 아래면 그만큼 더 높이 얹음
    bottom = stud_top + gap                       # 얹을 때 블록 바닥 높이
    Z = bottom + (h - g)                          # 그때 TCP (= 손가락 끝)
    tip_clear = Z - b.tip - stud_top
    rb.log(f'판 돌기 위에 얹기: 돌기 윗면 {stud_top:.2f}, 블록 바닥 {bottom:.2f}, TCP z={Z:.2f} '
           f'(손가락 끝이 돌기보다 {tip_clear:.2f} mm 위)')
    if tip_clear < STUD_CLEAR - 1e-6:
        raise Abort(f'손가락 끝이 돌기보다 {tip_clear:.2f} mm 위뿐 (최소 {STUD_CLEAR}) → --gap 늘리기')
    su = b.safe_u()
    above = bottom + h + STUD_H + b.tip + 10.0    # 얹힌 블록 돌기 위 10 mm (손가락을 여닫는 높이)
    rb.move([X, Y, su, 0, 180, C], 'user', V_FAST, '놓을 자리 위')
    rb.move([X, Y, Z + 40.0, 0, 180, C], 'user', V_SLOW, '접근')
    rb.move([X, Y, Z + 6.0, 0, 180, C], 'user', V_SLOW)
    rb.move([X, Y, Z, 0, 180, C], 'user', V_CREEP, '돌기 위에 얹는 높이 (힘 제어 시작)')
    if seat > 0:
        # 위에서 놓으면 떨어뜨리게 되므로, 잡은 채로 힘 제어로 내려가 돌기에 닿고 살짝 꽂은 뒤 놓음
        # (손가락이 먼저 돌기에 닿아도 힘 제어라 seat N 에서 멈춤)
        zs = rb.force_down('user', seat, seat * 0.75, 0.5, label=f'잡은 채로 살짝 꽂기 {seat:g} N',
                           min_travel=0.3)
        if zs is not None:
            down = Z - zs
            rb.log(f'살짝 꽂기: z {Z:.2f} → {zs:.2f} ({down:.2f} mm 내려감, 블록 바닥 약 {bottom - down:.2f}, '
                   f'돌기 윗면 {stud_top:.2f} 기준 {bottom - down - stud_top:+.2f})')
            if down > SEAT_MAX_DOWN:
                rb.release()
                rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW)
                raise Abort(f'살짝 꽂기에서 {down:.1f} mm 내려감 (> {SEAT_MAX_DOWN}) → 블록이 손가락에서 빠졌는지 확인')
    rb.release()
    rb.move([X, Y, above, 0, 180, C], 'user', V_CREEP, '물러나기 (블록 위로)')

    # 5단계: 닫은 손가락으로 돌기 줄(평평한 면)을 한 번 눌러 높은 쪽부터 끼움. 여기서는 실패해도 다음 단계로
    pause('5단계: 평평한 면 눌러 높은 쪽 끼우기')
    exp = (b.contact0 + t['base_mm'] + h) if b.contact0 is not None else None     # 끼워졌을 때 돌기 윗면 접촉
    rb.grip()
    tops = []
    for i, (px, py, top) in enumerate(t['press']):
        px, py = px + b.dx, py + b.dy
        start = top + STUD_H + b.tip + gap + 10.0     # 아직 덜 끼워져 gap 만큼 높음
        rb.move([px, py, start, 0, 180, C], 'user', V_SLOW, f'평평한 면 칸 {i + 1}')
        f = FLAT_PRESS
        z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'평평한 면 누르기 {f} N')
        if z is not None:
            tops.append(z)
            rb.log(f'평평한 면 칸 {i + 1}: {f} N z={z:.2f}' + (f' (끼웠을 때 {exp:.2f}, 차이 {z - exp:+.2f})' if exp is not None else ''))
        rb.move([px, py, start, 0, 180, C], 'user', V_SLOW)

    # 6단계: 중간 높이에서 앞뒤를 잡고 눌러 낮은 쪽까지 끼움
    pause(f'6단계: 윗면 − {mid_depth} 높이에서 앞뒤(뒷면 + 경사면) 잡고 눌러 끼우기')
    body_top = (max(tops) - STUD_H - b.tip) if tops else (stud_top - STUD_H + h)   # 지금 높은 쪽 몸통 윗면 (잰 값)
    gz = body_top - mid_depth                     # 중간 높이 잡는 TCP
    exp_mid = (floor + h - mid_depth)             # 끝까지 끼워졌을 때 그 TCP
    rb.log(f'중간 높이 잡기: 몸통 윗면 {body_top:.2f} − {mid_depth} → TCP z={gz:.2f} '
           f'(끝까지 끼우면 {exp_mid:.2f}, 손가락 끝이 블록 바닥에서 {h - mid_depth:.1f} mm)')
    rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW, '가운데 위')
    rb.release()
    rb.move([X, Y, gz, 0, 180, C], 'user', V_CREEP, '중간 높이')
    rb.grip()
    ok = False
    for f in MID_PRESS_STEPS:
        z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'잡은 채로 누르기 {f} N')
        if z is None:
            ok = True
            break
        d = z - exp_mid
        if d < -MID_SLIP:
            rb.release()
            rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW)
            raise Abort(f'잡은 채로 누르기 {f} N: 목표보다 {-d:.2f} mm 더 내려감 → 손가락이 블록에서 미끄러짐 (--mid-depth 조정)')
        if d <= TOL_UP:
            rb.log(f'끼움 확인 (가운데): {f} N z={z:.2f} (목표 {exp_mid:.2f}, 차이 {d:+.2f})')
            ok = True
            break
        rb.log(f'{f} N 부족: z={z:.2f} 목표 {exp_mid:.2f} (차이 {d:+.2f}, 낮은 쪽이 아직 들림)')
    rb.release()
    rb.move([X, Y, above, 0, 180, C], 'user', V_SLOW, '물러나기')
    rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
    if not ok:
        raise Abort(f'{MID_PRESS_STEPS[-1]:g} N 에도 가운데 높이가 목표보다 높음 → 낮은 쪽이 덜 꽂힘')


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
          f"평평한 면 {FLAT_PRESS:g} N → 중간 높이({a.mid_depth}) 잡고 {'→'.join(f'{f:g}' for f in MID_PRESS_STEPS)} N · 오프셋 dx={dx:+.2f} dy={dy:+.2f}")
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
