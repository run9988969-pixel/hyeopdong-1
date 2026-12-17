#!/usr/bin/env python3
"""지붕 3색 무작위 배치 시험 (2026-12-15)

빨강·파랑·노랑 지붕 3개를 판 위 무작위 자리(1층, 서로 떨어지게)에 놓습니다.
  - 2개: 정상 (레인에서 옆면 잡은 그대로 판에 놓기)
  - 1개: 90° 돌려 잡기 (방향 바꾸기 자리에서 손목 90° 돌려 앞뒤 다시 잡기 → 판에 놓기)
판에 놓는 방법은 셋 다 test_roof_regrasp.py 와 같음:
  흔들며 살짝 꽂기 → ① 집어서 누르기 → ② 평평한 면 누르기 → ③ 집어서 누르기(최종 확인)

예)  python3 robot/test_roof_three.py --dry              # 자리 뽑고 동작만 출력
     python3 robot/test_roof_three.py --seed 7           # 같은 배치 다시
     python3 robot/test_roof_three.py --rotated yellow   # 노랑을 90° 돌려 잡기

뽑은 배치는 examples/three-roof-last.json 으로 저장 (게임에서 열어 볼 수 있음).
자리 범위·간격은 가정값 (도달 범위 실측 전): 블록 왼쪽 아래 칸 x, y ∈ [--min, --max], 블록끼리 --clear 칸 이상.
"""
import argparse
import json
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_run import apply_place_map, apply_lane_off, path_check, ROOT, Abort, DryRobot, DsrRobot, Builder, convert, validate, wrap180  # noqa: E402
from test_roof_regrasp import (regrasp_90, place_on_studs, SEAT_PUSH, MIN_TIP_ABOVE_BOTTOM,  # noqa: E402
                               FLAT_PRESS, MID_PRESS_STEPS)

COLORS = ['red', 'blue', 'yellow']
KO = {'red': '빨강', 'blue': '파랑', 'yellow': '노랑'}
OUT_JSON = ROOT / 'examples/three-roof-last.json'


def pick_spots(rng, n, lo, hi, clear, tries=2000):
    """2×2 블록 n개의 왼쪽 아래 칸 (x, y). 블록 사이 빈 칸이 clear 이상 (그리퍼 손가락 자리)."""
    need = 2 + clear
    for _ in range(tries):
        spots = []
        while len(spots) < n:
            for _ in range(200):
                x, y = rng.randint(lo, hi), rng.randint(lo, hi)
                if all(abs(x - a) >= need or abs(y - b) >= need for a, b in spots):
                    spots.append((x, y))
                    break
            else:
                break
        if len(spots) == n:
            return spots
    sys.exit(f'범위 [{lo}, {hi}] 에 간격 {clear} 칸으로 {n}개를 못 놓음 → --min/--max/--clear 조정')


def make_game_json(spots, colors):
    blocks = []
    for i, ((x, y), c) in enumerate(zip(spots, colors), 1):
        blocks.append({'order': i, 'id': i, 'type': 'slope', 'color': c, 'x': x, 'y': y, 'layer': 1,
                       'base_mm': 0, 'rotation': 0, 'grip': 'x',
                       'press': [[x, y], [x, y + 1], [x + 1, y], [x + 1, y + 1]]})
    return {'version': 1, 'robot_ready': True, 'ungrippable': [], 'violations': [],
            'board': {'cols': 24, 'rows': 24, 'pitch_mm': 15.95, 'layer_mm': 19, 'max_layer': 7, 'max_top_mm': 133},
            'blocks': blocks}


def main():
    ap = argparse.ArgumentParser(description='지붕 3색 무작위 자리: 정상 2개 + 90° 돌려 잡기 1개')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--seed', type=int, help='무작위 씨앗 (같은 값이면 같은 배치)')
    ap.add_argument('--rotated', choices=COLORS, help='90° 돌려 잡을 색 (기본: 무작위)')
    ap.add_argument('--min', type=int, default=4, help='자리 범위: 블록 왼쪽 아래 칸 최소 (기본 4, 가정)')
    ap.add_argument('--max', type=int, default=18, help='자리 범위: 블록 왼쪽 아래 칸 최대 (기본 18, 가정)')
    ap.add_argument('--clear', type=int, default=2, help='블록 사이 빈 칸 수 (기본 2 = 게임 그리퍼 규칙)')
    ap.add_argument('--rot', type=float, default=90.0, help='돌려 잡기 손목 각도 (test_roof_regrasp 와 같음)')
    ap.add_argument('--depth', type=float, default=30.0, help='돌려 잡을 때 깊이 (test_roof_regrasp 와 같음)')
    ap.add_argument('--mid-depth', type=float, default=13.5, help='집어서 누르기 깊이')
    ap.add_argument('--seat', type=float, default=SEAT_PUSH, help='흔들며 살짝 꽂는 힘 N')
    ap.add_argument('--gap', type=float, default=0.5, help='흔들기 시작: 블록 바닥 − 돌기 윗면 mm')
    ap.add_argument('--dx', type=float)
    ap.add_argument('--dy', type=float)
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    a = ap.parse_args()

    seed = a.seed if a.seed is not None else random.randrange(1000)
    rng = random.Random(seed)
    colors = COLORS[:]
    rng.shuffle(colors)                                   # 놓는 순서
    rotated = a.rotated or rng.choice(COLORS)
    spots = pick_spots(rng, 3, a.min, a.max, a.clear)
    data = make_game_json(spots, colors)
    OUT_JSON.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding='utf-8')

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('배치 문제:\n  ' + '\n  '.join(errs))
    tasks, _, _ = convert(data, cfg)
    apply_place_map(tasks, cfg)
    apply_lane_off(tasks, cfg, skip={t['order'] for t in tasks if t['color'] == rotated})
    for t in tasks:
        if not t.get('pick'):
            sys.exit(f"레인 좌표 없음: slope/{t['color']}")
    if tasks[0]['height_mm'] - a.depth < MIN_TIP_ABOVE_BOTTOM:
        sys.exit('--depth 가 너무 깊음 (방향 바꾸기 자리 바닥에 손가락이 닿음)')
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))

    print(f"지붕 3색 무작위 배치 (seed {seed}) · {'드라이런' if a.dry else '실제 로봇'} · 저장 {OUT_JSON.relative_to(ROOT)}")
    for t, (x, y) in zip(tasks, spots):
        how = f'90° 돌려 잡기 (손목 {a.rot:+g}°, 깊이 {a.depth})' if t['color'] == rotated else '정상 (옆면 잡은 그대로)'
        print(f"  {t['order']}. {KO[t['color']]:2} 레인 {t['lane']} → 칸 ({x}, {y}) 사용자 ({t['place'][0]:.2f}, {t['place'][1]:.2f}) · {how}")
    print(f"  놓기: 흔들며 꽂기 {a.seat:g} N → ① 집어서 {MID_PRESS_STEPS[0]:g} N → ② 평평한 면 {FLAT_PRESS:g} N → "
          f"③ 집어서 {'→'.join(f'{f:g}' for f in MID_PRESS_STEPS)} N · 오프셋 dx={dx:+.2f} dy={dy:+.2f}")
    if not path_check(tasks, cfg):
        sys.exit('경로 검사 실패 → --seed 를 바꿔 다시')
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 레인 3곳의 지붕, 방향 바꾸기 자리·판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=False, dx=dx, dy=dy, roof_press=0.0)
    nop = lambda m: None  # noqa: E731
    done = []
    try:
        b.calibrate(tasks[0])
        for t in tasks:
            rb.log(f"===== {t['order']}/3 {KO[t['color']]} 지붕 ({'90° 돌려 잡기' if t['color'] == rotated else '정상'}) =====")
            b.pick_lane(t)
            if t['color'] == rotated:
                g = regrasp_90(b, t, a.rot, a.depth, nop)
                C = wrap180(t['place'][5] - a.rot)
            else:
                g, C = b.g, t['place'][5]
            place_on_studs(b, t, C, g, a.gap, a.mid_depth, a.seat, nop)
            b.mark_placed(t)
            done.append(KO[t['color']])
        rb.log('시험 끝: 세 지붕의 위치·높은 쪽 방향, 낮은 쪽이 판에 붙었는지 확인')
    except Abort as e:
        print(f"중단: {e}  (끝낸 것: {', '.join(done) or '없음'})")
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
