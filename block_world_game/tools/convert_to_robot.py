#!/usr/bin/env python3
"""게임 JSON → 로봇 작업 목록 변환기 (계산만 함. 로봇을 움직이지 않음)

사용:
  python3 tools/convert_to_robot.py examples/sample-house.json
  python3 tools/convert_to_robot.py 작품.json -c tools/robot_config.json -o 작업목록.json

- robot_ready 가 false 이거나 블록 정보가 모자라면 작업 목록을 만들지 않고 종료 코드 2.
- 좌표는 사용자 좌표계(ID 101, ③ 원점) mm. z=0 은 ③에서 1층 블록을 잡는 TCP 높이, 판 윗면은 plate_top_z(-3.26).
- 레인 좌표(pick)가 null 이면 집기 자세는 '미정'으로 두고 나머지는 계산한다.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def dims(b):
    if b['type'] == '3x2':
        return (2, 3) if b['rotation'] == 90 else (3, 2)
    return (2, 2)


def stud_cells(b):
    """지붕의 돌기 2칸 (게임 칸). rot 0:+y, 90:+x, 180:-y, 270:-x 쪽이 높음"""
    x, y, r = b['x'], b['y'], b['rotation']
    return {0: [(x, y + 1), (x + 1, y + 1)], 180: [(x, y), (x + 1, y)],
            90: [(x + 1, y), (x + 1, y + 1)], 270: [(x, y), (x, y + 1)]}[r]


def footprint(b):
    """블록이 덮는 게임 칸"""
    w, d = dims(b)
    return [(b['x'] + i, b['y'] + j) for i in range(w) for j in range(d)]


SUPPORT_TOL = 1.0   # 아래 블록 윗면과 이 블록 바닥 높이 차가 이 안이면 받침 (mm)


def support_cells(b, tops):
    """설계도로 계산한 받침 칸: 바로 아래 블록 윗면(지붕은 높은 쪽 돌기 줄만)이 이 블록 바닥과 맞닿는 칸.
    tops = {칸: [(먼저 놓인 블록 윗면 높이(판 기준 mm), 지붕인지), ...]}. 1층(base 0)은 판이 받쳐서 모든 칸."""
    base = float(b['base_mm'])
    cells = footprint(b)
    if base < SUPPORT_TOL:
        return cells
    return [c for c in cells if any(abs(z - base) <= SUPPORT_TOL for z, _ in tops.get(c, []))]


def on_roof(b, tops):
    """받침 칸 중 하나라도 지붕(돌기 한 줄)이 받치면 True — 받침이 약한 블록"""
    base = float(b['base_mm'])
    return base >= SUPPORT_TOL and any(abs(z - base) <= SUPPORT_TOL and r
                                       for c in footprint(b) for z, r in tops.get(c, []))


class Frame:
    """게임 칸 좌표(연속값) → 사용자 좌표계 mm"""

    def __init__(self, cfg):
        uf = cfg['user_frame']
        self.P = cfg['pitch_mm']
        self.ox, self.oy = uf['origin_cell']
        self.flip = uf['flip_y']

    def xy(self, gx, gy):
        # 원점 블록(2×2) 중심 = 게임 (ox+1, oy+1)
        X = (gx - (self.ox + 1)) * self.P
        Y = ((self.oy + 1) - gy if self.flip else gy - (self.oy + 1)) * self.P
        return round(X, 2), round(Y, 2)

    def side(self, game_side):
        """게임 방향(+x/-x/+y/-y) → 로봇 방향(+X/-X/+Y/-Y)"""
        s, ax = game_side[0], game_side[1]
        if ax == 'y' and self.flip:
            s = '-' if s == '+' else '+'
        return s + ax.upper()


def short_3x2(b):
    """3×2 를 짧은 면으로 잡는 블록인지 (12/16 게임 grip_face, 없으면 grip 이 긴 쪽 축인지로 판단)"""
    if b.get('type') != '3x2' or b.get('grip') not in ('x', 'y'):
        return False
    return b.get('grip_face') == 'short' or b['grip'] == ('x' if b.get('rotation', 0) in (0, 180) else 'y')


def validate(data, allow_short3x2=False):
    """allow_short3x2: 3×2 짧은 면 잡기(방향 바꾸기 자리 다시 잡기)를 할 수 있는 실행기만 True (build_with_roof)"""
    errs = []
    if data.get('robot_ready') is not True:
        errs.append('robot_ready 가 true 가 아님')
        for v in data.get('violations') or []:
            errs.append(f"  블록 id {v['id']}: {', '.join(v['why'])}")
    for b in data.get('blocks', []):
        if b.get('grip') not in ('x', 'y'):
            errs.append(f"블록 id {b.get('id')}: grip 없음")
        if len(b.get('press') or []) < 2:
            errs.append(f"블록 id {b.get('id')}: 누를 칸(press)이 2칸 미만")
        if not allow_short3x2 and short_3x2(b):
            # 12/16 레일에서는 긴 면을 잡으므로 손목만 돌리면 블록이 90° 틀어져 놓임 → 다시 잡기가 있는 build_with_roof 로만
            errs.append(f"블록 id {b.get('id')}: 3×2 짧은 면 잡기 (방향 바꾸기 자리 다시 잡기) — robot/build_with_roof.py 로 실행")
        if b.get('type') not in ('2x2', '3x2', 'slope'):
            errs.append(f"블록 id {b.get('id')}: 알 수 없는 종류 {b.get('type')}")
    orders = [b.get('order') for b in data.get('blocks', [])]
    if orders != list(range(1, len(orders) + 1)):
        errs.append('order 가 1부터 빠짐없이 이어지지 않음')
    return errs


def convert(data, cfg):
    fr = Frame(cfg)
    H = cfg['block_height_mm']
    grasp = cfg['grasp_from_top_mm']
    above = cfg['approach_above_mm']
    pz = cfg['plate_top_z']
    tasks, max_top, use = [], pz, {}
    tops = {}                                    # 칸 → 놓인 블록 윗면 높이 (판 기준), 받침 계산용
    for b in sorted(data['blocks'], key=lambda b: b['order']):
        w, d = dims(b)
        h = H[b['type']]
        base = float(b['base_mm'])
        top = pz + base + h                      # 블록 윗면 (사용자 좌표계 z)
        X, Y = fr.xy(b['x'] + w / 2, b['y'] + d / 2)
        tcp_z = top - grasp                      # 놓을 때 TCP 높이 (잡은 깊이 그대로)
        # 운반 높이: 잡은 블록 바닥이 지금까지 쌓인 가장 높은 윗면보다 approach 만큼 위
        clear_z = max_top - (grasp - h) + above
        roof = b['type'] == 'slope'
        studs = set(stud_cells(b)) if roof else None
        # 12/16 누를 칸 = 설계도로 계산한 받침 칸 (밑이 비어 있는 칸은 누르지 않음). 지붕은 그중 평평한 돌기 줄만
        sup = support_cells(b, tops)
        roof_under = on_roof(b, tops)
        press_cells = [c for c in sup if not roof or c in studs]
        game_press = [tuple(c) for c in b['press'] if not roof or tuple(c) in studs]
        note = None
        if sorted(press_cells) != sorted(game_press):
            note = f"게임 press {sorted(game_press)} → 받침 계산 {sorted(press_cells)}"
        if not press_cells:                      # 계산으로 누를 곳이 없으면 게임 값 (경고)
            note = f"받침 칸 계산 0칸 → 게임 press {sorted(game_press)} 사용"
            press_cells = game_press
        for c in footprint(b):
            if not roof or c in studs:           # 지붕 경사 쪽은 받침이 아님
                tops.setdefault(c, []).append((base + h, roof))
        press = [[*fr.xy(i + 0.5, j + 0.5), round(top, 2)] for i, j in press_cells]
        key = f"{b['type']}/{b['color']}"
        lane = cfg['lanes'].get(key)
        use[key] = use.get(key, 0) + 1
        t = {
            'order': b['order'], 'id': b['id'], 'type': b['type'], 'color': b['color'],
            'lane': lane['lane'] if lane else None,
            'pick': lane['pick'] if lane else None,
            'place': [X, Y, round(tcp_z, 2), 0.0, 180.0, cfg['grip_c_deg'][b['grip']]],
            'approach_z': round(max(tcp_z + above, clear_z), 2),
            'travel_z_min': round(clear_z, 2),
            'block_top_z': round(top, 2),
            'base_mm': base,
            'size_cells': [w, d],
            'height_mm': h,
            'grip': b['grip'],
            'press': press,
            'support': [len(sup), len(footprint(b))],   # 받침 칸 / 전체 칸
            'on_roof': roof_under,                       # 지붕 위에 올라감 (받침이 돌기 한 줄씩)
        }
        if note:
            t['press_note'] = note
        if roof:
            hs = {0: '+y', 90: '+x', 180: '-y', 270: '-x'}[b['rotation']]
            t['roof_high_side'] = fr.side(hs)
        tasks.append(t)
        max_top = max(max_top, top)
    return tasks, use, max_top


def main():
    ap = argparse.ArgumentParser(description='게임 JSON → 로봇 작업 목록 (계산만)')
    ap.add_argument('input')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('-o', '--output')
    a = ap.parse_args()
    data = json.loads(Path(a.input).read_text(encoding='utf-8'))
    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))

    errs = validate(data)
    if errs:
        print('작업 목록을 만들지 않았어요:')
        print('\n'.join('  ' + e for e in errs))
        sys.exit(2)

    tasks, use, max_top = convert(data, cfg)
    print(f"블록 {len(tasks)}개 · 최고 윗면 z={max_top:.2f} (판 윗면 {cfg['plate_top_z']}) · 사용자 좌표계 {cfg['user_frame']['id']}")
    print(f"{'순서':>3} {'종류':6} {'색':6} {'레인':>3} {'놓기 X':>8} {'Y':>8} {'Z':>7} {'C':>6} {'접근Z':>7} {'누름':>3}  비고")
    for t in tasks:
        X, Y, Z, _, _, C = t['place']
        note = []
        if t['pick'] is None:
            note.append('집기 미정')
        if 'roof_high_side' in t:
            note.append('지붕 높은 쪽 ' + t['roof_high_side'])
        print(f"{t['order']:>3} {t['type']:6} {t['color']:6} {str(t['lane']):>3} {X:8.2f} {Y:8.2f} {Z:7.2f} {C:6.1f} {t['approach_z']:7.2f} {len(t['press']):>3}  {', '.join(note)}")
    print('\n레인별 필요 개수:')
    for k, n in sorted(use.items()):
        lane = cfg['lanes'].get(k) or {}
        cap = lane.get('capacity')
        warn = '' if cap is None or n <= cap else f'  ⚠ 용량 {cap}개 초과 (조립 중 보충 필요)'
        print(f"  레인 {lane.get('lane', '?')} {k}: {n}개" + ('' if cap is not None else ' (용량 미정)') + warn)
    missing = sorted({k for k in use if (cfg['lanes'].get(k) or {}).get('pick') is None})
    if missing:
        print('\n집기 좌표가 아직 없는 레인: ' + ', '.join(missing))
    if a.output:
        out = {'source': Path(a.input).name, 'user_frame': cfg['user_frame']['id'],
               'note': '계산 결과. 실기 전에 좌표 방향(flip_y), 높이, 지붕 방향을 확인할 것', 'tasks': tasks}
        Path(a.output).write_text(json.dumps(out, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        print(f'\n저장: {a.output}')


if __name__ == '__main__':
    main()
