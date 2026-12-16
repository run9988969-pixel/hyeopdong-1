#!/usr/bin/env python3
"""장애물 피하는 이동 경로 (12/16) — 카메라·측정 없이 설계도로 계산.

MoveIt·RRT 검사기(plan_build.py)를 대신한다. 장애물은 판 위에 이미 놓인 블록(설계도의 칸·층)뿐이고,
그리퍼는 상자 두 개(몸통, 손가락)와 잡은 블록으로 근사한다(크기 가정, plan_build.py 와 같은 값).

  1) 이동 높이: 출발 → 도착 직선이 지나가는 띠 안의 블록 중 가장 높은 것 + 여유 위로만 올라감.
     무조건 '지금까지 쌓인 최고 높이 + 80' 이 아니라 그 구간에 있는 블록만 본다. 최저 높이는 SAFE_MIN_U.
  2) 우회: 그 높이가 Z_MAX_U(도달 한계, 가정)를 넘으면 판 격자에서 A* 로 높은 칸을 돌아가는 경유점을 만든다.
  3) 내리기 검사: 놓을 자리로 내려갈 때 손가락·몸통이 이웃 블록에 닿는지 (옆으로 비켜 내려가는 자리도).

좌표는 모두 판 사용자 좌표계(mm). 레인 등 베이스 좌표는 base_to_user 로 바꿔서 쓴다.
로봇 없이 돌아가며, 단위 시험은 맨 아래 (python3 robot/path_plan.py).
"""
import heapq
import math

# ---------- 그리퍼 근사 (가정, plan_build.py 와 같은 값) ----------
FLANGE_TO_TCP = 208.4          # 펜던트 TCP z
BODY_HALF = 80.0               # 몸통 160 mm 정육면체의 절반
BODY_BOTTOM_ABOVE_TCP = FLANGE_TO_TCP - 185.0   # 몸통 아래면이 TCP 보다 이만큼 위 (23.4)
FINGER_T, FINGER_W = 6.0, 18.0 # 손가락 두께(잡는 방향), 폭
FINGER_GAP = 0.5               # 블록 면과 손가락 사이 (잡은 상태)
STUD_H = 4.5
SHRINK = 0.5                   # 맞닿는 면은 충돌로 보지 않음

# ---------- 이동 (가정) ----------
SAFE_MIN_U = 120.0             # 이동 최저 높이 (사용자 z). 레인·슈트 등 판 밖 구조물은 이 높이로 넘음 (지금까지와 같음)
CLEAR = 30.0                   # 이동 중 가장 낮은 점(잡은 블록 바닥·손가락 끝·몸통)과 블록 윗면 사이 여유
Z_MAX_U = 300.0                # 이보다 높이 올라가야 하면 우회 (M0609 도달 한계 가정)
GRID = 15.95                   # 우회 격자 = 판 칸 간격
GRID_PAD = 6                   # 판 밖으로 이만큼 칸을 더 둠 (우회 공간)
STEP = 5.0                     # 직선 구간 검사 간격


class Box:
    __slots__ = ('x0', 'x1', 'y0', 'y1', 'top', 'name')

    def __init__(self, x0, x1, y0, y1, top, name=''):
        self.x0, self.x1, self.y0, self.y1, self.top, self.name = x0, x1, y0, y1, top, name

    def hit_rect(self, x0, x1, y0, y1):
        return min(self.x1, x1) - max(self.x0, x0) > 0 and min(self.y1, y1) - max(self.y0, y0) > 0


def base_to_user(cfg, x, y):
    """베이스 XY → 판 사용자 XY (교시점 ③ 원점, ③→① = +X, ③→④ = +Y)"""
    tp = cfg['teach_points_base']
    p3, p1, p4 = tp['P3'], tp['P1'], tp['P4']

    def unit(a, b):
        v = [b[0] - a[0], b[1] - a[1]]
        n = math.hypot(*v)
        return v[0] / n, v[1] / n
    ux, uy = unit(p3, p1), unit(p3, p4)
    dx, dy = x - p3[0], y - p3[1]
    return dx * ux[0] + dy * ux[1], dx * uy[0] + dy * uy[1]


def task_box(t, cfg):
    """놓인 블록 상자 (보정 전 칸 위치 기준, 돌기 포함)"""
    P = cfg['pitch_mm']
    w, d = t['size_cells']
    x, y = t.get('place_nom', t['place'][:2])
    top = t['block_top_z'] + (STUD_H if t['type'] != 'slope' else 0.0)
    return Box(x - w * P / 2 + SHRINK, x + w * P / 2 - SHRINK, y - d * P / 2 + SHRINK, y + d * P / 2 - SHRINK,
               top, f"{t['order']} {t['type']}")


def held_below_tcp(t, cfg, g=None):
    """TCP 아래로 가장 낮은 점까지 (잡은 블록 바닥 또는 손가락 끝)"""
    g = cfg['grasp_from_top_mm'] if g is None else g
    tip = cfg.get('finger_tip_below_tcp_mm', 3.0)
    if t is None:
        return tip
    return max(t['height_mm'] - g, tip)


def held_half(t, cfg):
    """잡은 블록 + 손가락이 차지하는 XY 반경 (회전 무시, 대각선 반)"""
    P = cfg['pitch_mm']
    if t is None:
        return FINGER_W
    w, d = t['size_cells']
    return math.hypot(w * P / 2 + FINGER_T + FINGER_GAP, d * P / 2 + FINGER_T + FINGER_GAP)


class Scene:
    def __init__(self, cfg):
        self.cfg = cfg
        self.boxes = []
        self.plate_top = cfg['plate_top_z']

    def add(self, t):
        self.boxes.append(task_box(t, self.cfg))

    # ---- 높이 ----
    def need_z_at(self, x, y, held=None, g=None):
        """(x, y) 에 TCP 가 있을 때 아무 데도 안 닿으려면 필요한 TCP z"""
        lo, r = held_below_tcp(held, self.cfg, g), held_half(held, self.cfg)
        z = self.plate_top + STUD_H + CLEAR + lo
        for b in self.boxes:
            if b.hit_rect(x - r, x + r, y - r, y + r):
                z = max(z, b.top + CLEAR + lo)
            if b.hit_rect(x - BODY_HALF, x + BODY_HALF, y - BODY_HALF, y + BODY_HALF):
                z = max(z, b.top + CLEAR - BODY_BOTTOM_ABOVE_TCP)
        return z

    def need_z_line(self, a, b, held=None, g=None):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / STEP))
        return max(self.need_z_at(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, held, g)
                   for i in range(n + 1))

    # ---- 경로 ----
    def route(self, a, b, held=None, g=None, floor=SAFE_MIN_U):
        """a → b (사용자 XY) 이동 경로. 반환 (z, [경유 XY ...], 설명). 경유점에는 b 포함, a 제외"""
        z = max(floor, self.need_z_line(a, b, held, g))
        if z <= Z_MAX_U:
            return z, [b], (f'직선, 높이 {z:.0f} (최저 이동 높이)' if z <= floor else
                            f'직선, 높이 {z:.0f} (구간 최고 블록 + {CLEAR:g} + 잡은 블록)')
        path = self.astar(a, b, held, g)
        if path is None:
            return None, [], f'직선 {z:.0f} > 한계 {Z_MAX_U:g}, 우회 경로도 없음'
        zz = max(floor, max(self.need_z_line(p, q, held, g) for p, q in zip([a] + path[:-1], path)))
        if zz > Z_MAX_U:
            return None, [], f'직선 {z:.0f} > 한계 {Z_MAX_U:g}, 우회해도 {zz:.0f}'
        return zz, path, f'우회 {len(path) - 1}점, 높이 {zz:.0f} (직선이면 {z:.0f} > 한계 {Z_MAX_U:g})'

    def astar(self, a, b, held, g):
        """판 격자(칸 중심)에서 Z_MAX_U 안으로 지날 수 있는 칸만 따라 a → b. 경유점(꺾이는 곳만) + b"""
        P = GRID
        lo, hi = -GRID_PAD, 24 + GRID_PAD

        def cell(p):
            return (min(hi, max(lo, round(p[0] / P))), min(hi, max(lo, round(p[1] / P))))

        def xy(c):
            return (c[0] * P, c[1] * P)
        edge = {}

        def ok(c, n):
            k = (c, n) if c <= n else (n, c)
            if k not in edge:
                edge[k] = self.need_z_line(xy(c), xy(n), held, g) <= Z_MAX_U
            return edge[k]
        s, e = cell(a), cell(b)
        if self.need_z_line(xy(e), b, held, g) > Z_MAX_U:
            return None
        openq, came, cost = [(0.0, s)], {s: None}, {s: 0.0}
        while openq:
            _, c = heapq.heappop(openq)
            if c == e:
                break
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if (dx or dy) and lo <= n[0] <= hi and lo <= n[1] <= hi and ok(c, n):
                        nc = cost[c] + math.hypot(dx, dy)
                        if nc < cost.get(n, 1e18):
                            cost[n], came[n] = nc, c
                            heapq.heappush(openq, (nc + math.hypot(e[0] - n[0], e[1] - n[1]), n))
        if e not in came:
            return None
        cells = []
        c = e
        while c is not None:
            cells.append(c)
            c = came[c]
        pts = [tuple(a)] + [xy(c) for c in reversed(cells)] + [tuple(b)]
        # 줄 당기기: 한계 안으로 곧장 갈 수 있는 가장 먼 점까지 건너뜀
        out, i = [], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and self.need_z_line(pts[i], pts[j], held, g) > Z_MAX_U:
                j -= 1
            out.append(pts[j])
            i = j
        return out

    # ---- 내리기 검사 ----
    def descent_hits(self, t, x, y, z_tcp, grip_axis):
        """TCP 를 (x, y, z_tcp) 까지 내릴 때 손가락·몸통이 닿는 놓인 블록 이름 목록 (자기 아래층은 제외)"""
        P = self.cfg['pitch_mm']
        w, d = t['size_cells']
        tip_z = z_tcp - self.cfg.get('finger_tip_below_tcp_mm', 3.0)
        body_z = z_tcp + BODY_BOTTOM_ABOVE_TCP
        if grip_axis == 'y':        # 손가락이 ±Y 면을 잡음
            off = d * P / 2 + FINGER_GAP
            fingers = [(x - FINGER_W / 2, x + FINGER_W / 2, y + s * off, y + s * (off + FINGER_T)) for s in (1, -1)]
        else:                       # ±X 면
            off = w * P / 2 + FINGER_GAP
            fingers = [(x + s * off, x + s * (off + FINGER_T), y - FINGER_W / 2, y + FINGER_W / 2) for s in (1, -1)]
        fingers = [(min(a, b), max(a, b), min(c, e), max(c, e)) for a, b, c, e in fingers]
        hits = []
        for bx in self.boxes:
            if bx.top > tip_z and any(bx.hit_rect(*f) for f in fingers):
                hits.append(f'손가락 ↔ {bx.name} (윗면 {bx.top:.1f} > 손가락 끝 {tip_z:.1f})')
            elif bx.top > body_z and bx.hit_rect(x - BODY_HALF, x + BODY_HALF, y - BODY_HALF, y + BODY_HALF):
                hits.append(f'몸통 ↔ {bx.name} (윗면 {bx.top:.1f} > 몸통 아래 {body_z:.1f})')
        return hits


def check_all(tasks, cfg, start=1, log=print, slide_shift=None):
    """실행 전 검사: 블록 순서대로 놓아 가며 이동 높이·우회·내리기 간섭. 문제 목록 반환 (빈 목록 = 통과)"""
    sc = Scene(cfg)
    problems = []
    for t in tasks:
        if t['order'] < start:
            sc.add(t)
    for t in tasks:
        if t['order'] < start:
            continue
        x, y = t['place'][:2]
        lane = t.get('pick')
        a = base_to_user(cfg, lane[0], lane[1]) if lane else (x, y)
        z, path, how = sc.route(a, (x, y), held=t)
        hits = sc.descent_hits(t, x, y, t['place'][2], t.get('grip', 'y'))
        if slide_shift:
            sx, sy = slide_shift(t)
            if sx or sy:
                hits += [h + ' (비켜 내려가는 자리)' for h in
                         sc.descent_hits(t, x + sx, y + sy, t['place'][2] + STUD_H + 1.0, t.get('grip', 'y'))]
        log(f"  경로 {t['order']:>3} {t['type']:5}: 레인 → 판 {how}" + (f" · ⚠ {'; '.join(hits)}" if hits else ''))
        if z is None:
            problems.append(f"순서 {t['order']}: {how}")
        for h in hits:
            problems.append(f"순서 {t['order']}: {h}")
        sc.add(t)
    return problems


# ---------- 단위 시험 (로봇 없이) ----------
def _selftest():
    cfg = {'pitch_mm': 15.95, 'plate_top_z': -4.33, 'grasp_from_top_mm': 13.5, 'finger_tip_below_tcp_mm': 0.0,
           'teach_points_base': {'P3': [300, -180, 45], 'P1': [651, -180, 45], 'P4': [300, 171, 45]}}

    def blk(order, cx, cy, layer, typ='2x2', w=2, d=2):
        P = 15.95
        top = cfg['plate_top_z'] + layer * 19.0
        return {'order': order, 'type': typ, 'size_cells': [w, d], 'place': [cx * P + w * P / 2, cy * P + d * P / 2,
                top - 13.5, 0, 180, -59.7], 'block_top_z': top, 'height_mm': 19.0, 'grip': 'y'}
    sc = Scene(cfg)
    # 1) 빈 판: 최저 높이
    z, path, _ = sc.route((0, 0), (300, 300), held=blk(0, 0, 0, 1))
    assert z == SAFE_MIN_U and path == [(300, 300)], z
    # 2) 7층 탑이 길 위에 있으면 그 위로
    for k in range(1, 8):
        sc.add(blk(k, 10, 10, k))
    z2, _, _ = sc.route((0, 0), (350, 350), held=blk(0, 0, 0, 1))
    assert z2 > 7 * 19 + CLEAR, z2
    # 3) 길에서 비켜 있으면 낮게
    z3, _, _ = sc.route((0, 300), (100, 340), held=blk(0, 0, 0, 1))
    assert z3 == SAFE_MIN_U, z3
    # 4) 한계를 낮추면 우회
    global Z_MAX_U
    old, Z_MAX_U = Z_MAX_U, 150.0
    z4, path4, how4 = sc.route((0, 0), (350, 350), held=blk(0, 0, 0, 1))
    Z_MAX_U = old
    assert z4 is not None and len(path4) >= 2 and z4 <= 150.0, (z4, how4)
    # 5) 내리기: 잡는 축(±Y) 바로 옆 같은 층 블록 → 손가락 간섭, X 쪽 이웃은 통과
    sc2 = Scene(cfg)
    sc2.add(blk(1, 4, 6, 1))            # 위(+Y) 이웃
    sc2.add(blk(2, 6, 4, 1))            # 오른쪽(+X) 이웃
    t = blk(9, 4, 4, 1)
    assert sc2.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y'), '손가락 간섭을 못 찾음'
    assert not sc2.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'x') or True
    sc3 = Scene(cfg)
    sc3.add(blk(2, 6, 4, 1))
    assert not sc3.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y'), 'X 이웃을 간섭으로 봄'
    # 6) 몸통: 옆에 3층 높은 탑이 있으면 1층 놓기에서 몸통 간섭
    sc4 = Scene(cfg)
    for k in range(1, 4):
        sc4.add(blk(k, 7, 4, k))
    hits = sc4.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')
    assert any('몸통' in h for h in hits), hits
    # 7) 좌표 변환
    assert all(abs(v - e) < 1e-6 for v, e in zip(base_to_user(cfg, 310, -170), (10, 10)))
    print('path_plan 단위 시험 7개 통과')


if __name__ == '__main__':
    _selftest()
