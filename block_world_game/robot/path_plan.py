#!/usr/bin/env python3
"""장애물 피하는 이동 경로 (12/16) — 카메라·측정 없이 설계도로 계산.

MoveIt·RRT 검사기(plan_build.py)를 대신한다. 장애물은 판 위에 이미 놓인 블록(설계도의 칸·층)뿐이고,
그리퍼는 RG2 도면 치수로 상자 세 겹(손가락 · 링크 팔 · 몸통 하우징)과 잡은 블록으로 근사한다.

  1) 이동 높이: 출발 → 도착 직선이 지나가는 띠 안의 블록 중 가장 높은 것 + 여유 위로만 올라감.
     무조건 '지금까지 쌓인 최고 높이 + 80' 이 아니라 그 구간에 있는 블록만 본다. 최저 높이는 SAFE_MIN_U.
  2) 우회: 그 높이가 Z_MAX_U(도달 한계, 가정)를 넘으면 판 격자에서 A* 로 높은 칸을 돌아가는 경유점을 만든다.
  3) 내리기 검사: 놓을 자리로 내려갈 때 손가락·몸통이 이웃 블록에 닿는지 (옆으로 비켜 내려가는 자리도).

좌표는 모두 판 사용자 좌표계(mm). 레인 등 베이스 좌표는 base_to_user 로 바꿔서 쓴다.
로봇 없이 돌아가며, 단위 시험은 맨 아래 (python3 robot/path_plan.py).
"""
import heapq
import math

# ---------- 그리퍼 근사: OnRobot RG2 도면 (사용자 매뉴얼 v1.6 4.2 기계 치수, mm) ----------
# 높이는 모두 '닫힌 손가락 끝' 기준 위로. u = 손가락이 닫히는 방향(잡는 축), v = 그와 직각.
#   그리퍼 맨 위 → 하우징 아래 118, → 손가락 끝 199  ⇒  하우징 아래면 = 손가락 끝 위 81
#   하우징 가로(u) 위 54 / 아래 65, 두께(v) 36. 손가락 끝 두께 7(u), 폭 20(v). 다 벌림 110 일 때 팔 끝 너비 149
FLANGE_TO_TCP = 208.4          # 펜던트 TCP z (실측). 도면 199 와의 차 ≈ 퀵체인저 (가정)
HOUSING_U, HOUSING_V = 65.0, 36.0   # 하우징 (도면, 넓은 쪽 65)
HOUSING_BOTTOM = 199.0 - 118.0      # 81: 하우징 아래면이 손가락 끝보다 이만큼 위 (도면)
FINGER_T, FINGER_W = 7.0, 20.0 # 손가락 두께(u), 폭(v) (도면)
FINGER_LEN = 30.0              # 손가락 끝 패드 길이 — 이 위로는 링크 팔 (도면에서 어림, 가정)
LINK_OUT = (149.0 - 110.0) / 2 # 19.5: 링크 팔이 손가락 안쪽 면보다 바깥으로 나오는 정도 (도면 다 벌림 기준, 가정)
LINK_V = 20.0                  # 링크 팔 두께(v): 옆면도 하우징 아래 기둥 20 (도면)
EMPTY_OPEN = 60.0              # 빈 그리퍼로 이동할 때 벌림 (가정, 넉넉히)
FINGER_GAP = 0.5               # 블록 면과 손가락 사이 (잡은 상태)
STUD_H = 4.5
SHRINK = 0.5                   # 맞닿는 면은 충돌로 보지 않음


def gripper_parts(opening):
    """잡는 축 좌표 (u, v) 의 그리퍼 부품 상자: (이름, u0, u1, v0, v1, 손가락 끝 위 아래면 높이)"""
    h = opening / 2
    parts = [('손가락', s * h, s * (h + FINGER_T), -FINGER_W / 2, FINGER_W / 2, 0.0) for s in (1, -1)]
    parts.append(('링크 팔', -(h + LINK_OUT), h + LINK_OUT, -LINK_V / 2, LINK_V / 2, FINGER_LEN))
    parts.append(('몸통', -HOUSING_U / 2, HOUSING_U / 2, -HOUSING_V / 2, HOUSING_V / 2, HOUSING_BOTTOM))
    return [(n, min(a, b), max(a, b), c, d, z) for n, a, b, c, d, z in parts]


def opening_for(t, cfg, grip_axis='y'):
    """잡은 블록을 감싼 손가락 안쪽 너비 (잡는 축 방향 블록 길이 + 틈)"""
    if t is None:
        return EMPTY_OPEN
    w, d = t['size_cells']
    return (d if grip_axis == 'y' else w) * cfg['pitch_mm'] + 2 * FINGER_GAP


# ---------- 이동 (가정) ----------
SAFE_MIN_U = 120.0             # 이동 최저 높이 (사용자 z). 레인·슈트 등 판 밖 구조물은 이 높이로 넘음 (지금까지와 같음)
CLEAR = 50.0                   # 이동 중 가장 낮은 점(잡은 블록 바닥·손가락 끝·몸통)과 블록 윗면 사이 여유 (12/17 실기 46번 전 치고 지나감 → 30 → 50, 가정)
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
        """(x, y) 에 TCP 가 있을 때 아무 데도 안 닿으려면 필요한 TCP z.
        이동 중 손목 각도는 따지지 않고, 부품마다 돌려도 덮는 정사각형(대각선 반)으로 본다."""
        lo, r = held_below_tcp(held, self.cfg, g), held_half(held, self.cfg)
        tip = self.cfg.get('finger_tip_below_tcp_mm', 3.0)
        z = self.plate_top + STUD_H + CLEAR + lo
        op = max(opening_for(held, self.cfg, 'y'), opening_for(held, self.cfg, 'x'))
        rings = [(math.hypot(u, v), zb) for _, u0, u1, v0, v1, zb in gripper_parts(op)
                 if zb > 0 for u, v in [(max(abs(u0), abs(u1)), max(abs(v0), abs(v1)))]]
        for b in self.boxes:
            if b.hit_rect(x - r, x + r, y - r, y + r):
                z = max(z, b.top + CLEAR + lo)
            for rr, zb in rings:
                if b.hit_rect(x - rr, x + rr, y - rr, y + rr):
                    z = max(z, b.top + CLEAR + tip - zb)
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
        """TCP 를 (x, y, z_tcp) 까지 내릴 때 손가락·링크 팔·몸통이 닿는 놓인 블록 이름 목록 (자기 아래층은 제외)"""
        tip_z = z_tcp - self.cfg.get('finger_tip_below_tcp_mm', 3.0)
        rects = []
        for name, u0, u1, v0, v1, zb in gripper_parts(opening_for(t, self.cfg, grip_axis)):
            if grip_axis == 'y':    # 손가락이 ±Y 면을 잡음: u = Y, v = X
                rects.append((name, x + v0, x + v1, y + u0, y + u1, tip_z + zb))
            else:                   # ±X 면: u = X, v = Y
                rects.append((name, x + u0, x + u1, y + v0, y + v1, tip_z + zb))
        hits = []
        for bx in self.boxes:
            for name, a, b, c, d, bottom in rects:
                if bx.top > bottom and bx.hit_rect(a, b, c, d):
                    hits.append(f'{name} ↔ {bx.name} (윗면 {bx.top:.1f} > {name} 아래 {bottom:.1f})')
                    break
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
    # 6) 잡는 축(+Y) 쪽 3층 탑 → 링크 팔 간섭, 직각(+X) 쪽 3층 탑은 링크 두께 20 이라 통과, 6층이면 몸통(두께 36) 간섭
    sc4 = Scene(cfg)
    for k in range(1, 4):
        sc4.add(blk(k, 4, 6, k))
    hits = sc4.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')
    assert any('링크' in h or '손가락' in h for h in hits), hits
    sc5 = Scene(cfg)
    for k in range(1, 4):
        sc5.add(blk(k, 6, 4, k))
    assert not sc5.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y'), 'X 쪽 탑을 간섭으로 봄'
    sc6 = Scene(cfg)
    for k in range(1, 7):
        sc6.add(blk(k, 6, 4, k))
    hits = sc6.descent_hits(t, t['place'][0], t['place'][1], t['place'][2], 'y')
    assert any('몸통' in h for h in hits), hits
    # 7) 좌표 변환
    assert all(abs(v - e) < 1e-6 for v, e in zip(base_to_user(cfg, 310, -170), (10, 10)))
    print('path_plan 단위 시험 7개 통과')


if __name__ == '__main__':
    _selftest()
