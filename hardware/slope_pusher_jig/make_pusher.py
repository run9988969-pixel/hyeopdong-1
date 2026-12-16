"""DUPLO 경사 브릭 누름 지그 (RG2) STL 생성.

필요: pip install manifold3d trimesh numpy
실행: python3 make_pusher.py  → print/ 아래에 출력용 STL 2개 (구멍 Ø10.4, Ø12)
"""
import os

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "print")

# 경사 브릭 실측 (mm)
W = 31.9      # 바닥 한 변
H = 28.5      # 높은 쪽 윗면 높이
LOW = 9.4     # 낮은 쪽 턱 높이
TOPD = 15.9   # 윗면 평평한 폭
SH = 4.3      # 돌기 높이
P = 16.0      # 돌기 간격
C = W / 2
CL = 0.4      # 경사면과 띄우는 간격

# RG2 기본 손가락 끝: 20.2 x 29.8 (아래가 둥근 U자) → 포켓은 0.2씩 여유
PW, PD = 20.6, 1.5   # 포켓 폭 / 깊이

# 지그
T = 10.0                                   # 브릭 윗면 위 판 두께
HD = SH + 1.2                              # 돌기 구멍 깊이 5.5
HX0, HX1 = C - 12, C + 12                  # 손잡이 24 (x)
HY0, HY1 = 1.95, W - 1.95                  # 손잡이 28 (y, RG2가 쥐는 방향)
HZ0 = H + T
HZ1 = HZ0 + 33                             # 손잡이 높이 33
PZ0 = HZ0 + 2.0                            # 포켓 턱: 손가락 끝 아래 끝이 걸리는 높이
PROF = [(0, H), (TOPD, H), (W, LOW + CL), (W, H + T), (0, H + T)]   # 옆에서 본 바닥 모양
HOLES = ((10.4, 1.0, "10.4"), (12.0, 0.5, "12"))                   # 구멍 지름, 입구 모따기, 파일 이름


def ccw(p):
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(p, p[1:] + p[:1]))
    return p if a > 0 else p[::-1]


def ext_y(prof, y0, y1):
    """(x, z) 단면을 y0~y1로 밀어내기"""
    return Manifold.extrude(CrossSection([ccw(list(prof))]), y1 - y0).rotate([90, 0, 0]).translate([0, y1, 0])


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cone(cx, cy, z0, h, r0, r1):
    return Manifold.cylinder(h, r0, r1, 96).translate([cx, cy, z0])


def u_shape(xc, zb, ztop):
    """아래가 둥근 U자 (x, z)"""
    r = PW / 2
    a = np.linspace(np.pi, 2 * np.pi, 40)
    return [(xc - r, ztop)] + [(xc + r * np.cos(t), zb + r + r * np.sin(t)) for t in a] + [(xc + r, ztop)]


def pockets(xc, zb, ztop, y_lo, y_hi):
    """손잡이 양쪽 면(y_lo, y_hi)에 손가락 끝 포켓"""
    u = u_shape(xc, zb, ztop)
    return ext_y(u, y_lo - 2, y_lo + PD) + ext_y(u, y_hi - PD, y_hi + 2)


def make(hole, chamfer):
    body = ext_y(PROF, 0, W) + box(HX0, HX1, HY0, HY1, HZ0, HZ1)
    for sy in (P / 2, P / 2 + P):
        body -= cone(P / 2, sy, H - 1, HD + 1, hole / 2, hole / 2)                       # 돌기 구멍
        body -= cone(P / 2, sy, H - 0.01, chamfer + 0.01, hole / 2 + chamfer, hole / 2)  # 입구 45° 모따기
    body -= pockets(C, PZ0, HZ1 + 5, HY0, HY1)
    # 출력 자세: 손잡이 윗면을 베드에 (x축 180° 회전), 바닥 z=0, 출력판 가운데
    m = body.rotate([180, 0, 0])
    bb = m.bounding_box()
    m = m.translate([-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]])
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for hole, chamfer, tag in HOLES:
        t = make(hole, chamfer)
        name = f"PRINT_slope_pusher_hole{tag}_chamfer.stl"
        t.export(os.path.join(OUT, name))
        print(f"{name}: watertight={t.is_watertight} size={np.round(t.extents, 1)} vol={t.volume / 1000:.1f} cm3")
