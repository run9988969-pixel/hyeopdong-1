"""3점(p00, p_x, p_y) 기반 Gram-Schmidt 4x4 보드 변환행렬 T_base<-board (순수 Python).

software_mapper, controller_user(DRCF User Frame 101), moveit_planner(PlanningScene)가
동일한 3D 기울기(Roll/Pitch/Yaw)와 plate_top_z_mm(-9.95 mm) 기준을 공유하도록 단일 구현을 제공한다.
"""
from dataclasses import dataclass
import math
from typing import Tuple


def _sub(a, b):
    return (float(a[0]) - float(b[0]), float(a[1]) - float(b[1]), float(a[2]) - float(b[2]))


def _dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(v) -> float:
    return math.sqrt(_dot(v, v))


def _unit(v):
    n = _norm(v)
    if n < 1e-9:
        raise ValueError('기준점이 중복되어 보드 축을 정의할 수 없습니다')
    return (v[0] / n, v[1] / n, v[2] / n)


@dataclass(frozen=True)
class BoardTransform:
    origin_mm: Tuple[float, float, float]
    x_axis: Tuple[float, float, float]
    y_axis: Tuple[float, float, float]
    z_axis: Tuple[float, float, float]
    plate_top_z_mm: float = -9.95
    ortho_deg: float = 90.0

    def matrix_4x4_mm(self) -> list:
        ox, oy, oz = self.origin_mm
        xx, xy, xz = self.x_axis
        yx, yy, yz = self.y_axis
        zx, zy, zz = self.z_axis
        return [
            [xx, yx, zx, ox],
            [xy, yy, zy, oy],
            [xz, yz, zz, oz],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def det(self) -> float:
        return _dot(self.x_axis, _cross(self.y_axis, self.z_axis))

    def user_to_base_mm(self, bx: float, by: float, z_user: float = 0.0) -> Tuple[float, float, float]:
        """원시 사용자 좌표계 (bx, by, z_user mm; 판 윗면 = plate_top_z_mm)를 로봇 Base 좌표(mm)로 변환한다."""
        ox, oy, oz = self.origin_mm
        return (
            ox + bx * self.x_axis[0] + by * self.y_axis[0] + z_user * self.z_axis[0],
            oy + bx * self.x_axis[1] + by * self.y_axis[1] + z_user * self.z_axis[1],
            oz + bx * self.x_axis[2] + by * self.y_axis[2] + z_user * self.z_axis[2],
        )

    def board_to_base_mm(self, bx: float, by: float, bz_above_plate: float = 0.0) -> Tuple[float, float, float]:
        """판 윗면 기준 보드 좌표 (bx, by, bz_above_plate mm)를 로봇 Base 좌표(mm)로 변환한다.

        z_in_frame = plate_top_z_mm + bz_above_plate (DRCF User Frame 101과 수치적 일치).
        """
        return self.user_to_base_mm(bx, by, float(self.plate_top_z_mm) + float(bz_above_plate))

    def base_to_user_mm(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        """로봇 Base 좌표(mm)를 원시 사용자 좌표계 (bx, by, z_user mm)로 역변환한다."""
        d = (float(x) - self.origin_mm[0], float(y) - self.origin_mm[1], float(z) - self.origin_mm[2])
        return (_dot(d, self.x_axis), _dot(d, self.y_axis), _dot(d, self.z_axis))

    def base_to_board_mm(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        """로봇 Base 좌표(mm)를 판 윗면 기준 보드 좌표 (bx, by, bz_above_plate mm)로 역변환한다."""
        bx, by, zf = self.base_to_user_mm(x, y, z)
        return (bx, by, zf - float(self.plate_top_z_mm))


def compute_board_transform(
    p00,
    p_x,
    p_y,
    *,
    plate_top_z_mm: float = -9.95,
    max_ortho_err_deg: float = 2.0,
) -> BoardTransform:
    """p00(원점), p_x(+X 기준점), p_y(+Y 기준점)로부터 오른손 직교정규 4x4 변환행렬을 산출한다.

    검증:
      1) 직각도 |angle(vx, vy) - 90°| <= max_ortho_err_deg (기본 2°)
      2) 오른손 법칙: z_hat = norm(x_hat × vy)의 Base Z 성분이 양수(+Z 상향)
      3) det(R) == +1
    """
    o = (float(p00[0]), float(p00[1]), float(p00[2]))
    vx = _sub(p_x, o)
    vy_raw = _sub(p_y, o)
    xh = _unit(vx)
    vy_u = _unit(vy_raw)

    cos_ang = max(-1.0, min(1.0, _dot(xh, vy_u)))
    ortho_deg = math.degrees(math.acos(cos_ang))
    if abs(ortho_deg - 90.0) > float(max_ortho_err_deg):
        raise ValueError(f'보드 기준점 직각도 오차 초과: {ortho_deg:.2f}° (허용 90±{max_ortho_err_deg:.1f}°)')

    zh = _unit(_cross(xh, vy_raw))
    if zh[2] <= 0.0:
        raise ValueError(f'오른손 법칙 위반: 보드 +Z축이 아래를 향합니다 (z_hat={zh}) — p_x/p_y 순서를 확인하세요')
    yh = _unit(_cross(zh, xh))

    return BoardTransform(
        origin_mm=o,
        x_axis=xh,
        y_axis=yh,
        z_axis=zh,
        plate_top_z_mm=float(plate_top_z_mm),
        ortho_deg=ortho_deg,
    )
