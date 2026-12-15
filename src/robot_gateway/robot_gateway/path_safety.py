"""관절 경로(MoveIt · RRT · 스플라인) 안전 검증 모듈 (순수 Python)."""
import math
from typing import Optional

PATH_MAX_POINTS = 100
PATH_MAX_STEP_DEG = 20.0
PATH_MIN_STEP_DEG = 0.5
PATH_START_TOL_DEG = 2.0
PATH_MAX_VEL_DEG_S = 60.0
PATH_MAX_ACC_DEG_S2 = 120.0

# M0609 URDF 기구학 관절 범위 (deg): J3만 ±150°, 나머지 ±360°
JOINT_LIMITS_DEG = (
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-150.0, 150.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
)


def check_joint_path(
    path_deg,
    *,
    min_points: int = 1,
    current_joints_deg=None,
    check_start: bool = True,
    start_tol_deg: float = PATH_START_TOL_DEG,
) -> Optional[str]:
    """관절 경로 형식·범위·스텝·출발 오차를 검사한다. 문제가 있으면 이유 문자열, 없으면 None."""
    if not isinstance(path_deg, (list, tuple)):
        return '관절 경로는 배열이어야 합니다'
    try:
        path = [[float(v) for v in q] for q in path_deg]
    except (TypeError, ValueError):
        return '숫자가 아닌 값이 있습니다'

    if not min_points <= len(path) <= PATH_MAX_POINTS:
        return f'경유점은 {min_points}~{PATH_MAX_POINTS}개여야 합니다 (받은 {len(path)}개)'

    for i, q in enumerate(path):
        if len(q) != 6 or not all(math.isfinite(v) for v in q):
            return f'{i + 1}번 경유점이 관절 6개 숫자가 아닙니다'
        for j, (v, (lo, hi)) in enumerate(zip(q, JOINT_LIMITS_DEG)):
            if not lo <= v <= hi:
                return f'{i + 1}번 경유점 J{j + 1}={v:.1f}°가 범위({lo:.0f}~{hi:.0f}°) 밖입니다'

    for i, (a, b) in enumerate(zip(path, path[1:])):
        d = max(abs(x - y) for x, y in zip(a, b))
        if d > PATH_MAX_STEP_DEG:
            return f'{i + 1}→{i + 2}번 경유점 사이 관절 변화 {d:.1f}°가 한계({PATH_MAX_STEP_DEG:.0f}°)를 넘습니다'

    if check_start and current_joints_deg is not None:
        try:
            cur = [float(v) for v in current_joints_deg]
        except (TypeError, ValueError):
            return '현재 관절각을 읽을 수 없어 출발점을 확인할 수 없습니다'
        if len(cur) != 6 or not all(math.isfinite(v) for v in cur):
            return '현재 관절각이 유효한 6축 배열이 아닙니다'
        d0 = max(abs(a - b) for a, b in zip(path[0], cur))
        if d0 > float(start_tol_deg):
            return (
                f'출발점이 현재 자세와 {d0:.1f}° 다릅니다 '
                f'(허용 {float(start_tol_deg):.1f}°) — 다시 계획 필요'
            )

    return None


def sanitize_joint_path(path_deg, *, min_step_deg: float = PATH_MIN_STEP_DEG) -> list:
    """DRCF movesj 스플라인 곡률 오류 방지: 연속 경유점 변화가 min_step_deg(0.5°) 미만인 중간 중복점을 제거한다.

    첫 번째 점과 마지막 목표점은 항상 보존한다.
    """
    pts = [[float(v) for v in q] for q in path_deg]
    if len(pts) <= 2:
        return pts
    tol = float(min_step_deg)
    out = [pts[0]]
    for q in pts[1:-1]:
        if max(abs(a - b) for a, b in zip(q, out[-1])) >= tol:
            out.append(q)
    # 마지막 목표점은 반드시 보존 (직전 중간점이 마지막 점과 너무 가까우면 중간점을 교체)
    last = pts[-1]
    if len(out) >= 2 and max(abs(a - b) for a, b in zip(last, out[-1])) < tol:
        out[-1] = last
    elif max(abs(a - b) for a, b in zip(last, out[-1])) >= 1e-6 or len(out) == 1:
        out.append(last)
    return out
