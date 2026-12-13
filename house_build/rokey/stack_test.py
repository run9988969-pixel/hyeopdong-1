"""Stack two Duplo bricks of each size on the newly taught plate."""

import argparse
from math import hypot, isfinite

from rokey.brick_placement import RECT_SEATED_TOP
from rokey.house_build import (
    GRIP_C, LAYER_HEIGHT_MM, add_insert_option, add_reject_option, resolve_reject, run_house,
)
from rokey.house_feed import PICKUP_X_OFFSET_MM, STUD_PITCH_MM


# Closed-gripper contact at the top of the seated 2×2 at each point.
CONTACT_POINTS = (
    (257.07, -182.18, 53.96),  # A: lower left
    (604.81, -174.26, 55.63),  # B: upper left, +X
    (247.70, 166.51, 53.79),   # C: lower right, +Y
    (598.52, 173.07, 54.00),   # D: upper right
    (426.24, -5.43, 55.88),    # E: plate center
)
# Mean of the five readings (54.65 mm); E alone read 1.23 mm higher.
PLATE_TOP = sum(point[2] for point in CONTACT_POINTS) / len(CONTACT_POINTS)
PLATE_STUDS = 24
CORNER_TO_CENTER = (PLATE_STUDS / 2 - 1) * STUD_PITCH_MM


def horizontal_teaching(points):
    """Fit XY directions from four edges and anchor the grid at E."""
    a, b, c, d, center = points
    # Average +X edges and +Y edges rotated to point in the +X direction.
    dx = (b[0] - a[0]) + (d[0] - c[0]) + (c[1] - a[1]) + (d[1] - b[1])
    dy = (b[1] - a[1]) + (d[1] - c[1]) - (c[0] - a[0]) - (d[0] - b[0])
    length = hypot(dx, dy)
    ux, uy = dx / length, dy / length
    center_x, center_y, _ = center
    x = center_x - CORNER_TO_CENTER * (ux - uy)
    y = center_y - CORNER_TO_CENTER * (uy + ux)
    # Height differences between A-E are teaching error: treat the plate as flat.
    z = PLATE_TOP - RECT_SEATED_TOP
    span = 2 * STUD_PITCH_MM
    return (
        (x, y, z, 0.0, 0.0, 0.0),
        (x + span * ux, y + span * uy, z, 0.0, 0.0, 0.0),
        (x - span * uy, y + span * ux, z, 0.0, 0.0, 0.0),
    )


TEST_PLATE_TEACHING = horizontal_teaching(CONTACT_POINTS)
PICKUP_BASE_XYZ = (*CONTACT_POINTS[0][:2], PLATE_TOP - RECT_SEATED_TOP)
TARGETS = {"2x2": (-4, -2), "2x3": (2, 2)}


def make_steps(bricks, *, target=None, offset=(0.0, 0.0), start_layer=1, offset_z=0.0):
    """Build the steps for separate two-layer stacks."""
    steps = []
    for brick in bricks:
        i, j = target if target is not None else TARGETS[brick]
        rectangular = brick == "2x3"
        corner_i = i + PLATE_STUDS // 2 - 1
        corner_j = j + PLATE_STUDS // 2 - 1
        if not (0 <= corner_i <= PLATE_STUDS - (3 if rectangular else 2)
                and 0 <= corner_j <= PLATE_STUDS - 2):
            raise ValueError(f"{brick} 중앙 기준 시작 칸 ({i}, {j})이 조립판 밖입니다")
        if corner_i <= 2 and corner_j <= 1:
            raise ValueError(f"{brick} 중앙 기준 시작 칸 ({i}, {j})이 픽업 영역과 겹칩니다")
        angle = GRIP_C - 90.0
        center_x = CORNER_TO_CENTER + (i + (0.5 if rectangular else 0.0)) * STUD_PITCH_MM + offset[0]
        center_y = CORNER_TO_CENTER + j * STUD_PITCH_MM + offset[1]
        for layer in range(start_layer, 3):
            height = (layer - 1) * LAYER_HEIGHT_MM + offset_z
            steps.append((
                len(steps) + 1, brick, center_x, center_y, height,
                PICKUP_X_OFFSET_MM[brick], angle, angle, 90 if rectangular else 0,
            ))
    return steps


def main():
    """Preview the bench test or run it after operator confirmation."""
    parser = argparse.ArgumentParser(description="새 배치판에서 2×2·2×3 각각 2층 시험")
    parser.add_argument("brick", nargs="?", choices=("both", *TARGETS), default="both")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="실제 로봇 동작")
    mode.add_argument(
        "--setup-frame", action="store_true", help="이동 없이 좌표계만 준비하고 검증",
    )
    parser.add_argument("--frame-id", type=int, help="검증 후 재사용할 컨트롤러 좌표계 ID")
    parser.add_argument("--target", type=int, nargs=2, metavar=("I", "J"),
                        help="판 중앙을 기준으로 한 규격을 시험할 시작 칸")
    parser.add_argument("--offset-xy", type=float, nargs=2, metavar=("DX", "DY"),
                        help="한 규격에 적용할 조립판 기준 XY 실측 보정 (mm)")
    parser.add_argument("--offset-z", type=float, default=0.0, metavar="DZ",
                        help="놓는 목표 높이 보정 (mm, 음수 = 더 깊이). 판정 기준도 함께 이동")
    parser.add_argument("--start-layer", type=int, choices=(1, 2), default=1,
                        help="1층이 이미 설치된 한 규격은 2층부터 시험")
    add_reject_option(parser)
    add_insert_option(parser)
    args = parser.parse_args()
    if args.reject_pose and not all(isfinite(v) for v in args.reject_pose):
        parser.error("--reject-pose에는 유한한 숫자 여섯 개를 입력하세요")
    if args.frame_id is not None and not 101 <= args.frame_id <= 127:
        parser.error("--frame-id는 현재 드라이버에서 101~127이어야 합니다")
    if args.brick == "both" and (args.target is not None or args.offset_xy is not None):
        parser.error("--target과 --offset-xy는 2x2 또는 2x3을 선택해 사용하세요")
    if not isfinite(args.offset_z) or abs(args.offset_z) > 3.0:
        parser.error("--offset-z는 -3~3 mm 범위로 입력하세요")
    if args.offset_xy is not None and not all(isfinite(v) for v in args.offset_xy):
        parser.error("--offset-xy는 유한한 숫자 두 개를 입력하세요")
    if args.brick == "both" and args.start_layer == 2:
        parser.error("--start-layer 2는 2x2 또는 2x3을 선택해 사용하세요")
    bricks = TARGETS if args.brick == "both" else (args.brick,)
    try:
        steps = make_steps(
            bricks, target=args.target, offset=args.offset_xy or (0.0, 0.0),
            start_layer=args.start_layer, offset_z=args.offset_z,
        )
    except ValueError as exc:
        parser.error(str(exc))
    if args.setup_frame:
        return run_house(
            steps, plate_teaching=TEST_PLATE_TEACHING, frame_id=args.frame_id,
            setup_only=True,
        )

    print("24×24 배치판 · 목표 기준: 판 중앙 · 픽업: 왼쪽아래")
    for number, brick, x, y, z, dx, *_ in steps:
        i, j = args.target if args.target is not None else TARGETS[brick]
        print(
            f"[{number}] {brick} {round(z / LAYER_HEIGHT_MM) + 1}층 · "
            f"중앙 기준 시작 칸 ({i}, {j}) · "
            f"중앙 기준 브릭 중심 ({x - CORNER_TO_CENTER:.3f}, "
            f"{y - CORNER_TO_CENTER:.3f}, {z:.3f}) mm · "
            f"픽업 베이스 X {PICKUP_BASE_XYZ[0] + dx:.3f} mm"
        )
    reject = resolve_reject(args, TEST_PLATE_TEACHING, PICKUP_BASE_XYZ)
    if not args.execute:
        print("미리보기 · 실제 로봇 동작은 --execute 사용")
        return None

    return run_house(
        steps, plate_teaching=TEST_PLATE_TEACHING, pickup_label="왼쪽아래 임시 픽업 자리",
        frame_id=args.frame_id, pickup_base_xyz=PICKUP_BASE_XYZ,
        reject_pose=reject, insert=args.insert,
    )


if __name__ == "__main__":
    raise SystemExit(main())
