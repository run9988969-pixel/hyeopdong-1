"""Guide manual brick feeding using the saved house assembly plans."""

import argparse
import csv
from pathlib import Path


HOUSES = {
    "1": ("뾰족지붕 집", "1_뾰족집_순서.csv"),
    "2": ("마당 있는 집", "2_마당집_순서.csv"),
    "3": ("속 빈 집", "3_속빈집_순서.csv"),
}
PLAN_DIR = Path.home() / "co_op_3_ws" / "block_print" / "도면"
STUD_PITCH_MM = 15.95
PICKUP_X_OFFSET_MM = {"2x2": 0.0, "2x3": STUD_PITCH_MM / 2}


def placement_offset(step):
    """Return the target center relative to the plate's taught reference."""
    return (
        float(step["center_i"]) * STUD_PITCH_MM,
        float(step["center_j"]) * STUD_PITCH_MM,
        float(step["height_mm"]),
    )


def main():
    """Show the next brick after the operator confirms the current step."""
    parser = argparse.ArgumentParser(description="듀플로 집 수동 공급 안내")
    parser.add_argument(
        "house",
        choices=HOUSES,
        help="1 뾰족지붕 집, 2 마당 있는 집, 3 속 빈 집",
    )
    parser.add_argument("--plan-dir", type=Path, default=PLAN_DIR)
    parser.add_argument(
        "--show-placement",
        action="store_true",
        help="브릭 규격과 함께 픽업 중심 오프셋과 조립 위치를 표시",
    )
    args = parser.parse_args()
    name, filename = HOUSES[args.house]
    path = args.plan_dir / filename
    try:
        with path.open(encoding="utf-8-sig", newline="") as plan:
            steps = list(csv.DictReader(plan))
    except OSError as exc:
        parser.error(f"조립 순서 파일을 열 수 없습니다 ({path})\n{exc}")

    print(f"{name} · 브릭 {len(steps)}개")
    try:
        for step in steps:
            size = step["type"].replace("x", "×")
            print(
                f'[{step["step"]}/{len(steps)}] '
                f'{size} 브릭 1개를 픽업 자리에 놓으세요. '
                f'(조립 {step["layer"]}층)'
            )
            if args.show_placement:
                offset = PICKUP_X_OFFSET_MM[step["type"]]
                x, y, z = placement_offset(step)
                print(f"  픽업 중심 오프셋 (2×2 기준, 로봇 X) {offset:+.3f} mm")
                print(
                    f'  조립판 시작 칸 (x={step["x"]}, y={step["y"]}), '
                    f'회전 {step["rot"]}°, 그리퍼 접근 축 {step["grip"].upper()}'
                )
                print(
                    f"  조립판 기준 목표 중심 오프셋 "
                    f"X={x:.3f}, Y={y:.3f}, Z={z:.3f} mm"
                )
            while True:
                command = input("픽업이 끝나면 Enter, 종료는 q > ").strip().lower()
                if command == "q":
                    return
                if not command:
                    break
    except (EOFError, KeyboardInterrupt):
        print("\n공급 안내를 종료했습니다.")
        return

    print("브릭 공급 안내를 마쳤습니다.")


if __name__ == "__main__":
    main()
