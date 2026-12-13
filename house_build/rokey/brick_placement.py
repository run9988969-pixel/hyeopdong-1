"""Reusable 2×2 and 2×3 placement operations in the assembly-plate frame."""

from rokey.house_feed import STUD_PITCH_MM

PRESS_STEPS = [20.0, 25.0, 30.0, 35.0]
PRESS_VIBRATION_HOLD = 2.0
TOL_UP = 1.0
TOL_DOWN = 4.0
ENGAGE_MARGIN = 2.0
# Use the existing 0.7 mm tilt limit as an initial, conservative 2×2 Z window.
SQUARE_ENGAGE_TOL = 0.7

# The team's pick32.py measured these for 2×3 placement.
RECT_SEATED_TOP = 15.74
RECT_PRESS_SIDE_MM = 4.0
CHECK_PUSH, CHECK_TH = 15.0, 10.0
TILT_TOL = 0.7
MAX_REPRESS = 2


class Abort(Exception):
    """Stop the assembly operation after a placement or motion failure."""


class EngagementFailure(Abort):
    """The brick is still held after a failed, completed engagement attempt."""


class PlacedFailure(Abort):
    """The brick was released at the target but failed the seating check."""

    def __init__(self, message, expected_z):
        super().__init__(message)
        self.expected_z = expected_z


class PullFailure(EngagementFailure):
    """The pull test lifted the brick: it is held again, and the cell must be checked."""

    def __init__(self, message, expected_z):
        super().__init__(message)
        self.expected_z = expected_z


LAYER_HEIGHT_MM = 19.0
REGRAB_SPEED = 10
EMPTY_TOL = 4.0

# ---------- 안착 판정 ----------
# [3] 바닥 닿음: 힘을 한 단계 올려도 Z가 이만큼도 안 내려가면 끝까지 들어간 것
# 판이 눌려 휘면 힘마다 계속 내려가서 오판한다(12/13 실측 5 N당 0.6~0.9 mm). 판을 받친 뒤에만 켤 것.
PLATEAU_CHECK = False
PLATEAU_TOL = 0.2
# [2] 당겨보기: 다시 잡고 위로 이 힘으로 당겨서, 이만큼 넘게 따라오면 덜 꽂힌 것
# False면 당겨보기를 건너뛰고 바로 위로 빠진다.
PULL_CHECK = True
PULL_FORCE = 1.0
PULL_TOL = 0.5
PULL_TIME = 1.0


def rectangular_press_offsets(rotation):
    """Return four offsets around the 2×3 center in the plate frame."""
    offsets = [
        (along, across)
        for across in (RECT_PRESS_SIDE_MM, -RECT_PRESS_SIDE_MM)
        for along in (-STUD_PITCH_MM / 2, STUD_PITCH_MM / 2)
    ]
    if rotation == 90:
        return offsets
    return [(-across, along) for along, across in offsets]


class BrickPlacement:
    """Place a held brick using the caller's motion, force and gripper APIs."""

    def __init__(self, *, pose, move, grip, release, force_down, wiggle,
                 clearance, log, current=None, hold=None, pull=None):
        self.pose = pose
        self.hold = hold
        self.pull = pull
        self.current = current
        self.move = move
        self.grip = grip
        self.release = release
        self.force_down = force_down
        self.wiggle = wiggle
        self.clearance = clearance
        self.log = log

    def _target(self, x, y, z, angle):
        return self.pose(x, y, z, 0.0, 180.0, angle)

    def _seat_brick(self, x, y, z, angle, *, low_margin, high_margin):
        self.move(self._target(x, y, self.clearance, angle))
        self.move(self._target(x, y, z + 15.0, angle))
        self.move(self._target(x, y, z + 6.0, angle))
        engagement_z = z + high_margin
        before = self.current() if self.current else None
        measured_z = self.wiggle(engagement_z)
        if before is not None:
            # Where the studs pulled the held brick under the soft XY compliance.
            after = self.current()
            self.log.info(
                f"XY 위치 · 목표 대비 흔들기 전 ({before[0] - x:+.2f}, {before[1] - y:+.2f}) → "
                f"맞물린 뒤 ({after[0] - x:+.2f}, {after[1] - y:+.2f}) mm · "
                f"보정 후보 ({after[0] - before[0]:+.2f}, {after[1] - before[1]:+.2f})"
            )
        if not z - low_margin <= measured_z <= engagement_z:
            # A significantly low or missing reading leaves the brick state uncertain.
            error = EngagementFailure if measured_z > engagement_z else Abort
            raise error(
                f"돌기 맞춤 실패 · 실측 Z={measured_z:.2f} mm · "
                f"판정 범위 {z - low_margin:.2f}~{engagement_z:.2f} mm"
            )
        self.log.info(f"돌기 맞춤 높이 통과 · 실측 Z={measured_z:.2f} mm")
        self.release()

    def place_2x2(self, x, y, z, *, angle, pickup_top):
        """Place a square brick at the plate coordinates and check its center."""
        expected_z = pickup_top + z
        # Partly engaged is enough here: the press, plateau and pull checks confirm seating.
        self._seat_brick(x, y, z, angle, low_margin=SQUARE_ENGAGE_TOL,
                         high_margin=ENGAGE_MARGIN)
        ready = self._target(x, y, expected_z + 10.0, angle)
        self.move(ready)
        self.grip()
        if self._press_until_bottom(expected_z, "2×2 중앙") is None:
            raise PlacedFailure("2×2 끼움 높이 또는 바닥 닿음 검사 실패", expected_z)
        self.move(ready)
        measured_z = self.force_down(CHECK_PUSH, CHECK_TH)
        if not expected_z - TOL_DOWN <= measured_z <= expected_z + TOL_UP:
            raise PlacedFailure(
                f"2×2 누름 후 높이 재검사 실패 · "
                f"실측 Z={measured_z:.2f} mm · 목표 Z={expected_z:.2f} mm",
                expected_z,
            )
        self.log.info(f"2×2 누름 후 높이 재검사 통과 · Z={measured_z:.2f} mm")
        self.move(ready)
        self._pull_check(x, y, z, angle, expected_z)

    def place_2x3(self, x, y, z, *, angle, rotation):
        """Place a rectangular brick and check heights at four rotated points."""
        expected_z = RECT_SEATED_TOP + z
        self._seat_brick(x, y, z, angle, low_margin=TOL_DOWN, high_margin=ENGAGE_MARGIN)
        self.move(self._target(x, y, expected_z + 10.0, angle))
        self.grip()
        poses = [
            self._target(x + dx, y + dy, expected_z + 10.0, angle)
            for dx, dy in rectangular_press_offsets(rotation)
        ]
        if not self._press_rectangle(poses, expected_z):
            raise PlacedFailure("2×3 끼움 높이 또는 기울기 검사 실패", expected_z)
        self.move(self._target(x, y, expected_z + 10.0, angle))
        self._pull_check(x, y, z, angle, expected_z)

    def regrab(self, x, y, z, angle):
        """Open above a released brick and grip it again at the placing height."""
        above = self._target(x, y, z + 40.0, angle)
        current = self.current()
        self.move(self.pose(*current[:2], max(current[2], z + 40.0), *current[3:]),
                  REGRAB_SPEED, REGRAB_SPEED)
        self.move(above, REGRAB_SPEED, REGRAB_SPEED)
        self.release()
        self.move(self._target(x, y, z + 10.0, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.move(self._target(x, y, z, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.grip()
        self.move(self._target(x, y, z + 30.0, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.move(self._target(x, y, self.clearance, angle))

    def check_empty(self, x, y, expected_z, angle):
        """Touch the target with closed jaws and confirm the brick is gone."""
        empty_z = expected_z - LAYER_HEIGHT_MM
        ready = self._target(x, y, expected_z + 10.0, angle)
        self.move(self._target(x, y, self.clearance, angle))
        self.grip()
        self.move(ready)
        measured = self.force_down(CHECK_PUSH, CHECK_TH)
        self.move(ready)
        self.move(self._target(x, y, self.clearance, angle))
        if measured > empty_z + EMPTY_TOL:
            raise Abort(
                f"다시 잡기 실패 · 목표 칸에 브릭이 남아 있음 · "
                f"실측 Z={measured:.2f} mm · 빈 칸 기대 Z={empty_z:.2f} mm"
            )
        if measured < empty_z - EMPTY_TOL:
            raise Abort(
                f"목표 칸 아래층이 기대보다 낮음 · 실측 Z={measured:.2f} mm · "
                f"기대 Z={empty_z:.2f} mm"
            )
        self.log.info(f"목표 칸 비움 확인 · Z={measured:.2f} mm")

    def _press_until_bottom(self, expected_z, label):
        """Press harder step by step until the height is in range and stops changing."""
        previous = None
        for force in PRESS_STEPS:
            z = self.force_down(force, force * 0.75, PRESS_VIBRATION_HOLD, vibrate=True)
            in_range = expected_z - TOL_DOWN <= z <= expected_z + TOL_UP
            if in_range and not PLATEAU_CHECK:
                self.log.info(f"{label} 높이 기준 통과 · {force} N · Z={z:.2f} mm · 목표 {expected_z:.2f}")
                return z
            if in_range and previous is not None and previous - z <= PLATEAU_TOL:
                self.log.info(
                    f"{label} 바닥 닿음 · {force} N · Z={z:.2f} mm "
                    f"(직전보다 {previous - z:.2f} mm) · 목표 {expected_z:.2f}"
                )
                return z
            self.log.info(
                f"{label} {force} N · Z={z:.2f} mm · 목표 {expected_z:.2f}"
                + ("" if previous is None else f" · 직전보다 {previous - z:.2f} mm 더 들어감")
            )
            previous = z if in_range else None
        return None

    def _pull_check(self, x, y, z, angle, expected_z):
        """Grip the placed brick again and pull up gently; a seated brick stays put."""
        if self.pull is None or not PULL_CHECK:
            self.move(self._target(x, y, self.clearance, angle))
            return
        self.release()
        self.move(self._target(x, y, z + 10.0, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.move(self._target(x, y, z, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.hold()
        rise = self.pull(PULL_FORCE, PULL_TOL * 2, PULL_TIME)
        if rise > PULL_TOL:
            raise PullFailure(
                f"당겨보기 실패 · {PULL_FORCE:g} N에 {rise:.2f} mm 따라 올라옴 "
                f"(기준 {PULL_TOL} mm)", expected_z,
            )
        self.log.info(f"당겨보기 통과 · {PULL_FORCE:g} N에 {rise:.2f} mm")
        self.release()
        self.move(self._target(x, y, expected_z + 10.0, angle), REGRAB_SPEED, REGRAB_SPEED)
        self.move(self._target(x, y, self.clearance, angle))

    def _press_rectangle(self, poses, expected_z):
        def press_corner(index):
            ready = poses[index]
            self.move(ready)
            self._press_until_bottom(expected_z, f"2×3 지점 {index + 1}")
            self.move(ready)

        for index in range(len(poses)):
            press_corner(index)

        for retry in range(MAX_REPRESS + 1):
            measured = []
            for ready in poses:
                self.move(ready)
                measured.append(self.force_down(CHECK_PUSH, CHECK_TH))
                self.move(ready)
            low, high = min(measured), max(measured)
            tilt = high - low
            self.log.info(
                f"2×3 네 지점 Z {[round(value, 2) for value in measured]} mm · "
                f"목표 {expected_z:.2f} mm · 높이 차 {tilt:.2f} mm"
            )
            if tilt <= TILT_TOL and expected_z - TOL_DOWN <= low and high <= expected_z + TOL_UP:
                return True
            if retry < MAX_REPRESS:
                press_corner(measured.index(high))
        return False
