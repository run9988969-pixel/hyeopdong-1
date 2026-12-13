"""Assemble a planned house using the taught plate and manual feeding."""

import argparse
import csv
from functools import lru_cache
from math import dist, hypot, isfinite
import time

from rokey.brick_placement import (
    Abort, BrickPlacement, EngagementFailure, PlacedFailure, PullFailure, RECT_SEATED_TOP,
)
from rokey.house_feed import (
    HOUSES, PLAN_DIR, PICKUP_X_OFFSET_MM, placement_offset,
)

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
# Taught with Tool Weight and GripperDA_v2 in the existing pick_place test.
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v2"
GRIP_C = 30.3
SAFE_Z = 120.0
LAYER_HEIGHT_MM = 19.0
HOME_JOINTS = (0.0, 0.0, 90.0, 0.0, 90.0, 0.0)
# This controller has previously taken more than 13 seconds to create a frame.
FRAME_RESPONSE_TIMEOUT = 20.0
PLATE_TEACHING = (
    (293.560, -247.240, 40.030, 154.43, 179.28, -174.72),
    (644.520, -249.330, 41.040, 174.52, 179.59, -154.61),
    (295.010,  103.680, 39.220,  24.72, -178.50,  54.86),
)

# ---------- 힘 / 확인 ----------
TOUCH_PUSH, TOUCH_TH = 20.0, 10.0
TIMEOUT     = 10.0

# Measured values and press cycle from the team's pick32.py.
PRESS_VIB_AMP = [0.5, 0.5, 0.0, 0.0, 0.0, 0.0]
PRESS_VIB_PERIOD = [0.4, 0.5, 1.0, 1.0, 1.0, 1.0]

# 기준 윗면 정상 범위 (펜던트 실측 약 14.2)
# 벗어나면 그리퍼가 안 닫혔거나 ③에 블럭이 없는 것 → 중단
REF_MIN, REF_MAX = 5.0, 25.0

# ---------- 흔들기 ----------
WIGGLE_AMP     = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
WIGGLE_PERIOD  = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]
WIGGLE_TIMEOUT = 5.0
SETTLE_TIME    = 0.5

# ---------- 나선 삽입 (펙인홀) ----------
# XY는 부드럽게 해서 돌기 모따기가 브릭을 밀어 맞추게 하고, 회전은 단단하게 해서 비틀림을 막는다.
STX_SPIRAL    = [500.0, 500.0, 1000.0, 400.0, 400.0, 400.0]
SPIRAL_PUSH   = 20.0   # N, 누르는 힘
SPIRAL_RMAX   = 1.0    # mm, 탐색 최대 반경
SPIRAL_REV    = 4      # 바퀴 수
SPIRAL_TIME   = 6.0    # s, 나선 한 번 걸리는 시간

STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
F_DIR_Z  = [0, 0, 1, 0, 0, 0]

V_FAST, A_FAST = 30, 30
V_SLOW, A_SLOW = 30, 30

GRIP_TIME  = 1.0      # 그리퍼 동작 대기 (초)
RESET_TIME = 0.2      # 신호를 둘 다 OFF로 내린 뒤 쉬는 시간 (초)

# 임시 폐기 자리: 픽업 자리 기준 판 좌표 (dX, dY) mm, 높이는 픽업 잡는 높이 + dZ mm.
# 판 -Y 쪽 = 픽업 모서리에서 배치판 바깥. 이 높이에서 그리퍼를 열어 바닥에 떨어뜨린다.
TEMP_REJECT_OFFSET_MM = (0.0, -100.0, 40.0)


def add_reject_option(parser):
    """Accept a taught release pose or the temporary spot beside the pickup."""
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--reject-pose", type=float, nargs=6,
        metavar=("X", "Y", "Z", "A", "B", "C"),
        help="베이스 기준 폐기함 위의 TCP 자세. 같은 브릭을 한 번 다시 시도",
    )
    group.add_argument(
        "--temp-reject", action="store_true",
        help="픽업 자리에서 배치판 바깥(판 -Y 100mm)에 실패 브릭을 버리고 한 번 다시 시도",
    )


def temp_reject_xyz(plate_teaching, pickup_xyz=None, offset=TEMP_REJECT_OFFSET_MM):
    """Return the base XYZ of the temporary reject spot beside the pickup."""
    origin, point_x, point_y = plate_teaching
    base = pickup_xyz if pickup_xyz is not None else origin[:3]
    axes = []
    for point in (point_x, point_y):
        vx, vy = point[0] - origin[0], point[1] - origin[1]
        length = hypot(vx, vy)
        axes.append((vx / length, vy / length))
    (xx, xy), (yx, yy) = axes
    dx, dy, dz = offset
    return (base[0] + dx * xx + dy * yx, base[1] + dx * xy + dy * yy, base[2] + dz)


def resolve_reject(args, plate_teaching, pickup_xyz=None):
    """Pick the reject target from the parsed options and show it."""
    if not args.temp_reject:
        return args.reject_pose
    xyz = temp_reject_xyz(plate_teaching, pickup_xyz)
    print(
        f"임시 폐기 자리 (베이스) X {xyz[0]:.1f}, Y {xyz[1]:.1f}, Z {xyz[2]:.1f} mm "
        "· 잡고 있던 자세 그대로 내려가서 놓음"
    )
    return xyz


def add_insert_option(parser):
    """Choose how the held brick finds the studs."""
    parser.add_argument(
        "--insert", choices=("wiggle", "spiral"), default="wiggle",
        help="wiggle: 흔들기(기본, pick32와 같음), spiral: 순응제어+나선 탐색(시험용)",
    )


def run_house(steps, home_first=False, *, plate_teaching=PLATE_TEACHING,
              pickup_label="③", frame_id=None, setup_only=False, pickup_base_xyz=None, reject_pose=None,
              insert="wiggle"):
    """Pick and place each brick after the operator supplies it."""
    import rclpy
    import DR_init
    from rclpy.signals import SignalHandlerOptions

    DR_init.__dsr__id = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    # Let Ctrl+C reach the cleanup handler before ROS tears down the context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = rclpy.create_node("house_build", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    # 노드 등록 '후'에 import 해야 함
    import DSR_ROBOT2
    from DSR_ROBOT2 import (
        movej, movel,
        get_current_posx, task_compliance_ctrl, set_desired_force,
        release_force, release_compliance_ctrl, check_force_condition,
        amove_periodic, amove_spiral, set_digital_output, wait,
        DR_BASE, DR_TOOL, DR_AXIS_Z, DR_SSTOP, ON, OFF,
    )
    from DR_common2 import posj, posx
    from dsr_msgs2.srv import (
        CoordTransform, GetRobotState, MoveStop, SetRefCoord, SetUserCartCoord2,
    )

    log = node.get_logger()
    clearance = max(SAFE_Z, max(step[4] for step in steps) + 2 * LAYER_HEIGHT_MM)

    # 서비스는 /dsr01/dsr_controller2/... 아래에 있음
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    setup_clients = {
        name: node.create_client(service_type, f"dsr_controller2/{group}/{name}")
        for name, group, service_type in (
            ("set_user_cart_coord2", "force", SetUserCartCoord2),
            ("set_ref_coord", "motion", SetRefCoord),
            ("coord_transform", "force", CoordTransform),
            ("get_robot_state", "system", GetRobotState),
        )
    }
    motion_started = False
    at_clearance = False
    holding_brick = False
    jaws_closed = False  # Starting condition confirmed by the operator.

    def setup_call(name, request, *, response_timeout=5.0, attempts=1):
        client = setup_clients[name]
        if not client.wait_for_service(timeout_sec=5.0):
            raise Abort(f"{client.srv_name} 서비스를 5초 안에 찾지 못했습니다")
        for attempt in range(attempts):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=response_timeout)
            if future.done():
                result = future.result()
                if result is None or not result.success:
                    raise Abort(f"{client.srv_name} 서비스가 요청을 거부했습니다")
                return result
            future.cancel()
            if attempt + 1 < attempts:
                log.warn(f"{client.srv_name} 응답 지연 · 읽기 전용 요청 한 번 재시도")
        raise Abort(
            f"{client.srv_name} 응답 없음 · {response_timeout:g}초씩 {attempts}회"
        )

    @lru_cache(maxsize=8)
    def transform_to_base(frame, coordinates):
        request = CoordTransform.Request(
            pos_in=list(coordinates), ref_in=frame, ref_out=DR_BASE,
        )
        return setup_call("coord_transform", request, attempts=2).conv_posx

    def verify_frame(frame, origin, point_x, point_y):
        origin_xyz = origin[:3]
        actual_origin = transform_to_base(frame, (0.0,) * 6)[:3]
        origin_error = dist(actual_origin, origin_xyz)
        if not origin_error <= 0.5:
            actual = tuple(round(value, 3) for value in actual_origin)
            raise Abort(
                f"좌표계 {frame} 원점 불일치 · 실제 XYZ {actual} mm · "
                f"기대 XYZ {origin_xyz} mm · 차이 {origin_error:.3f} mm"
            )
        dx = tuple(x - o for x, o in zip(point_x, origin_xyz))
        x_axis = tuple(value / hypot(*dx) for value in dx)
        dy = tuple(y - o for y, o in zip(point_y, origin_xyz))
        projection = sum(y * x for y, x in zip(dy, x_axis))
        dy = tuple(y - projection * x for y, x in zip(dy, x_axis))
        y_axis = tuple(value / hypot(*dy) for value in dy)
        for axis, direction in enumerate((x_axis, y_axis)):
            probe = [0.0] * 6
            probe[axis] = 100.0
            actual = transform_to_base(frame, tuple(probe))[:3]
            expected = [o + 100.0 * d for o, d in zip(origin_xyz, direction)]
            if not dist(actual, expected) <= 0.5:
                raise Abort(f"좌표계 {frame}의 {'XY'[axis]}축이 티칭값과 다릅니다")

    # ---------- DRL에만 있던 함수 대체 ----------
    def stop_motion(mode=DR_SSTOP):          # DRL stop(DR_SSTOP) 대체
        if not stop_cli.wait_for_service(timeout_sec=2.0):
            raise Abort("move_stop 서비스 없음 → 흔들기를 멈출 수 없음")
        req = MoveStop.Request()
        req.stop_mode = mode
        fut = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if not fut.done() or fut.result() is None or not fut.result().success:
            raise Abort("move_stop 응답 없음")

    def safe_release():                      # 힘 제어가 켜져 있으면 끄기
        released = True
        for f in (release_force, release_compliance_ctrl):
            try:
                released = f() == 0 and released
            except Exception:
                released = False
        return released

    # ---------- 그리퍼 (RG2는 신호가 바뀔 때 반응 → 먼저 둘 다 OFF) ----------
    def grip():
        set_jaws(True)

    def release():
        set_jaws(False)

    def set_jaws(closed):
        nonlocal jaws_closed
        if jaws_closed is closed:
            return
        jaws_closed = None
        for index in (1, 2):
            if set_digital_output(index, OFF) != 0:
                raise Abort(f"그리퍼 출력 {index} 초기화 실패")
        wait(RESET_TIME)
        if set_digital_output(1 if closed else 2, ON) != 0:
            raise Abort("그리퍼 닫기 실패" if closed else "그리퍼 열기 실패")
        wait(GRIP_TIME)
        jaws_closed = closed

    def go_home():
        if setup_call("get_robot_state", GetRobotState.Request()).robot_state != 1:
            raise Abort("로봇이 대기 상태가 아니어서 홈 복귀를 중단했습니다")
        if movej(posj(*HOME_JOINTS), vel=10.0, acc=10.0) != 0:
            raise Abort("홈 자세 이동 실패")

    def finish_at_home():
        go_home()
        release()
        log.info("홈 복귀 완료 · 그리퍼 열림")

    try:
        if not setup_only:
            log.info("move_stop 서비스 확인")
            if not stop_cli.wait_for_service(timeout_sec=5.0):
                raise Abort("move_stop 서비스를 찾을 수 없음 (bringup / Discovery 확인)")

        # 자동 모드에서는 set_tool / set_tcp 가 거부됨 → 펜던트 설정 사용
        log.info("[준비 2/4] Tool / TCP 는 펜던트 설정 사용 ({} / {})".format(TOOL_NAME, TCP_NAME))

        # ---------- 판 티칭 점 (베이스 기준) ----------
        origin, point_x, point_y = plate_teaching

        if frame_id is None:
            log.info("조립판 사용자 좌표계 생성")
            frame_request = SetUserCartCoord2.Request(
                x1=list(origin), x2=list(point_x), x3=list(point_y),
                pos=list(origin), ref=DR_BASE
            )
            USER = setup_call(
                "set_user_cart_coord2", frame_request, response_timeout=FRAME_RESPONSE_TIMEOUT
            ).id
        else:
            USER = frame_id
            log.info(f"기존 좌표계 {USER}의 원점과 축 확인")
        # This driver's ROS coordinate fields are signed int8.
        if not 101 <= USER <= 127:
            raise Abort(f"사용자 좌표계 생성 실패 (컨트롤러 ID: {USER})")
        if setup_only or frame_id is not None:
            try:
                verify_frame(USER, origin, point_x, point_y)
            except Abort as error:
                if setup_only:
                    raise
                log.error(f"중단: {error}")
                log.error("좌표계가 지워졌거나 다릅니다 · --setup-frame으로 새로 만든 번호를 쓰세요")
                if input("홈 경로가 비어 있으면 Enter로 홈 복귀, 취소는 q > ").strip() == "":
                    motion_started = True
                    go_home()
                    log.info("홈 복귀 완료")
                return 1
        if setup_only:
            log.info(f"좌표계 원점과 X·Y축 검증 완료 · --frame-id {USER}")
            return
        setup_call("set_ref_coord", SetRefCoord.Request(coord=USER))
        # The SDK's force APIs read their reference from this client-side setting.
        DSR_ROBOT2._g_coord = USER
        log.info("사용자 좌표계 ID = {}".format(USER))

        if home_first:
            answer = input("홈 이동 경로가 비어 있으면 Enter, 취소는 q > ").strip()
            if answer:
                return
            motion_started = True
            go_home()

        def mv(p, v=V_SLOW, a=A_SLOW, ref=USER):
            if movel(p, v=v, a=a, ref=ref) != 0:
                raise Abort(f"이동 실패: {p}")

        def cur_z():
            pos, sol = get_current_posx(ref=USER)
            return pos[2]

        # ROS2 버전: 조건 만족 = 0, 불만족 = -1
        def force_ok(th):
            return check_force_condition(DR_AXIS_Z, min=th) == 0

        # ---------- 힘으로 내려서 접촉 z 반환 ----------
        def force_down(push, th, hold=0.0, *, vibrate=False):
            task_compliance_ctrl(STX_HARD)
            wait(0.5)
            set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            t0 = time.time()
            while not force_ok(th):
                if time.time() - t0 > TIMEOUT:
                    safe_release()
                    raise Abort("접촉 실패 ({}N)".format(push))
                wait(0.01)
            if vibrate:
                repeats = int(hold / min(PRESS_VIB_PERIOD[:2])) + 1
                if amove_periodic(
                    amp=PRESS_VIB_AMP, period=PRESS_VIB_PERIOD,
                    atime=0.1, repeat=repeats, ref=DR_TOOL,
                ) != 0:
                    raise Abort("누름 진동 시작 실패")
                wait(hold)
                stop_motion()
                wait(0.3)
            elif hold > 0:
                wait(hold)
            z = cur_z()
            release_force()
            release_compliance_ctrl()
            return z

        # ---------- 쥔 채로 흔들면서 돌기 맞추기 ----------
        def place_wiggle(z_ok):
            task_compliance_ctrl(STX_SOFT)
            wait(0.5)
            set_desired_force([0.0, 0.0, -TOUCH_PUSH, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            if amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD,
                              atime=0.2, repeat=20, ref=DR_TOOL) != 0:
                raise Abort("돌기 맞춤 진동 시작 실패")
            deadline = time.monotonic() + WIGGLE_TIMEOUT
            while time.monotonic() < deadline and cur_z() > z_ok:
                wait(0.05)
            stop_motion(DR_SSTOP)        # 흔들기 멈춤
            wait(SETTLE_TIME)            # 20N으로 더 눌러서 끝까지
            if not safe_release():
                raise Abort("돌기 맞춤 후 힘 제어 해제 실패")
            return cur_z()

        # ---------- 순응제어로 누르면서 작은 나선으로 돌기 찾기 ----------
        def place_spiral(z_ok):
            task_compliance_ctrl(STX_SPIRAL)
            wait(0.5)
            set_desired_force([0.0, 0.0, -SPIRAL_PUSH, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            wait(0.5)
            if cur_z() <= z_ok:
                log.info(f"누르기만으로 돌기 맞춤 · Z={cur_z():.2f} mm")
            else:
                if amove_spiral(rev=SPIRAL_REV, rmax=SPIRAL_RMAX, lmax=0.0,
                                time=SPIRAL_TIME, axis=DR_AXIS_Z, ref=DR_TOOL) != 0:
                    safe_release()
                    raise Abort("나선 탐색 시작 실패")
                deadline = time.monotonic() + SPIRAL_TIME + 0.5
                while time.monotonic() < deadline and cur_z() > z_ok:
                    wait(0.02)
                stop_motion(DR_SSTOP)
                log.info(f"나선 탐색 종료 · Z={cur_z():.2f} mm · 기준 {z_ok:.2f}")
            wait(SETTLE_TIME)            # 같은 힘으로 조금 더 눌러서 안착
            if not safe_release():
                raise Abort("돌기 맞춤 후 힘 제어 해제 실패")
            return cur_z()

        # ---------- 단계적으로 눌러 끼우고 확인 ----------
        def release_placed_brick():
            nonlocal holding_brick
            release()
            holding_brick = False

        def hold_brick():
            nonlocal holding_brick
            grip()
            holding_brick = True

        # ---------- 잡은 브릭을 위로 살짝 당겨서 따라 올라온 높이 반환 ----------
        def pull_up(force, limit, duration):
            task_compliance_ctrl(STX_HARD)
            wait(0.5)
            start = cur_z()
            set_desired_force([0.0, 0.0, force, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            rise = 0.0
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                rise = max(rise, cur_z() - start)
                if rise > limit:
                    break
                wait(0.02)
            if not safe_release():
                raise Abort("당겨보기 후 힘 제어 해제 실패")
            return rise

        placement = BrickPlacement(
            pose=posx, move=mv, grip=grip, release=release_placed_brick,
            force_down=force_down, wiggle=place_spiral if insert == "spiral" else place_wiggle,
            clearance=clearance, log=log,
            current=lambda: get_current_posx(ref=USER)[0],
            hold=hold_brick, pull=pull_up,
        )

        def discard_brick():
            nonlocal at_clearance
            if setup_call("get_robot_state", GetRobotState.Request()).robot_state != 1:
                raise Abort("대기 상태가 아니어서 폐기 이동을 중단했습니다")
            current, _ = get_current_posx(ref=DR_BASE)
            above_current = list(current)
            # XYZ only: keep the orientation the brick is held in now.
            target = list(reject_pose) if len(reject_pose) == 6 else [*reject_pose, *current[3:]]
            above_bin = list(target)
            safe_height = max(current[2], origin[2] + clearance, target[2] + 60.0)
            above_current[2] = above_bin[2] = safe_height
            mv(posx(*above_current), v=15, a=15, ref=DR_BASE)
            mv(posx(*above_bin), v=15, a=15, ref=DR_BASE)
            mv(posx(*target), v=15, a=15, ref=DR_BASE)
            release_placed_brick()
            mv(posx(*above_bin), v=15, a=15, ref=DR_BASE)
            at_clearance = True

        for step in steps:
            number, brick, x, y, z, pick_dx, pick_c, place_c, rotation = step
            pick_ref = transform_to_base(USER, (0.0, 0.0, 0.0, 0.0, 180.0, pick_c))

            pick_xyz = pick_ref[:3] if pickup_base_xyz is None else pickup_base_xyz

            def pick(height):
                return posx(
                    pick_xyz[0] + pick_dx, pick_xyz[1], pick_xyz[2] + height,
                    pick_ref[3], pick_ref[4], pick_ref[5],
                )

            for attempt in range(2 if reject_pose is not None else 1):
                jaws_prompt = "그리퍼가 열려 있는지 확인하세요. " if number == 1 and attempt == 0 else ""
                command = input(
                    f"[{number}] {brick.replace('x', '×')} 브릭을 {pickup_label}에 놓고, "
                    f"{jaws_prompt}작업 영역에서 나온 뒤 Enter (종료 q) > "
                ).strip().lower()
                while command not in ("", "q"):
                    command = input("준비 완료 Enter, 종료 q > ").strip().lower()
                if command == "q":
                    if at_clearance:
                        finish_at_home()
                    return

                motion_started = True
                at_clearance = False
                mv(pick(clearance), ref=DR_BASE)
                grip()
                mv(pick(40.0), ref=DR_BASE)
                ref_top = force_down(TOUCH_PUSH, TOUCH_TH)
                if not REF_MIN <= ref_top <= REF_MAX:
                    raise Abort(f"{number}번 브릭의 픽업 높이 이상: {ref_top:.2f} mm")
                # As in pick32.py: grip 15.74 mm below the measured top, so a brick
                # resting loosely on the pickup is held at the same depth as a seated one.
                pickup_plate = pick_xyz[2] - origin[2]
                lift = max(0.0, ref_top - pickup_plate - RECT_SEATED_TOP)
                log.info(
                    f"{number}번 픽업 윗면 Z={ref_top:.2f} mm · "
                    f"다 꽂힌 기준 {pickup_plate + RECT_SEATED_TOP:.2f} · 잡는 높이 +{lift:.2f} mm"
                )

                mv(pick(40.0 + lift), ref=DR_BASE)
                release()
                mv(pick(10.0 + lift), ref=DR_BASE)
                mv(pick(lift), ref=DR_BASE)
                holding_brick = True
                grip()
                mv(pick(30.0 + lift), 10, 10, ref=DR_BASE)
                mv(pick(clearance), ref=DR_BASE)

                log.info(
                    f"{number}번 브릭 배치 시작 · 판 기준 "
                    f"X={x:.2f}, Y={y:.2f}, Z={z:.2f} mm · C={place_c:.1f}°"
                )
                try:
                    if brick == "2x3":
                        placement.place_2x3(x, y, z, angle=place_c, rotation=rotation)
                    else:
                        placement.place_2x2(
                            x, y, z, angle=place_c,
                            # Compare against the plate under the pickup, not the frame height.
                            pickup_top=ref_top - pickup_plate - lift,
                        )
                except PlacedFailure as error:
                    if reject_pose is None:
                        raise
                    log.warn(f"{number}번 놓은 뒤 검사 실패 · 다시 잡아서 폐기: {error}")
                    if not safe_release():
                        raise Abort("힘 제어 해제 실패로 다시 잡기 중단") from error
                    placement.regrab(x, y, z, place_c)
                    holding_brick = True
                    discard_brick()
                    placement.check_empty(x, y, error.expected_z, place_c)
                    at_clearance = True
                    if attempt == 1:
                        raise Abort(f"{number}번 재시도도 실패: {error}") from error
                    log.warn(f"{number}번 브릭 폐기 완료 · 같은 규격의 새 브릭을 준비하세요")
                    continue
                except EngagementFailure as error:
                    if reject_pose is None or not holding_brick or jaws_closed is not True:
                        raise
                    log.warn(f"{number}번 {error} · 폐기 위치로 이동")
                    discard_brick()
                    if isinstance(error, PullFailure):
                        placement.check_empty(x, y, error.expected_z, place_c)
                        at_clearance = True
                    if attempt == 1:
                        raise Abort(f"{number}번 재시도도 실패: {error}") from error
                    log.warn(f"{number}번 브릭 폐기 완료 · 같은 규격의 새 브릭을 준비하세요")
                    continue

                at_clearance = True
                log.info(f"{number}번 브릭 완료")
                break

        finish_at_home()
    except Exception as e:
        log.error("중단: {}".format(e))
        if motion_started:
            try:
                stop_motion()
            except Exception as stop_error:
                log.error(f"정지 요청 실패: {stop_error}")
            else:
                released = safe_release()
                if released and not holding_brick and jaws_closed is not None:
                    try:
                        state = setup_call("get_robot_state", GetRobotState.Request()).robot_state
                        if state == 1 and input(
                            "그리퍼가 비어 있고 위쪽 및 홈 경로가 비어 있으면 "
                            "Enter로 복귀, 취소는 q > "
                        ).strip() == "":
                            if not at_clearance:
                                current, _ = get_current_posx(ref=USER)
                                retreat = list(current)
                                retreat[2] = max(retreat[2], clearance)
                                mv(posx(*retreat))
                            finish_at_home()
                        elif state != 1:
                            log.warn(f"로봇 상태 {state} · 홈 복귀 보류")
                    except (Exception, KeyboardInterrupt) as recovery_error:
                        log.error(f"홈 복귀 보류: {recovery_error}")
                else:
                    log.warn("힘 제어 해제 또는 빈 그리퍼 상태를 확인하지 못해 홈 복귀 보류")
        return 1
    except KeyboardInterrupt:
        log.warn("Ctrl+C 중단")
        if motion_started:
            try:
                stop_motion(DR_SSTOP)
            except Exception as stop_error:
                log.error(f"정지 요청 실패: {stop_error}")
        return 130
    finally:
        if motion_started:
            safe_release()
        node.destroy_node()
        rclpy.shutdown()


def main():
    """Read the saved CSV, preview targets, and optionally execute them."""
    parser = argparse.ArgumentParser(description="듀플로 집 조립")
    parser.add_argument("house", choices=HOUSES)
    parser.add_argument("--execute", action="store_true", help="실제 로봇 동작")
    parser.add_argument("--home-first", action="store_true", help="조립 전에 홈 자세로 이동")
    parser.add_argument("--limit", type=int, help="처음 N개 단계만 실행")
    add_reject_option(parser)
    add_insert_option(parser)
    args = parser.parse_args()
    if args.reject_pose and not all(isfinite(v) for v in args.reject_pose):
        parser.error("--reject-pose에는 유한한 숫자 여섯 개를 입력하세요")
    if args.limit is not None and args.limit < 1:
        parser.error("--limit에는 1 이상을 입력하세요")
    if args.home_first and not args.execute:
        parser.error("--home-first는 --execute와 함께 사용하세요")

    name, filename = HOUSES[args.house]
    try:
        with (PLAN_DIR / filename).open(encoding="utf-8-sig", newline="") as plan:
            rows = list(csv.DictReader(plan))
        if not rows:
            raise ValueError("조립 순서가 비어 있습니다")
        rectangular_faces = {
            row["grip_face"] for row in rows if row["type"] == "2x3"
        }
        if len(rectangular_faces) > 1:
            raise ValueError("같은 픽업 방향을 쓰려면 2x3의 잡는 면이 일정해야 합니다")
        # The square brick can use the same pickup orientation as the 2x3.
        # The existing 2x3 test uses C-90 for the long faces of an X-aligned brick.
        pick_c = GRIP_C - 90.0 if rectangular_faces == {"long"} else GRIP_C
        steps = []
        for index, row in enumerate(rows, 1):
            brick, axis, face = row["type"], row["grip"], row["grip_face"]
            rotation = int(row["rot"])
            if rotation not in (0, 90):
                raise ValueError(f"{index}번 회전은 0° 또는 90°여야 합니다")
            if int(row["step"]) != index or axis not in ("x", "y"):
                raise ValueError(f"{index}번 단계 번호 또는 잡는 축이 잘못됐습니다")
            if face not in (("any",) if brick == "2x2" else ("short", "long")):
                raise ValueError(f"{index}번 잡는 면이 잘못됐습니다")
            x, y, z = placement_offset(row)
            if not (0 <= x <= 23 * 15.95 and 0 <= y <= 23 * 15.95
                    and z == (int(row["layer"]) - 1) * LAYER_HEIGHT_MM and z >= 0):
                raise ValueError(f"{index}번 목표가 조립판 범위를 벗어났습니다")

            place_c = GRIP_C - 90.0 if axis == "y" else GRIP_C
            steps.append((index, brick, x, y, z, PICKUP_X_OFFSET_MM[brick], pick_c, place_c, rotation))
    except (OSError, ValueError, KeyError) as exc:
        parser.error(f"조립 순서 오류: {exc}")

    steps = steps[:args.limit]
    print(f"{name} · {len(steps)}단계")
    if args.execute:
        reject = resolve_reject(args, PLATE_TEACHING)
        return run_house(steps, home_first=args.home_first, reject_pose=reject, insert=args.insert)
    print("미리보기 · 실제 로봇 동작은 --execute 사용")
    for index, brick, x, y, z, dx, pick_c, place_c, _ in steps:
        print(
            f"[{index}] {brick} · 픽업 베이스 X {dx:+.3f} mm · "
            f"조립판 XYZ ({x:.3f}, {y:.3f}, {z:.3f}) mm · "
            f"잡기 C={pick_c:.1f}°, 놓기 C={place_c:.1f}°"
        )


if __name__ == "__main__":
    raise SystemExit(main())
