# =========================================================
#  2x3 블럭 3층 쌓기 - ROS2 노드 버전 (DSR_ROBOT2, DART 2.12.1)
#  - ① 모서리에 2x3 블럭을 "걸쳐만" 둠 (긴 방향 = 판 +X), 매번 같은 자리
#  - 매번 ① 블럭 윗면을 재고 → 윗면 기준으로 잡아서 들어올림
#  - 목표 위치에 놓을 때 Y 보정 (그리퍼 90° 회전에 따른 오차)
#  - 네 귀퉁이를 진동 주며 누르기 → 힘 빼고 네 곳 다시 재서 기울기 검사
#  - Tool / TCP 는 펜던트 설정 사용
#  실행: ros2 run rokey pick32   (bringup 먼저 실행)
# =========================================================
import time
import rclpy
import DR_init

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

TOOL_NAME = "Tool Weight"      # 펜던트에서 켜져 있어야 함
TCP_NAME  = "GripperDA_v2"

# ---------- 판 / 블럭 설정 ----------
PITCH_XY = 15.95      # 판 돌기 간격 (실측)
PITCH_Z  = 19.0       # 블럭 한 층 높이
SAFE_Z   = 120.0      # 판 위 이동 높이

GRIP_C   = 30.3       # 판 줄에 맞는 그리퍼 각도
BLOCK_C  = GRIP_C - 90.0   # 손가락이 30mm 폭(짧은 쪽)을 잡도록 90° 회전

BLOCK_DX = 0.5        # 2x3 블럭 중심 = 왼쪽 2x2 중심에서 +X로 0.5칸

N_LAYER            = 3
PICK_I, PICK_J     = 21, 0     # ① 모서리 (블럭 왼쪽 2x2 = 21칸, 오른쪽 = 22칸 = ①)
TARGET_I, TARGET_J = 5, 5      # 쌓을 위치 (블럭 왼쪽 2x2 위치)

# [1] 목표 위치 Y 보정 (mm). +Y 쪽이 뜨면 +, -Y 쪽이 뜨면 - 방향으로 0.5씩 조정
PLACE_DY = 0.5

CHECK_GRIP_DIR = True          # 첫 블럭 집기 전 멈춰서 그리퍼 방향 확인

# ---------- 높이 기준 ----------
GRASP_DEPTH = 15.74   # 블럭 윗면 ~ 잡는 점(TCP) 거리 (실측)
SEATED_TOP  = 15.74   # 판에 다 끼운 1층 블럭 윗면 높이 (판 좌표)

PICK_TOUCH_PUSH, PICK_TOUCH_TH = 15.0, 10.0   # ① 윗면 측정 (10N 기준)
PICK_TOP_MIN = SEATED_TOP - 2.0
PICK_TOP_MAX = SEATED_TOP + 8.0

# ---------- [2] 네 귀퉁이 누르기 ----------
# 블럭 왼쪽 2x2 위치 기준 (X: 칸 단위, Y: mm). A = 왼쪽 2x2 중심, B = 오른쪽 2x2 중심
PRESS_DY = 4.0        # 블럭 Y 중심에서 ±4mm (돌기와 안 겹치는 평평한 곳)
PRESS_POINTS = [("A+Y", 0.0, +PRESS_DY), ("B+Y", 1.0, +PRESS_DY),
                ("A-Y", 0.0, -PRESS_DY), ("B-Y", 1.0, -PRESS_DY)]

TOUCH_PUSH  = 20.0
PRESS_STEPS = [20.0, 25.0, 30.0, 35.0]   # 40N에서 충돌 → 35N까지
PRESS_HOLD  = 2.0                        # 1.0 → 2.0초
TOL_UP      = 1.0
TOL_DOWN    = 4.0
TIMEOUT     = 10.0

# ---------- [3] 누른 뒤 기울기 검사 ----------
CHECK_PUSH, CHECK_TH = 15.0, 10.0
TILT_TOL    = 0.7     # 네 곳 높이 차이 허용 (mm)
MAX_REPRESS = 2       # 높은 곳 다시 누르기 최대 횟수

# ---------- [4] 누를 때 미세 진동 ----------
PRESS_VIB_AMP    = [0.5, 0.5, 0.0, 0.0, 0.0, 0.0]
PRESS_VIB_PERIOD = [0.4, 0.5, 1.0, 1.0, 1.0, 1.0]

# ---------- 흔들기 (놓을 때) ----------
WIGGLE_AMP     = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
WIGGLE_PERIOD  = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]
WIGGLE_TIMEOUT = 5.0
ENGAGE_MARGIN  = 2.0
SETTLE_TIME    = 0.5

STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
F_DIR_Z  = [0, 0, 1, 0, 0, 0]

V_FAST, A_FAST = 100, 100
V_SLOW, A_SLOW = 30, 30

GRIP_TIME  = 1.0
RESET_TIME = 0.2


class Abort(Exception):
    pass


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("pick_place", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    from DSR_ROBOT2 import (
        set_user_cart_coord, set_ref_coord, movel,
        get_current_posx, task_compliance_ctrl, set_desired_force,
        release_force, release_compliance_ctrl, check_force_condition,
        check_position_condition, amove_periodic, set_digital_output, wait,
        DR_BASE, DR_TOOL, DR_AXIS_Z, DR_SSTOP, ON, OFF,
    )
    from DR_common2 import posx
    from dsr_msgs2.srv import MoveStop

    log = node.get_logger()
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")

    def stop_motion(mode=DR_SSTOP):
        if not stop_cli.wait_for_service(timeout_sec=2.0):
            raise Abort("move_stop 서비스 없음 → 동작을 멈출 수 없음")
        req = MoveStop.Request()
        req.stop_mode = mode
        fut = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if not fut.done():
            raise Abort("move_stop 응답 없음")

    def safe_release():
        for f in (release_force, release_compliance_ctrl):
            try:
                f()
            except Exception:
                pass

    # ---------- 그리퍼 (먼저 둘 다 OFF → 확실히 동작) ----------
    def grip():
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        wait(RESET_TIME)
        set_digital_output(1, ON)
        wait(GRIP_TIME)

    def release():
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        wait(RESET_TIME)
        set_digital_output(2, ON)
        wait(GRIP_TIME)

    try:
        log.info("[준비 1/4] move_stop 서비스 확인")
        if not stop_cli.wait_for_service(timeout_sec=5.0):
            raise Abort("move_stop 서비스를 찾을 수 없음 (bringup / Discovery 확인)")

        log.info("[준비 2/4] Tool / TCP 는 펜던트 설정 사용 ({} / {})".format(TOOL_NAME, TCP_NAME))

        log.info("[준비 3/4] 그리퍼 초기화: 열기 → 닫기")
        release()
        grip()

        P3 = posx(293.560, -247.240, 40.030, 154.43, 179.28, -174.72)   # ③ 원점
        P1 = posx(644.520, -249.330, 41.040, 174.52, 179.59, -154.61)   # ① X축 방향
        P4 = posx(295.010,  103.680, 39.220,  24.72, -178.50,  54.86)   # ④ Y축 방향

        log.info("[준비 4/4] 사용자 좌표계 생성")
        USER = set_user_cart_coord(P3, P1, P4, P3, ref=DR_BASE)
        if USER is None or USER < 0:
            raise Abort("사용자 좌표계 생성 실패")
        set_ref_coord(USER)
        log.info("사용자 좌표계 ID = {}".format(USER))

        # ---------- 판 좌표 도우미 ----------
        def pt(i, j, z, ox=0.0, oy=0.0):    # i, j 칸 단위, ox/oy mm 추가 이동
            return posx(i * PITCH_XY + ox, j * PITCH_XY + oy, z, 0.0, 180.0, BLOCK_C)

        def pick_block(z):                  # ① 블럭 중심
            return pt(PICK_I + BLOCK_DX, PICK_J, z)

        def tgt_block(z):                   # 목표 블럭 중심 (Y 보정 포함)
            return pt(TARGET_I + BLOCK_DX, TARGET_J, z, oy=PLACE_DY)

        def tgt_press(dx, dy, z):           # 목표 블럭의 누르는 점 (Y 보정 포함)
            return pt(TARGET_I + dx, TARGET_J, z, oy=PLACE_DY + dy)

        def mv(p, v, a):
            movel(p, v=v, a=a, ref=USER)

        def cur_z():
            pos, sol = get_current_posx(ref=USER)
            return pos[2]

        def force_ok(th):                   # ROS2: 만족 = 0
            return check_force_condition(DR_AXIS_Z, min=th) == 0

        def pos_below(zmax):
            return check_position_condition(DR_AXIS_Z, max=zmax, ref=USER) == 0

        # ---------- 힘으로 내려서 접촉 z 반환 (vib=True면 누르는 동안 미세 진동) ----------
        def force_down(push, th, hold=0.0, vib=False):
            task_compliance_ctrl(STX_HARD)
            wait(0.5)
            set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            t0 = time.time()
            while not force_ok(th):
                if time.time() - t0 > TIMEOUT:
                    safe_release()
                    raise Abort("접촉 실패 ({}N)".format(push))
                wait(0.01)
            if vib and hold > 0:
                rep = int(hold / min(PRESS_VIB_PERIOD[:2])) + 1
                amove_periodic(amp=PRESS_VIB_AMP, period=PRESS_VIB_PERIOD,
                               atime=0.1, repeat=rep, ref=DR_TOOL)
                wait(hold)
                stop_motion(DR_SSTOP)
                wait(0.3)                    # 진동 멈춘 뒤 힘 유지한 채로 안정
            elif hold > 0:
                wait(hold)
            z = cur_z()
            release_force()
            release_compliance_ctrl()
            return z

        def place_wiggle(z_ok):
            task_compliance_ctrl(STX_SOFT)
            wait(0.5)
            set_desired_force([0.0, 0.0, -TOUCH_PUSH, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD,
                           atime=0.2, repeat=20, ref=DR_TOOL)
            t0 = time.time()
            ok = True
            while not pos_below(z_ok):
                if time.time() - t0 > WIGGLE_TIMEOUT:
                    ok = False
                    break
                wait(0.01)
            stop_motion(DR_SSTOP)
            wait(SETTLE_TIME)
            release_force()
            release_compliance_ctrl()
            return ok

        # ---------- 한 점을 단계적으로 진동 주며 누르기 ----------
        def press_point(name, dx, dy, expected_z):
            mv(tgt_press(dx, dy, expected_z + 10.0), V_SLOW, A_SLOW)
            z = None
            for f in PRESS_STEPS:
                z = force_down(f, f * 0.75, PRESS_HOLD, vib=True)
                if expected_z - TOL_DOWN <= z <= expected_z + TOL_UP:
                    log.info("   {} 누름 OK {}N z={:.2f}".format(name, f, z))
                    break
                log.warn("   {} {}N 부족 z={:.2f} 목표 {:.2f}".format(name, f, z, expected_z))
            mv(tgt_press(dx, dy, expected_z + 10.0), V_SLOW, A_SLOW)
            return z

        # ---------- 힘 빼고 네 곳 높이 다시 재기 ----------
        def measure_points(expected_z):
            zs = {}
            for name, dx, dy in PRESS_POINTS:
                mv(tgt_press(dx, dy, expected_z + 10.0), V_SLOW, A_SLOW)
                zs[name] = force_down(CHECK_PUSH, CHECK_TH)
                mv(tgt_press(dx, dy, expected_z + 10.0), V_SLOW, A_SLOW)
            return zs

        # ---------- 네 귀퉁이 누르기 + 기울기 검사 ----------
        def press_all_and_check(layer, expected_z):
            for name, dx, dy in PRESS_POINTS:
                press_point(name, dx, dy, expected_z)

            for r in range(MAX_REPRESS + 1):
                zs = measure_points(expected_z)
                hi = max(zs, key=zs.get)
                lo = min(zs, key=zs.get)
                diff = zs[hi] - zs[lo]
                log.info("  {}층 검사: {} (차이 {:.2f})".format(
                    layer, ", ".join("{} {:.2f}".format(n, zs[n]) for n, _, _ in PRESS_POINTS), diff))
                if diff <= TILT_TOL and zs[hi] <= expected_z + TOL_UP:
                    return sum(zs.values()) / len(zs)
                if r == MAX_REPRESS:
                    break
                log.warn("  기울어짐/덜 들어감 → {} 다시 누르기 ({}/{})".format(hi, r + 1, MAX_REPRESS))
                for name, dx, dy in PRESS_POINTS:
                    if name == hi:
                        press_point(name, dx, dy, expected_z)
            return None

        # =================================================
        #  메인
        # =================================================
        prev_top = 0.0

        for k in range(N_LAYER):
            log.info("{}층 시작".format(k + 1))

            # 1) 2층부터: 목표 위치 위에서 리필 대기
            if k > 0:
                input(">>> ①에 2x3 블럭을 (긴 방향 +X) 걸쳐 놓고 Enter ({}층) ".format(k + 1))

            # 2) ① 블럭 윗면 재기 (A 지점, 닫은 그리퍼)
            mv(pick_block(SAFE_Z), V_FAST, A_FAST)
            grip()
            mv(pt(PICK_I, PICK_J, SEATED_TOP + 30.0), V_FAST, A_FAST)
            pick_top = force_down(PICK_TOUCH_PUSH, PICK_TOUCH_TH)
            log.info("① 블럭 윗면 z={:.2f} (다 끼우면 {:.2f})".format(pick_top, SEATED_TOP))
            if not (PICK_TOP_MIN <= pick_top <= PICK_TOP_MAX):
                mv(pt(PICK_I, PICK_J, SAFE_Z), V_SLOW, A_SLOW)
                raise Abort("① 블럭 윗면 이상 z={:.2f} (정상 {:.1f}~{:.1f}) → 블럭 없음 / 잘못 놓임"
                            .format(pick_top, PICK_TOP_MIN, PICK_TOP_MAX))
            grasp_z = max(0.0, pick_top - GRASP_DEPTH)
            mv(pt(PICK_I, PICK_J, pick_top + 15.0), V_SLOW, A_SLOW)

            # 3) 이번 층 높이 계산
            expected = SEATED_TOP if k == 0 else prev_top + PITCH_Z
            z_k = expected - GRASP_DEPTH
            log.info("{}층 계산: 윗면 {:.2f}, 잡는 높이 {:.2f} / ①에서 잡는 높이 {:.2f}".format(
                k + 1, expected, z_k, grasp_z))

            # 4) ① 블럭 중심에서 집어서 들어올리기
            release()
            mv(pick_block(grasp_z + 30.0), V_SLOW, A_SLOW)
            if k == 0 and CHECK_GRIP_DIR:
                input(">>> 손가락이 블럭의 30mm 폭(짧은 쪽) 양옆에 있으면 Enter, 아니면 Ctrl+C ")
            mv(pick_block(grasp_z + 10.0), V_SLOW, A_SLOW)
            mv(pick_block(grasp_z), V_SLOW, A_SLOW)
            grip()
            mv(pick_block(grasp_z + 30.0), 20, 20)
            mv(pick_block(SAFE_Z), V_FAST, A_FAST)

            # 5) 목표 위치(Y 보정)에 흔들면서 내려놓기
            mv(tgt_block(SAFE_Z), V_FAST, A_FAST)
            mv(tgt_block(z_k + 15.0), V_FAST, A_FAST)
            mv(tgt_block(z_k + 6.0), V_SLOW, A_SLOW)
            if not place_wiggle(z_k + ENGAGE_MARGIN):
                raise Abort("{}층 흔들기 실패 z={:.2f} 목표 {:.2f}".format(
                    k + 1, cur_z(), z_k + ENGAGE_MARGIN))
            log.info("{}층 내려놓은 z={:.2f} (다 끼우면 {:.2f})".format(k + 1, cur_z(), z_k))
            release()

            # 6) 네 귀퉁이 진동 누르기 → 힘 빼고 다시 재서 기울기 검사
            mv(tgt_block(expected + 10.0), V_SLOW, A_SLOW)
            grip()
            top = press_all_and_check(k + 1, expected)
            if top is None:
                mv(tgt_block(SAFE_Z), V_SLOW, A_SLOW)
                raise Abort("{}층 끼움 실패 (기울어짐 또는 덜 들어감, 목표 {:.2f})".format(k + 1, expected))
            prev_top = top

            mv(tgt_block(SAFE_Z), V_SLOW, A_SLOW)
            log.info("{}층 완료 윗면 평균 z={:.2f}".format(k + 1, prev_top))

        log.info("2x3 {}층 쌓기 완료".format(N_LAYER))

    except Abort as e:
        log.error("중단: {}".format(e))
    except KeyboardInterrupt:
        log.warn("Ctrl+C 중단")
        try:
            stop_motion(DR_SSTOP)
        except Abort:
            pass
    finally:
        safe_release()
        rclpy.shutdown()


if __name__ == "__main__":
    main()