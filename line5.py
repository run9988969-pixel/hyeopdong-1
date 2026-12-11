# =========================================================
#  2x2 블럭 +X 일자 길 잇기 - ROS2 노드 버전 (DSR_ROBOT2, DART 2.12.1)
#  - ③에 꽉 끼운 2x2 블럭을 매번 집음 (사람이 리필 → 터미널 Enter)
#  - j = ROW_J 줄에 START_I 부터 +X로 2칸씩, N_BLOCK 개 이어 붙임
#  - 손가락은 Y쪽 면을 잡음 (X쪽은 이웃 블럭과 붙기 때문)
#  - 놓기: 판 Y + 회전만 흔들기 / 누르기: 가운데 진동 누르기
#  - 검사: 돌기 4개 위 높이 차이로 기울기 확인 → 높은 돌기 다시 누르기
#  - Tool / TCP 는 펜던트 설정 사용
#  실행: ros2 run rokey pick_line   (bringup 먼저 실행)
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
SAFE_Z   = 120.0      # 판 위 이동 높이

GRIP_C   = 30.3            # 판 줄에 맞는 그리퍼 각도
BLOCK_C  = GRIP_C - 90.0   # 손가락이 Y쪽 면을 잡도록 90° 회전

PICK_I, PICK_J = 0, 0      # ③ 모서리
ROW_J          = 5         # 길을 놓을 줄
START_I        = 2         # 첫 블럭 위치
STEP_I         = 2         # 2x2 블럭 = 2칸
N_BLOCK        = 5

PLACE_DY  = 0.5       # 그리퍼 90° 회전에 따른 Y 보정 (mm)
PLACE_GAP = 0.3       # 두 번째 블럭부터 +X로 띄워서 내려놓기 (mm)

CHECK_GRIP_DIR = True # 첫 블럭 집기 전 멈춰서 그리퍼 방향 확인

# ---------- 힘 / 확인 ----------
TOUCH_PUSH, TOUCH_TH = 20.0, 10.0
PRESS_STEPS = [20.0, 25.0, 30.0, 35.0]   # 40N에서 충돌 → 35N까지
PRESS_HOLD  = 2.0
TOL_UP      = 1.0
TOL_DOWN    = 4.0
TIMEOUT     = 10.0
REF_MIN, REF_MAX = 5.0, 25.0   # ③ 기준 윗면 정상 범위

# ---------- 기울기 검사 (돌기 4개 위) ----------
STUD_OFS   = PITCH_XY / 2.0    # 블럭 중심에서 돌기까지 (7.98mm)
STUD_POINTS = [("+X+Y", +1, +1), ("+X-Y", +1, -1),
               ("-X+Y", -1, +1), ("-X-Y", -1, -1)]
CHECK_PUSH, CHECK_TH = 15.0, 10.0
TILT_TOL    = 0.7     # 돌기 4개 높이 차이 허용 (mm)
MAX_REPRESS = 2

# ---------- 누를 때 미세 진동 (판 Y 방향만) ----------
PRESS_VIB_AMP    = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0]
PRESS_VIB_PERIOD = [1.0, 0.4, 1.0, 1.0, 1.0, 1.0]

# ---------- 놓을 때 흔들기 (판 Y + 회전, X 없음) ----------
WIGGLE_AMP     = [0.0, 1.5, 0.0, 0.0, 0.0, 1.0]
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
    node = rclpy.create_node("pick_line", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    from DSR_ROBOT2 import (
        set_user_cart_coord, set_ref_coord, movel,
        get_current_posx, task_compliance_ctrl, set_desired_force,
        release_force, release_compliance_ctrl, check_force_condition,
        check_position_condition, amove_periodic, set_digital_output, wait,
        DR_BASE, DR_AXIS_Z, DR_SSTOP, ON, OFF,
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
        def pt(i, j, z, ox=0.0, oy=0.0):    # i, j 칸 단위 (2x2 중심), ox/oy mm
            return posx(i * PITCH_XY + ox, j * PITCH_XY + oy, z, 0.0, 180.0, BLOCK_C)

        def pick_pt(z):
            return pt(PICK_I, PICK_J, z)

        def slot_pt(n, z, ox=0.0, oy=0.0):  # n번째 블럭 자리 (Y 보정 포함)
            return pt(START_I + STEP_I * n, ROW_J, z, ox=ox, oy=PLACE_DY + oy)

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
                rep = int(hold / PRESS_VIB_PERIOD[1]) + 1
                amove_periodic(amp=PRESS_VIB_AMP, period=PRESS_VIB_PERIOD,
                               atime=0.1, repeat=rep, ref=USER)
                wait(hold)
                stop_motion(DR_SSTOP)
                wait(0.3)
            elif hold > 0:
                wait(hold)
            z = cur_z()
            release_force()
            release_compliance_ctrl()
            return z

        # ---------- 쥔 채로 판 Y + 회전으로 흔들며 놓기 ----------
        def place_wiggle(z_ok):
            task_compliance_ctrl(STX_SOFT)
            wait(0.5)
            set_desired_force([0.0, 0.0, -TOUCH_PUSH, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD,
                           atime=0.2, repeat=20, ref=USER)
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
        def press_at(p_up, name, expected_z, z_ofs=0.0):
            """p_up: 누를 점 위(+10mm) 자세. z_ofs: 그 점의 정상 높이 차 (돌기 위면 +돌기높이)"""
            mv(p_up, V_SLOW, A_SLOW)
            z = None
            for f in PRESS_STEPS:
                z = force_down(f, f * 0.75, PRESS_HOLD, vib=True)
                if z <= expected_z + z_ofs + TOL_UP and z >= expected_z + z_ofs - TOL_DOWN:
                    log.info("   {} 누름 OK {}N z={:.2f}".format(name, f, z))
                    break
                log.warn("   {} {}N 부족 z={:.2f} 목표 {:.2f}".format(name, f, z, expected_z + z_ofs))
            mv(p_up, V_SLOW, A_SLOW)
            return z

        # ---------- 돌기 4개 위 높이 재기 (힘 빼고 10N) ----------
        def measure_studs(n, expected_z):
            zs = {}
            for name, sx, sy in STUD_POINTS:
                up = slot_pt(n, expected_z + 15.0, ox=sx * STUD_OFS, oy=sy * STUD_OFS)
                mv(up, V_SLOW, A_SLOW)
                zs[name] = force_down(CHECK_PUSH, CHECK_TH)
                mv(up, V_SLOW, A_SLOW)
            return zs

        # ---------- 가운데 누르기 + 기울기 검사 ----------
        def press_and_check(n, expected_z):
            # 1) 가운데(돌기 4개 사이) 진동 누르기
            z_c = press_at(slot_pt(n, expected_z + 10.0), "가운데", expected_z)
            if z_c is None or z_c > expected_z + TOL_UP:
                return None

            # 2) 돌기 4개 위 높이 비교 → 기울었으면 가장 높은 돌기 다시 누르기
            for r in range(MAX_REPRESS + 1):
                zs = measure_studs(n, expected_z)
                hi = max(zs, key=zs.get)
                lo = min(zs, key=zs.get)
                diff = zs[hi] - zs[lo]
                log.info("  {}번 검사: {} (차이 {:.2f})".format(
                    n + 1, ", ".join("{} {:.2f}".format(k, zs[k]) for k, _, _ in STUD_POINTS), diff))
                if diff <= TILT_TOL:
                    return z_c
                if r == MAX_REPRESS:
                    break
                log.warn("  기울어짐 → {} 돌기 다시 누르기 ({}/{})".format(hi, r + 1, MAX_REPRESS))
                sx, sy = [(a, b) for k, a, b in STUD_POINTS if k == hi][0]
                stud_ofs_z = zs[hi] - zs[lo]           # 높은 돌기는 낮은 돌기 높이까지 눌러야 함
                press_at(slot_pt(n, expected_z + 15.0, ox=sx * STUD_OFS, oy=sy * STUD_OFS),
                         hi, zs[lo] - stud_ofs_z * 0.0, 0.0)
            return None

        # =================================================
        #  메인
        # =================================================
        ref_top = 0.0

        for n in range(N_BLOCK):
            log.info("{}번 블럭 시작 (자리 i={}, j={})".format(n + 1, START_I + STEP_I * n, ROW_J))

            # 1) 두 번째부터: 직전 자리 위에서 리필 대기
            if n > 0:
                input(">>> ③에 2x2 블럭을 꽉 끼우고 Enter ({}번) ".format(n + 1))

            # 2) 첫 번째만: 닫은 그리퍼로 ③ 블럭 윗면(가운데) 측정
            mv(pick_pt(SAFE_Z), V_FAST, A_FAST)
            if n == 0:
                grip()
                mv(pick_pt(40.0), V_FAST, A_FAST)
                ref_top = force_down(TOUCH_PUSH, TOUCH_TH)
                log.info("기준 윗면 z={:.2f}".format(ref_top))
                if not (REF_MIN <= ref_top <= REF_MAX):
                    mv(pick_pt(SAFE_Z), V_SLOW, A_SLOW)
                    raise Abort("기준 윗면 이상 z={:.2f} (정상 {}~{}) → 그리퍼가 안 닫혔거나 ③에 블럭 없음"
                                .format(ref_top, REF_MIN, REF_MAX))
                mv(pick_pt(ref_top + 15.0), V_SLOW, A_SLOW)

            expected = ref_top          # 모든 블럭 윗면 = 판에 다 끼운 높이 (z=0 에서 잡음)

            # 3) ③ 블럭 집기
            release()
            mv(pick_pt(30.0), V_SLOW, A_SLOW)
            if n == 0 and CHECK_GRIP_DIR:
                input(">>> 손가락이 블럭의 Y쪽 면 양옆에 있으면 Enter, 아니면 Ctrl+C ")
            mv(pick_pt(10.0), V_SLOW, A_SLOW)
            mv(pick_pt(0.0), V_SLOW, A_SLOW)
            grip()
            mv(pick_pt(30.0), 10, 10)
            mv(pick_pt(SAFE_Z), V_FAST, A_FAST)

            # 4) n번째 자리에 놓기 (두 번째부터 +X로 살짝 띄움)
            gap = PLACE_GAP if n > 0 else 0.0
            mv(slot_pt(n, SAFE_Z, ox=gap), V_FAST, A_FAST)
            mv(slot_pt(n, 15.0, ox=gap), V_FAST, A_FAST)
            mv(slot_pt(n, 6.0, ox=gap), V_SLOW, A_SLOW)
            if not place_wiggle(ENGAGE_MARGIN):
                raise Abort("{}번 흔들기 실패 z={:.2f} 목표 {:.2f}".format(
                    n + 1, cur_z(), ENGAGE_MARGIN))
            log.info("{}번 내려놓은 z={:.2f} (다 끼우면 0.00)".format(n + 1, cur_z()))
            release()
            mv(slot_pt(n, expected + 10.0), V_SLOW, A_SLOW)

            # 5) 가운데 누르기 + 돌기 4개 기울기 검사
            grip()
            top = press_and_check(n, expected)
            if top is None:
                mv(slot_pt(n, SAFE_Z), V_SLOW, A_SLOW)
                raise Abort("{}번 끼움 실패 (기울어짐 또는 덜 들어감, 목표 {:.2f})".format(n + 1, expected))

            mv(slot_pt(n, SAFE_Z), V_SLOW, A_SLOW)
            log.info("{}번 완료 윗면 z={:.2f}".format(n + 1, top))

        log.info("2x2 블럭 {}개 길 잇기 완료".format(N_BLOCK))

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