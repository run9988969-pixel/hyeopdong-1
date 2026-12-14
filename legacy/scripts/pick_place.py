# =========================================================
#  사용자 좌표계 3층 쌓기 - ROS2 노드 버전 (DSR_ROBOT2, DART 2.12.1)
#  - 매번 ③ 모서리에서 2x2 블럭을 집음 (사람이 리필 → 터미널 Enter)
#  - 같은 목표 위치에 3층까지 일자로 쌓기
#  - 층 높이 = 바로 아래층 실측 윗면 + PITCH_Z
#  - Tool / TCP 는 펜던트 설정 사용 (자동 모드에서는 set_tool, set_tcp 거부됨)
#  실행: ros2 run rokey pick_place   (bringup 먼저 실행)
# =========================================================
import time
import rclpy
import DR_init

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# 펜던트에서 이 이름이 켜져 있어야 함 (판 티칭 때와 같은 TCP)
TOOL_NAME = "Tool Weight"
TCP_NAME  = "GripperDA_v2"

# ---------- 판 / 쌓기 설정 ----------
PITCH_XY = 15.95      # 판 돌기 간격 (실측)
PITCH_Z  = 19.0       # 블럭 한 층 높이
GRIP_C   = 30.3       # 판 줄에 맞는 그리퍼 각도: ABC = (0, 180, 30.3)
SAFE_Z   = 120.0      # 판 위 이동 높이

N_LAYER            = 3
PICK_I, PICK_J     = 0, 0      # 집는 위치 = ③ 모서리
TARGET_I, TARGET_J = 5, 5      # 쌓을 위치

# ---------- 힘 / 확인 ----------
TOUCH_PUSH, TOUCH_TH = 20.0, 10.0
PRESS_STEPS = [20.0, 25.0, 30.0, 35.0]
PRESS_HOLD  = 1.0
TOL_UP      = 1.0      # 목표보다 이만큼 높으면 = 덜 들어감 → 실패
TOL_DOWN    = 4.0      # 목표보다 이만큼 낮아도 통과
TIMEOUT     = 10.0

# 기준 윗면 정상 범위 (펜던트 실측 약 14.2)
# 벗어나면 그리퍼가 안 닫혔거나 ③에 블럭이 없는 것 → 중단
REF_MIN, REF_MAX = 5.0, 25.0

# ---------- 흔들기 ----------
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

GRIP_TIME  = 1.0      # 그리퍼 동작 대기 (초)
RESET_TIME = 0.2      # 신호를 둘 다 OFF로 내린 뒤 쉬는 시간 (초)


class Abort(Exception):
    """작업 중단 (DRL의 tp_popup 알람 + exit 대신)"""
    pass


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("pick_place", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    # 노드 등록 '후'에 import 해야 함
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

    # 서비스는 /dsr01/dsr_controller2/... 아래에 있음
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")

    # ---------- DRL에만 있던 함수 대체 ----------
    def stop_motion(mode=DR_SSTOP):          # DRL stop(DR_SSTOP) 대체
        if not stop_cli.wait_for_service(timeout_sec=2.0):
            raise Abort("move_stop 서비스 없음 → 흔들기를 멈출 수 없음")
        req = MoveStop.Request()
        req.stop_mode = mode
        fut = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if not fut.done():
            raise Abort("move_stop 응답 없음")

    def safe_release():                      # 힘 제어가 켜져 있으면 끄기
        for f in (release_force, release_compliance_ctrl):
            try:
                f()
            except Exception:
                pass

    # ---------- 그리퍼 (RG2는 신호가 바뀔 때 반응 → 먼저 둘 다 OFF) ----------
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
        # 실행 전 move_stop 서비스가 있는지 먼저 확인 (없으면 바로 중단)
        log.info("[준비 1/4] move_stop 서비스 확인")
        if not stop_cli.wait_for_service(timeout_sec=5.0):
            raise Abort("move_stop 서비스를 찾을 수 없음 (bringup / Discovery 확인)")

        # 자동 모드에서는 set_tool / set_tcp 가 거부됨 → 펜던트 설정 사용
        log.info("[준비 2/4] Tool / TCP 는 펜던트 설정 사용 ({} / {})".format(TOOL_NAME, TCP_NAME))

        # 그리퍼 상태 맞추기 (로봇은 움직이지 않음)
        log.info("[준비 3/4] 그리퍼 초기화: 열기 → 닫기")
        release()
        grip()

        # ---------- 판 티칭 점 (베이스 기준) ----------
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
        def stud(i, j, z):
            return posx(i * PITCH_XY, j * PITCH_XY, z, 0.0, 180.0, GRIP_C)

        def mv(p, v, a):
            movel(p, v=v, a=a, ref=USER)

        def cur_z():
            pos, sol = get_current_posx(ref=USER)
            return pos[2]

        # ROS2 버전: 조건 만족 = 0, 불만족 = -1
        def force_ok(th):
            return check_force_condition(DR_AXIS_Z, min=th) == 0

        def pos_ok(zmin=None, zmax=None):
            kw = {}
            if zmin is not None: kw["min"] = zmin
            if zmax is not None: kw["max"] = zmax
            return check_position_condition(DR_AXIS_Z, ref=USER, **kw) == 0

        # ---------- 힘으로 내려서 접촉 z 반환 ----------
        def force_down(push, th, hold=0.0):
            task_compliance_ctrl(STX_HARD)
            wait(0.5)
            set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            t0 = time.time()
            while not force_ok(th):
                if time.time() - t0 > TIMEOUT:
                    safe_release()
                    raise Abort("접촉 실패 ({}N)".format(push))
                wait(0.01)
            if hold > 0:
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
            amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD,
                           atime=0.2, repeat=20, ref=DR_TOOL)
            t0 = time.time()
            ok = True
            while not pos_ok(zmax=z_ok):
                if time.time() - t0 > WIGGLE_TIMEOUT:
                    ok = False
                    break
                wait(0.01)
            stop_motion(DR_SSTOP)        # 흔들기 멈춤
            wait(SETTLE_TIME)            # 20N으로 더 눌러서 끝까지
            release_force()
            release_compliance_ctrl()
            return ok

        # ---------- 단계적으로 눌러 끼우고 확인 ----------
        def press_and_check(expected_z):
            for f in PRESS_STEPS:
                z = force_down(f, f * 0.75, PRESS_HOLD)
                if expected_z - TOL_DOWN <= z <= expected_z + TOL_UP:
                    log.info("끼움 OK {}N z={:.2f} 목표 {:.2f}".format(f, z, expected_z))
                    return z
                log.warn("{}N 부족 z={:.2f} 목표 {:.2f}".format(f, z, expected_z))
            return None

        # =================================================
        #  메인
        # =================================================
        ref_top  = 0.0
        prev_top = 0.0

        for k in range(N_LAYER):
            # 1) ③ 위로 이동 (2층부터 리필 대기)
            log.info("{}층 시작: ③ 위로 이동".format(k + 1))
            mv(stud(PICK_I, PICK_J, SAFE_Z), V_FAST, A_FAST)
            if k > 0:
                input(">>> ③에 블럭을 꽉 끼우고 Enter ({}층) ".format(k + 1))

            # 2) 첫 번째만: 닫은 그리퍼로 ③ 블럭 윗면 측정 + 범위 검사
            if k == 0:
                grip()
                mv(stud(PICK_I, PICK_J, 40.0), V_FAST, A_FAST)
                ref_top = force_down(TOUCH_PUSH, TOUCH_TH)
                log.info("기준 윗면 z={:.2f}".format(ref_top))
                if not (REF_MIN <= ref_top <= REF_MAX):
                    mv(stud(PICK_I, PICK_J, SAFE_Z), V_SLOW, A_SLOW)
                    raise Abort("기준 윗면 이상 z={:.2f} (정상 {}~{}) → 그리퍼가 안 닫혔거나 ③에 블럭 없음"
                                .format(ref_top, REF_MIN, REF_MAX))
                mv(stud(PICK_I, PICK_J, ref_top + 15.0), V_SLOW, A_SLOW)

            # 3) 이번 층 높이 계산
            expected = ref_top if k == 0 else prev_top + PITCH_Z
            z_k = expected - ref_top
            log.info("{}층 계산: 윗면 {:.2f}, 잡는 높이 {:.2f}".format(k + 1, expected, z_k))

            # 4) ③ 블럭 집기
            release()
            mv(stud(PICK_I, PICK_J, 10.0), V_SLOW, A_SLOW)
            mv(stud(PICK_I, PICK_J, 0.0), V_SLOW, A_SLOW)
            grip()
            mv(stud(PICK_I, PICK_J, 30.0), 10, 10)
            mv(stud(PICK_I, PICK_J, SAFE_Z), V_FAST, A_FAST)

            # 5) 목표 위치에 흔들면서 내려놓기
            mv(stud(TARGET_I, TARGET_J, SAFE_Z), V_FAST, A_FAST)
            mv(stud(TARGET_I, TARGET_J, z_k + 15.0), V_FAST, A_FAST)
            mv(stud(TARGET_I, TARGET_J, z_k + 6.0), V_SLOW, A_SLOW)
            if not place_wiggle(z_k + ENGAGE_MARGIN):
                raise Abort("{}층 흔들기 실패 z={:.2f} 목표 {:.2f}".format(
                    k + 1, cur_z(), z_k + ENGAGE_MARGIN))
            log.info("{}층 내려놓은 z={:.2f} (다 끼우면 {:.2f})".format(k + 1, cur_z(), z_k))
            release()

            # 6) 닫은 그리퍼로 윗면을 눌러 끼우기 + 확인
            mv(stud(TARGET_I, TARGET_J, expected + 10.0), V_SLOW, A_SLOW)
            grip()
            top = press_and_check(expected)
            if top is None:
                msg = "{}층 끼움 실패 z={:.2f} 목표 {:.2f} (기준 {:.2f})".format(
                    k + 1, cur_z(), expected, ref_top)
                mv(stud(TARGET_I, TARGET_J, SAFE_Z), V_SLOW, A_SLOW)
                raise Abort(msg)
            prev_top = top

            mv(stud(TARGET_I, TARGET_J, SAFE_Z), V_SLOW, A_SLOW)
            log.info("{}층 완료 윗면 z={:.2f}".format(k + 1, prev_top))

        log.info("{}층 쌓기 완료".format(N_LAYER))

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