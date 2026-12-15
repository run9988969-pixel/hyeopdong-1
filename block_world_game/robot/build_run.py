#!/usr/bin/env python3
# =========================================================
#  블록 월드 실행기 - 게임 JSON → 실제 로봇 (DSR_ROBOT2, DART 2.12.1)
#
#  게임에서 '내보내기'한 JSON 을 그대로 받아:
#    1) 변환 (tools/convert_to_robot.py 와 같은 계산)
#    2) 판 높이 측정: 첫 블록 자리의 판 돌기를 닫은 손가락으로 살짝 터치
#    3) 블록마다
#       레인 위 → 손가락 모아 살짝 누르기(블록 평평하게 + 레인 비었는지 확인)
#       → 2.5 mm 올라가 열기 → 잡는 높이로 내려가 잡기 → 들어 올리기
#       → (계획 결과가 '방향 바꾸기 자리'면) 내려놓고 손목 180° 돌려 다시 잡기
#       → 안전 높이로 판 위 이동 → 흔들며 내려놓기 → 열기
#       → 닫은 손가락으로 누를 칸 눌러 끼우고 높이 확인
#
#  'start' 입력 후 한 번에 진행한다 (--step 이면 단계마다 Enter).
#  --dry 는 로봇 없이 동작 목록만 출력한다 (bringup 불필요).
#
#  실행 (bringup 먼저, 펜던트 Tool/TCP = Tool Weight / GripperDA_v2):
#    python3 robot/build_run.py 작품.json --dry          # 동작 목록만
#    python3 robot/build_run.py 작품.json --upto 1       # 첫 블록만 실제로
#    python3 robot/build_run.py 작품.json --plan 작업.plan.json   # 계획기의 손목/다시 잡기 결정 사용
#
#  '가정' 표시 값은 실기 확인 전. 처음에는 블록 1개로 시험할 것.
# =========================================================
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))
from convert_to_robot import convert, validate  # noqa: E402

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
TOOL_NAME, TCP_NAME = "Tool Weight", "GripperDA_v2"     # 펜던트에서 켜져 있어야 함

# ---------- 속도 ----------
V_FAST, A_FAST = 80, 80
V_SLOW, A_SLOW = 25, 25
V_CREEP = 10

# ---------- 레인 출입 (레인 위로는 높이 못 올림) ----------
# 레인에서 잡은 뒤 LANE_LIFT 만큼만 들고, 그 높이 그대로 판 안쪽 '출입점'까지 수평으로 들어와서
# 거기서 안전 높이로 올라간다. 레인으로 갈 때는 반대 (출입점 위 안전 높이 → 내려옴 → 레인으로 수평).
# 출입점 = 레인 위치를 판 가장자리에서 LANE_ENTRY_IN 만큼 안쪽으로 당긴 점 (설정 lane_entry_in_mm)
LANE_ENTRY_IN = 60.0      # 판 가장자리에서 안쪽으로 (mm)
LANE_PATH_CLEAR = 40.0    # 레인 ↔ 출입점 낮은 통로 양옆 여유 (손가락·블록 반폭, mm)
LANE_PATH_ABOVE = 10.0    # 통로 높이가 놓인 블록 돌기 윗면보다 이만큼은 높아야 함 (mm)

# ---------- 드라이런 경로 검사 (--dry) ----------
HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]   # 드라이런 출발 자세 (실제는 현재 자세)
CHECK_STEPS = 12          # movel 한 번을 이만큼 나눠 IK 로 따라감
SINGULAR_DEG = 10.0       # J5(손목)·J3(팔꿈치)가 0° 에서 이만큼 안쪽이면 특이점 근처 경고
JUMP_DEG = 30.0           # 나눈 한 칸에서 관절이 이만큼 넘게 튀면 경고 (손목 뒤집힘)

# ---------- 높이 (mm) ----------
STUD_H = 4.5
SAFE_MIN_U = 120.0       # 판 위 이동 최소 높이 (사용자 좌표계 z)
SAFE_ABOVE_TOP = 40.0    # 지금까지 쌓인 가장 높은 윗면 + 이만큼 위로 이동
LANE_ABOVE = 40.0        # 레인 블록 (돌기) 윗면 위 대기 높이 - 가정 (레인 벽 높이 미정)
LANE_LIFT = 50.0         # 잡은 뒤 들어 올리는 높이 - 가정
PRESS_LIFT = 2.5         # 누른 뒤 열기 전에 올라가는 높이
PLACE_START = 6.0        # 놓기: 계산한 높이 + 이만큼에서 흔들기 시작 (pick_place 와 같음, 12/14 10→6)
ENGAGE_MARGIN = 3.0      # 흔들기: 놓기 높이 + 이만큼까지 내려가면 맞물린 것으로 봄

# ---------- 힘 ----------
LANE_PUSH, LANE_TH = 8.0, 6.0          # 레인 블록 살짝 누르기 (N) - 가정 5~10 N
LANE_EMPTY_MM = 8.0                    # 예상보다 이만큼 더 내려가면 레인이 빈 것
LANE_HIGH_MM = 4.0                     # 예상보다 이만큼 높으면 블록이 걸쳐 있음 → 경고
LANE_Z_TOL = 10.0                      # 레인 블록 윗면이 예상과 이만큼 넘게 다르면 중단 (좌표 Z 오류)
TOUCH_PUSH, TOUCH_TH = 15.0, 10.0      # 판 높이 측정
PRESS_STEPS = [20.0, 25.0, 30.0, 35.0] # 끼우기 (pick_place 와 같음)
PRESS_HOLD = 1.0
TOL_UP, TOL_DOWN = 1.0, 4.0            # 끼운 높이 허용 (목표보다 높으면 덜 들어감)
TIMEOUT = 10.0
LANE_TIMEOUT = 15.0                    # 레인 누르기 제한 시간 (8 N 은 느리게 내려감)
LANE_FORCE_START = 10.0                # 예상 접촉 높이 + 이만큼까지는 movel, 그 아래만 힘 제어

WIGGLE_AMP = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
WIGGLE_PERIOD = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]
WIGGLE_TIMEOUT = 5.0
SETTLE_TIME = 0.5
STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
F_DIR_Z = [0, 0, 1, 0, 0, 0]

GRIP_TIME, RESET_TIME = 1.0, 0.2


class Abort(Exception):
    pass


def vertical_abc(posx, yaw_off=0.0):
    """교시 자세의 손가락 방향만 남기고 툴을 정확히 아래로: (a, b, c) = (0, 180, c)"""
    m = R.from_euler('ZYZ', posx[3:6], degrees=True).as_matrix()
    yaw = np.degrees(np.arctan2(m[1, 0], m[0, 0])) + yaw_off
    c = (180.0 - yaw + 180.0) % 360.0 - 180.0          # ZYZ(0,180,c) 의 툴 x 방향 = 180 - c
    return [0.0, 180.0, round(c, 3)]


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# =========================================================
#  로봇 접근 계층: --dry 이면 출력만, 아니면 DSR_ROBOT2 호출
# =========================================================
class DryRobot:
    """--dry: 동작을 출력만. 기구학을 불러올 수 있으면 movel 마다 경로를 나눠 IK 로 따라가며
    도달 불가(작업공간 밖, 알람 1206)·특이점 근처(3205)·관절 튐을 미리 찾는다."""

    def __init__(self, cfg=None):
        self.z = {}
        self.kin, self.q, self.pose = None, None, None
        self.problems = []
        self.min_j5 = self.min_j3 = 999.0
        if cfg is not None:
            try:
                import plan_build
                self.kin, _ = plan_build.model(cfg)
                self.q = np.deg2rad(HOME_DEG)
                self.pose = self.kin.fk(self.q)
            except Exception as e:      # ROS 환경 없이도 드라이런은 되게
                print(f'  (경로 검사 생략: 기구학을 불러오지 못함 — {e})')

    def log(self, s):
        print('  · ' + s)

    def _goal(self, p, frame):
        if frame == 'user':
            return self.kin.user_pose(p[0], p[1], p[2], p[5])
        g = np.eye(4)
        g[:3, :3] = R.from_euler('ZYZ', p[3:6], degrees=True).as_matrix()
        g[:3, 3] = np.asarray(p[:3], float) / 1000.0
        return g

    def _check(self, p, frame, label):
        from scipy.spatial.transform import Slerp
        goal = self._goal(p, frame)
        a, b = self.pose, goal
        rots = Slerp([0, 1], R.from_matrix([a[:3, :3], b[:3, :3]]))
        q = self.q
        for i in range(1, CHECK_STEPS + 1):
            s = i / CHECK_STEPS
            m = np.eye(4)
            m[:3, :3] = rots([s]).as_matrix()[0]
            m[:3, 3] = a[:3, 3] + (b[:3, 3] - a[:3, 3]) * s
            nq = self.kin.ik(m, q)
            if nq is None:
                self.problems.append(f'도달 불가 (작업공간 밖?): {frame} {[round(v, 1) for v in p[:3]]} {label} ({s:.0%} 지점)')
                self.log(f'⚠ {self.problems[-1]}')
                self.pose = goal                          # 다음 동작은 목표에서 이어서 검사
                return
            jump = np.rad2deg(np.max(np.abs(nq - q)))
            if jump > JUMP_DEG:
                self.problems.append(f'관절 {jump:.0f}° 튐 (손목 뒤집힘?): {frame} {[round(v, 1) for v in p[:3]]} {label}')
                self.log(f'⚠ {self.problems[-1]}')
            q = nq
            j5, j3 = abs(np.rad2deg(q[4])), abs(np.rad2deg(q[2]))
            self.min_j5, self.min_j3 = min(self.min_j5, j5), min(self.min_j3, j3)
            if j5 < SINGULAR_DEG or j3 < SINGULAR_DEG:
                self.problems.append(f'특이점 근처 J5 {j5:.1f}° J3 {j3:.1f}°: {frame} {[round(v, 1) for v in p[:3]]} {label}')
                self.log(f'⚠ {self.problems[-1]}')
                break
        self.q, self.pose = q, goal

    def move(self, p, frame, v, label=''):
        self.log(f"movel {frame:4} [{', '.join(f'{x:8.2f}' for x in p)}] v={v} {label}")
        if self.kin is not None:
            self._check(p, frame, label)

    def cur_pose_base(self):
        return None

    def report(self):
        if self.kin is None:
            return
        print(f'\n경로 검사: movel 을 {CHECK_STEPS}칸씩 나눠 IK 로 따라감 · 최소 |J5| {self.min_j5:.1f}° · 최소 |J3| {self.min_j3:.1f}°')
        if self.problems:
            print(f'⚠ 문제 {len(self.problems)}건 — 실제 로봇에서 알람(1206 작업공간 밖 / 3205 특이점)이 날 수 있음:')
            for x in self.problems:
                print('   - ' + x)
        else:
            print('문제 없음 (모든 목표 도달 가능, 특이점·관절 튐 없음)')

    def grip(self):
        self.log('그리퍼 닫기')

    def release(self):
        self.log('그리퍼 열기')

    def force_down(self, frame, push, th, hold=0.0, label='', timeout=TIMEOUT):
        self.log(f'힘 제어로 내려가기 {push} N (멈춤 {th} N) {label} → 접촉 높이 측정')
        return None

    def wiggle_place(self, z_ok):
        self.log(f'흔들며 내려놓기 (사용자 z ≤ {z_ok:.2f} 이면 맞물림)')
        return True

    def cur_z(self, frame):
        return None

    def close(self):
        pass


class DsrRobot:
    def __init__(self, cfg):
        import rclpy
        import DR_init
        # 클래스 안에서 DR_init.__dsr__x 로 쓰면 파이썬이 이름을 _DsrRobot__dsr__x 로 바꿔 버림 → setattr 사용
        setattr(DR_init, '__dsr__id', ROBOT_ID)
        setattr(DR_init, '__dsr__model', ROBOT_MODEL)
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('block_world_run', namespace=ROBOT_ID)
        setattr(DR_init, '__dsr__node', self.node)
        import DSR_ROBOT2 as D        # 노드 등록 후 import
        from DR_common2 import posx
        from dsr_msgs2.srv import MoveStop
        self.D, self.posx, self.MoveStop = D, posx, MoveStop
        self.logger = self.node.get_logger()
        self.stop_cli = self.node.create_client(MoveStop, 'dsr_controller2/motion/move_stop')
        if not self.stop_cli.wait_for_service(timeout_sec=5.0):
            raise Abort('move_stop 서비스를 찾을 수 없음 (bringup / Discovery 확인)')
        tp = cfg['teach_points_base']
        P = {k: posx(*tp[k], *tp['abc'][k]) for k in ('P3', 'P1', 'P4')}
        self.USER = D.set_user_cart_coord(P['P3'], P['P1'], P['P4'], P['P3'], ref=D.DR_BASE)
        if self.USER is None or self.USER < 0:
            raise Abort('사용자 좌표계 생성 실패')
        self.log(f'사용자 좌표계 ID = {self.USER} (판 ③ 원점)')

    def log(self, s):
        self.logger.info(s)

    def ref(self, frame):
        return self.D.DR_BASE if frame == 'base' else self.USER

    def move(self, p, frame, v, label=''):
        self.D.movel(self.posx(*p), v=v, a=v, ref=self.ref(frame))

    def _io(self, ch):
        D = self.D
        D.set_digital_output(1, D.OFF)
        D.set_digital_output(2, D.OFF)
        D.wait(RESET_TIME)
        D.set_digital_output(ch, D.ON)
        D.wait(GRIP_TIME)

    def grip(self):
        self._io(1)

    def release(self):
        self._io(2)

    def safe_release(self):
        for f in (self.D.release_force, self.D.release_compliance_ctrl):
            try:
                f()
            except Exception:
                pass

    def cur_z(self, frame):
        pos, _ = self.D.get_current_posx(ref=self.ref(frame))
        return pos[2]

    def cur_pose_base(self):
        pos, _ = self.D.get_current_posx(ref=self.D.DR_BASE)
        return [float(v) for v in pos]

    def force_down(self, frame, push, th, hold=0.0, label='', timeout=TIMEOUT):
        D = self.D
        D.task_compliance_ctrl(STX_HARD)
        D.wait(0.5)
        D.set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
        t0 = time.time()
        while D.check_force_condition(D.DR_AXIS_Z, min=th) != 0:   # ROS2: 만족 = 0
            if time.time() - t0 > timeout:
                self.safe_release()
                raise Abort(f'접촉 실패 {label} ({push} N, {timeout} s)')
            D.wait(0.01)
        if hold > 0:
            D.wait(hold)
        z = self.cur_z(frame)
        D.release_force()
        D.release_compliance_ctrl()
        return z

    def stop_motion(self):
        req = self.MoveStop.Request()
        req.stop_mode = self.D.DR_SSTOP
        fut = self.stop_cli.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=3.0)
        if not fut.done():
            raise Abort('move_stop 응답 없음')

    def wiggle_place(self, z_ok):
        D = self.D
        D.task_compliance_ctrl(STX_SOFT)
        D.wait(0.5)
        D.set_desired_force([0.0, 0.0, -20.0, 0.0, 0.0, 0.0], dir=F_DIR_Z)
        D.amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD, atime=0.2, repeat=20, ref=D.DR_TOOL)
        t0, ok = time.time(), True
        while D.check_position_condition(D.DR_AXIS_Z, max=z_ok, ref=self.USER) != 0:
            if time.time() - t0 > WIGGLE_TIMEOUT:
                ok = False
                break
            D.wait(0.01)
        self.stop_motion()
        D.wait(SETTLE_TIME)
        D.release_force()
        D.release_compliance_ctrl()
        return ok

    def close(self):
        self.safe_release()
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


# =========================================================
#  조립 동작
# =========================================================
class Builder:
    def __init__(self, rb, cfg, step, dx=0.0, dy=0.0):
        self.rb, self.cfg, self.step = rb, cfg, step
        self.dx, self.dy = dx, dy                       # 놓기 오프셋 (사용자 좌표계 mm)
        self.g = cfg['grasp_from_top_mm']
        self.tip = cfg.get('finger_tip_below_tcp_mm', 3.0)
        self.O_z = cfg['teach_points_base']['P3'][2]    # 사용자 z=0 의 베이스 높이 (판 기울기 0.23° 무시)
        self.contact0 = None        # 판 돌기 윗면 터치 높이 (사용자 z, 닫은 손가락)
        self.max_top = cfg['plate_top_z']
        self.placed = []                                 # 지금까지 판에 있는 블록 (레인 통로 검사용)
        tp = cfg['teach_points_base']
        O = np.array(tp['P3'], float)
        X = np.array(tp['P1'], float) - O; X /= np.linalg.norm(X)
        Zv = np.cross(X, np.array(tp['P4'], float) - O); Zv /= np.linalg.norm(Zv)
        self.O, self.B = O, np.column_stack((X, np.cross(Zv, X), Zv))   # 베이스 = O + B @ 사용자
        self.board_w = cfg.get('board_mm', 24 * cfg.get('pitch_mm', 15.95))
        self.entry_in = float(cfg.get('lane_entry_in_mm', LANE_ENTRY_IN))
        self.lane_entry = cfg.get('lane_entry', True)

    # ---------- 레인 출입점 ----------
    def u2b(self, u):
        return self.O + self.B @ np.asarray(u, float)

    def b2u(self, b):
        return self.B.T @ (np.asarray(b, float) - self.O)

    def entry_point(self, t, base_z):
        """레인 t 의 출입점 (베이스 x, y) 와 통로 검사. base_z = 통로 높이 (베이스)."""
        lane_u = self.b2u(t['pick'][:3])
        lo, hi = self.entry_in, self.board_w - self.entry_in
        ex, ey = float(np.clip(lane_u[0], lo, hi)), float(np.clip(lane_u[1], lo, hi))
        path_z = base_z - self.O[2]                       # 통로 높이 (사용자 z, 판 기울기 무시 — safe_u 와 같은 근사)
        a, b = np.array(lane_u[:2]), np.array([ex, ey])
        for q in self.placed:
            top = q['block_top_z'] + (STUD_H if q['type'] != 'slope' else 0.0)
            if top + LANE_PATH_ABOVE <= path_z:
                continue
            w, d = (np.array(q.get('size_cells', [2, 2])) * self.cfg.get('pitch_mm', 15.95)) / 2.0
            c = np.array(q['place'][:2])
            # 통로 선분과 블록 중심 거리 (블록은 외접원으로 근사)
            ab = b - a
            s = 0.0 if not ab.any() else float(np.clip(np.dot(c - a, ab) / np.dot(ab, ab), 0, 1))
            dist = np.linalg.norm(a + s * ab - c)
            if dist < np.hypot(w, d) + LANE_PATH_CLEAR:
                raise Abort(f"레인 {t['lane']} ↔ 출입점 낮은 통로(사용자 z {path_z:.0f})에 순서 {q['order']} 블록"
                            f"(윗면 {top:.0f})이 걸림 → lane_entry_in_mm 조정 또는 놓는 순서 확인")
        e = self.u2b([ex, ey, 0.0])
        return float(e[0]), float(e[1])

    def safe_u(self):
        return max(SAFE_MIN_U, self.max_top + SAFE_ABOVE_TOP + 40.0)

    def rise_first(self):
        """시작할 때 지금 자세에서 비스듬히 가지 않고, 먼저 제자리에서 수직으로 안전 높이까지 올라간다.
        (중단 뒤 --start 로 이어 할 때 손이 블록 근처 낮은 곳에 있을 수 있음)"""
        rb = self.rb
        cur = rb.cur_pose_base()
        target = self.O_z + self.safe_u()
        if cur is None:
            rb.log(f'시작: 먼저 수직으로 안전 높이(베이스 z {target:.1f})까지 — 드라이런은 홈에서 출발로 봄')
            return
        if cur[2] < target - 1.0:
            rb.log(f'시작: 현재 베이스 z {cur[2]:.1f} → 제자리에서 수직으로 {target:.1f} 까지 올라감')
            rb.move([cur[0], cur[1], target, *cur[3:6]], 'base', V_SLOW, '먼저 수직 상승')
        else:
            rb.log(f'시작: 이미 안전 높이 위 (베이스 z {cur[2]:.1f} ≥ {target:.1f})')

    def pause(self, msg):
        if self.step:
            input(f'>>> {msg} — Enter 로 진행, Ctrl+C 로 중단 ')

    # ---------- 판 높이 측정 ----------
    def calibrate(self, t):
        rb = self.rb
        x, y = t['press'][0][:2] if t['press'] else t['place'][:2]
        x, y = x + self.dx, y + self.dy
        C = t['place'][5]
        rb.log(f'판 높이 측정: 첫 블록 자리 돌기 (사용자 {x:.2f}, {y:.2f})')
        self.pause('판 높이 측정 (닫은 손가락으로 판 돌기를 살짝 터치)')
        rb.grip()
        rb.move([x, y, self.safe_u(), 0, 180, C], 'user', V_FAST, '판 위')
        exp = self.cfg['plate_top_z'] + STUD_H + self.tip
        rb.move([x, y, exp + 15.0, 0, 180, C], 'user', V_SLOW, '터치 시작')
        z = rb.force_down('user', TOUCH_PUSH, TOUCH_TH, label='판 돌기')
        rb.move([x, y, self.safe_u(), 0, 180, C], 'user', V_SLOW)
        if z is not None:
            self.contact0 = z
            est = z - STUD_H - self.tip
            rb.log(f'판 돌기 접촉 z={z:.2f} → 판 윗면 추정 {est:.2f} (설정 {self.cfg["plate_top_z"]}, 손가락 끝 가정 {self.tip})')
            if abs(est - self.cfg['plate_top_z']) > 8.0:
                raise Abort(f'판 높이가 설정과 8 mm 넘게 다름 (측정 {est:.2f}) → 판·좌표계 확인')

    # ---------- 레인에서 집기 ----------
    def pick_lane(self, t):
        rb, p = self.rb, t['pick']
        abc = vertical_abc(p)
        stud = STUD_H if t['type'] != 'slope' else 0.0
        gz = p[2]                                            # 잡는 높이 (교시, 베이스 z)
        above = gz + self.g + stud + LANE_ABOVE
        exp_contact = gz + self.g + stud + self.tip           # 닫은 손가락 끝이 닿을 때 TCP
        safe_b = max(gz + LANE_LIFT, self.O_z + self.safe_u())
        rb.log(f"레인 {t['lane']} ({t['type']} {t['color']}) 집기")
        rb.grip()                                            # 누르기용으로 모음
        if self.lane_entry:
            ex, ey = self.entry_point(t, above)
            hb = self.O[2] + self.safe_u()
            rb.move([ex, ey, hb, *abc], 'base', V_FAST, '출입점 위 (판 안, 안전 높이)')
            rb.move([ex, ey, above, *abc], 'base', V_SLOW, '출입점에서 수직으로 내려옴')
            rb.move([p[0], p[1], above, *abc], 'base', V_SLOW, '레인 대기 (수평 진입)')
        else:
            rb.move([p[0], p[1], safe_b, *abc], 'base', V_FAST, '레인 위 (안전 높이)')
            rb.move([p[0], p[1], above, *abc], 'base', V_SLOW, '레인 대기')
        # 힘 제어는 느리므로 예상 접촉 10 mm 위까지는 천천히 movel (pick_place 와 같은 방식)
        rb.move([p[0], p[1], exp_contact + LANE_FORCE_START, *abc], 'base', V_CREEP, '누르기 시작 높이')
        z = rb.force_down('base', LANE_PUSH, LANE_TH, hold=0.3, label='레인 블록 누르기', timeout=LANE_TIMEOUT)
        if z is not None:
            d = z - exp_contact
            rb.log(f'레인 누르기 접촉 z={z:.2f} (예상 {exp_contact:.2f}, 차이 {d:+.2f})')
            if d < -LANE_EMPTY_MM:
                rb.move([p[0], p[1], above, *abc], 'base', V_SLOW)
                raise Abort(f"레인 {t['lane']} 비었음? (예상보다 {-d:.1f} mm 아래)")
            if d > LANE_HIGH_MM:
                rb.log(f'⚠ 블록 윗면이 예상보다 {d:.1f} mm 높음 → 레인 좌표 Z 를 {gz + d:.2f} 로 고치면 맞음')
            if abs(d) > LANE_Z_TOL:
                rb.move([p[0], p[1], above, *abc], 'base', V_SLOW)
                raise Abort(f"레인 {t['lane']} 블록 윗면이 예상과 {d:+.1f} mm 다름 (허용 ±{LANE_Z_TOL}) → 레인 좌표 Z 확인")
            top_z = z
        else:
            top_z = exp_contact
        # 잡는 높이 = 잰 윗면(돌기 위 접촉) − 손가락 끝 − 돌기 − 잡는 깊이(13.5). 교시 Z 는 위치 추정에만 씀
        grip_z = top_z - self.tip - stud - self.g
        rb.log(f'잡는 높이 z={grip_z:.2f} (윗면 − {self.g} mm, 교시 {gz:.2f}에서 {grip_z - gz:+.2f})')
        rb.move([p[0], p[1], top_z + PRESS_LIFT, *abc], 'base', V_CREEP, '살짝 올라감')
        rb.release()
        rb.move([p[0], p[1], grip_z, *abc], 'base', V_CREEP, '잡는 높이')
        rb.grip()
        rb.move([p[0], p[1], grip_z + LANE_LIFT, *abc], 'base', V_CREEP, '들어 올리기')
        if self.lane_entry:
            ex, ey = self.entry_point(t, grip_z + LANE_LIFT)
            rb.move([ex, ey, grip_z + LANE_LIFT, *abc], 'base', V_SLOW, '출입점으로 수평 진출 (판 안)')
            rb.move([ex, ey, self.O[2] + self.safe_u(), *abc], 'base', V_SLOW, '판 안에서 안전 높이로')
        else:
            rb.move([p[0], p[1], safe_b, *abc], 'base', V_SLOW)
        return self.g

    # ---------- 방향 바꾸기 자리 ----------
    def regrasp(self, t):
        rb, s = self.rb, self.cfg['regrasp_station']['pose']
        stud = STUD_H if t['type'] != 'slope' else 0.0
        a0, a1 = vertical_abc(s), vertical_abc(s, 180.0)
        gz = s[2]
        above = gz + self.g + stud + LANE_ABOVE
        safe_b = max(gz + LANE_LIFT, self.O_z + self.safe_u())
        rb.log('방향 바꾸기 자리: 내려놓고 손목 180° 돌려 다시 잡기')
        rb.move([s[0], s[1], safe_b, *a0], 'base', V_FAST, '자리 위')
        rb.move([s[0], s[1], above, *a0], 'base', V_SLOW)
        rb.move([s[0], s[1], gz + 6.0, *a0], 'base', V_CREEP, '내려놓기 직전')
        rb.move([s[0], s[1], gz + 1.0, *a0], 'base', V_CREEP)
        rb.release()
        rb.move([s[0], s[1], above, *a0], 'base', V_SLOW, '물러나기')
        rb.move([s[0], s[1], above, *a1], 'base', V_SLOW, '손목 180°')
        rb.move([s[0], s[1], gz, *a1], 'base', V_CREEP, '다시 잡는 높이')
        rb.grip()
        rb.move([s[0], s[1], gz + LANE_LIFT, *a1], 'base', V_CREEP)
        rb.move([s[0], s[1], safe_b, *a1], 'base', V_SLOW)

    # ---------- 판에 놓기 + 끼우기 ----------
    def place(self, t, C, g_meas=None):
        rb = self.rb
        X, Y, Z = t['place'][:3]
        # 놓기 높이 = 블록 윗면 − 실제 잡은 깊이. 판 높이를 쟀으면 그 값 기준
        plate = (self.contact0 - STUD_H - self.tip) if self.contact0 is not None else self.cfg['plate_top_z']
        top = plate + t['base_mm'] + t['height_mm']
        g = g_meas if g_meas is not None else self.g
        Z_new = top - g
        rb.log(f'놓기 높이 {Z_new:.2f} (윗면 {top:.2f} − 잡은 깊이 {g:.2f}; 계산값 {Z:.2f}에서 {Z_new - Z:+.2f})')
        approach = t['approach_z'] + (Z_new - Z)
        Z = Z_new
        X, Y = X + self.dx, Y + self.dy
        su = self.safe_u()
        rb.move([X, Y, su, 0, 180, C], 'user', V_FAST, '놓을 자리 위')
        rb.move([X, Y, approach, 0, 180, C], 'user', V_SLOW, '접근')
        rb.move([X, Y, Z + PLACE_START, 0, 180, C], 'user', V_SLOW, '흔들기 시작')
        if not rb.wiggle_place(Z + ENGAGE_MARGIN):
            rb.log(f'⚠ 흔들기 중 목표 높이 도달 못 함 (z={rb.cur_z("user")}) → 누르기로 확인')
        rb.release()
        # 닫은 손가락으로 누를 칸을 눌러 끼우기
        exp = (self.contact0 + t['base_mm'] + t['height_mm']) if self.contact0 is not None else None
        if t['type'] == 'slope':
            exp = None      # 지붕 높이(28.5)는 가정이라 확인하지 않고 누르기만
        for i, (px, py, top) in enumerate(t['press']):
            px, py = px + self.dx, py + self.dy
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW, f'누를 칸 {i + 1}')
            if i == 0:
                rb.grip()
            ok = False
            for f in PRESS_STEPS:
                z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'누르기 {f} N')
                if z is None or exp is None or exp - TOL_DOWN <= z <= exp + TOL_UP:
                    if z is not None:
                        rb.log(f'끼움 칸 {i + 1}: {f} N z={z:.2f}' + (f' (목표 {exp:.2f})' if exp is not None else ''))
                    ok = True
                    break
                rb.log(f'{f} N 부족 z={z:.2f} 목표 {exp:.2f}')
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW)
            if not ok:
                rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
                raise Abort(f"순서 {t['order']} 칸 {i + 1} 끼움 실패")
        rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
        self.max_top = max(self.max_top, t['block_top_z'])
        self.placed.append(t)


def main():
    ap = argparse.ArgumentParser(description='게임 JSON → 실제 로봇 조립')
    ap.add_argument('game_json', help='게임에서 내보낸 JSON')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--plan', help='plan_build.py 결과 (.plan.json): 손목 180°/다시 잡기 결정을 따름')
    ap.add_argument('--start', type=int, default=1, help='이 순서부터 (앞 블록은 이미 놓였다고 봄)')
    ap.add_argument('--upto', type=int, help='이 순서까지만')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    ap.add_argument('--step', action='store_true', help='단계마다 Enter 를 기다림 (기본: 한 번에 진행)')
    ap.add_argument('--dx', type=float, help='놓기 오프셋 x (사용자 mm, ③→① 쪽 +). 설정 place_offset 보다 우선')
    ap.add_argument('--dy', type=float, help='놓기 오프셋 y (사용자 mm, ③→④ 쪽 +). 설정 place_offset 보다 우선')
    ap.add_argument('--no-lane-entry', action='store_true',
                    help='예전 방식: 레인 바로 위에서 안전 높이까지 올림 (기본은 판 안 출입점에서 올림)')
    ap.add_argument('--no-calib', action='store_true', help='판 높이 측정 건너뜀 (끼움 높이 확인도 안 함)')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    data = json.loads(Path(a.game_json).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, use, _ = convert(data, cfg)
    missing = sorted({f"{t['type']}/{t['color']}" for t in tasks if not t.get('pick')})
    if missing:
        sys.exit('레인 좌표가 없는 블록: ' + ', '.join(missing))
    modes = {}
    if a.plan:
        for r in json.loads(Path(a.plan).read_text(encoding='utf-8'))['results']:
            if r.get('ok'):
                modes[r['order']] = (r.get('mode', '바로'), r.get('place_c'))
            else:
                print(f"⚠ 계획 실패 블록: 순서 {r['order']} — {r.get('error', '')[:80]}")
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))
    run = [t for t in tasks if t['order'] >= a.start and (a.upto is None or t['order'] <= a.upto)]
    print(f"블록 {len(run)}개 실행 예정 (전체 {len(tasks)}) · {'드라이런' if a.dry else '실제 로봇'}")
    print(f"놓기 오프셋 dx={dx:+.2f} dy={dy:+.2f} mm (사용자 좌표계" + (', 명령줄 지정)' if a.dx is not None or a.dy is not None else ', 설정 파일)'))
    for t in run:
        m = modes.get(t['order'], ('바로', None))[0]
        print(f"  {t['order']:>3} {t['type']:5} {t['color']:6} 레인 {t['lane']}  놓기 ({t['place'][0]:.2f}, {t['place'][1]:.2f}, {t['place'][2]:.2f})  {m}")
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 레인 블록, 판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot(cfg) if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=a.step and not a.dry, dx=dx, dy=dy)
    # 이미 놓인 블록 높이 반영 (--start)
    b.board_w = data['board']['cols'] * data['board']['pitch_mm']
    b.lane_entry = not a.no_lane_entry
    for t in tasks:
        if t['order'] < a.start:
            b.max_top = max(b.max_top, t['block_top_z'])
            b.placed.append(t)
    try:
        if run:
            b.rise_first()
        if not a.no_calib and run:
            b.calibrate(run[0])
        for t in run:
            mode, pc = modes.get(t['order'], ('바로', None))
            C = pc if pc is not None else t['place'][5]
            if t['type'] == 'slope' and mode == '손목 180°':
                raise Abort('지붕은 손목만 180° 돌리면 높은 쪽이 바뀜 (계획 결과 확인)')
            b.pause(f"순서 {t['order']} {t['type']} {t['color']} ({mode})")
            g_meas = b.pick_lane(t)
            if mode == '방향 바꾸기 자리':
                b.regrasp(t)
                g_meas = None      # 다시 잡은 깊이는 자리 교시값 기준 (설정값 사용)
            b.place(t, C, g_meas)
            rb.log(f"순서 {t['order']} 완료")
        rb.log('조립 완료')
        if a.dry:
            rb.report()
    except Abort as e:
        print(f'중단: {e}')
        sys.exit(1)
    except KeyboardInterrupt:
        print('Ctrl+C 중단')
        if not a.dry:
            try:
                rb.stop_motion()
            except Exception:
                pass
        sys.exit(1)
    finally:
        rb.close()


if __name__ == '__main__':
    main()
