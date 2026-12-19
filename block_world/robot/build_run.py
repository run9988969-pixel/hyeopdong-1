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
#
#  이상 표시 (12/15 추가, 터미널 출력만 · 동작·흐름은 원래와 같음):
#    - 두산 함수(movel, 그리퍼 IO, 힘 제어)가 실패(-1)를 돌려주면 ⚠ 와 로봇 상태·마지막 알람 출력
#    - movel 뒤 실제 위치가 목표와 1 mm 넘게 다르면 ⚠ 출력
#    - 이동이 예상보다 오래 안 끝나면 몇 초마다 ⏳ 출력
#    - 어느 경우에도 멈추거나 건너뛰지 않음 (원래 코드처럼 다음 줄로 진행)
# =========================================================
import argparse
import json
import sys
import threading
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

# ---------- 지붕(slope) 레인 집기 (12/15) ----------
# 지붕은 윗면이 경사라 가운데를 누르면 잰 높이로 잡는 높이를 정할 수 없음 →
#   1) 평평한 돌기 쪽으로 옮겨 눌러서 '레인이 비었는지'만 확인
#   2) 잡기는 교시한 Z(레인 pick 의 z)로
SLOPE_PLACE_DX = -5.0                  # 지붕을 판에 놓을 때 사용자 좌표계 X 로 이만큼 더 옮김 (놓기·누를 칸 모두, 12/15)
SLOPE_PLACE_DY = 0.0                   # 사용자 좌표계 Y
SLOPE_PLACE_DZ = -5.0                  # 지붕을 내려놓을 때 계산한 놓기 높이보다 이만큼 더 아래로 (흔들기 시작·맞물림 판정 모두, 12/15)
SLOPE_PRESS_DX = 0.0                   # 누르는 위치 오프셋 (베이스 X, mm). 12/15: 8.0 → 0 (더 이동하지 않음)
SLOPE_PRESS_DY = 0.0                   # 누르는 위치 오프셋 (베이스 Y, mm)
#   레인별로 다르게 하려면 robot_config.json 레인에 "press_dxy": [dx, dy] 를 넣으면 그 값이 우선
SLOPE_FORCE_START = 30.0               # 지붕은 닿는 높이를 몰라 예상 접촉 + 이만큼 위부터 힘 제어 (부딪혀 안전정지 방지)
SLOPE_LANE_TIMEOUT = 30.0              # 지붕 확인 누르기 제한 시간 (s). 8 N 은 초당 약 1.7 mm 라 30 mm 위에서 시작하면 15 s 로는 모자람 (12/15)

WIGGLE_AMP = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
WIGGLE_PERIOD = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]
WIGGLE_TIMEOUT = 5.0
SETTLE_TIME = 0.5
STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
F_DIR_Z = [0, 0, 1, 0, 0, 0]

GRIP_TIME, RESET_TIME = 1.0, 0.2

# ---------- 이상 표시 (출력만) ----------
POS_TOL_MM = 1.0           # movel 뒤 실제 위치가 목표와 이만큼 넘게 다르면 경고
SLOW_AFTER = 10.0          # 이동이 예상 시간보다 이만큼(초) 더 걸리면 경고 시작
SLOW_EVERY = 5.0           # 그 뒤 이 간격으로 다시 경고

# 두산 get_robot_state() 값 (dsr_common2/include/DRFC.h)
STATE_NAMES = {0: 'INITIALIZING 초기화 중', 1: 'STANDBY 대기', 2: 'MOVING 동작 중', 3: 'SAFE_OFF 서보 꺼짐',
               4: 'TEACHING 직접교시', 5: 'SAFE_STOP 안전정지', 6: 'EMERGENCY_STOP 비상정지', 7: 'HOMMING 원점 복귀',
               8: 'RECOVERY 복구 모드', 9: 'SAFE_STOP2 안전정지2', 10: 'SAFE_OFF2 서보 꺼짐2', 15: 'NOT_READY 준비 안 됨'}


def warn_print(s):
    """이상 표시: 터미널에만 출력 (출력이 실패해도 무시)"""
    try:
        print(s, flush=True)
    except Exception:
        pass


class SlowWatch:
    """블로킹 호출이 예상보다 오래 걸리면 터미널에 ⏳ 만 출력. 로봇 함수는 부르지 않음 (두산 호출은 동시에 부르면 안 됨)"""

    def __init__(self, what, expect):
        self.what, self.expect, self.ev = what, expect, threading.Event()

    def __enter__(self):
        self.t0 = time.time()
        threading.Thread(target=self._run, daemon=True).start()
        return self

    def __exit__(self, *exc):
        self.ev.set()
        return False

    def _run(self):
        at = self.expect + SLOW_AFTER
        while not self.ev.wait(0.5):
            el = time.time() - self.t0
            if el >= at:
                warn_print(f'⏳ [{self.what}] {el:.0f}초째 안 끝남 (예상 약 {self.expect:.0f}초) '
                           '→ 펜던트 알람·비상정지·안전정지·서보 상태 확인')
                at += SLOW_EVERY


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
    def __init__(self):
        self.z = {}

    def log(self, s):
        print('  · ' + s)

    def move(self, p, frame, v, label=''):
        self.log(f"movel {frame:4} [{', '.join(f'{x:8.2f}' for x in p)}] v={v} {label}")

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

    # ---------- 이상 표시 (출력만, 흐름은 바꾸지 않음) ----------
    def _status(self):
        """로봇 상태·마지막 알람을 한 번 읽어 문자열로 (읽기 실패도 문자열로)"""
        D, out = self.D, []
        try:
            st = D.get_robot_state()
            out.append(f'로봇 상태 {st} ' + (STATE_NAMES.get(st, '?') if isinstance(st, int) else ''))
        except Exception as e:
            out.append(f'로봇 상태 읽기 실패 {e!r}')
        try:
            al = D.get_last_alarm()
            out.append(f'마지막 알람 {al}'.replace('\n', ' '))
        except Exception as e:
            out.append(f'마지막 알람 읽기 실패 {e!r}')
        return out

    def _report(self, ret, what):
        """두산 함수 반환값이 0(성공)이 아니면 경고만 출력하고 그대로 진행"""
        if ret == 0:
            return
        warn_print(f'⚠ {what} 실패 (반환값 {ret}) — 원래 코드처럼 다음 동작으로 진행')
        for line in self._status():
            warn_print(f'    {line}')

    def move(self, p, frame, v, label=''):
        D, name = self.D, (label or f'이동 ({frame})')
        tgt = [float(x) for x in p]
        try:
            pos, _ = D.get_current_posx(ref=self.ref(frame))
            dist = float(np.linalg.norm(np.subtract([pos[i] for i in range(3)], tgt[:3])))
        except Exception:
            dist = None
        expect = 2.0 * dist / max(v, 1) + 2.0 if dist is not None else 10.0
        with SlowWatch(f'이동 {name}', expect):
            ret = D.movel(self.posx(*p), v=v, a=v, ref=self.ref(frame))
        self._report(ret, f"이동 '{name}' (movel {frame} [{', '.join(f'{x:.2f}' for x in tgt)}])")
        try:
            pos, _ = D.get_current_posx(ref=self.ref(frame))
            err = float(np.linalg.norm(np.subtract([pos[i] for i in range(3)], tgt[:3])))
            if err > POS_TOL_MM:
                warn_print(f"⚠ 이동 '{name}' 뒤 위치가 목표와 {err:.1f} mm 다름 "
                           f"(현재 [{', '.join(f'{float(pos[i]):.2f}' for i in range(3))}]) — 그대로 진행")
        except Exception as e:
            warn_print(f"⚠ 이동 '{name}' 뒤 현재 위치 읽기 실패 {e!r}")

    def _io(self, ch):
        D = self.D
        what = '그리퍼 닫기' if ch == 1 else '그리퍼 열기'
        self._report(D.set_digital_output(1, D.OFF), f'{what}: DO1 끄기')
        self._report(D.set_digital_output(2, D.OFF), f'{what}: DO2 끄기')
        D.wait(RESET_TIME)
        self._report(D.set_digital_output(ch, D.ON), f'{what}: DO{ch} 켜기')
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

    def force_down(self, frame, push, th, hold=0.0, label='', timeout=TIMEOUT):
        D = self.D
        self._report(D.task_compliance_ctrl(STX_HARD), f'{label}: 순응 제어 켜기')
        D.wait(0.5)
        self._report(D.set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z), f'{label}: 힘 설정')
        t0 = time.time()
        while D.check_force_condition(D.DR_AXIS_Z, min=th) != 0:   # ROS2: 만족 = 0
            if time.time() - t0 > timeout:
                try:
                    zz = self.cur_z(frame)
                    warn_print(f'⚠ {label}: {timeout} s 안에 {th} N 에 안 닿음 · 그때 z={zz:.2f}')
                except Exception:
                    pass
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
        self._report(D.task_compliance_ctrl(STX_SOFT), '흔들기: 순응 제어 켜기')
        D.wait(0.5)
        self._report(D.set_desired_force([0.0, 0.0, -20.0, 0.0, 0.0, 0.0], dir=F_DIR_Z), '흔들기: 힘 설정')
        self._report(D.amove_periodic(amp=WIGGLE_AMP, period=WIGGLE_PERIOD, atime=0.2, repeat=20, ref=D.DR_TOOL),
                     '흔들기 동작 (amove_periodic)')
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

    def safe_u(self):
        return max(SAFE_MIN_U, self.max_top + SAFE_ABOVE_TOP + 40.0)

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
        if t['type'] == 'slope':
            return self.pick_lane_slope(t)
        rb, p = self.rb, t['pick']
        abc = vertical_abc(p)
        stud = STUD_H if t['type'] != 'slope' else 0.0
        gz = p[2]                                            # 잡는 높이 (교시, 베이스 z)
        above = gz + self.g + stud + LANE_ABOVE
        exp_contact = gz + self.g + stud + self.tip           # 닫은 손가락 끝이 닿을 때 TCP
        safe_b = max(gz + LANE_LIFT, self.O_z + self.safe_u())
        rb.log(f"레인 {t['lane']} ({t['type']} {t['color']}) 집기")
        rb.grip()                                            # 누르기용으로 모음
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
        rb.move([p[0], p[1], safe_b, *abc], 'base', V_SLOW)
        return self.g

    # ---------- 레인에서 집기: 지붕 전용 ----------
    def pick_lane_slope(self, t):
        """지붕: 돌기 쪽(오프셋 위치)을 눌러 레인이 비었는지만 확인 → 교시 Z 로 잡기"""
        rb, p = self.rb, t['pick']
        abc = vertical_abc(p)
        gz = p[2]                                            # 잡는 높이 (교시, 베이스 z) - 그대로 사용
        lane_cfg = self.cfg['lanes'].get(f"slope/{t['color']}", {})
        pdx, pdy = lane_cfg.get('press_dxy') or (SLOPE_PRESS_DX, SLOPE_PRESS_DY)
        qx, qy = p[0] + pdx, p[1] + pdy                      # 누르는 위치
        above = gz + self.g + LANE_ABOVE
        exp_contact = gz + self.g + self.tip                  # 대략의 예상 (확인용)
        safe_b = max(gz + LANE_LIFT, self.O_z + self.safe_u())
        rb.log(f"레인 {t['lane']} (slope {t['color']}) 집기 · 지붕: 누르기 위치 오프셋 "
               f"({pdx:+.1f}, {pdy:+.1f}) mm, 잡기는 교시 Z {gz:.2f}")
        # 1) 확인 누르기 (돌기 쪽)
        rb.grip()                                            # 누르기용으로 모음
        rb.move([qx, qy, safe_b, *abc], 'base', V_FAST, '레인 위 (안전 높이)')
        rb.move([qx, qy, above, *abc], 'base', V_SLOW, '레인 대기 (누를 곳 위)')
        rb.move([qx, qy, exp_contact + SLOPE_FORCE_START, *abc], 'base', V_CREEP, '누르기 시작 높이')
        z = rb.force_down('base', LANE_PUSH, LANE_TH, hold=0.3, label='지붕 레인 확인 누르기', timeout=SLOPE_LANE_TIMEOUT)
        if z is not None:
            d = z - exp_contact
            rb.log(f'지붕 레인 누르기 접촉 z={z:.2f} (대략 예상 {exp_contact:.2f}, 차이 {d:+.2f}) · 높이는 확인용, 잡기에 안 씀')
            if d < -LANE_EMPTY_MM:
                rb.move([qx, qy, above, *abc], 'base', V_SLOW)
                raise Abort(f"레인 {t['lane']} 비었음? (예상보다 {-d:.1f} mm 아래)")
        # 2) 위로 빠져서 원래 잡는 자리 위로 → 열고 교시 Z 로 내려가 잡기
        rb.move([qx, qy, above, *abc], 'base', V_SLOW, '누른 뒤 위로')
        rb.move([p[0], p[1], above, *abc], 'base', V_SLOW, '잡는 자리 위')
        rb.release()
        rb.move([p[0], p[1], gz, *abc], 'base', V_CREEP, '잡는 높이 (교시 Z)')
        rb.grip()
        rb.move([p[0], p[1], gz + LANE_LIFT, *abc], 'base', V_CREEP, '들어 올리기')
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
        if t['type'] == 'slope':
            Z_new += SLOPE_PLACE_DZ
            rb.log(f'지붕 놓기 높이 보정 {SLOPE_PLACE_DZ:+.1f} mm')
        rb.log(f'놓기 높이 {Z_new:.2f} (윗면 {top:.2f} − 잡은 깊이 {g:.2f}; 계산값 {Z:.2f}에서 {Z_new - Z:+.2f})')
        approach = t['approach_z'] + (Z_new - Z)
        Z = Z_new
        # 놓기 오프셋: 전체 (--dx/--dy, place_offset) + 지붕이면 지붕 보정 (사용자 좌표계)
        odx, ody = self.dx, self.dy
        if t['type'] == 'slope':
            odx, ody = odx + SLOPE_PLACE_DX, ody + SLOPE_PLACE_DY
            rb.log(f'지붕 놓기 보정 ({SLOPE_PLACE_DX:+.1f}, {SLOPE_PLACE_DY:+.1f}) mm (사용자 좌표계)')
        X, Y = X + odx, Y + ody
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
            px, py = px + odx, py + ody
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

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=a.step and not a.dry, dx=dx, dy=dy)
    # 이미 놓인 블록 높이 반영 (--start)
    for t in tasks:
        if t['order'] < a.start:
            b.max_top = max(b.max_top, t['block_top_z'])
    try:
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
