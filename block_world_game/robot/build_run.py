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
#
#  '가정' 표시 값은 실기 확인 전. 처음에는 블록 1개로 시험할 것.
# =========================================================
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import path_plan  # noqa: E402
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
# 12/17 공정 시간 줄이기: 이동 높이 위 공중 이동만 빠르게 (도착 자세는 같아 위치 오차는 그대로). 값은 가정
V_AIR_EMPTY, A_AIR_EMPTY = 200, 150     # 빈 손 (레인으로 갈 때 등)
V_AIR_HELD, A_AIR_HELD = 130, 80        # 블록 든 손: 가속은 예전(80) 그대로 낮게 → 손 안에서 안 밀리게
BLEND_R = 10.0                          # 공중 경유점(들어 올림 끝·이동 끝)에서 멈추지 않고 이어 가는 반경 mm (그만큼 모서리를 안쪽으로 질러감)
LANE_EXIT = 10.0                        # 레인에서 잡고 이만큼(레인 벽 빠져나올 때)만 천천히 올림
# 손목 나눠 돌리기 (12/16): 손목 C 가 크게 바뀌는 이동은 '그 자리에서 조인트 6만 천천히' 돌린 뒤 자세 고정 직선 이동
# (지붕 높은 쪽 +180° 를 이동과 한 번에 하면 조인트 4~5 가 순간적으로 빨라짐). 값은 가정
WRIST_TURN_MIN = 120.0     # 이보다 크게 바뀔 때만 나눔 (°). 일반 블록 레인↔판 ~90° 는 그대로 (7층 탑 문제 없었음)
WRIST_VEL = 20.0           # 조인트 6 속도 (°/s). 12/16 30 → 20 (블록 든 채 삐걱임)
WRIST_ACC = 10.0           # 조인트 6 가속 (°/s²). 출발·멈춤을 부드럽게
J6_LIMIT = 350.0           # 조인트 6 범위 ±360 에서 여유 둔 값
J_VEL = 20.0               # 지붕 든 채 레인→판 이동의 관절 이동 속도 (°/s, 가정)
J_ACC = 10.0               # 그 가속 (°/s², 가정)
J_SAMPLES = 10             # 관절 이동 중 TCP 높이를 fkin 으로 미리 확인하는 점 수
J_DIP = 2.0                # 이동 중 출발·도착 중 낮은 쪽보다 이만큼 더 내려가면 관절 이동 안 함 (mm)

# ---------- 높이 (mm) ----------
STUD_H = 4.5
SAFE_MIN_U = 120.0       # 판 위 이동 최소 높이 (사용자 좌표계 z)
SAFE_ABOVE_TOP = 40.0    # 지금까지 쌓인 가장 높은 윗면 + 이만큼 위로 이동
LANE_ABOVE = 40.0        # 레인 블록 (돌기) 윗면 위 대기 높이 - 가정 (레인 벽 높이 미정)
LANE_LIFT = 50.0         # 잡은 뒤 들어 올리는 높이 - 가정
PRESS_LIFT = 2.5         # 누른 뒤 열기 전에 올라가는 높이
LANE_OPEN_LIFT = 10.0    # 12/17 레인 블록 짚은 뒤 이만큼 올라가서 그리퍼 벌림 (2.5 에서 벌리다 안전 정지, 가정)
PLACE_START = 6.0        # 놓기: 계산한 높이 + 이만큼에서 흔들기 시작 (pick_place 와 같음, 12/14 10→6)
ENGAGE_MARGIN = 3.0      # 흔들기: 놓기 높이 + 이만큼까지 내려가면 맞물린 것으로 봄

# ---------- 힘 ----------
LANE_PUSH, LANE_TH = 12.0, 9.0         # 레인 블록 누르기 (N). 12/17 8/6 → 12/9 (블록을 레인 바닥에 더 확실히 앉힘)
LANE_HOLD = 0.5                        # 레인 누른 채 머무는 시간 (s). 12/17 0.3 → 0.5
LANE_EMPTY_MM = 8.0                    # 예상보다 이만큼 더 내려가면 레인이 빈 것
LANE_HIGH_MM = 4.0                     # 예상보다 이만큼 높으면 블록이 걸쳐 있음 → 경고
LANE_Z_TOL = 10.0                      # 레인 블록 윗면이 예상과 이만큼 넘게 다르면 중단 (좌표 Z 오류)
TOUCH_PUSH, TOUCH_TH = 15.0, 10.0      # 판 높이 측정
PRESS_STEPS = [20.0, 25.0, 30.0]       # 놓은 뒤 끼우기 (양끝·귀퉁이). 12/18 35 N 양끝 누르기 중 로봇 안전 정지 → 30 N까지 (30→35 N에 0.24 mm만 내려감)
PRESS_HOLD = 1.0
END_LEVEL_TOL = 1.0      # 12/17 양끝 누르기: 두 끝 높이 차가 이 안이면 손가락 축 둘레로 안 기울어진 것 (가정)
HOLD_PRESS_STEPS = [25.0, 30.0, 35.0]   # 12/16: 걸친 블록·지붕은 놓기 전에 잡은 채로 이 힘으로 눌러 끼움 (가정)
HOLD_ALL_STEPS = [20.0, 25.0, 30.0]     # 12/16: 다 받쳐진 3×2·2×2 잡은 채 누르기 (35 N 에서 힘 초과 안전 정지 → 낮춤, 가정)
HOLD_TOL = 1.0                          # 블록 바닥이 끝까지 끼운 높이에서 이 안이면 끼운 것 (TCP 높이로 판단, 가정)
WEAK_AMP = [0.5, 0.5, 0.0, 0.0, 0.0, 0.0]   # 12/16: 받침 약한 블록(걸침·지붕 위)은 판 X·Y ±0.5 mm, 회전 없이 흔듦 (가정)
HOLD_SLIP = 3.0                         # 끝까지 끼운 높이보다 이만큼 더 내려가면 손가락이 미끄러진 것 → 그만 누름 (가정)
PRESS_ANYWAY = 3.0       # 12/15: 밀어 넣고도 못 맞물렸을 때, 블록 바닥이 돌기 윗면 + 이만큼 안이면 그냥 놓고 누르기로 끼움
PRESS_ALL = 30.0         # 12/15: 덜 들어간 칸이 있으면 누를 칸 전체를 이 힘으로 한 번씩. 12/18 35 → 30 (안전 정지)
PRESS_RETRY = [35.0]               # 그다음 덜 들어간 칸만 이 힘으로 다시 (가정). 12/18 35·40·45 → 35 하나 (35 N 넘으면 안전 정지 위험)
CENTER_PRESS = 30.0      # 12/15: 끼우기 처음에 블록 가운데(돌기 사이 윗면)를 한 번 누름 (가정). 높이 판정은 안 함
ROOF_GRIP_PRESS = 30.0   # 12/15 20→30. 지붕: 흔들어 놓은 뒤 잡은 채로 누르는 힘 (N). 한쪽만 누르면 낮은 쪽이 덜 꽂혀서 가운데로 누름. --roof-press 로 바꿈
TOL_UP, TOL_DOWN = 1.0, 4.0            # 끼운 높이 허용 (목표보다 높으면 덜 들어감)
TIMEOUT = 10.0
LANE_TIMEOUT = 30.0                    # 레인 누르기 제한 시간 (8 N 은 느리게 내려감). 12/15 15→30 (시작 높이 30 mm 로 늘려서)
FZ_BIAS_MAX = 10.0                     # 닿기 전 외력이 이보다 크면 측정 중단 (추정 오차가 너무 큼)
RETOUCH_TOL = 1.5                      # 판 높이 측정이 설정과 이만큼 넘게 다르면 다른 돌기 한 번 더 (돌기 사이 짚음 의심, 가정)
MIN_TRAVEL = 1.0                       # 힘 제어로 이만큼도 안 내려가고 접촉이면 오검출로 봄 (레인·판 터치만, 12/15)
LANE_FORCE_START = 30.0                # 예상 접촉 높이 + 이만큼까지는 movel, 그 아래만 힘 제어. 12/15 10→30 (지붕 레인 movel 충돌)

WIGGLE_AMP = [1.5, 1.5, 0.0, 0.0, 0.0, 2.0]
WIGGLE_PERIOD = [1.0, 1.4, 1.0, 1.0, 1.0, 1.2]
WIGGLE_TIMEOUT = 5.0
# 옆에 블록이 있을 때 놓기 (12/15: 옆 블록 윗면 모서리에 올라타 기울어짐)
SIDE_SHIFT = 1.5                       # 같은 층 이웃 반대쪽으로 이만큼 비켜 내려감 (가정). 다시 시도할 때 2배
NEIGHBOR_AMP = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]   # 이웃이 있으면 옆으로 흔들지 않고 회전만 작게 (°)
# 밀어 넣기 (12/15: 1.5·3 mm 비켜도 걸림 → 3×2 가 손가락 가운데가 아니게 잡힘). 모두 가정값
SLIDE_SHIFT = 6.0                      # 이웃 반대쪽으로 이만큼 비켜 내려감
SLIDE_LIFT = 1.0                       # 블록 바닥이 아래 돌기 윗면 + 이만큼 높이에서 옆으로 밂
SLIDE_PUSH = 5.0                       # 밀 때 아래로 누르는 힘 N (돌기에 맞으면 떨어져 들어가게)
SLIDE_FLIM = 5.0                       # 옆 힘이 이만큼 늘면 멈춤 (옆 블록 벽·돌기에 닿음)
SLIDE_V = 5.0                          # 미는 속도 mm/s
SLIDE_OVER = 1.0                       # 원래 자리보다 이웃 쪽으로 이만큼까지 밂
SLIDE_TIMEOUT = 8.0
GAP_ABOVE = 2.0                        # 12/17 양옆이 다 막힌 틈: 블록 바닥이 옆 블록 윗면 + 이만큼일 때까지만 위치 제어로 내려감
GAP_AMP = 0.5                          # 12/17 양옆 막힌 틈: 막힌 축으로만 이만큼 흔들어 양쪽 벽 사이 가운데로 (회전 없음, 가정)
GAP_TIMEOUT = 15.0                     # 그 아래는 순응 제어로 흔들며 내려감 (틈 깊이 ~20 mm, 가정)
GAP_CLEAR = 5.0                        # 12/17 양옆 막힌 틈: 열린 축으로 옆 블록 끝보다 이만큼 더 비켜(틈 밖) 내려감 (2 → 5)
GAP_SLIDE_LIFT = 1.5                   # 그 자리에서 블록 바닥 = 아래 돌기 윗면 + 이만큼 (밀 때 돌기에 안 걸리게 아래로 안 누름)
GAP_SLIDE_MAX = 40.0                   # 비키는 거리가 이보다 길면 옆에서 밀어 넣기 안 함 (위에서 흔들며 내려가기)
GAP_HIT_REST = 1.0                     # 밀다가 닿아 멈췄을 때 자리까지 이만큼 넘게 남으면 옆 블록 끝에 걸린 것
GAP_BACK = 1.5                         # 걸리면 이만큼 뒤로 물러난 뒤 막힌 축으로 조금 옮겨 다시 밂
GAP_STEPS = [0.25, -0.25, 0.5, -0.5, 0.75, -0.75, 1.0, -1.0, 1.25, -1.25, 1.5, -1.5]   # 다시 밀 때 막힌 축 위치 (자리 기준 mm, 가정) · 12/17 ±1.0 → ±1.5
GAP_INSIDE_RETRY = 3                   # 12/17 틈 안에 들어간 뒤 멈추면 막힌 축은 그대로 열린 축으로만 다시 미는 횟수 (가정)
SIDE_WIGGLE = 1.5                     # 이웃이 있을 때 이웃 없는 축으로만 흔드는 크기 mm (판 좌표)
SEARCH_ON = False                      # 12/15: 옮겨 가며 흔들기 끔 → 못 맞물리면 그 자리에서 놓고 바로 누르기. True 면 다시 켬
SEARCH_STEPS = [1.0, -1.0, 2.0, -2.0]  # 밀어 넣고도 못 내려가면 이웃 없는 축으로 이만큼 옮겨 다시 (12/15 -Y 어긋남)
SEARCH_LIFT = 2.0                      # 옮기기 전에 들어 올리는 높이
SEARCH_TIMEOUT = 3.0
STX_SLIDE = [3000.0, 3000.0, 300.0, 200.0, 200.0, 200.0]   # 옆은 단단히(위치 제어), 위아래만 부드럽게
STX_GAP_SLIDE = [3000.0, 3000.0, 3000.0, 200.0, 200.0, 200.0]   # 12/17 틈으로 밀기: 위아래도 단단히, 힘 제어 없음
#   (0 N 힘 제어로 밀었더니 힘 센서 치우침을 없애려고 3.6 mm 떠올라 순서 24 못 내려감)
SETTLE_TIME = 0.5
STX_HARD = [3000.0, 3000.0, 500.0, 300.0, 300.0, 300.0]
STX_SOFT = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
F_DIR_Z = [0, 0, 1, 0, 0, 0]

GRIP_TIME, RESET_TIME = 1.0, 0.2


class Abort(Exception):
    pass


# 12/18 판 높이 저장: 처음 시작(--start 1 등)에 잰 판 돌기 높이를 주문(게임 JSON 파일 이름)별로 저장하고,
# 실패 뒤 이어 하기(--start N>1)는 저장값을 읽어 판 터치를 건너뜀 (끼움 높이 확인·이동 높이 보정은 그대로 살아 있음)
PLATE_DIR = Path.home() / '.local' / 'share' / 'hyeopdong1' / 'plate_meas'
PLATE_MAX_AGE_H = 12.0                 # 이보다 오래된 저장값은 안 씀 (판을 옮겼을 수 있음, 가정)


def plate_meas_path(game_json):
    return PLATE_DIR / (Path(game_json).stem + '.json')


def plate_load(game_json, cfg):
    """(contact0, 설명) — 쓸 수 없으면 (None, 이유)"""
    p = plate_meas_path(game_json)
    if not p.exists():
        return None, f'저장값 없음 ({p})'
    try:
        d = json.loads(p.read_text(encoding='utf-8'))
        age_h = (time.time() - float(d['time'])) / 3600.0
        if age_h > PLATE_MAX_AGE_H:
            return None, f'저장값이 {age_h:.1f}시간 지남 (> {PLATE_MAX_AGE_H:g})'
        if abs(float(d['plate_top_z_cfg']) - cfg['plate_top_z']) > 1e-6 or \
                abs(float(d['tip']) - cfg.get('finger_tip_below_tcp_mm', 3.0)) > 1e-6:
            return None, '설정 판 높이·손가락 끝 값이 저장 때와 다름'
        return float(d['contact0']), f"{p.name} ({d.get('when', '')}, 순서 {d.get('order')}에서 잼, {age_h:.1f}시간 전)"
    except Exception as e:      # 파일이 깨졌으면 다시 잼
        return None, f'저장값 읽기 실패: {e}'


def plate_save(game_json, cfg, contact0, order):
    p = plate_meas_path(game_json)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps({
        'contact0': round(float(contact0), 3), 'order': order, 'time': time.time(),
        'when': time.strftime('%Y-%m-%d %H:%M:%S'), 'plate_top_z_cfg': cfg['plate_top_z'],
        'tip': cfg.get('finger_tip_below_tcp_mm', 3.0), 'game_json': str(Path(game_json).resolve()),
    }, ensure_ascii=False, indent=1), encoding='utf-8')
    return p


def plate_init(b, a, run, cfg, dry):
    """판 높이: --no-calib 이면 안 잼 / 이어 하기(--start>1, --recalib 아님)이고 저장값이 있으면 그 값 / 아니면 재고 저장"""
    if a.no_calib or not run:
        return
    rb = b.rb
    if a.start > 1 and not a.recalib:
        c0, why = plate_load(a.game_json, cfg)
        if c0 is not None:
            b.contact0 = c0
            rb.log(f'판 높이 측정 건너뜀 (이어 하기): 저장값 판 돌기 z={c0:.2f} → 판 윗면 {c0 - STUD_H - b.tip:.2f} '
                   f'(설정 {cfg["plate_top_z"]}) — {why}')
            return
        rb.log(f'이어 하기지만 저장된 판 높이를 못 씀 ({why}) → 다시 잼')
    b.calibrate(run[0])
    if b.contact0 is not None and not dry:
        p = plate_save(a.game_json, cfg, b.contact0, run[0]['order'])
        rb.log(f'판 높이 저장: {p}')


def vertical_abc(posx, yaw_off=0.0):
    """교시 자세의 손가락 방향만 남기고 툴을 정확히 아래로: (a, b, c) = (0, 180, c)"""
    m = R.from_euler('ZYZ', posx[3:6], degrees=True).as_matrix()
    yaw = np.degrees(np.arctan2(m[1, 0], m[0, 0])) + yaw_off
    c = (180.0 - yaw + 180.0) % 360.0 - 180.0          # ZYZ(0,180,c) 의 툴 x 방향 = 180 - c
    return [0.0, 180.0, round(c, 3)]


def tool_yaw(abc):
    """ZYZ (a, b, c) 자세의 툴 x 방향 각도. 툴이 아래(b≈180)면 a·c 가 서로 바뀌어 나올 수 있어 c 차이로는 손목 회전을 못 구함"""
    m = R.from_euler('ZYZ', list(abc), degrees=True).as_matrix()
    return math.degrees(math.atan2(m[1, 0], m[0, 0]))


def _ikin_sane(q):
    """ikin 결과가 쓸 만한 관절값인지 (12/16 실기: 해 공간에 따라 관절 1000°대 엉뚱한 값이 옴)"""
    return all(abs(float(v)) <= 360.0 for v in q)


def _dsr_fail(r):
    """DSR ikin/fkin 결과가 실패(None 또는 정수 -1)인지. 성공하면 배열이 와서 '== -1' 로 비교하면 ValueError"""
    return r is None or (isinstance(r, (int, float)) and r == -1)


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# =========================================================
#  9점 보정 지도 (tools/teach_user_frame.py --map)
# =========================================================
MAP_MAX = 5.0          # 보정 지도에 이보다 큰 dx·dy 가 하나라도 있으면 지도 전체를 안 씀 (12/15 줄 바뀜 사고)


def map_correction(cfg, X, Y):
    """판 좌표 (X, Y) 에서 보정 (dx, dy). 지도가 없거나 교시점이 바뀌었으면 None"""
    m = cfg.get('place_map')
    if not m or not m.get('points'):
        return None
    tp = cfg['teach_points_base']
    if any(max(abs(a - b) for a, b in zip(f, tp[k])) > 0.5 for f, k in zip(m['frame'], ('P3', 'P1', 'P4'))):
        return None
    pts = m['points']
    xs = sorted({round(q['X'], 1) for q in pts})
    ys = sorted({round(q['Y'], 1) for q in pts})
    grid = {(round(q['X'], 1), round(q['Y'], 1)): (q['dx'], q['dy']) for q in pts}

    def at(x, y):                       # 빠진 점은 가장 가까운 점
        if (x, y) in grid:
            return grid[(x, y)]
        q = min(pts, key=lambda q: (q['X'] - x) ** 2 + (q['Y'] - y) ** 2)
        return q['dx'], q['dy']

    def span(v, vs):
        if len(vs) == 1:
            return vs[0], vs[0], 0.0
        v = min(max(v, vs[0]), vs[-1])  # 지도 밖은 가장자리 값
        for i in range(len(vs) - 1):
            if v <= vs[i + 1]:
                return vs[i], vs[i + 1], (v - vs[i]) / (vs[i + 1] - vs[i])
        return vs[-2], vs[-1], 1.0
    x0, x1, u = span(X, xs)
    y0, y1, w = span(Y, ys)
    a00, a10, a01, a11 = at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1)
    return tuple((1 - u) * (1 - w) * a00[i] + u * (1 - w) * a10[i] + (1 - u) * w * a01[i] + u * w * a11[i]
                 for i in range(2))


def press_groups(press, pitch):
    """누를 칸을 옆으로 붙은(한 칸 거리) 덩어리로 묶음. 다리처럼 가운데가 빈 블록은 덩어리가 둘 (12/16)"""
    left, groups = list(press), []
    while left:
        grp, todo = [], [left.pop(0)]
        while todo:
            q = todo.pop()
            grp.append(q)
            near = [r for r in left if math.hypot(r[0] - q[0], r[1] - q[1]) < 1.3 * pitch]
            for r in near:
                left.remove(r)
            todo += near
        groups.append(grp)
    return groups


def shift_task(t, dx, dy):
    """놓는 위치·누를 칸 XY 를 옮김. 처음 위치는 place_nom 에 남김 (이웃 판단용)"""
    t.setdefault('place_nom', list(t['place'][:2]))
    t['place'][0] = round(t['place'][0] + dx, 2)
    t['place'][1] = round(t['place'][1] + dy, 2)
    for p in t['press']:
        p[0], p[1] = round(p[0] + dx, 2), round(p[1] + dy, 2)


LANE_OFF_WARN = 5.0


def lane_off_entry(off, C):
    """손목 C 에 쓸 레인 보정 항목. 기본(c_deg) · flip(+180°) · by_c(손목 각도별, 12/16 x 잡기 지붕 등) 중
    c_deg 가 C 에 가장 가까운 것 (45° 안). 없으면 기본 값을 돌려 씀"""
    cands = [off] + ([off['flip']] if off.get('flip') else []) + list(off.get('by_c', []))
    best = min(cands, key=lambda e: abs(wrap180(C - e.get('c_deg', C))))
    if best is not off and abs(wrap180(C - best['c_deg'])) > 45.0:
        return off
    return best


def lane_off_user(off, C):
    """레인 place_off(툴 기준) → 손목 C 일 때 사용자 좌표 (dx, dy). 툴 X = (−cosC, sinC), 툴 Y = (sinC, cosC)
    12/16: off 에 'flip'(손목 +180° 쪽에서 따로 맞춘 값)이 있고 C 가 기준 c_deg 에서 90° 넘게 벗어나면 그 값을 씀
    (손 안 치우침만이 아니라 손목 따라 돌지 않는 오차도 있어서 하나를 돌려 쓰면 한쪽이 어긋남)"""
    off = lane_off_entry(off, C)
    tx, ty = off['tool']
    c, s = math.cos(math.radians(C)), math.sin(math.radians(C))
    return -c * tx + s * ty, s * tx + c * ty


def apply_lane_off(tasks, cfg, log=print, skip=()):
    """레인별 놓기 보정(12/15 lane_probe): 집은 레인의 place_off 를 놓는 손목 각도에 맞게 돌려 XY 에 더함.
    skip: 적용하지 않을 순서 (지붕 앞뒤 다시 잡기 — 손 안 위치가 바뀜)"""
    out = []
    for t in tasks:
        off = (cfg['lanes'].get(f"{t['type']}/{t['color']}") or {}).get('place_off')
        if not off or t['order'] in skip:
            continue
        dx, dy = lane_off_user(off, t['place'][5])
        shift_task(t, dx, dy)
        t['lane_d'] = (round(dx, 2), round(dy, 2))
        est = lane_off_entry(off, t['place'][5]).get('estimate')
        out.append(f"{t['order']}:({dx:+.2f},{dy:+.2f})" + (' 추정' if est else '') +
                   (' ⚠' if max(abs(dx), abs(dy)) > LANE_OFF_WARN else ''))
    if out:
        log('레인별 놓기 보정 적용: ' + ', '.join(out) + (f'  (다시 잡기 지붕 {sorted(skip)} 은 안 함)' if skip else ''))
    big = [t['order'] for t in tasks if 'lane_d' in t and max(map(abs, t['lane_d'])) > LANE_OFF_WARN]
    if big:
        log(f'  ⚠ {LANE_OFF_WARN:g} mm 넘는 레인 보정 (순서 {big}) — 그대로 적용함')
    return bool(out)


def apply_place_map(tasks, cfg, log=print):
    """놓는 위치·누를 칸 XY 에 보정 지도 값을 더함. 적용했으면 True"""
    m = cfg.get('place_map')
    if not m:
        return False
    big = [q['cell'] for q in m.get('points', []) if abs(q['dx']) > MAP_MAX or abs(q['dy']) > MAP_MAX]
    if big:
        log(f"⚠ 보정 지도에 {MAP_MAX} mm 넘는 점 {big} → 다른 칸에 찍힌 것으로 보고 지도 전체를 적용 안 함 (--map 다시)")
        return False
    if map_correction(cfg, 0.0, 0.0) is None:
        log(f"⚠ 보정 지도({m.get('date')})가 지금 교시점과 다른 좌표계에서 찍힘 → 적용 안 함 (teach_user_frame.py --map 다시)")
        return False
    for t in tasks:
        c = map_correction(cfg, *t.get('place_nom', t['place'][:2]))
        shift_task(t, c[0], c[1])
        t['map_d'] = (round(c[0], 2), round(c[1], 2))
    log(f"보정 지도 적용 ({m.get('date')}, {len(m['points'])}점): " +
        ', '.join(f"{t['order']}:({t['map_d'][0]:+.2f},{t['map_d'][1]:+.2f})" for t in tasks))
    return True


# =========================================================
#  로봇 접근 계층: --dry 이면 출력만, 아니면 DSR_ROBOT2 호출
# =========================================================
class DryRobot:
    def __init__(self):
        self.z = {}

    def reachable(self, p, frame):
        return True, '드라이런'

    def log(self, s):
        print('  · ' + s)

    user_yaw = 0.0      # 사용자 X 축의 베이스 각도 (Builder 가 채움)
    yaw_b = None        # 마지막 자세의 툴 x 방향 (베이스 각도) — 드라이런 손목 추적용

    def tool_yaw_b(self, p, frame):
        return wrap180(180.0 - p[5] + (self.user_yaw if frame == 'user' else 0.0))

    def move(self, p, frame, v, label='', a=None, r=0.0):
        self.log(f"movel {frame:4} [{', '.join(f'{x:8.2f}' for x in p)}] v={v}" + (f" a={a}" if a else '') +
                 (f" 이어 가기 r={r:g}" if r else '') + f" {label}")
        self.yaw_b = self.tool_yaw_b(p, frame)
        self.last = (list(p), frame)

    def cur_c_user(self):
        return wrap180(180.0 - (self.yaw_b - self.user_yaw))

    def need_turn(self, p, frame):
        return self.yaw_b is not None and abs(wrap180(self.tool_yaw_b(p, frame) - self.yaw_b)) > WRIST_TURN_MIN

    def rise(self, z_user, z_base, label=''):
        """지금 XY·자세 그대로 수직으로 이동 높이까지 올라감 (이미 높으면 안 움직임)"""
        p, frame = self.last
        z = z_user if frame == 'user' else z_base
        if p[2] < z - 0.5:
            self.move([p[0], p[1], z, *p[3:6]], frame, V_SLOW, label)

    def move_joint(self, p, frame, label=''):
        self.log(f"movej → {frame:4} [{', '.join(f'{x:8.2f}' for x in p)}] {J_VEL:g}°/s (관절 이동) {label}")
        self.yaw_b = self.tool_yaw_b(p, frame)
        self.last = (list(p), frame)
        return True, '드라이런'

    def turn_wrist(self, p, frame, label=''):
        """손목이 WRIST_TURN_MIN 넘게 바뀌면 제자리에서 조인트 6만 돌림. 돌린 각도(툴 C 기준) 반환, 안 돌리면 0"""
        if not self.need_turn(p, frame):
            return 0.0
        d = wrap180(self.tool_yaw_b(p, frame) - self.yaw_b)
        self.log(f"movej 조인트 6만 {-d:+.1f}° (제자리, {WRIST_VEL:g}°/s) {label}")
        self.yaw_b = self.tool_yaw_b(p, frame)
        return -d

    def grip(self):
        self.log('그리퍼 닫기')

    def release(self):
        self.log('그리퍼 열기')

    def force_down(self, frame, push, th, hold=0.0, label='', timeout=TIMEOUT, min_travel=None):
        chk = (f', 직전 외력만큼 목표·멈춤 힘을 올림, {min_travel} mm 미만 이동이면 오검출로 재시도'
               if min_travel else '')
        self.log(f'힘 제어로 내려가기 {push} N (멈춤 {th} N) {label} → 접촉 높이 측정{chk}')
        return None

    def wiggle_place(self, z_ok, push=20.0, amp=None, timeout=None, ref='tool', stx=None):
        a = amp or WIGGLE_AMP
        self.log(f'흔들며 내려놓기 {push:g} N, {ref} 기준 X ±{a[0]:g} Y ±{a[1]:g} mm ±{a[5]:g}° (사용자 z ≤ {z_ok:.2f} 이면 맞물림)')
        return True

    def slide_to(self, p, v, f_lim, push, label='', timeout=None, stx=None):
        self.log(f"옆으로 밀기 → user [{p[0]:.2f}, {p[1]:.2f}] v={v} " +
                 (f'아래 {push:g} N' if push else '위아래 힘 제어 없음(높이 고정)') + f", 옆 힘 {f_lim:g} N 늘면 멈춤 {label}")
        return p[0], p[1], False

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
        from DR_common2 import posx, posj
        self.posj = posj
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

    def reachable(self, p, frame):
        """도달 확인 (12/16): 컨트롤러 ikin → fkin 으로 되돌려 위치가 2 mm 안이면 도달. (ok, 설명), 확인 못 하면 (None, 이유)"""
        D = self.D
        try:
            pb = list(p) if frame == 'base' else list(D.coord_transform(self.posx(*p), self.USER, D.DR_BASE))
            pb = [float(v) for v in pb]
            sol = D.get_current_solution_space()
            sols = ([int(sol)] if isinstance(sol, int) and 0 <= sol <= 7 else []) + [k for k in range(8) if k != sol]
            seen = []
            for sp in sols:     # 지금 해 공간부터, 엉뚱한 해면 다른 해 공간도 (12/16)
                q = D.ikin(self.posx(*pb), sp)
                if _dsr_fail(q):
                    continue
                q = [float(v) for v in q]       # ikin 결과는 배열 → fkin 은 list/posj 만 받음 (틀리면 DR_Error 가 rclpy 를 꺼 버림)
                if not _ikin_sane(q):
                    seen.append(f'해 공간 {sp}: 관절 범위 밖')
                    continue
                back = D.fkin(q)
                if _dsr_fail(back):
                    continue
                d = sum((float(back[i]) - pb[i]) ** 2 for i in range(3)) ** 0.5
                if d < 2.0:
                    return True, f'해 공간 {sp}, 관절 {[round(v, 1) for v in q]}'
                seen.append(f'해 공간 {sp}: ikin→fkin 차이 {d:.1f} mm')
            # 교시로 늘 가던 레인 자리도 ikin 이 엉뚱한 해를 줘서(12/16) '못 감'으로 단정하지 않음
            return None, 'ikin 으로 확인 안 됨 (' + '; '.join(seen[:3]) + ')'
        except Exception as e:
            return None, f'{type(e).__name__}: {e}'

    def move(self, p, frame, v, label='', a=None, r=0.0):
        if label:   # 실물에서도 어느 동작에서 멈췄는지 알 수 있게
            self.log(f"→ {label} ({frame} z={p[2]:.2f})")
        if r:       # 12/17 공중 경유점: 반경 r 에 들어서면 다음 이동으로 이어 감 (멈추지 않음)
            self.D.movel(self.posx(*p), v=v, a=a or v, radius=r, ref=self.ref(frame))
        else:
            self.D.movel(self.posx(*p), v=v, a=a or v, ref=self.ref(frame))

    def _target_rot(self, p, frame):
        D = self.D
        pb = list(p) if frame == 'base' else list(D.coord_transform(self.posx(*p), self.USER, D.DR_BASE))
        return pb, R.from_euler('ZYZ', pb[3:6], degrees=True)

    def _rot_err(self, a, m_t):
        return (R.from_euler('ZYZ', list(a)[3:6], degrees=True).inv() * m_t).magnitude() * 180.0 / math.pi

    def cur_c_user(self):
        """지금 툴의 사용자 좌표 C (자세를 (0, 180, C) 로 보고 툴 x 방향으로 구함 — a·c 가 바뀌어 나와도 맞음)"""
        cur, _ = self.D.get_current_posx(ref=self.USER)
        return wrap180(180.0 - tool_yaw(list(cur)[3:6]))

    def need_turn(self, p, frame):
        _, m_t = self._target_rot(p, frame)
        cur, _ = self.D.get_current_posx(ref=self.D.DR_BASE)
        return self._rot_err(cur, m_t) > WRIST_TURN_MIN

    def rise(self, z_user, z_base, label=''):
        cur, _ = self.D.get_current_posx(ref=self.USER)
        if cur[2] < z_user - 0.5:
            self.move([cur[0], cur[1], z_user, *cur[3:6]], 'user', V_SLOW, label)

    def move_joint(self, p, frame, label=''):
        """p 로 관절 이동(movej) (12/16): 멀리 뻗은 레인 자세에서 직선 이동하면 조인트 4·5 가 꺾여 부하 → 관절을 고르게 움직임.
        ikin(지금 해 공간) 후 조인트 1·4·6 은 지금 값에 가장 가까운 같은 각도로. 이동 중 TCP 높이를 fkin 으로 미리 확인해서
        출발·도착 중 낮은 쪽보다 J_DIP 넘게 내려가면 안 함. (했으면 True, 이유)"""
        D = self.D
        pb = [float(v) for v in (p if frame == 'base' else D.coord_transform(self.posx(*p), self.USER, D.DR_BASE))]
        q0 = [float(v) for v in D.get_current_posj()]
        sol = D.get_current_solution_space()
        q = D.ikin(self.posx(*pb), int(sol) if isinstance(sol, int) and sol >= 0 else 2)
        if _dsr_fail(q):
            return False, 'ikin 해 없음'
        q = [float(v) for v in q]
        if not _ikin_sane(q):
            return False, 'ikin 해가 관절 범위 밖'
        for i in (0, 3, 5):
            alts = [q[i] + k * 360.0 for k in (-1, 0, 1) if abs(q[i] + k * 360.0) <= J6_LIMIT]
            if alts:
                q[i] = min(alts, key=lambda a: abs(a - q0[i]))
        back = D.fkin(q, ref=D.DR_BASE)
        if _dsr_fail(back) or sum((float(back[k]) - pb[k]) ** 2 for k in range(3)) ** 0.5 > 2.0:
            return False, 'ikin→fkin 위치 안 맞음'
        cur, _ = D.get_current_posx(ref=D.DR_BASE)
        z_lo = min(float(cur[2]), pb[2]) - J_DIP
        for k in range(1, J_SAMPLES):
            qs = [a + (b - a) * k / J_SAMPLES for a, b in zip(q0, q)]
            f = D.fkin(qs, ref=D.DR_BASE)
            if _dsr_fail(f):
                return False, 'fkin 응답 없음'
            if float(f[2]) < z_lo:
                return False, f'이동 중 {z_lo - float(f[2]):.1f} mm 더 내려감'
        dq = max(abs(b - a) for a, b in zip(q0, q))
        self.log(f"→ 관절 이동 {label} (가장 많이 도는 관절 {dq:.0f}°, {J_VEL:g}°/s 가속 {J_ACC:g}°/s², 관절 {[round(v, 1) for v in q]})")
        D.movej(q, vel=J_VEL, acc=J_ACC)
        return True, ''

    def turn_wrist(self, p, frame, label=''):
        """손목이 WRIST_TURN_MIN 넘게 바뀌면 지금 자리에서 조인트 6만 천천히 돌림 (12/16).
        돌릴 방향은 fkin 으로 목표 자세와 맞는지(5° 안) 확인하고, 그중 돌린 뒤 조인트 6 이 범위 가운데(0°)에 가까운 쪽
        (12/16 실기: 끝 쪽으로 돌리면 뒤 이동에서 조인트 4·5 가 꺾여 부하). 돌린 각도 반환"""
        D = self.D
        pb, m_t = self._target_rot(p, frame)
        cur, _ = D.get_current_posx(ref=D.DR_BASE)
        ang = lambda a: self._rot_err(a, m_t)
        if ang(cur) <= WRIST_TURN_MIN:
            return 0.0
        q = [float(v) for v in D.get_current_posj()]
        best = None
        d0 = wrap180(tool_yaw(pb[3:6]) - tool_yaw(list(cur)[3:6]))   # C 차이가 아니라 툴 x 방향 차이 (12/16)
        for s0 in (d0, -d0):
            for s in (s0, s0 - 360.0, s0 + 360.0):
                if abs(q[5] + s) > J6_LIMIT:
                    continue
                q2 = q[:5] + [q[5] + s]
                back = D.fkin([float(v) for v in q2], ref=D.DR_BASE)
                if _dsr_fail(back):
                    continue
                err = ang(back)
                key = (abs(q2[5]), abs(s))
                if err < 5.0 and (best is None or key < best[1]):
                    best = (err, key, q2, s)
        if best is None:
            self.log(f'손목 나눠 돌리기 못 찾음 → 직선 이동이 같이 돌림 {label}')
            return 0.0
        self.log(f'→ 조인트 6만 {best[3]:+.1f}° 돌리기 ({q[5]:.1f} → {best[2][5]:.1f}°, 제자리, 남는 자세 차이 {best[0]:.1f}°) {label}')
        D.movej([float(v) for v in best[2]], vel=WRIST_VEL, acc=WRIST_ACC)
        return best[3]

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

    def tool_fz(self):
        try:
            return float(self.D.get_tool_force(ref=self.D.DR_BASE)[2])
        except Exception:
            return None

    def force_down(self, frame, push, th, hold=0.0, label='', timeout=TIMEOUT, min_travel=None):
        # min_travel: 접촉까지 이만큼은 내려가야 진짜 접촉. 못 내려가면 센서 치우침으로 보고 1번 재시도
        tries = 2 if min_travel else 1
        for k in range(tries):
            z0, fz = self.cur_z(frame), self.tool_fz()
            p_eff, th_eff = push, th
            if min_travel and fz is not None:
                # 닿기만 확인하는 측정: 외력 추정값이 닿기 전부터 치우쳐 있으면(12/15 4.5 N) 그만큼 기준을 올려 늘어난 힘만 봄
                if abs(fz) > FZ_BIAS_MAX:
                    raise Abort(f'{label}: 닿기 전 외력 Fz={fz:.2f} N 이 너무 큼 (>{FZ_BIAS_MAX}) → 펜던트 외력·자세 확인')
                bias = max(fz, 0.0)
                p_eff, th_eff = push + bias, th + bias
            self.log(f'힘 제어 시작 {label}: z={z0:.2f}, 외력 Fz={fz if fz is None else round(fz, 2)} N '
                     f'→ 목표 {p_eff:.2f} N, 멈춤 {th_eff:.2f} N')
            z = self._force_down(frame, p_eff, th_eff, hold, label, timeout)
            if not min_travel or z0 - z >= min_travel:
                return z
            self.log(f'⚠ {label}: {z0 - z:+.2f} mm 만 움직이고 접촉 판정 → 힘 센서 오검출로 봄')
            if k + 1 < tries:
                self.D.wait(0.5)
        raise Abort(f'힘 센서 오검출 {label}: 내려가지 않았는데 {th} N 이상 (펜던트 외력 값 확인)')

    def _force_down(self, frame, push, th, hold, label, timeout):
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

    def tool_fxy(self):
        f = self.D.get_tool_force(ref=self.D.DR_BASE)
        return float(f[0]), float(f[1])

    def slide_to(self, p, v, f_lim, push, label='', timeout=None, stx=None):
        """위아래는 push N 으로 누르며 user p(x, y, z) 쪽으로 천천히 옆 이동. 옆 힘이 f_lim 늘면 멈춤.
        push 가 0 이면 힘 제어를 켜지 않음 (순응 제어 stx 만, 12/17 틈으로 밀기). (멈춘 x, y, 닿아서 멈췄는지) 반환"""
        D = self.D
        D.task_compliance_ctrl(stx or STX_SLIDE)
        D.wait(0.5)
        if push:
            D.set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
            D.wait(0.3)
        # 12/17 기준 옆 힘은 순응·힘 제어를 켠 뒤에 잼. 켜기 전에 재면 블록이 옆 벽을 누르던 힘(16번 Y 24.6 N)이
        # 순응 제어로 풀리면서 5 N 넘게 변해, 움직이자마자 '닿음'으로 멈췄음
        fx0, fy0 = self.tool_fxy()
        self.log(f'옆으로 밀기 시작 {label}: 목표 user ({p[0]:.2f}, {p[1]:.2f}), 시작 옆 힘 ({fx0:.1f}, {fy0:.1f}) N')
        D.amovel(self.posx(*p), v=v, a=v * 2, ref=self.USER)
        t0, hit = time.time(), False
        try:
            D.wait(0.2)
            while True:
                fx, fy = self.tool_fxy()
                if ((fx - fx0) ** 2 + (fy - fy0) ** 2) ** 0.5 > f_lim:
                    hit = True
                    self.stop_motion()
                    break
                if D.check_motion() == 0:          # 0 = 멈춤 (목표 도착)
                    break
                if time.time() - t0 > (timeout or SLIDE_TIMEOUT):
                    self.stop_motion()
                    break
                D.wait(0.01)
            D.wait(0.3)
            pos, _ = D.get_current_posx(ref=self.USER)
        finally:
            self.safe_release()
        return pos[0], pos[1], hit

    def stop_motion(self):
        req = self.MoveStop.Request()
        req.stop_mode = self.D.DR_SSTOP
        fut = self.stop_cli.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=3.0)
        if not fut.done():
            raise Abort('move_stop 응답 없음')

    def wiggle_place(self, z_ok, push=20.0, amp=None, timeout=None, ref='tool', stx=None):
        # stx: 강성 (기본 STX_SOFT). 12/16 누름판은 경사에 밀려 미끄러지지 않게 옆을 단단히(STX_HARD)
        # ref='user' 이면 흔들기 축이 판 X·Y (이웃 쪽 축만 0 으로 만들 때). push·amp·timeout 기본값 = 2×2·3×2 놓기와 같음. 지붕 앞뒤 낮게 잡기는 작게 (test_roof_regrasp)
        D = self.D
        D.task_compliance_ctrl(stx or STX_SOFT)
        D.wait(0.5)
        D.set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], dir=F_DIR_Z)
        D.amove_periodic(amp=amp or WIGGLE_AMP, period=WIGGLE_PERIOD, atime=0.2, repeat=20,
                         ref=self.USER if ref == 'user' else D.DR_TOOL)
        t0, ok = time.time(), True
        while D.check_position_condition(D.DR_AXIS_Z, max=z_ok, ref=self.USER) != 0:
            if time.time() - t0 > (timeout or WIGGLE_TIMEOUT):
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
    def __init__(self, rb, cfg, step, dx=0.0, dy=0.0, roof_press=ROOF_GRIP_PRESS):
        self.rb, self.cfg, self.step = rb, cfg, step
        tp = cfg['teach_points_base']
        rb.user_yaw = math.degrees(math.atan2(tp['P1'][1] - tp['P3'][1], tp['P1'][0] - tp['P3'][0]))
        self.roof_press = roof_press                    # 지붕 잡은 채로 누르는 힘 (0 이면 안 함)
        self.dx, self.dy = dx, dy                       # 놓기 오프셋 (사용자 좌표계 mm)
        self.g = cfg['grasp_from_top_mm']
        self.tip = cfg.get('finger_tip_below_tcp_mm', 3.0)
        self.O_z = cfg['teach_points_base']['P3'][2]    # 사용자 z=0 의 베이스 높이 (판 기울기 0.23° 무시)
        self.contact0 = None        # 판 돌기 윗면 터치 높이 (사용자 z, 닫은 손가락)
        self.max_top = cfg['plate_top_z']
        self.placed = []            # 이미 놓인 블록 (이웃 판단용)
        self.scene = path_plan.Scene(cfg)   # 장애물 = 놓인 블록 (12/16 경로 계획)
        self.pos = None             # 마지막으로 간 곳 (사용자 XY)
        self.C = None               # 마지막 손목 C (사용자 좌표계)
        self.reach_ok = True        # 도달 확인을 계속할지 (확인 못 하면 끔)

    def mark_placed(self, t):
        self.placed.append(t)
        self.max_top = max(self.max_top, t['block_top_z'])
        self.scene.add(t)

    # ---------- 이동 경로 (path_plan) ----------
    def check_reach(self, p, frame, label):
        if not self.reach_ok:
            return
        ok, why = self.rb.reachable(p, frame)
        if ok is None:
            self.rb.log(f'⚠ 도달 확인 못 함 ({why}) → 이번 실행은 도달 확인 끔')
            self.reach_ok = False
        elif not ok:
            raise Abort(f'{label}: 로봇이 닿지 못하는 자세 ({why}) — 움직이기 전에 멈춤')

    def leg(self, x, y, held=None, g=None):
        """지금 자리 → (x, y) 이동 높이와 경유점 (사용자 좌표)"""
        a = self.pos if self.pos is not None else (x, y)
        z, path, how = self.scene.route(a, (x, y), held, g)
        if z is None:
            raise Abort(f'이동 경로 없음: {how}')
        z += max(0.0, self.plate_shift())   # 12/17 잰 판이 설정보다 높으면 놓인 블록도 그만큼 높음 → 이동 높이도 올림
        if len(path) > 1:
            self.rb.log(f'경로: {how}')
        return z, path

    @staticmethod
    def roof_joint(held, path):
        """지붕 든 채 우회 경유점 없는 직선 경로(레인→판, 레인→방향 바꾸기 자리)는 관절 이동 (12/16 실기: 직선 이동이면 관절 부하)"""
        return bool(held) and held.get('type') == 'slope' and len(path) == 1

    @staticmethod
    def air(held):
        """공중 이동 속도·가속 (12/17): 빈 손은 빠르게, 블록 든 손은 가속 낮게"""
        if held and held.get('type') == 'slope':
            return V_FAST, A_FAST           # 지붕 든 손은 예전 그대로 (12/16 삐걱임)
        return (V_AIR_HELD, A_AIR_HELD) if held else (V_AIR_EMPTY, A_AIR_EMPTY)

    def travel(self, p, frame, v, label, joint, a=None, r=0.0):
        """이동 높이에서 목표 위로: joint 면 관절 이동(movej, 높이 미리 확인), 안 되면 직선 이동"""
        if joint:
            ok, why = self.rb.move_joint(p, frame, label)
            if ok:
                return
            self.rb.log(f'관절 이동 안 함 ({why}) → 직선 이동')
        self.rb.move(p, frame, v, label, a=a, r=r)

    def go_user(self, x, y, C, held=None, g=None, label='', v=None):
        """판 위 (x, y) 위로 장애물을 피해 이동. 이동 높이(사용자 z) 반환"""
        z, path = self.leg(x, y, held, g)
        c0 = self.C if self.C is not None else C
        # 손목이 WRIST_TURN_MIN 넘게 바뀌면(지붕 높은 쪽 +180° 등) 손목은 그대로 둔 채 이동하고
        # 도착한 자리 위 공중(이동 높이)에서 조인트 6만 돌림 (12/16: 멀리 뻗은 레인 자세에서 돌리면 관절 부하)
        big = self.rb.need_turn([0, 0, 0, 0, 180, C], 'user')
        va, aa = self.air(held)
        if v is not None:
            va, aa = v, None
        if big:
            c0 = round(self.rb.cur_c_user(), 3)
            self.rb.rise(z, self.O_z + z, '이동 높이로 수직 상승 (손목은 그대로)')
        for i, (wx, wy) in enumerate(path[:-1], 1):
            p = [wx, wy, z, 0, 180, c0]
            self.check_reach(p, 'user', f'우회 경유점 {i}')
            self.rb.move(p, 'user', va, f'우회 경유점 {i}', a=aa, r=BLEND_R)
        p = [x, y, z, 0, 180, C]
        joint = self.roof_joint(held, path)
        if big:
            pc = [x, y, z, 0, 180, c0]
            self.check_reach(pc, 'user', label or '이동')
            self.travel(pc, 'user', va, (label + ' (손목 그대로)').strip(), joint, a=aa)
            if not self.rb.turn_wrist(p, 'user', '(놓을 자리 위 공중에서 손목 맞추기)'):
                self.check_reach(p, 'user', label or '이동')
                self.rb.move(p, 'user', V_SLOW, '손목 맞추기 (제자리 직선 이동)')
        else:
            self.check_reach(p, 'user', label or '이동')
            # 이동 끝(놓을 자리 위)은 이어 가기: 바로 다음이 같은 자리 수직 접근이라 모서리만 안쪽으로 질러감
            self.travel(p, 'user', va, label, joint, a=aa, r=BLEND_R)
        self.pos, self.C = (x, y), C
        return z

    def go_base(self, bx, by, abc, z_min_b, held=None, g=None, label=''):
        """판 밖(레인·방향 바꾸기 자리) 베이스 (bx, by) 위로 이동. 베이스 z 반환 (z_min_b 이상)"""
        u = path_plan.base_to_user(self.cfg, bx, by)
        z, path = self.leg(*u, held, g)
        c0 = self.C if self.C is not None else 0.0
        va, aa = self.air(held)
        if self.rb.need_turn([0, 0, 0, *abc], 'base'):
            self.rb.rise(z, self.O_z + z, '손목 돌리기 전 이동 높이로 수직 상승')
        if self.rb.turn_wrist([0, 0, 0, *abc], 'base', '(이동 전 손목 맞추기)'):
            c0 = round(wrap180(abc[2] + self.rb.user_yaw), 3)   # 베이스 C → 사용자 C
        for i, (wx, wy) in enumerate(path[:-1], 1):
            p = [wx, wy, z, 0, 180, c0]
            self.check_reach(p, 'user', f'우회 경유점 {i}')
            self.rb.move(p, 'user', va, f'우회 경유점 {i}', a=aa, r=BLEND_R)
        zb = max(z_min_b, self.O_z + z)
        p = [bx, by, zb, *abc]
        self.check_reach(p, 'base', label or '이동')
        self.travel(p, 'base', va, label, self.roof_joint(held, path), a=aa, r=BLEND_R)
        self.pos, self.C = u, None
        return zb

    def lift_for(self, bx, by, t, g, x, y):
        """판 밖 (bx, by) 에서 블록 t 를 잡고 (x, y) 로 갈 때 들어 올릴 베이스 z"""
        z, _, _ = self.scene.route(path_plan.base_to_user(self.cfg, bx, by), (x, y), t, g)
        return self.O_z + (z if z is not None else self.safe_u())

    def neighbours(self, t):
        """같은 층에서 t 바로 옆에 붙어 있는 놓인 블록 방향 집합 {'+X','-X','+Y','-Y'} (사용자 좌표계)"""
        P = self.cfg['pitch_mm']

        def box(u):
            w, d = u['size_cells']
            x, y = u.get('place_nom', u['place'][:2])      # 보정 전 칸 위치로 판단 (레인 보정이 블록마다 달라서)
            return (x - w * P / 2, x + w * P / 2, y - d * P / 2, y + d * P / 2)
        x0, x1, y0, y1 = box(t)
        sides = set()
        for o in self.placed:
            if abs(o['base_mm'] - t['base_mm']) > 1.0:
                continue
            a0, a1, b0, b1 = box(o)
            ov_y = min(y1, b1) - max(y0, b0) > 0.3 * P
            ov_x = min(x1, a1) - max(x0, a0) > 0.3 * P
            if ov_y and abs(a0 - x1) < 0.3 * P:
                sides.add('+X')
            if ov_y and abs(a1 - x0) < 0.3 * P:
                sides.add('-X')
            if ov_x and abs(b0 - y1) < 0.3 * P:
                sides.add('+Y')
            if ov_x and abs(b1 - y0) < 0.3 * P:
                sides.add('-Y')
        return sides

    def side_shift(self, t, k=1.0):
        """이웃 반대쪽으로 비킬 (sx, sy), 흔들기 크기, 로그 문구. 양쪽에 다 있으면 그 축은 비키지 않음"""
        nb = self.neighbours(t)
        if not nb:
            return 0.0, 0.0, None, ''
        d = SIDE_SHIFT * k
        sx = (-d if '+X' in nb else d if '-X' in nb else 0.0) if not {'+X', '-X'} <= nb else 0.0
        sy = (-d if '+Y' in nb else d if '-Y' in nb else 0.0) if not {'+Y', '-Y'} <= nb else 0.0
        amp = list(NEIGHBOR_AMP)
        if not nb & {'+X', '-X'}:
            amp[0] = SIDE_WIGGLE
        if not nb & {'+Y', '-Y'}:
            amp[1] = SIDE_WIGGLE
        free = ('X ' if amp[0] else '') + ('Y ' if amp[1] else '')
        return sx, sy, amp, (f"옆 블록 {','.join(sorted(nb))} → 반대로 ({sx:+.1f}, {sy:+.1f}) mm 비켜 내려감, "
                             f"판 {free}±{SIDE_WIGGLE:g} mm 와 회전 ±{NEIGHBOR_AMP[5]:g}° 만 흔들기")

    def _box(self, u):
        P = self.cfg['pitch_mm']
        w, d = u['size_cells']
        x, y = u.get('place_nom', u['place'][:2])
        return (x - w * P / 2, x + w * P / 2, y - d * P / 2, y + d * P / 2)

    def gap_slide_plan(self, t, X, Y, Zc):
        """12/17 양옆 막힌 틈: 열린 축 쪽 틈 밖(옆 블록 끝 + GAP_CLEAR)으로 비킬 (sx, sy, 열린 축 0/1, 문구). 못 하면 None.
        한 축 양쪽이 막히고 다른 축은 비어 있을 때만. 비킨 자리·미는 길에 블록이 있거나 그리퍼가 닿으면 반대쪽, 둘 다 안 되면 None"""
        nb = self.neighbours(t)
        if {'+X', '-X'} <= nb and not nb & {'+Y', '-Y'}:
            ax = 1                      # 열린 축 Y 로 밀어 넣음
        elif {'+Y', '-Y'} <= nb and not nb & {'+X', '-X'}:
            ax = 0
        else:
            return None
        x0, x1, y0, y1 = self._box(t)
        lo, hi = ((x0, x1), (y0, y1))[ax]             # 열린 축 구간
        blo, bhi = ((x0, x1), (y0, y1))[1 - ax]       # 막힌 축 구간
        bottom = t['base_mm'] + STUD_H + GAP_SLIDE_LIFT   # 밀 때 블록 바닥 (판 기준)
        obst = []
        for o in self.placed:
            if o['base_mm'] + o['height_mm'] <= bottom + 0.2 or o['base_mm'] >= t['base_mm'] + t['height_mm']:
                continue                # 아래층(받침) · 더 위 블록은 밀 때 안 닿음
            b = self._box(o)
            obst.append(((b[0], b[1]), (b[2], b[3]))[ax] + ((b[0], b[1]), (b[2], b[3]))[1 - ax])
        walls = [o for o in obst if o[2] < bhi + 0.5 and o[3] > blo - 0.5]   # 막힌 축으로 붙어 있거나 겹침
        cands = []
        for d in (1.0, -1.0):
            s = max([(o[1] - lo) if d > 0 else (hi - o[0]) for o in walls] + [0.0]) + GAP_CLEAR
            if s > GAP_SLIDE_MAX:
                continue
            a0, a1 = (lo, hi + s) if d > 0 else (lo - s, hi)            # 미는 길 (열린 축)
            if any(o[0] < a1 - 0.2 and o[1] > a0 + 0.2 and o[2] < bhi - 0.2 and o[3] > blo + 0.2 for o in obst):
                continue                # 미는 길·비킨 자리에 블록
            sx, sy = (d * s, 0.0) if ax == 0 else (0.0, d * s)
            if self.scene.descent_hits(t, X + sx, Y + sy, Zc + STUD_H + GAP_SLIDE_LIFT, t.get('grip', 'y')):
                continue                # 비킨 자리로 내려가면 그리퍼가 닿음
            cands.append((s, sx, sy))
        if not cands:
            return None
        s, sx, sy = min(cands)
        axn = 'XY'[ax]
        return sx, sy, ax, (f"양옆 막힘 ({','.join(sorted(nb))}) → 열린 축 {axn} 로 {sx + sy:+.1f} mm 틈 밖에 내려가 "
                            f"{axn} 로 밀어 넣음 (블록 바닥 = 돌기 위 {GAP_SLIDE_LIFT:g} mm, 걸리면 막힌 축으로 "
                            f"{GAP_STEPS[0]:g} mm 씩 옮겨 다시)")

    def gap_slide_in(self, t, X, Y, Zs, C, sx, sy, ax):
        """틈 밖 (X+sx, Y+sy, Zs) 에서 자리 (X, Y) 로 밂 (열린 축 ax). 옆 블록 끝에 걸리면 GAP_BACK 물러나
        막힌 축으로 GAP_STEPS 위치로 조금씩 옮겨 다시 밂. (들어간 x, y) 또는 None(전부 걸림)
        12/17 (16번): 블록 앞이 이미 옆 블록 사이에 들어간 뒤 멈추면(틈 안 마찰 추정) 막힌 축은 옮기지 않고
        (옮기면 양옆 벽만 누름) 열린 축으로만 GAP_INSIDE_RETRY 번 다시 밂. 그래도 안 되면 틈 밖으로 빼낸 뒤에
        막힌 축을 옮김"""
        rb = self.rb
        s = abs(sx + sy)
        e = (sx / s, sy / s)                          # 틈 밖 쪽 단위 방향
        entry = s - GAP_CLEAR                         # 자리까지 이보다 덜 남으면 블록 앞이 옆 블록 사이에 들어간 것
        offs = [0.0] + GAP_STEPS
        rem = s                                       # 지금 자리에서 밀 거리 (제한 시간용)
        k, tries = 0, 0
        while True:
            off = offs[k]
            tx, ty = (X, Y + off) if ax == 0 else (X + off, Y)   # 막힌 축으로 옮긴 자리
            x, y, hit = rb.slide_to([tx, ty, Zs, 0, 180, C], SLIDE_V, SLIDE_FLIM, 0.0, stx=STX_GAP_SLIDE,
                                    timeout=rem / SLIDE_V + 4.0,
                                    label=f"순서 {t['order']} 틈으로" + (f" (막힌 축 {'YX'[ax]} {off:+.2f})" if k else '') +
                                          (f" (틈 안 다시 {tries}/{GAP_INSIDE_RETRY})" if tries else ''))
            rest = (x - tx) * e[0] + (y - ty) * e[1]  # 자리까지 남은 거리 (틈 밖 쪽 +)
            zn = rb.cur_z('user')
            rb.log(f"틈으로 밀기: {'닿아서 멈춤' if hit else '끝까지 감'} user ({x:.2f}, {y:.2f}), 자리까지 {rest:+.2f} mm" +
                   (f", 높이 z={zn:.2f} (밀기 높이 {Zs:.2f}에서 {zn - Zs:+.2f})" if zn is not None else ''))
            if rest <= GAP_HIT_REST:
                return x, y
            inside = rest < entry - 0.5
            if inside and tries < GAP_INSIDE_RETRY:
                # 틈 안에서 멈춤 → 막힌 축은 그대로, 조금 물러나 열린 축으로만 다시
                tries += 1
                rb.log(f"틈 안으로 {entry - rest:.1f} mm 들어간 뒤 멈춤 (옆 블록 사이 마찰 추정) → 막힌 축 {'YX'[ax]} {off:+.2f} 그대로, "
                       f"{GAP_BACK:g} mm 물러나 열린 축으로만 다시 밂 {tries}/{GAP_INSIDE_RETRY}")
                rb.move([x + e[0] * GAP_BACK, y + e[1] * GAP_BACK, Zs, 0, 180, C], 'user', V_CREEP, '걸림 → 뒤로 물러남')
                rem = rest + GAP_BACK
                continue
            k += 1
            if k >= len(offs):
                return None
            tries = 0
            n = offs[k]
            if inside:
                # 막힌 축은 틈 밖에서만 옮김 (틈 안에서 옮기면 양옆 벽을 누름)
                bx, by = tx + e[0] * s, ty + e[1] * s
                rb.move([bx, by, Zs, 0, 180, C], 'user', V_CREEP, '틈 밖으로 빼냄 (막힌 축 옮기기 전)')
                rem = s
            else:
                # 옆 블록 끝(입구)에 걸림 (또는 제한 시간) → 뒤로 물러나 막힌 축으로 다음 위치만큼 옮겨 다시
                bx, by = x + e[0] * GAP_BACK, y + e[1] * GAP_BACK
                rb.move([bx, by, Zs, 0, 180, C], 'user', V_CREEP, '걸림 → 뒤로 물러남')
                rem = rest + GAP_BACK
            rb.log(f"다시 밀기 {k}/{len(GAP_STEPS)}: 막힌 축 {'YX'[ax]} {n:+.2f} mm 로 옮김")
            rb.move([bx, Y + n, Zs, 0, 180, C] if ax == 0 else [X + n, by, Zs, 0, 180, C],
                    'user', V_CREEP, '막힌 축으로 조금 옮김')

    def slide_in(self, t, X, Y, Zs, C, sx, sy):
        """(X+sx, Y+sy, Zs) 에서 이웃 쪽으로 밀어 원래 자리 (X, Y) (+SLIDE_OVER) 까지. 멈춘 (x, y) 반환"""
        rb = self.rb
        n = (sx ** 2 + sy ** 2) ** 0.5 or 1.0
        tx, ty = X - sx / n * SLIDE_OVER, Y - sy / n * SLIDE_OVER
        x, y, hit = rb.slide_to([tx, ty, Zs, 0, 180, C], SLIDE_V, SLIDE_FLIM, SLIDE_PUSH,
                                label=f"순서 {t['order']}")
        # 원래 자리 기준으로 이웃 반대쪽(+)에 얼마나 남았는지 = 잡힌 위치 오차 추정
        rest = ((x - X) * sx + (y - Y) * sy) / n
        rb.log(f"밀어 넣기: {'닿아서 멈춤' if hit else '끝까지 감'} user ({x:.2f}, {y:.2f}) — 원래 자리에서 이웃 반대쪽으로 "
               f"{rest:+.2f} mm" + (' (블록이 손가락에서 이웃 쪽으로 치우쳐 잡혔을 가능성)' if hit and rest > 0.5 else ''))
        return x, y

    def press_ends(self, t, press, exp, C):
        """12/17 양끝 누르기. 손가락이 ±Y 면을 잡으면(grip y) X 양끝, ±X 면이면 Y 양끝의 변 가운데를 누름.
        두 끝 모두 목표 위 TOL_UP 안이고 서로 높이 차가 END_LEVEL_TOL 안이면 True"""
        rb = self.rb
        ax = 0 if t.get('grip', 'y') == 'y' else 1          # 양끝을 잡을 축 (손가락 축과 직각)
        vals = [q[ax] for q in press]
        mid = sum(q[1 - ax] for q in press) / len(press)
        top = press[0][2]
        zs = []
        for k, e in enumerate((min(vals), max(vals)), 1):
            px, py = (e, mid) if ax == 0 else (mid, e)
            px, py = px + self.dx, py + self.dy
            name = f"양끝 {k} ({'X' if ax == 0 else 'Y'} {'−' if k == 1 else '+'}쪽 변 가운데)"
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW, name)
            z = None
            for f in PRESS_STEPS:
                z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'{name} 누르기 {f} N')
                if z is None or z <= exp + TOL_UP:
                    break
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW)
            if z is None:               # 드라이런
                continue
            rb.log(f'{name}: z={z:.2f} (돌기 위 닿으면 {exp:.2f}, 돌기 사이 윗면이면 {exp - STUD_H:.2f})')
            zs.append(z)
        if len(zs) < 2:
            rb.log('양끝 누르기 (드라이런: 실기에선 두 끝 높이 같고 목표 안이면 귀퉁이 누르기 생략)')
            return False
        d = abs(zs[0] - zs[1])
        ok = max(zs) <= exp + TOL_UP and min(zs) >= exp - STUD_H - TOL_DOWN and d <= END_LEVEL_TOL
        rb.log(f"양끝 높이 차 {d:.2f} mm (허용 {END_LEVEL_TOL:g}) → " +
               ('끼움 확인, 귀퉁이 누르기 생략' if ok else '⚠ 기울었거나 덜 들어감 → 귀퉁이 누르기로'))
        return ok

    def hold_press(self, t, z_full, label='', amp=None, steps=None):
        """12/16 놓기 전에 잡은 채로 아래로 눌러 끼움 (손을 놓는 순간 걸친 블록·지붕이 넘어지는 문제).
        z_full = 끝까지 끼웠을 때 TCP 높이. 그 + HOLD_TOL 안에 들어오면 멈춤. 반환: 끼웠으면 True"""
        rb = self.rb
        steps = steps or HOLD_PRESS_STEPS
        for f in steps:
            if amp is not None:     # 12/16 누르면서 앞뒤·양옆 살짝 흔들기 (판 X·Y)
                rb.wiggle_place(z_full + HOLD_TOL, push=f, amp=amp, ref='user')
                z = rb.cur_z('user')
            else:
                z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'{label}잡은 채로 끼우기 {f:g} N')
            if z is None:
                return None
            rb.log(f'{label}잡은 채로 끼우기 {f:g} N: z={z:.2f} (끝까지 끼우면 {z_full:.2f}, 차이 {z - z_full:+.2f})')
            if z < z_full - HOLD_SLIP:
                rb.log(f'⚠ 끝까지 끼운 높이보다 {z_full - z:.1f} mm 더 내려감 → 손가락이 미끄러진 것으로 보고 그만 누름')
                return False
            if z <= z_full + HOLD_TOL:
                return True
        rb.log(f'⚠ {label}잡은 채로 {steps[-1]:g} N 에도 끝까지 안 들어감 → 놓고 받쳐진 칸 누르기로 넘어감')
        return False

    def seat_search(self, t, x0, y0, z_full, z_ok, C, amp, push=20.0):
        """밀어 넣은 뒤 흔들기로 못 내려갔을 때: 돌기에 걸친 높이면 이웃 없는 축으로 SEARCH_STEPS 만큼 옮겨 다시 흔듦.
        들어가면 True (찾은 보정 로그)"""
        rb = self.rb
        if not SEARCH_ON:
            return False
        ex, ey = (1.0 if amp[0] else 0.0), (1.0 if amp[1] else 0.0)
        zc = rb.cur_z('user')
        if not (ex or ey):
            return False
        if zc is not None and zc > z_full + STUD_H + 0.5:
            rb.log(f'⚠ 돌기에 걸친 높이보다 높음 (z={zc:.2f}, 끝까지 끼운 높이 {z_full:.2f}) → 옆 블록 위 등에 걸린 것, 옮기지 않음')
            return False
        zr = (zc if zc is not None else z_full + STUD_H) + SEARCH_LIFT
        for d in SEARCH_STEPS:
            x, y = x0 + d * ex, y0 + d * ey
            rb.log(f"다시 찾기: {'X' if ex else 'Y'} {d:+g} mm 옮겨 흔들기")
            rb.move([x, y, zr, 0, 180, C], 'user', V_CREEP, '들어 올려 옮김')
            if rb.wiggle_place(z_ok, push=push, amp=amp, timeout=SEARCH_TIMEOUT, ref='user'):
                X, Y = t['place'][0] + self.dx, t['place'][1] + self.dy
                rb.log(f'다시 찾기 성공: 원래 자리에서 ({x - X:+.2f}, {y - Y:+.2f}) mm (place_offset 보정 후보)')
                return True
        rb.log('다시 찾기 실패')
        return False

    def safe_u(self):
        return max(SAFE_MIN_U, self.max_top + SAFE_ABOVE_TOP + 40.0)

    def pause(self, msg):
        if self.step:
            input(f'>>> {msg} — Enter 로 진행, Ctrl+C 로 중단 ')

    # ---------- 판 높이 측정 ----------
    def calibrate(self, t):
        rb = self.rb
        # 12/16: 누를 칸 좌표에는 레인 놓기 보정(손 안 블록 치우침)이 더해져 있음 → 빈 손가락 터치는 빼고 돌기 가운데를 짚음
        # (2x2 빨강 레인 보정 +2.0, +3.0 만큼 돌기 가장자리를 짚어 판을 2.3 mm 낮게 잰 적 있음)
        ldx, ldy = t.get('lane_d', (0.0, 0.0))
        cells = [(q[0] - ldx + self.dx, q[1] - ldy + self.dy) for q in t['press']] or \
                [(t['place'][0] - ldx + self.dx, t['place'][1] - ldy + self.dy)]
        x, y = cells[0]
        C = t['place'][5]
        base = float(t.get('base_mm', 0.0))   # 2층 이상이면 아래 블록 돌기를 터치 (12/15 --start 5 충돌 위험)
        rb.log(f'판 높이 측정: 첫 블록 자리 돌기 가운데 (사용자 {x:.2f}, {y:.2f}, 레인 보정 뺌)' +
               (f' — 아래 블록 돌기 (판 + {base:g} mm) 터치' if base else ''))
        self.pause('판 높이 측정 (닫은 손가락으로 판 돌기를 살짝 터치)')
        rb.grip()
        exp = self.cfg['plate_top_z'] + base + STUD_H + self.tip

        def touch(px, py, lab):
            zu = self.go_user(px, py, C, label=lab)
            rb.move([px, py, exp + 15.0, 0, 180, C], 'user', V_SLOW, '터치 시작')
            zt = rb.force_down('user', TOUCH_PUSH, TOUCH_TH, label='판 돌기', min_travel=MIN_TRAVEL)
            rb.move([px, py, zu, 0, 180, C], 'user', V_SLOW)
            return zt

        z = touch(x, y, '판 위')
        if z is not None and abs(z - base - STUD_H - self.tip - self.cfg['plate_top_z']) > RETOUCH_TOL:
            # 돌기 사이·가장자리를 짚으면 낮게 나옴 → 다른 돌기(같은 블록의 다른 누를 칸, 1층이면 옆 돌기)를 한 번 더, 높은 값
            if len(cells) > 1:
                x2, y2 = cells[1]
            elif not base:
                x2, y2 = x + self.cfg['pitch_mm'], y
            else:
                x2 = None
            if x2 is None:
                rb.log(f'⚠ 판 높이가 설정과 {RETOUCH_TOL:g} mm 넘게 다름 — 다시 짚을 다른 돌기 없음, 그대로 씀')
            else:
                rb.log(f'판 높이가 설정과 {RETOUCH_TOL:g} mm 넘게 다름 (z={z:.2f}) → 다른 돌기 (사용자 {x2:.2f}, {y2:.2f}) 한 번 더')
                z2 = touch(x2, y2, '판 위 (다시 짚기)')
                if z2 is not None:
                    rb.log(f'다시 짚기 z={z2:.2f} (처음 {z:.2f}) → 높은 쪽 {max(z, z2):.2f} 씀')
                    z = max(z, z2)
        if z is not None:
            self.contact0 = z - base                      # 판 돌기 높이로 환산
            est = self.contact0 - STUD_H - self.tip
            rb.log(f'판 돌기 접촉 z={z:.2f}' + (f' (아래 블록 돌기, − {base:g})' if base else '') + f' → 판 윗면 추정 {est:.2f} (설정 {self.cfg["plate_top_z"]}, 손가락 끝 가정 {self.tip})')
            if abs(est - self.cfg['plate_top_z']) > 8.0:
                raise Abort(f'판 높이가 설정과 8 mm 넘게 다름 (측정 {est:.2f}) → 판·좌표계 확인')

    # ---------- 레인에서 집기 ----------
    def pick_lane(self, t):
        rb, p = self.rb, t['pick']
        abc = vertical_abc(p)
        stud = STUD_H        # 지붕도 평평한 면에 돌기가 있어 닫은 손가락이 돌기에 먼저 닿음 (12/15)
        gz = p[2]                                            # 잡는 높이 (교시, 베이스 z)
        above = gz + self.g + stud + LANE_ABOVE
        exp_contact = gz + self.g + stud + self.tip           # 닫은 손가락 끝이 닿을 때 TCP
        rb.log(f"레인 {t['lane']} ({t['type']} {t['color']}) 집기")
        rb.grip()                                            # 누르기용으로 모음
        self.go_base(p[0], p[1], abc, gz + LANE_LIFT, label='레인 위 (안전 높이)')
        rb.move([p[0], p[1], above, *abc], 'base', V_SLOW, '레인 대기')
        # 힘 제어는 느리므로 예상 접촉 LANE_FORCE_START 위까지는 천천히 movel (pick_place 와 같은 방식)
        rb.move([p[0], p[1], exp_contact + LANE_FORCE_START, *abc], 'base', V_CREEP, '누르기 시작 높이')
        z = rb.force_down('base', LANE_PUSH, LANE_TH, hold=LANE_HOLD, label='레인 블록 누르기', timeout=LANE_TIMEOUT,
                          min_travel=MIN_TRAVEL)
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
        rb.move([p[0], p[1], top_z + LANE_OPEN_LIFT, *abc], 'base', V_CREEP, '그리퍼 벌리는 높이 (블록 윗면 위)')
        rb.release()
        rb.move([p[0], p[1], grip_z, *abc], 'base', V_CREEP, '잡는 높이')
        rb.grip()
        # 12/17 처음 LANE_EXIT(레인 벽 빠져나올 때)만 천천히, 그 위는 든 손 공중 속도로 올라가 이동으로 이어 감
        rb.move([p[0], p[1], grip_z + LANE_EXIT, *abc], 'base', V_CREEP, '들어 올리기 (레인 빠져나오기)')
        # 다음 이동(레인 → 놓을 자리)에 필요한 높이까지 그 자리에서 올라감 (잡은 블록 포함)
        tx, ty = t['place'][0] + self.dx, t['place'][1] + self.dy
        rb.move([p[0], p[1], max(grip_z + LANE_LIFT, self.lift_for(p[0], p[1], t, self.g, tx, ty)), *abc],
                'base', V_AIR_HELD, '들어 올리기', a=A_AIR_HELD, r=BLEND_R)
        return self.g

    # ---------- 방향 바꾸기 자리 ----------
    def regrasp(self, t):
        rb, s = self.rb, self.cfg['regrasp_station']['pose']
        stud = STUD_H if t['type'] != 'slope' else 0.0
        a0, a1 = vertical_abc(s), vertical_abc(s, 180.0)
        gz = s[2]
        above = gz + self.g + stud + LANE_ABOVE
        rb.log('방향 바꾸기 자리: 내려놓고 손목 180° 돌려 다시 잡기')
        safe_b = self.go_base(s[0], s[1], a0, gz + LANE_LIFT, held=t, label='자리 위')
        rb.move([s[0], s[1], above, *a0], 'base', V_SLOW)
        rb.move([s[0], s[1], gz + 6.0, *a0], 'base', V_CREEP, '내려놓기 직전')
        rb.move([s[0], s[1], gz + 1.0, *a0], 'base', V_CREEP)
        rb.release()
        rb.move([s[0], s[1], above, *a0], 'base', V_SLOW, '물러나기')
        rb.move([s[0], s[1], above, *a1], 'base', V_SLOW, '손목 180°')
        rb.move([s[0], s[1], gz, *a1], 'base', V_CREEP, '다시 잡는 높이')
        rb.grip()
        rb.move([s[0], s[1], gz + LANE_LIFT, *a1], 'base', V_CREEP)
        tx, ty = t['place'][0] + self.dx, t['place'][1] + self.dy
        rb.move([s[0], s[1], max(safe_b, self.lift_for(s[0], s[1], t, self.g, tx, ty)), *a1], 'base', V_SLOW)

    def plate_shift(self):
        """잰 판 윗면 − 설정 판 윗면. 간섭 검사(놓인 블록 = 설계·설정 높이)와 같은 기준으로 비교하려고 TCP 높이에서 뺌 (12/16)"""
        if self.contact0 is None:
            return 0.0
        return (self.contact0 - STUD_H - self.tip) - self.cfg['plate_top_z']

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
        sx, sy, amp, msg = self.side_shift(t, SLIDE_SHIFT / SIDE_SHIFT)
        gap = bool(msg) and sx == 0.0 and sy == 0.0
        if gap:
            # 12/17 양옆 막힌 틈: 열린 축으로 흔들면 앞뒤로 옆 블록 모서리에 걸림 → 막힌 축으로만 작게 (가로 사이 = X, 세로 사이 = Y)
            nb = self.neighbours(t)
            amp = [GAP_AMP if {'+X', '-X'} <= nb else 0.0, GAP_AMP if {'+Y', '-Y'} <= nb else 0.0, 0.0, 0.0, 0.0, 0.0]
            msg = msg.split(' mm 비켜')[0] + f" mm 비켜 내려감, 막힌 축 {'X ' if amp[0] else ''}{'Y ' if amp[1] else ''}±{GAP_AMP:g} mm 만 흔들기 (회전 없음)"
        # 12/16 받침이 약한 블록(일부만 받쳐짐 · 지붕 위): 크게 흔들거나 돌리면 허공·경사 쪽으로 굴러 떨어짐
        sup = t.get('support')
        full = sup is None or sup[0] >= sup[1]
        hold_ok = False         # 12/17 다 받쳐진 블록을 잡은 채로 끝까지(+1 mm) 넣었는지 → 양끝 누르기로 줄일 수 있음
        weak = t['type'] != 'slope' and (not full or t.get('on_roof'))
        if weak:
            amp = WEAK_AMP if amp is None else [WEAK_AMP[0] if amp[0] else 0.0, WEAK_AMP[1] if amp[1] else 0.0,
                                                0.0, 0.0, 0.0, 0.0]
            rb.log(f"받침 약한 블록 ({'받침 ' + str(sup[0]) + '/' + str(sup[1]) + '칸' if not full else '지붕 위'}) "
                   f"→ 판 X ±{amp[0]:g} Y ±{amp[1]:g} mm, 회전 없이 흔들며 놓고 잡은 채로 끼움")
        # 12/16 끝까지 끼운 자리(X, Y, Z) + 비켜 내려가는 자리(돌기 바로 위 Zs 까지만 내려감) 둘 다 검사
        # 판을 설정보다 낮게(높게) 쟀으면 놓인 블록도 같이 낮게(높게) 있음 → 같은 기준으로 검사 (12/16)
        Zc = Z - self.plate_shift()
        hits = self.scene.descent_hits(t, X, Y, Zc, t.get('grip', 'y'))
        if msg:
            hits += [h + ' (비켜 내려가는 자리)' for h in
                     self.scene.descent_hits(t, X + sx, Y + sy, Zc + STUD_H + SLIDE_LIFT, t.get('grip', 'y'))]
        if hits:
            raise Abort(f"순서 {t['order']}: 내려가면 그리퍼가 닿음 — {'; '.join(hits)} (블록은 잡혀 있음)")
        plan = self.gap_slide_plan(t, X, Y, Zc) if gap else None
        if plan:
            # 12/17 양옆 막힌 틈 (사용자 요청): 열린 축 쪽 틈 밖에 돌기 바로 위까지 내려가 → 옆으로 밀어 틈에 넣음.
            #  옆 블록 끝에 걸리면 물러나 막힌 축으로 조금씩 옮겨 다시 → 자리에서 막힌 축으로만 작게 흔들며 내려감
            gx, gy, ax, gmsg = plan
            rb.log(gmsg)
            Zs = Z + STUD_H + GAP_SLIDE_LIFT
            su = self.go_user(X + gx, Y + gy, C, held=t, g=g, label='틈 밖 (열린 축으로 비킴)')
            rb.move([X + gx, Y + gy, approach, 0, 180, C], 'user', V_SLOW, '접근')
            rb.move([X + gx, Y + gy, Zs + 6.0, 0, 180, C], 'user', V_SLOW)
            rb.move([X + gx, Y + gy, Zs, 0, 180, C], 'user', V_CREEP, f'밀기 시작 높이 (틈 밖, 돌기 위 {GAP_SLIDE_LIFT:g} mm)')
            if self.gap_slide_in(t, X, Y, Zs, C, gx, gy, ax) is None:
                rb.move([X + gx, Y + gy, Zs, 0, 180, C], 'user', V_CREEP, '틈 밖으로 빼냄 (블록 잡은 채)')
                rb.move([X + gx, Y + gy, approach, 0, 180, C], 'user', V_CREEP, '들어 올림 (블록 잡은 채)')
                raise Abort(f"순서 {t['order']}: 막힌 축으로 ±{max(GAP_STEPS):g} mm 옮겨 가며 밀어도 틈에 못 들어감 "
                            f"→ 보정값 확인. 블록은 그리퍼에 잡혀 있음. 손으로 빼고 --start {t['order']}")
            # 12/17 밀고 온 축(열린 축)은 옆 블록이 없어 흔들어도 안 걸림 → X·Y 둘 다 (밀며 0.86 mm 더 가서 못 맞물린 적 있음)
            amp = [GAP_AMP, GAP_AMP, 0.0, 0.0, 0.0, 0.0]
            rb.log(f'자리에서 판 X·Y ±{GAP_AMP:g} mm 흔들며 내려감 (회전 없음)')
            seated = rb.wiggle_place(Z + ENGAGE_MARGIN, amp=amp, timeout=GAP_TIMEOUT, ref='user')
            zw = rb.cur_z('user')
            if zw is not None:
                rb.log(f"흔들며 내려간 뒤 z={zw:.2f} (끝까지 끼운 높이 {Z:.2f}, 맞물림 ≤ {Z + ENGAGE_MARGIN:.2f}, 밀기 높이 {Zs:.2f})")
            if not seated:
                zc = zw
                if zc is not None and zc <= Z + STUD_H + PRESS_ANYWAY:
                    rb.log(f'⚠ 못 맞물림 (z={zc:.2f}, 끝까지 끼운 높이 {Z:.2f}, 돌기 위 {zc - Z - STUD_H:+.2f}) '
                           f'→ 그 자리에서 놓고 가운데 누르기로 끼움')
                else:
                    rb.move([X, Y, approach, 0, 180, C], 'user', V_CREEP, '들어 올림 (블록 잡은 채)')
                    raise Abort(f"순서 {t['order']}: 틈에 밀어 넣은 뒤 못 내려감 (z={zc}, 목표 ≤ {Z + ENGAGE_MARGIN:.2f}) "
                                f"→ 블록은 그리퍼에 잡혀 있음. 손으로 빼고 --start {t['order']}")
        elif gap:
            # 12/17 양옆이 다 막혀 비킬 곳 없음(비킴 0): 밀어 넣기 경로는 틈 안(돌기 바로 위)까지 위치 제어로 내려가
            #  X 1 mm 만 어긋나도 옆 블록 모서리에 걸려 힘 초과 안전 정지 → 옆 블록 위까지만 위치 제어, 그 아래는 순응 제어로 흔들며
            Zg = Z + t['height_mm'] + GAP_ABOVE           # 블록 바닥 = (같은 층) 옆 블록 윗면 + GAP_ABOVE
            rb.log(msg.replace('비켜 내려감', '양옆 막힘 → 비키지 않고 옆 블록 위에서부터 순응 제어로 흔들며 내려감'))
            su = self.go_user(X, Y, C, held=t, g=g, label='놓을 자리 위 (양옆 막힌 틈)')
            rb.move([X, Y, max(approach, Zg + 6.0), 0, 180, C], 'user', V_SLOW, '접근')
            rb.move([X, Y, Zg, 0, 180, C], 'user', V_CREEP, '틈 위 (블록 바닥 = 옆 블록 윗면 + 2 mm)')
            if not rb.wiggle_place(Z + ENGAGE_MARGIN, amp=amp, timeout=GAP_TIMEOUT, ref='user'):
                zc = rb.cur_z('user')
                if zc is not None and zc <= Z + STUD_H + PRESS_ANYWAY:
                    rb.log(f'⚠ 못 맞물림 (z={zc:.2f}, 끝까지 끼운 높이 {Z:.2f}, 돌기 위 {zc - Z - STUD_H:+.2f}) '
                           f'→ 그 자리에서 놓고 가운데 누르기로 끼움')
                else:
                    rb.move([X, Y, max(approach, Zg + 6.0), 0, 180, C], 'user', V_CREEP, '들어 올림 (블록 잡은 채)')
                    raise Abort(f"순서 {t['order']}: 양옆 막힌 틈에 못 들어감 (z={zc}, 목표 ≤ {Z + ENGAGE_MARGIN:.2f}) "
                                f"→ 옆 블록 모서리에 걸렸을 가능성 (X 보정 확인). 블록은 그리퍼에 잡혀 있음. 손으로 빼고 --start {t['order']}")
        elif not msg:
            su = self.go_user(X, Y, C, held=t, g=g, label='놓을 자리 위')
            rb.move([X, Y, approach, 0, 180, C], 'user', V_SLOW, '접근')
            rb.move([X, Y, Z + PLACE_START, 0, 180, C], 'user', V_SLOW, '흔들기 시작')
            if not (rb.wiggle_place(Z + ENGAGE_MARGIN, amp=amp, ref='user') if weak else rb.wiggle_place(Z + ENGAGE_MARGIN)):
                rb.log(f'⚠ 흔들기 중 목표 높이 도달 못 함 (z={rb.cur_z("user")}) → 누르기로 확인')
        else:
            # 옆 블록이 있으면: 반대로 비켜 돌기 바로 위까지 내려가 → 이웃 쪽으로 밀어 자리 잡기 → 흔들며 내려감
            rb.log(msg.replace('비켜 내려감', '비켜 내려가 밀어 넣음'))
            Zs = Z + STUD_H + SLIDE_LIFT                 # 블록 바닥 = 아래 돌기 윗면 + SLIDE_LIFT
            su = self.go_user(X + sx, Y + sy, C, held=t, g=g, label='놓을 자리 위 (비킴)')
            rb.move([X + sx, Y + sy, approach, 0, 180, C], 'user', V_SLOW, '접근')
            rb.move([X + sx, Y + sy, Zs + 6.0, 0, 180, C], 'user', V_SLOW)
            rb.move([X + sx, Y + sy, Zs, 0, 180, C], 'user', V_CREEP, '밀기 시작 높이 (돌기 바로 위)')
            x0, y0 = self.slide_in(t, X, Y, Zs, C, sx, sy)
            if not rb.wiggle_place(Z + ENGAGE_MARGIN, amp=amp, ref='user') and \
                    not self.seat_search(t, x0, y0, Z, Z + ENGAGE_MARGIN, C, amp):
                zc = rb.cur_z('user')
                if zc is not None and zc <= Z + STUD_H + PRESS_ANYWAY:
                    # 돌기 위에 얹혀 있음 (옆 블록 위가 아님) → 그 자리에서 놓고 가운데·귀퉁이 누르기로 끼움
                    rb.log(f'⚠ 못 맞물림 (z={zc:.2f}, 끝까지 끼운 높이 {Z:.2f}, 돌기 위 {zc - Z - STUD_H:+.2f}) '
                           f'→ 그 자리에서 놓고 가운데 누르기로 끼움')
                else:
                    rb.move([X, Y, approach, 0, 180, C], 'user', V_CREEP, '들어 올림 (블록 잡은 채)')
                    raise Abort(f"순서 {t['order']}: 밀어 넣은 뒤에도 못 내려감 (z={zc}, 목표 ≤ {Z + ENGAGE_MARGIN:.2f}) "
                                f"→ 블록은 그리퍼에 잡혀 있음. 손으로 빼고 --start {t['order']}")
        if sup and not full:
            rb.log(f"밑이 비어 있는 블록: 받침 {sup[0]}/{sup[1]}칸 → 놓기 전에 잡은 채로 끼우고, 받쳐진 칸만 누름" +
                   (f" ({t['press_note']})" if t.get('press_note') else ''))
        if weak:
            self.hold_press(t, Z, amp=amp)      # 누르면서 앞뒤·양옆 살짝 흔들어 끝까지 끼운 뒤 놓음
        elif t['type'] != 'slope':
            # 12/16 실기: 흔들기는 끝까지 높이 + 3 mm 만 와도 맞물림으로 보고 놓아서, 덜 들어간 채 놓으면 위에서 눌러도 안 들어감
            #  (양옆 막힌 틈은 amp 가 막힌 축이라 그 축으로만 흔듦)
            #  → 모든 3×2·2×2 도 놓기 전에 잡은 채로 흔들며 25→30→35 N 끝까지 눌러 넣음 (이웃 쪽 축은 안 흔듦)
            hamp = WEAK_AMP if amp is None else [WEAK_AMP[0] if amp[0] else 0.0, WEAK_AMP[1] if amp[1] else 0.0,
                                                  0.0, 0.0, 0.0, 0.0]
            if not any(hamp):
                hamp = None                     # 흔들 축이 없으면 수직으로만 누름
            ok = self.hold_press(t, Z, amp=hamp, steps=HOLD_ALL_STEPS)
            hold_ok = ok is not False
            if ok is False:
                rb.log('⚠ 잡은 채로 끝까지 못 넣음 → 놓고 가운데·귀퉁이 누르기로 끼움')
        if t['type'] == 'slope' and self.roof_press > 0 and full:
            # 지붕은 돌기 쪽 한 줄만 누를 수 있어서, 놓기 전에 잡은 채로 블록 가운데를 눌러 4칸을 고르게 끼움
            z0 = rb.cur_z('user')
            z1 = rb.force_down('user', self.roof_press, self.roof_press * 0.75, PRESS_HOLD,
                               label=f'지붕 잡은 채로 누르기 {self.roof_press} N')
            if z0 is not None and z1 is not None:
                rb.log(f'지붕 잡은 채로 누르기: z {z0:.2f} → {z1:.2f} ({z1 - z0:+.2f} mm, 놓기 목표 {Z:.2f})')
        rb.release()
        # 닫은 손가락으로 누를 칸을 눌러 끼우기
        exp = (self.contact0 + t['base_mm'] + t['height_mm']) if self.contact0 is not None else None
        if t['type'] == 'slope':
            exp = None      # 지붕 높이(28.5)는 가정이라 확인하지 않고 누르기만
        press = t['press']
        centers = []        # 12/18 3×2: 귀퉁이 뒤 가운데를 한 번 더 누를 자리
        recenter = False
        if t['type'] != 'slope' and press:
            # 한 귀퉁이부터 누르면 반대쪽이 들려 덜 끼워짐(12/15 칸 1 +1.5 mm) → 가운데 먼저, 그다음 네 귀퉁이
            # 12/16 가운데 = 누를 칸(받침 칸)들의 가운데. 다 받쳐진 블록은 블록 가운데와 같고, 걸친 블록은 받쳐진 쪽 가운데
            ctop = press[0][2]
            # 12/16 다리(가운데가 빈 블록): 받침 칸이 떨어진 덩어리로 나뉘면 덩어리마다 그 가운데를 따로 누름
            for gi, grp in enumerate(press_groups(press, self.cfg['pitch_mm']), 1):
                cx = sum(q[0] for q in grp) / len(grp) + self.dx
                cy = sum(q[1] for q in grp) / len(grp) + self.dy
                name = '가운데 누르기 (누를 칸 가운데)' if gi == 1 and len(grp) == len(press) else f'가운데 누르기 (받침 덩어리 {gi}, {len(grp)}칸)'
                rb.move([cx, cy, ctop + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW, name)
                rb.grip()
                zc = rb.force_down('user', CENTER_PRESS, CENTER_PRESS * 0.75, PRESS_HOLD, label=f'가운데 누르기 {CENTER_PRESS:g} N')
                if zc is not None:
                    rb.log(f'가운데 누르기 {CENTER_PRESS:g} N: z={zc:.2f} (돌기 사이 윗면이면 끼웠을 때 약 '
                           f'{exp - STUD_H:.2f})' if exp is not None else f'가운데 누르기: z={zc:.2f}')
                rb.move([cx, cy, ctop + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW)
                centers.append((cx, cy, name))
            # 12/17 가운데 + 양끝: 잡은 채로 끝까지 넣었으면 손가락 축과 직각인 축의 양끝 변 가운데(돌기 2개 사이)만 눌러
            #  두 끝 높이가 같고(손가락 축 둘레로 안 기욺) 목표 안이면 귀퉁이 누르기 생략. 아니면 아래 귀퉁이 누르기
            if hold_ok and full and exp is not None and len(press_groups(press, self.cfg['pitch_mm'])) == 1:
                if self.press_ends(t, press, exp, C):
                    rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
                    self.mark_placed(t)
                    return
            xs = [q[0] for q in press]
            ys = [q[1] for q in press]
            corners = [q for q in press if q[0] in (min(xs), max(xs)) and q[1] in (min(ys), max(ys))]
            if len(corners) == 4:
                # 대각 순서: 한쪽을 누른 뒤 반대쪽
                corners.sort(key=lambda q: (q[0] > (min(xs) + max(xs)) / 2, q[1] > (min(ys) + max(ys)) / 2))
                press = [corners[0], corners[3], corners[1], corners[2]]
                # 12/18 3×2: 길어서 귀퉁이를 누르면 반대쪽이 들려 귀퉁이마다 잰 높이가 안 맞음
                #  → 가운데 → 네 귀퉁이 → 가운데, 높이 판정은 마지막 가운데 누르기 뒤 덜 들어간 칸만 다시 눌러서
                recenter = t['type'] == '3x2' and len(centers) == 1
        def press_cell(name, px, py, top, steps):
            px, py = px + self.dx, py + self.dy
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW, f'누를 칸 {name}')
            ok, z = False, None
            for f in steps:
                z = rb.force_down('user', f, f * 0.75, PRESS_HOLD, label=f'누르기 {f} N')
                if z is None or exp is None or exp - TOL_DOWN <= z <= exp + TOL_UP:
                    if z is not None:
                        rb.log(f'끼움 칸 {name}: {f} N z={z:.2f}' + (f' (목표 {exp:.2f})' if exp is not None else ''))
                    ok = True
                    break
                rb.log(f'{f} N 부족 z={z:.2f} 목표 {exp:.2f} (칸 {name})')
            rb.move([px, py, top + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW)
            return ok

        rb.grip()
        # 1회차: 귀퉁이를 다 눌러 봄 (한 칸 실패해도 멈추지 않음, 12/15)
        bad = [i for i, (px, py, top) in enumerate(press, 1) if not press_cell(i, px, py, top, PRESS_STEPS)]
        if recenter:
            cx, cy, name = centers[0]
            if bad:
                rb.log(f'3×2 귀퉁이 {bad} 높이 안 맞음 → 가운데 다시 누른 뒤 그 칸만 다시 판정')
            rb.move([cx, cy, ctop + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW, '3×2 ' + name + ' 한 번 더')
            zc = rb.force_down('user', CENTER_PRESS, CENTER_PRESS * 0.75, PRESS_HOLD, label=f'가운데 다시 누르기 {CENTER_PRESS:g} N')
            if zc is not None:
                rb.log(f'가운데 다시 누르기 {CENTER_PRESS:g} N: z={zc:.2f}')
            rb.move([cx, cy, ctop + STUD_H + self.tip + 10.0, 0, 180, C], 'user', V_SLOW)
            bad = [i for i in bad if not press_cell(f'{i} 다시', *press[i - 1], PRESS_STEPS)]
        if bad and exp is not None:
            # 2회차: 덜 들어간 칸이 있으면 누를 칸 전부를 한 번씩 세게 → 덜 들어간 칸만 힘 올려 다시
            rb.log(f'⚠ 덜 들어간 칸 {bad} → 누를 칸 전체 {PRESS_ALL:g} N 한 번씩 누른 뒤 그 칸 다시')
            for j, (px, py, top) in enumerate(t['press'], 1):
                press_cell(f'전체 {j}', px, py, top, [PRESS_ALL])
            bad = [i for i in bad if not press_cell(i, *press[i - 1], PRESS_RETRY)]
        if bad:
            rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
            raise Abort(f"순서 {t['order']} 칸 {bad} 끼움 실패 (다시 눌러도 목표 높이 안 됨)")
        rb.move([X, Y, su, 0, 180, C], 'user', V_SLOW)
        self.mark_placed(t)


def path_check(tasks, cfg, start=1):
    """실행 전 경로 검사 (path_plan). 통과하면 True"""
    print('경로 검사 (설계도 기준: 놓인 블록 = 장애물, 그리퍼 = RG2 도면 치수):')
    probs = path_plan.check_all(tasks, cfg, start)
    for p in probs:
        print('  ✗ ' + p)
    print('  → 통과' if not probs else f'  → 문제 {len(probs)}개')
    return not probs


def main():
    ap = argparse.ArgumentParser(description='게임 JSON → 실제 로봇 조립')
    ap.add_argument('game_json', help='게임에서 내보낸 JSON')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--no-path-check', action='store_true', help='실행 전 경로·그리퍼 간섭 검사를 건너뜀')
    ap.add_argument('--start', type=int, default=1, help='이 순서부터 (앞 블록은 이미 놓였다고 봄)')
    ap.add_argument('--upto', type=int, help='이 순서까지만')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 목록만 출력')
    ap.add_argument('--step', action='store_true', help='단계마다 Enter 를 기다림 (기본: 한 번에 진행)')
    ap.add_argument('--dx', type=float, help='놓기 오프셋 x (사용자 mm, ③→① 쪽 +). 설정 place_offset 보다 우선')
    ap.add_argument('--dy', type=float, help='놓기 오프셋 y (사용자 mm, ③→④ 쪽 +). 설정 place_offset 보다 우선')
    ap.add_argument('--roof-press', type=float, default=ROOF_GRIP_PRESS,
                    help=f'지붕을 잡은 채로 누르는 힘 N (기본 {ROOF_GRIP_PRESS:g}, 0 이면 안 함)')
    ap.add_argument('--no-calib', action='store_true', help='판 높이 측정 건너뜀 (끼움 높이 확인도 안 함)')
    ap.add_argument('--recalib', action='store_true', help='이어 하기(--start>1)여도 저장된 판 높이를 쓰지 않고 다시 잼')
    ap.add_argument('--no-map', action='store_true', help='9점 보정 지도(place_map)를 쓰지 않음')
    ap.add_argument('--no-lane-off', action='store_true', help='레인별 놓기 보정(place_off)을 쓰지 않음')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    data = json.loads(Path(a.game_json).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, use, _ = convert(data, cfg)
    if not a.no_map:
        apply_place_map(tasks, cfg)
    if not a.no_lane_off:
        apply_lane_off(tasks, cfg)
    missing = sorted({f"{t['type']}/{t['color']}" for t in tasks if not t.get('pick')})
    if missing:
        sys.exit('레인 좌표가 없는 블록: ' + ', '.join(missing))
    off = cfg.get('place_offset') or {}
    dx = a.dx if a.dx is not None else float(off.get('dx', 0.0))
    dy = a.dy if a.dy is not None else float(off.get('dy', 0.0))
    run = [t for t in tasks if t['order'] >= a.start and (a.upto is None or t['order'] <= a.upto)]
    print(f"블록 {len(run)}개 실행 예정 (전체 {len(tasks)}) · {'드라이런' if a.dry else '실제 로봇'}")
    print(f"놓기 오프셋 dx={dx:+.2f} dy={dy:+.2f} mm (사용자 좌표계" + (', 명령줄 지정)' if a.dx is not None or a.dy is not None else ', 설정 파일)'))
    for t in run:
        print(f"  {t['order']:>3} {t['type']:5} {t['color']:6} 레인 {t['lane']}  놓기 ({t['place'][0]:.2f}, {t['place'][1]:.2f}, {t['place'][2]:.2f})")
    if not a.no_path_check and not path_check(tasks, cfg, a.start):
        sys.exit('경로 검사 실패 → 설계도(잡는 방향·순서)를 고치거나 --no-path-check')
    if not a.dry:
        print('\n실제 로봇이 움직입니다. 펜던트 Tool/TCP, 레인 블록, 판 위 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')

    rb = DryRobot() if a.dry else DsrRobot(cfg)
    b = Builder(rb, cfg, step=a.step and not a.dry, dx=dx, dy=dy, roof_press=a.roof_press)
    # 이미 놓인 블록 높이 반영 (--start)
    for t in tasks:
        if t['order'] < a.start:
            b.mark_placed(t)
    try:
        plate_init(b, a, run, cfg, a.dry)
        for t in run:
            C = t['place'][5]
            b.pause(f"순서 {t['order']} {t['type']} {t['color']}")
            g_meas = b.pick_lane(t)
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
