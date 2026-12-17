#!/usr/bin/env python3
"""판 사용자 좌표계 다시 교시 (2026-12-15)

시작하면 로봇이 레인에서 2×2 빨강을 조립 때와 똑같이 집어(윗면 터치 → 윗면 − 13.5) 홈 자세
(관절 0, 0, 90, 0, 90, 0)로 갑니다 ('start' 입력 후). 그 뒤로 로봇은 움직이지 않습니다.
홈에 도착하면 코드가 로봇을 수동 모드로 바꿈 (안 되면 펜던트에서 바꾸라고 안내). 끝나면 자동으로 되돌릴지 물음.
사람이 펜던트 직접교시로 잡힌 블록을 각 귀퉁이 자리에 꽉 끼우고 Enter 를 누르면 지금 TCP 자세
(베이스 DR_BASE posx)를 읽어 robot_config.json 의 teach_points_base 에 넣습니다.
→ 잡는 깊이가 매번 같아서 네 점 높이·위치 기준이 항상 같음. --no-pick 이면 예전처럼 사람이 블록을 잡게 맞춤.

교시점 (기존과 같은 정의, 화면 라벨과 무관하게 위치 기준):
  ③ P3 = 원점   : 게임 칸 (x=0,  y=22) 에 꽂은 2×2 블록 가운데
  ① P1 = +X 쪽  : 게임 칸 (x=22, y=22) 2×2 블록 가운데
  ④ P4 = +Y 쪽  : 게임 칸 (x=0,  y=0)  2×2 블록 가운데
  ② P2 = 대각   : 게임 칸 (x=22, y=0)  2×2 블록 가운데 (검증용, 좌표계 계산에는 안 씀)
  → 판 네 귀퉁이 2×2 자리. 잡힌 블록을 그 자리 돌기에 꽉 끼운 상태에서 Enter (그리퍼는 수직).
    다음 점으로 갈 때는 직접교시로 블록째 들어 올려 옮김 (그리퍼는 열지 않음).

저장 전에 검사: 변 길이(22칸 × pitch), 직각, ② 예측 오차, 판 기울기, 기존 값과 차이.
사용자 z=0 이 ③ 교시 높이라, ③ Z 가 바뀌면 plate_top_z 도 같이 옮겨 저장 (판 터치로 다시 확인됨).

예)  sod && python3 tools/teach_user_frame.py              # 4점 교시
     sod && python3 tools/teach_user_frame.py --only P1    # 한 점만 다시
     python3 tools/teach_user_frame.py --fake               # 로봇 없이 계산·저장 흐름 확인 (저장 안 함)
     sod && python3 tools/teach_user_frame.py --map         # 9점 보정 지도 (칸 0·11·22 × 0·11·22)
     python3 tools/teach_user_frame.py --map --dry          # 보정 지도 흐름만 (가짜 값, 저장 안 함)
"""
import argparse
import datetime
import json
import math
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CFG = ROOT / 'tools/robot_config.json'
ROBOT_ID, ROBOT_MODEL = 'dsr01', 'm0609'
ORDER = ['P3', 'P1', 'P4', 'P2']
HOME_J = (0.0, 0.0, 90.0, 0.0, 90.0, 0.0)      # robot_gateway HOME_JOINTS_DEG 와 같음
HOME_V = 20.0
MODE_MANUAL, MODE_AUTO = 0, 1                  # SetRobotMode: 0 = 수동(직접교시 가능), 1 = 자동
WHERE = {'P3': '③ 원점 — 게임 칸 (0, 22) 2×2', 'P1': '① +X — 게임 칸 (22, 22) 2×2',
         'P4': '④ +Y — 게임 칸 (0, 0) 2×2', 'P2': '② 대각(검증) — 게임 칸 (22, 0) 2×2'}
SIDE_TOL = 3.0        # 변 길이 허용 mm
ANGLE_TOL = 1.0       # 직각 허용 °
DIAG_TOL = 2.0        # ② 예측 오차 허용 mm


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def check(P, pitch):
    """교시점 검사. (문구 목록, 경고 목록)"""
    lines, warn = [], []
    want = 22 * pitch
    ex, ey = sub(P['P1'], P['P3']), sub(P['P4'], P['P3'])
    sides = {'③→①': norm(ex), '③→④': norm(ey)}
    if 'P2' in P:
        sides['④→②'] = norm(sub(P['P2'], P['P4']))
        sides['①→②'] = norm(sub(P['P2'], P['P1']))
    for k, v in sides.items():
        lines.append(f'변 {k}: {v:.1f} mm (22칸 × {pitch} = {want:.1f}, 차이 {v - want:+.1f})')
        if abs(v - want) > SIDE_TOL:
            warn.append(f'변 {k} 길이가 {v - want:+.1f} mm 다름 → 그 점을 다시 찍기')
    ang = math.degrees(math.acos(sum(ex[i] * ey[i] for i in range(2)) / (norm(ex[:2] + [0]) * norm(ey[:2] + [0]))))
    lines.append(f'③ 직각: {ang:.2f}° (평면에서)')
    if abs(ang - 90) > ANGLE_TOL:
        warn.append(f'직각이 {ang - 90:+.2f}° 어긋남 → ① 또는 ④ 다시 찍기')
    if 'P2' in P:
        pred = [P['P1'][i] + P['P4'][i] - P['P3'][i] for i in range(3)]
        e = norm(sub(P['P2'], pred)[:2] + [0])
        lines.append(f'② 예측 오차: {e:.2f} mm (평면), Z {P["P2"][2] - pred[2]:+.2f} mm')
        if e > DIAG_TOL:
            warn.append(f'② 예측 오차 {e:.2f} mm → 네 점 중 하나가 어긋남 (변 길이 큰 쪽 다시)')
    zs = [P[k][2] for k in P]
    tilt = math.degrees(math.atan2(max(zs) - min(zs), want))
    lines.append(f'Z: {", ".join(f"{k} {P[k][2]:.1f}" for k in P)} → 높이 차 {max(zs) - min(zs):.1f} mm (기울기 약 {tilt:.2f}°)')
    if max(zs) - min(zs) > 4.0:
        warn.append('네 점 Z 차이가 4 mm 넘음 → 잡는 깊이가 점마다 달랐는지 확인')
    return lines, warn


class Reader:
    def __init__(self):
        import rclpy
        import DR_init
        setattr(DR_init, '__dsr__id', ROBOT_ID)
        setattr(DR_init, '__dsr__model', ROBOT_MODEL)
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('teach_user_frame', namespace=ROBOT_ID)
        setattr(DR_init, '__dsr__node', self.node)
        import DSR_ROBOT2 as D
        self.D = D

    def read(self, k=None):
        pos, _ = self.D.get_current_posx(ref=self.D.DR_BASE)
        return [round(float(x), 2) for x in pos]

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


class PickReader:
    """build_run 의 DsrRobot·Builder 로 레인 2×2 빨강을 집고 홈으로. 읽기는 같은 노드로"""
    def __init__(self, cfg, dry=False):
        sys.path.insert(0, str(ROOT / 'robot'))
        from build_run import DsrRobot, DryRobot, Builder
        self.rb = DryRobot() if dry else DsrRobot(cfg)
        self.cfg, self.dry, self.Builder = cfg, dry, Builder

    def pick_and_home(self):
        lane = self.cfg['lanes']['2x2/red']
        t = {'order': 0, 'type': '2x2', 'color': 'red', 'lane': lane['lane'], 'pick': lane['pick']}
        b = self.Builder(self.rb, self.cfg, step=False, roof_press=0.0)
        b.pick_lane(t)                                   # 윗면 터치 → 윗면 − 13.5 잡기 → 들어 올려 안전 높이
        self.rb.log(f'홈 자세로 (관절 {HOME_J})')
        if not self.dry:
            from DR_common2 import posj
            self.rb.D.movej(posj(*HOME_J), v=HOME_V, a=HOME_V)

    def set_mode(self, mode):
        """로봇 모드 바꾸고 확인. 성공 True"""
        name = '수동' if mode == MODE_MANUAL else '자동'
        if self.dry:
            self.rb.log(f'로봇 모드 → {name}')
            return True
        D = self.rb.D
        try:
            ret = D.set_robot_mode(mode)
            D.wait(0.5)
            now = D.get_robot_mode()
        except Exception as e:
            print(f'  모드 전환 오류: {e}')
            return False
        print(f'  로봇 모드 → {name}: 응답 {ret}, 지금 모드 {now}')
        return ret == 0 and now == mode

    def read_user(self, exp=None):
        """사용자 좌표계(판) posx. dry 면 exp + 작은 오차"""
        if self.dry:
            import random
            return [exp[0] + random.uniform(-1.5, 1.5), exp[1] + random.uniform(-1.5, 1.5), exp[2] + random.uniform(-0.8, 0.8),
                    0.0, 180.0, self.cfg['grip_c_deg']['y']]
        pos, _ = self.rb.D.get_current_posx(ref=self.rb.USER)
        return [round(float(x), 2) for x in pos]

    def read(self, k=None):
        if self.dry:
            tp = self.cfg['teach_points_base']
            return [*tp[k], *tp['abc'][k]]
        pos, _ = self.rb.D.get_current_posx(ref=self.rb.D.DR_BASE)
        return [round(float(x), 2) for x in pos]

    def release(self):
        try:
            self.rb.release()
            return True
        except Exception as e:
            print(f'  그리퍼 열기 실패 ({e}) → 펜던트에서 열기')
            return False

    def close(self):
        self.rb.close()


MAP_CELLS = [(0, 0), (11, 0), (22, 0), (22, 11), (11, 11), (0, 11), (0, 22), (11, 22), (22, 22)]   # 2×2 왼쪽 아래 칸 (뱀 순서)
MAP_WARN = 5.0        # 계산 위치와 이만큼 넘게 다르면 다른 칸에 꽂은 것 → 다시 찍어야 넘어감


def map_where(cx, cy):
    """게임 칸 → 판 위 실제 위치 설명 (③ 원점 = 게임 (0, 22), ① = (22, 22), ④ = (0, 0), ② = (22, 0))"""
    name = {(0, 22): '③ 원점 귀퉁이', (22, 22): '① 귀퉁이 (+X 끝)', (0, 0): '④ 귀퉁이 (+Y 끝)', (22, 0): '② 귀퉁이 (대각)',
            (11, 22): '③과 ① 사이 변 가운데', (11, 0): '④와 ② 사이 변 가운데', (0, 11): '③과 ④ 사이 변 가운데',
            (22, 11): '①과 ② 사이 변 가운데', (11, 11): '판 한가운데'}
    return name.get((cx, cy), '')


def frame_key(cfg):
    """보정 지도가 어떤 사용자 좌표계로 찍혔는지 (교시점 ③①④)"""
    tp = cfg['teach_points_base']
    return [list(tp[k]) for k in ('P3', 'P1', 'P4')]


def run_map(a, cfg, path):
    """9점 보정 지도: 2×2 빨강을 집어 9칸에 끼워 보고, 계산 위치와 실제 TCP 차이(dx, dy, z)를 저장"""
    sys.path.insert(0, str(ROOT / 'tools'))
    from convert_to_robot import Frame
    fr = Frame(cfg)
    g = cfg['grasp_from_top_mm']
    h = cfg['block_height_mm']['2x2']
    exp_z = cfg['plate_top_z'] + h - g                    # 끼운 2×2 를 윗면 − g 로 잡았을 때 TCP (가정: 손가락 끝 0)
    C_ok = [cfg['grip_c_deg']['x'], cfg['grip_c_deg']['y']]
    print('9점 보정 지도 — 2×2 빨강을 집어 9칸에 끼워 보고, 계산 위치와의 차이를 저장합니다.')
    print(f'사용자 좌표계는 지금 교시점 기준 (③ {cfg["teach_points_base"]["P3"]}). 손목 C 는 조립 때처럼 '
          f'{C_ok[1]:.1f}(grip y) 또는 {C_ok[0]:.1f}(grip x) 근처로 맞추면 오차가 가장 작음.')
    pick = not a.no_pick
    rd = PickReader(cfg, dry=a.dry)
    if pick and not a.dry:
        print('\n실제 로봇이 움직입니다 (레인 1 → 홈). 레인 2×2 빨강, 주변 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            rd.close()
            sys.exit('취소')
    try:
        if pick:
            rd.pick_and_home()
        if not rd.set_mode(MODE_MANUAL):
            input('\n⚠ 코드로 수동 모드 전환이 안 됨 → 펜던트에서 수동 모드로 바꾼 뒤 Enter ')
        pts = []
        for i, (cx, cy) in enumerate(MAP_CELLS, 1):
            ex, ey = fr.xy(cx + 1, cy + 1)
            while True:
                q = (f'\n▶ {i}/9 [{map_where(cx, cy)}] 게임 칸 ({cx}, {cy}) 2×2 자리 (판 X {ex:.1f}, Y {ey:.1f} — ③에서 '
                     f'+X {ex / cfg["pitch_mm"]:.0f}칸, +Y {ey / cfg["pitch_mm"]:.0f}칸): 잡힌 블록을 꽉 끼운 뒤 Enter (s = 건너뛰기) ')
                ans = '' if a.dry else input(q).strip().lower()
                if ans == 's':
                    break
                p = rd.read_user([ex, ey, exp_z])
                dx, dy, dz = p[0] - ex, p[1] - ey, p[2] - exp_z
                print(f'  실제 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) C={p[5]:.1f} → 차이 dx {dx:+.2f}, dy {dy:+.2f}, z {dz:+.2f} (계산 z {exp_z:.2f})')
                if abs(dx) > MAP_WARN or abs(dy) > MAP_WARN:
                    print(f'  ⚠ {MAP_WARN} mm 넘게 다름 → 다른 칸에 꽂은 것. [{map_where(cx, cy)}] 자리에 다시 꽂고 찍으세요')
                    if not a.dry:
                        continue
                if min(abs(((p[5] - c + 180) % 360) - 180) for c in C_ok + [c + 180 for c in C_ok]) > 10:
                    print('  ⚠ 손목 C 가 조립 때와 10° 넘게 다름 → 블록이 손가락에서 치우친 방향이 달라져 오차가 섞일 수 있음')
                if abs(p[4]) < 170:
                    print(f'  ⚠ 툴이 수직이 아님 (B={p[4]:.1f}°)')
                ok = 'y' if a.dry else input('  이 값으로? (Enter = 예, r = 다시 찍기) ').strip().lower()
                if ok != 'r':
                    pts.append({'cell': [cx, cy], 'X': ex, 'Y': ey, 'dx': round(dx, 2), 'dy': round(dy, 2),
                                'z': round(p[2], 2), 'C': round(p[5], 1)})
                    break
    except KeyboardInterrupt:
        print('\n중단 (저장 안 함)')
        rd.close()
        sys.exit(1)
    if not a.dry:
        if pick and input('\n블록을 손으로 받친 뒤 Enter = 그리퍼 열기 (n = 그대로 둠) ').strip().lower() != 'n':
            rd.release()
        if input('자동 모드로 되돌릴까요? (Enter = 예, n = 수동으로 둠) ').strip().lower() != 'n':
            if not rd.set_mode(MODE_AUTO):
                print('  ⚠ 자동 모드 전환 안 됨 → 펜던트에서 바꾸기')
    rd.close()

    print('\n=== 보정 지도 (판 좌표 mm, +X = ③→①, +Y = ③→④) ===')
    print('  칸        dx      dy      z')
    for q in pts:
        print(f"  ({q['cell'][0]:>2},{q['cell'][1]:>2})  {q['dx']:+6.2f}  {q['dy']:+6.2f}  {q['z']:7.2f}")
    if len(pts) < 9:
        print(f'  ⚠ {len(pts)}점만 찍음 → 빠진 칸은 가까운 점으로 채워서 보간')
    if pts:
        zs = [q['z'] for q in pts]
        print(f"  평균 dx {sum(q['dx'] for q in pts) / len(pts):+.2f}, dy {sum(q['dy'] for q in pts) / len(pts):+.2f}, "
              f"z 범위 {min(zs):.2f} ~ {max(zs):.2f} (차이 {max(zs) - min(zs):.2f})")
    if a.dry or not pts:
        print('\n드라이런: 저장하지 않음' if a.dry else '찍은 점 없음')
        return
    if input("\n저장하려면 'save' 입력: ").strip() != 'save':
        print('저장 안 함')
        return
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    bk = ROOT / 'backup' / f'robot_config.pre_map_{stamp}.json'
    shutil.copy(path, bk)
    cfg['place_map'] = {'date': datetime.date.today().isoformat(), 'frame': frame_key(cfg), 'points': pts,
                        '_': '2×2 빨강(레인 1)을 13.5 깊이로 잡고 직접교시로 끼운 TCP − 계산 위치. 조립 때 놓는 XY 에 보간해서 더함 '
                             '(build_run.apply_place_map). frame 이 지금 교시점과 다르면 무시. z 는 기록만 (판 높이는 터치로 잼)'}
    path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'저장: place_map {len(pts)}점 → {path.relative_to(ROOT)} (이전 파일 {bk.relative_to(ROOT)})')


class FakeReader:
    """--fake: 지금 설정값에 작은 오차를 더해 돌려줌 (계산·출력 확인용)"""
    def __init__(self, cfg):
        self.tp = cfg['teach_points_base']

    def read(self, k):
        return [*(v + 0.3 for v in self.tp[k]), *self.tp['abc'][k]]

    def close(self):
        pass


def main():
    ap = argparse.ArgumentParser(description='판 사용자 좌표계 교시점 다시 찍기 (로봇은 움직이지 않음)')
    ap.add_argument('-c', '--config', default=str(CFG))
    ap.add_argument('--only', choices=ORDER, nargs='+', help='이 점만 다시 찍음 (나머지는 지금 값)')
    ap.add_argument('--z-add', type=float, default=0.0,
                    help='찍은 Z 에 더할 값 mm (예: 너무 깊게 잡고 찍었으면 +). 12/14 교시는 +10')
    ap.add_argument('--fake', action='store_true', help='로봇 없이 지금 설정값 + 0.3 mm 로 흐름만 확인 (저장 안 함)')
    ap.add_argument('--no-pick', action='store_true', help='레인에서 집지 않음 (사람이 블록을 잡게 맞춤, 예전 방식)')
    ap.add_argument('--dry', action='store_true', help='집기·홈 이동 동작 목록만 출력하고 끝 (로봇 없이)')
    ap.add_argument('--map', action='store_true', help='9점 보정 지도 찍기 (교시점은 그대로, place_map 저장)')
    ap.add_argument('--pick-only', action='store_true',
                    help='집고 홈으로 간 뒤 끝 (블록은 잡은 채). 그다음 펜던트에서 수동 모드 → --no-pick 으로 찍기')
    a = ap.parse_args()

    path = Path(a.config)
    cfg = json.loads(path.read_text(encoding='utf-8'))
    if a.map:
        run_map(a, cfg, path)
        return
    tp = cfg['teach_points_base']
    pitch = cfg['pitch_mm']
    old = {k: list(tp[k]) for k in ORDER if k in tp}
    new_xyz = {k: list(v) for k, v in old.items()}
    new_abc = {k: list(tp['abc'][k]) for k in ORDER if k in tp.get('abc', {})}
    todo = a.only or ORDER

    pick = not a.no_pick and not a.fake
    print('판 사용자 좌표계 교시' + (' — 먼저 레인에서 2×2 빨강을 집어 홈 자세로 갑니다' if pick else ' — 로봇은 움직이지 않습니다'))
    print(f'펜던트 Tool/TCP 가 블록 조립 때와 같은지 먼저 확인 (다르면 모든 점이 어긋남). Z 보정 {a.z_add:+g} mm')
    if a.dry:
        rd = PickReader(cfg, dry=True)
        rd.pick_and_home()
        if not a.pick_only:
            rd.set_mode(MODE_MANUAL)
            rd.rb.log('… 직접교시로 ③ ① ④ ② 찍기 … → 그리퍼 열기(선택) → 자동 모드로 되돌리기(선택)')
        return
    if pick:
        print('\n실제 로봇이 움직입니다 (레인 1 → 홈). 레인 2×2 빨강, 주변 장애물, 비상정지 버튼을 확인하세요.')
        if input("시작하려면 'start' 입력: ").strip() != 'start':
            sys.exit('취소')
        rd = PickReader(cfg)
        try:
            rd.pick_and_home()
        except BaseException as e:
            print(f'집기 중단: {e}')
            rd.close()
            sys.exit(1)
        if a.pick_only:
            print('\n집기 완료 (블록은 잡은 채). 펜던트에서 수동 모드로 바꾸고 직접교시로 옮긴 뒤:')
            print('  sod && cd ~/workspace/hyeopdong-1/block_world_game && python3 tools/teach_user_frame.py --no-pick')
            rd.close()
            return
        if not rd.set_mode(MODE_MANUAL):
            input('\n⚠ 코드로 수동 모드 전환이 안 됨 → 펜던트에서 수동 모드로 바꾼 뒤 Enter ')
        print('\n집기 완료, 수동 모드. 이제 펜던트 직접교시로 블록째 옮기세요 (코드는 더 움직이지 않음).')
    else:
        rd = FakeReader(cfg) if a.fake else Reader()
    try:
        for k in todo:
            while True:
                msg = (f'\n▶ {k} {WHERE[k]}: ' +
                       ('잡힌 블록을 그 자리 돌기에 꽉 끼운 뒤' if pick else
                        '블록을 꽉 끼우고, 그리퍼를 수직으로 세워 손가락이 블록 양옆 가운데를 잡게 맞춘 뒤') +
                       ' Enter (s = 건너뛰기, Ctrl+C = 중단) ')
                ans = '' if a.fake else input(msg).strip().lower()
                if ans == 's':
                    break
                p = rd.read(k)
                xyz = [p[0], p[1], round(p[2] + a.z_add, 2)]
                d = sub(xyz, old[k]) if k in old else [0, 0, 0]
                print(f'  {k} = ({xyz[0]:.2f}, {xyz[1]:.2f}, {xyz[2]:.2f})  자세 ({p[3]:.1f}, {p[4]:.1f}, {p[5]:.1f})  '
                      f'기존과 차이 ({d[0]:+.2f}, {d[1]:+.2f}, {d[2]:+.2f})')
                if abs(p[4]) < 170:
                    print(f'  ⚠ 툴이 수직이 아님 (B={p[4]:.1f}°, 수직이면 ±180 근처) → 다시 맞추는 걸 권장')
                ok = 'y' if a.fake else input('  이 값으로? (Enter = 예, r = 다시 찍기) ').strip().lower()
                if ok != 'r':
                    new_xyz[k], new_abc[k] = xyz, [round(x, 1) for x in p[3:6]]
                    break
    except KeyboardInterrupt:
        print('\n중단 (저장 안 함)')
        rd.close()
        sys.exit(1)
    if pick:
        if input('\n블록을 손으로 받친 뒤 Enter = 그리퍼 열기 (n = 그대로 둠) ').strip().lower() != 'n':
            rd.release()
        if input('자동 모드로 되돌릴까요? (Enter = 예, n = 수동으로 둠) ').strip().lower() != 'n':
            if not rd.set_mode(MODE_AUTO):
                print('  ⚠ 자동 모드 전환 안 됨 → 펜던트에서 바꾸기')
    rd.close()

    print('\n=== 검사 ===')
    lines, warn = check(new_xyz, pitch)
    for s in lines:
        print('  ' + s)
    for w in warn:
        print('  ⚠ ' + w)
    dz = new_xyz['P3'][2] - old['P3'][2]
    plate_new = round(cfg['plate_top_z'] - dz, 2)
    print(f'\n③ Z 변화 {dz:+.2f} mm → plate_top_z {cfg["plate_top_z"]} → {plate_new} (사용자 z=0 이 ③ 높이라서. 실행 때 판 터치로 다시 확인)')
    if a.fake:
        print('\n--fake: 저장하지 않음')
        return
    if input(f"\n저장하려면 'save' 입력 ({'경고 ' + str(len(warn)) + '개 있음' if warn else '경고 없음'}): ").strip() != 'save':
        print('저장 안 함')
        return
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    bk = ROOT / 'backup' / f'robot_config.pre_teach_{stamp}.json'
    bk.parent.mkdir(exist_ok=True)
    shutil.copy(path, bk)
    for k in ORDER:
        tp[k] = new_xyz[k]
        tp['abc'][k] = new_abc[k]
    today = datetime.date.today().isoformat()
    tp['_old'] = f"{today} 재교시 전: " + ', '.join(f'{k} {old[k]}' for k in ORDER if k in old)
    tp['_'] = (f"{today} teach_user_frame.py 재교시 (베이스 mm, Z 보정 {a.z_add:+g}). ③ 원점, ①=+X, ④=+Y, ②=대각(검증용). "
               f"검사: {' / '.join(lines)}")
    cfg['plate_top_z'] = plate_new
    cfg['_plate_top_z'] = f"{today} 재교시로 ③ Z {dz:+.2f} 만큼 옮겨 계산 (가정, 판 터치로 확인). 이전: {cfg.get('_plate_top_z', '')}"
    path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'저장: {path.relative_to(ROOT)} (이전 파일 {bk.relative_to(ROOT)})')
    print('다음: 2×2 하나로 확인 → python3 robot/build_run.py examples/<2×2 하나>.json  (판 터치 높이·끼움 확인)')


if __name__ == '__main__':
    main()
