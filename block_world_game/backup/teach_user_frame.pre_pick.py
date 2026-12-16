#!/usr/bin/env python3
"""판 사용자 좌표계 다시 교시 (2026-12-15)

로봇은 움직이지 않습니다. 사람이 펜던트 직접교시(핸드 가이드)로 TCP 를 옮기고 Enter 를 누르면
지금 TCP 자세(베이스 DR_BASE posx)를 읽어 robot_config.json 의 teach_points_base 에 넣습니다.

교시점 (기존과 같은 정의, 화면 라벨과 무관하게 위치 기준):
  ③ P3 = 원점   : 게임 칸 (x=0,  y=22) 에 꽂은 2×2 블록 가운데
  ① P1 = +X 쪽  : 게임 칸 (x=22, y=22) 2×2 블록 가운데
  ④ P4 = +Y 쪽  : 게임 칸 (x=0,  y=0)  2×2 블록 가운데
  ② P2 = 대각   : 게임 칸 (x=22, y=0)  2×2 블록 가운데 (검증용, 좌표계 계산에는 안 씀)
  → 판 네 귀퉁이 2×2 자리. 2×2 블록을 꽉 끼워 두고, 그리퍼를 수직으로 세워 손가락이 블록 양옆 가운데를
    잡도록 맞춘 뒤 (4점 모두 같은 깊이로) Enter.

저장 전에 검사: 변 길이(22칸 × pitch), 직각, ② 예측 오차, 판 기울기, 기존 값과 차이.
사용자 z=0 이 ③ 교시 높이라, ③ Z 가 바뀌면 plate_top_z 도 같이 옮겨 저장 (판 터치로 다시 확인됨).

예)  sod && python3 tools/teach_user_frame.py              # 4점 교시
     sod && python3 tools/teach_user_frame.py --only P1    # 한 점만 다시
     python3 tools/teach_user_frame.py --fake               # 로봇 없이 계산·저장 흐름 확인 (저장 안 함)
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
    a = ap.parse_args()

    path = Path(a.config)
    cfg = json.loads(path.read_text(encoding='utf-8'))
    tp = cfg['teach_points_base']
    pitch = cfg['pitch_mm']
    old = {k: list(tp[k]) for k in ORDER if k in tp}
    new_xyz = {k: list(v) for k, v in old.items()}
    new_abc = {k: list(tp['abc'][k]) for k in ORDER if k in tp.get('abc', {})}
    todo = a.only or ORDER

    print('판 사용자 좌표계 교시 — 로봇은 움직이지 않습니다. 펜던트 직접교시로 TCP 를 옮기세요.')
    print(f'펜던트 Tool/TCP 가 블록 조립 때와 같은지 먼저 확인 (다르면 모든 점이 어긋남). Z 보정 {a.z_add:+g} mm')
    rd = FakeReader(cfg) if a.fake else Reader()
    try:
        for k in todo:
            while True:
                msg = (f'\n▶ {k} {WHERE[k]}: 블록을 꽉 끼우고, 그리퍼를 수직으로 세워 손가락이 블록 양옆 가운데를 '
                       f'잡게 맞춘 뒤 Enter (s = 건너뛰기, Ctrl+C = 중단) ')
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
