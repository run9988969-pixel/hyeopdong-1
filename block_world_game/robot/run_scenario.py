#!/usr/bin/env python3
"""게임 JSON 하나로 전체 조립 시나리오 실행 (12/16).

순서:
  1. 게임 JSON 고르기 (인자 없으면 ~/Downloads 의 가장 최근 block-world-*.json)
  2. build_with_roof.py --dry 로 먼저 끝까지 돌려 봄 (경로·간섭·지붕·누름판·3×2 짧은 면 판단까지)
     → '중단' 이 나오면 로봇은 움직이지 않고 끝냄
  3. 레인별 필요한 블록 수·특수 동작 요약 + 준비 확인 → y 입력해야 실기 실행

알고리즘·좌표·보정값은 모두 build_with_roof.py / build_run.py / tools/robot_config.json 그대로 씀
(지붕 높은 쪽 손목 +180°, 앞뒤 다시 잡기·보정, 아래층 닿으면 깊이 28 + 누름판, 받침 4/4 지붕 누름판,
 3×2 짧은 면 다시 잡기·보정, 잡은 채로 끝까지 누르기, 9점 지도·레인 보정, 경로 검사).

예:
  python3 robot/run_scenario.py                         # 가장 최근 게임 저장 파일
  python3 robot/run_scenario.py examples/sample-house.json
  python3 robot/run_scenario.py my.json --dry-only      # 로봇 없이 확인만
  python3 robot/run_scenario.py my.json -- --start 3    # -- 뒤는 build_with_roof.py 옵션 그대로
"""
import argparse
import collections
import glob
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNNER = HERE / 'build_with_roof.py'


def latest_game_json():
    c = glob.glob(os.path.expanduser('~/Downloads/block-world-*.json'))
    return max(c, key=os.path.getmtime) if c else None


def main():
    ap = argparse.ArgumentParser(description='게임 JSON 하나로 전체 조립 (먼저 드라이런, 확인 후 실기)')
    ap.add_argument('game_json', nargs='?', help='게임 JSON (없으면 ~/Downloads 가장 최근 block-world-*.json)')
    ap.add_argument('--dry-only', action='store_true', help='드라이런 확인만 하고 끝냄')
    ap.add_argument('--yes', action='store_true', help='확인 질문 없이 바로 실기 실행')
    ap.add_argument('--full-log', action='store_true', help='드라이런 동작 목록 전체 출력')
    a, extra = ap.parse_known_args()
    if extra and extra[0] == '--':
        extra = extra[1:]

    gj = a.game_json or latest_game_json()
    if not gj or not os.path.exists(gj):
        sys.exit('게임 JSON 이 없습니다 (인자로 주거나 게임에서 저장 → ~/Downloads/block-world-*.json)')
    gj = os.path.abspath(gj)
    print(f'게임 JSON: {gj}')
    if extra:
        print(f'추가 옵션: {" ".join(extra)}')

    # 1) 드라이런
    if '--press-only' in extra or '--no-hit-check' in extra:
        print('⚠ --press-only / --no-hit-check 는 단위 시험용입니다')
    r = subprocess.run([sys.executable, str(RUNNER), gj, '--dry'] + [x for x in extra if x != '--dry'],
                       capture_output=True, text=True)
    out = (r.stdout or '') + (r.stderr or '')
    lines = out.splitlines()
    if a.full_log:
        print(out)
    else:
        head = []
        for ln in lines:
            if '=====' in ln or ln.strip().startswith('· 판 높이'):
                break
            head.append(ln)
        print('\n'.join(head))
    last = lines[-1] if lines else ''
    ok = r.returncode == 0 and '조립 완료' in last
    if not ok:
        print('\n' + '\n'.join(l for l in lines if '중단' in l or 'Error' in l or 'Traceback' in l) or last)
        sys.exit('✗ 드라이런에서 멈춤 → 로봇은 움직이지 않았습니다. 위 이유를 고친 뒤 다시')

    # 2) 요약
    orders = [l for l in lines if re.match(r'^\s+\d+ (2x2|3x2|slope)\s', l)]
    lane = collections.Counter()
    for l in orders:
        m = re.search(r'(\d+)\s+(2x2|3x2|slope)\s+(\w+)\s+레인 (\d+)', l)
        if m:
            lane[(int(m.group(4)), m.group(2), m.group(3))] += 1
    jig = sorted({int(x) for l in lines if '누름판 (받침 4/4칸 지붕)' in l for x in re.findall(r'\d+', l.split('순서')[1].split('—')[0])})
    feats = {
        '지붕 앞뒤 다시 잡기': sum('지붕 앞뒤 다시 잡기' in l for l in orders),
        '지붕 손목 +180°': sum('+180°' in l for l in orders),
        '3×2 짧은 면 다시 잡기': sum('3×2 짧은 면' in l for l in orders),
        '아래층 닿아 깊이 28 + 위에서 누름': sum('다시 잡는 깊이' in l and '→' in l for l in lines),
        '받침 약한 블록 (걸침)': sum('받침 약한 블록' in l for l in lines),
    }
    print('\n===== 전체 시나리오 요약 =====')
    print(f'블록 {len(orders)}개 · 드라이런 끝까지 통과 ✓')
    print('레인별 필요한 블록:')
    for (ln, ty, co), n in sorted(lane.items()):
        print(f'  레인 {ln:>2} {ty:<5} {co:<6} × {n}')
    for k, v in feats.items():
        if v:
            print(f'  {k}: {v}')
    if jig:
        print(f'  누름판 쓰는 순서: {jig}')
    if a.dry_only:
        print('\n--dry-only: 여기서 끝 (로봇 안 움직임)')
        return

    print('\n실행 전 확인:')
    print('  · 판 위 비어 있음 (--start 로 이어서면 앞 순서 블록은 놓여 있어야 함)')
    print('  · 위 레인에 블록 개수만큼 채움 · 방향 바꾸기 자리 비어 있음')
    if jig:
        print('  · 누름판이 교시 자리에 있음')
    print('  · 펜던트 TCP GripperDA_v2 · 툴 무게 Tool Weight · 비상정지 손 닿는 곳')
    if not a.yes:
        try:
            ans = input('실기 실행할까요? (y/N) ').strip().lower()
        except EOFError:
            ans = ''
        if ans not in ('y', 'yes', 'ㅛ'):
            print('실행 안 함')
            return
    # 3) 실기: 같은 옵션으로 build_with_roof.py 실행 (로그는 그대로 터미널)
    os.execv(sys.executable, [sys.executable, str(RUNNER), gj] + [x for x in extra if x != '--dry'])


if __name__ == '__main__':
    main()
