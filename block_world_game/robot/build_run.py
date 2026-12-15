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
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from block_motions import (  # noqa: E402
    Abort, Builder, DryRobot, DsrRobot, convert, validate, ROOT)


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
    ap.add_argument('--safe-by-placed', action='store_true',
                    help='예전 방식: 안전 높이를 지금까지 쌓인 최고 높이로 (기본은 도면 전체 최고 높이로 처음에 한 번)')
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
    if not a.safe_by_placed:
        b.set_design(tasks)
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
