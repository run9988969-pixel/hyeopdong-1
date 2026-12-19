#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""force_measure.py — 보드 스터드 접촉 force 측정 (baseline + 접촉 거동).

평시 baseline(높이에 따른 변도)과 접촉 순간의 force(방향·크기)를 Z 위치 대비
로깅한다. 접촉 판정 기준(방향 vs 크기 vs baseline 보상) 설계의 실측 근거를
확보하기 위한 측정 도구다.

실행 (bringup 먼저, 펜던트 Tool/TCP = GripperDA_v2 켜져 있어야 함):
  sod
  python3 block_world_game/tools/force_measure.py --dry   # 동작 계획만 확인
  python3 block_world_game/tools/force_measure.py         # 기본 cell (0,23), 자동 크리프
  python3 block_world_game/tools/force_measure.py --step  # step 모드(권장): Enter마다 1mm 하강
  python3 block_world_game/tools/force_measure.py --cell 0,23 --th 25 --creep-v 3

모드:
  - 자동 모드(기본): 비동기 크리프 하강 + force 폴링. 힘 임계 초과 시 소프트 정지(DR_SSTOP).
  - step 모드(--step): Enter 마다 --step-mm 씩 동기 하강 → 매 스텝 후 정지. 사용자가 통제하므로
    안전상 권장. 힘 임계 초과 시 계속 내리려면 'yes' 를 직접 입력해야 함.

⚠ 안전 (반드시 확인할 것):
  - 2단계 속도: 접근(빠름) → 크리프(느림). 힘 임계 |Fz| 초과 시 안전정지(DR_SSTOP).
  - 최대 하강 거리 + Z 하한으로 범위를 제한한다.
  - 시작 전 로봇 상태 확인, 비상정지 버튼을 손 닿는 곳에 둘 것. 판 위 주변 비우기.
  - --dry 로 계획을 확인한 뒤, 소범위·저속부터 실기 확인할 것.
  - 힘 임계/하한으로 정지하면 DR_SSTOP(소프트 정지)이 걸릴 수 있음 → 펜던트에서 리셋 필요.
  - 힘 임계(--th)는 평시 baseline보다 높게 잡을 것 (baseline에 오검출 방지).
  - 이 스크립트는 DSR 드라이버에 직접 연결(아비터 우회). 아비터가 제어권을 잡지 않는지 확인할 것.
"""
import argparse
import csv
import sys
import time

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"

# 보드 코너 teach 점 (base 좌표, station.yaml board_ref). cell → base 선형 보간용.
# 튜플: (x, y, rx, ry, rz)  [자세는 ZYZ 오일러, deg]
_P00 = (286.549, -195.220, 90.012, 179.978, 120.377)   # cell (0,0)  = p00
_PX = (667.705, -193.331, 90.157, 179.978, 120.523)    # cell (23,0) = p_x
_PY = (284.721, 185.679, 85.382, 179.977, 115.748)     # cell (0,23) = p_y
_N = 23  # 24x24 그리드 → cell 인덱스 0..23


def cell_to_base(cx, cy):
    """cell (cx,cy) → base (x, y, rx, ry, rz). 코너 3점 선형 보간."""
    ux, uy = (_PX[0] - _P00[0]) / _N, (_PX[1] - _P00[1]) / _N
    vx, vy = (_PY[0] - _P00[0]) / _N, (_PY[1] - _P00[1]) / _N
    x = _P00[0] + cx * ux + cy * vx
    y = _P00[1] + cx * uy + cy * vy
    fx, fy = cx / _N, cy / _N
    rx = _P00[2] + fx * (_PX[2] - _P00[2]) + fy * (_PY[2] - _P00[2])
    ry = _P00[3] + fx * (_PX[3] - _P00[3]) + fy * (_PY[3] - _P00[3])
    rz = _P00[4] + fx * (_PX[4] - _P00[4]) + fy * (_PY[4] - _P00[4])
    return x, y, rx, ry, rz


def main():
    ap = argparse.ArgumentParser(
        description='보드 스터드 접촉 force 측정',
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cell', default='0,23',
                    help='측정 셀 cx,cy (기본 0,23 = 로봇 기준 왼쪽 아래)')
    ap.add_argument('--start-z', type=float, default=60.0, help='XY 이동 안전 Z (base mm)')
    ap.add_argument('--approach-v', type=float, default=20.0, help='접근 속도 (mm/s)')
    ap.add_argument('--creep-from', type=float, default=52.0, help='크리프 시작 Z (base mm)')
    ap.add_argument('--creep-v', type=float, default=3.0, help='크리프 속도 (mm/s)')
    ap.add_argument('--th', type=float, default=25.0,
                    help='힘 임계 |Fz| (N) — 초과 시 안전정지 (baseline보다 높게)')
    ap.add_argument('--max-travel', type=float, default=20.0, help='크리프 최대 하강 (mm)')
    ap.add_argument('--z-min', type=float, default=42.0, help='Z 하한 (base mm)')
    ap.add_argument('--poll', type=float, default=0.02, help='force 폴링 간격 (s)')
    ap.add_argument('--step', action='store_true',
                    help='step 모드: 자동 크리프 대신 Enter마다 --step-mm 씩 하강 ( safer, 사용자가 통제)')
    ap.add_argument('--step-mm', type=float, default=1.0, help='step 모드 1회 하강량 (mm, 기본 1)')
    ap.add_argument('--csv', default=None, help='CSV 출력 경로 (기본: 타임스탬프 파일)')
    ap.add_argument('--dry', action='store_true', help='로봇 없이 동작 계획만 출력')
    args = ap.parse_args()

    try:
        cx, cy = (int(v) for v in args.cell.split(','))
    except ValueError:
        ap.error('--cell 은 "cx,cy" 형식이어야 함 (예: 0,23)')
    if not (0 <= cx <= _N and 0 <= cy <= _N):
        ap.error(f'cell 범위 밖: ({cx},{cy}) — 0..{_N}')

    tx, ty, rx, ry, rz = cell_to_base(cx, cy)
    csv_path = args.csv or f'force_measure_{time.strftime("%Y%m%d_%H%M%S")}.csv'

    print(f'측정 셀 ({cx},{cy}) → base xy=({tx:.2f}, {ty:.2f})  자세=({rx:.1f}, {ry:.1f}, {rz:.1f})')
    if args.step:
        print(f'경로: 현재높이→Z={args.start_z:.0f} 상승(필요시) → XY이동 → Z={args.creep_from:.0f}까지 '
              f'접근({args.approach_v:.0f} mm/s) → [step 모드] Enter마다 {args.step_mm:.1f} mm 하강')
        print(f'정지 조건: Z<{args.z_min:.0f} | 하강>{args.max_travel:.0f} mm (자동) | '
              f'|Fz|>{args.th:.0f} N 초과 시 계속 내리려면 \'yes\' 필요')
    else:
        print(f'경로: 현재높이→Z={args.start_z:.0f} 상승(필요시) → XY이동 → Z={args.creep_from:.0f}까지 '
              f'접근({args.approach_v:.0f} mm/s) → 크리프 {args.creep_v:.1f} mm/s로 하강')
        print(f'정지 조건: |Fz|>{args.th:.0f} N | 하강>{args.max_travel:.0f} mm | Z<{args.z_min:.0f} | '
              f'목표(Z={args.z_min:.0f}) 도달')
    print(f'CSV 출력: {csv_path}')

    if args.dry:
        print('\n[dry] 로봇 없이 계획만 출력함. 실기는 --dry 를 빼고 실행.')
        return

    print('\n⚠ 실기 측정 — 판 위 주변을 비우고, 비상정지 버튼을 손 닿는 곳에 두고 시작할 것.')
    if input("시작하려면 'start' 입력: ").strip() != 'start':
        print('취소함.')
        return

    # ---- DSR 초기화 (build_run.py DsrRobot 패턴; 사용자 좌표계 없이 base 좌표계 사용) ----
    import rclpy
    import DR_init
    setattr(DR_init, '__dsr__id', ROBOT_ID)
    setattr(DR_init, '__dsr__model', ROBOT_MODEL)
    rclpy.init()
    node = rclpy.create_node('force_measure', namespace=ROBOT_ID)
    setattr(DR_init, '__dsr__node', node)
    import DSR_ROBOT2 as D
    from DR_common2 import posx
    from dsr_msgs2.srv import MoveStop

    stop_cli = node.create_client(MoveStop, 'dsr_controller2/motion/move_stop')
    if not stop_cli.wait_for_service(timeout_sec=5.0):
        print('⚠ move_stop 서비스 없음 — bringup / Discovery 확인 후 다시 실행.', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    hard_stop = False

    def stop_motion():
        nonlocal hard_stop
        hard_stop = True
        req = MoveStop.Request()
        req.stop_mode = D.DR_SSTOP
        fut = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        return fut.done()

    rows = []

    def sample(tag, t_start):
        force = D.get_tool_force(ref=D.DR_BASE)
        pos, _ = D.get_current_posx(ref=D.DR_BASE)
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
        f = [float(v) for v in list(force)[:6]]
        t = time.time() - t_start
        print(f'[{tag:<4}] t={t:6.2f}s  z={z:8.2f}  Fx={f[0]:+7.2f} Fy={f[1]:+7.2f} Fz={f[2]:+7.2f}  '
              f'Mx={f[3]:+6.2f} My={f[4]:+6.2f} Mz={f[5]:+6.2f}')
        rows.append([tag, round(t, 3), round(x, 3), round(y, 3), round(z, 3)] +
                    [round(v, 3) for v in f])
        return z, f

    reason = ''
    try:
        # 0) 현재 높이 확인 — 안전 높이보다 낮으면 XY 이동 전에 먼저 상승
        cur, _ = D.get_current_posx(ref=D.DR_BASE)
        if float(cur[2]) < args.start_z:
            print(f'→ 안전 높이 상승 (현재 z={float(cur[2]):.2f} → {args.start_z:.2f})')
            D.movel(posx(float(cur[0]), float(cur[1]), args.start_z,
                         float(cur[3]), float(cur[4]), float(cur[5])),
                    v=args.approach_v, a=args.approach_v, ref=D.DR_BASE)
        # 1) XY를 안전 높이에서 이동
        print(f'→ XY 이동 ({tx:.2f}, {ty:.2f}) @ z={args.start_z:.2f}')
        D.movel(posx(tx, ty, args.start_z, rx, ry, rz),
                v=args.approach_v, a=args.approach_v, ref=D.DR_BASE)
        # 2) 크리프 시작 높이까지 접근
        print(f'→ 접근 하강 z={args.creep_from:.2f} ({args.approach_v:.0f} mm/s)')
        D.movel(posx(tx, ty, args.creep_from, rx, ry, rz),
                v=args.approach_v, a=args.approach_v, ref=D.DR_BASE)

        # 3) 하강 측정 — step 모드(사용자 통제) 또는 자동 크리프
        t_start = time.time()
        z0, _ = sample('시작', t_start)
        if args.step:
            # --- step 모드: 동기 movel 로 Enter마다 step-mm 하강 → 매 스텝 후 정지(사용자 통제) ---
            print(f'→ [step 모드] Enter = {args.step_mm:.1f} mm 하강, q = 종료 '
                  f'(힘 임계 |Fz|>{args.th:.0f} N 초과 시 계속 내리려면 \'yes\' 필요)')
            step_count = 0
            while True:
                z, f = sample(f'스텝{step_count}', t_start)
                travel = z0 - z
                if z < args.z_min:
                    reason = f'Z 하한 도달 z={z:.2f} < {args.z_min:.0f}'
                    print(f'⚠ {reason} — 자동 종료')
                    break
                if travel > args.max_travel:
                    reason = f'최대 하강 초과 {travel:.2f} mm > {args.max_travel:.0f} mm'
                    print(f'⚠ {reason} — 자동 종료')
                    break
                exceeded = abs(f[2]) > args.th
                if exceeded:
                    print(f'  ⚠ 힘 임계 초과 |Fz|={abs(f[2]):.2f} N > {args.th:.0f} N — 접촉/과압 가능성')
                if exceeded:
                    prompt = "  ⚠ 계속 내리려면 'yes' / 종료하려면 q: "
                else:
                    prompt = f'  Enter = {args.step_mm:.1f} mm 하강 (z={z:.2f}) / q = 종료: '
                cmd = input(prompt).strip().lower()
                if cmd == 'q':
                    reason = '사용자 종료 (q)'
                    break
                if exceeded and cmd != 'yes':
                    print("  (계속 내리려면 'yes' 입력, 종료하려면 q)")
                    continue
                z_new = z - args.step_mm
                D.movel(posx(tx, ty, z_new, rx, ry, rz),
                        v=args.creep_v, a=args.creep_v, ref=D.DR_BASE)
                D.wait(0.1)
                step_count += 1
            sample('정지', t_start)
        else:
            # --- 자동 모드: 비동기 크리프 하강 + 폴링 (이동 중 측정) ---
            print(f'→ 크리프 하강 시작 (z0={z0:.2f}, {args.creep_v:.1f} mm/s) — '
                  f'|Fz|>{args.th:.0f} N 감지 시 안전정지')
            D.amovel(posx(tx, ty, args.z_min, rx, ry, rz),
                     v=args.creep_v, a=args.creep_v, ref=D.DR_BASE)
            D.wait(0.1)
            while True:
                z, f = sample('크리프', t_start)
                travel = z0 - z
                if abs(f[2]) > args.th:
                    reason = f'힘 임계 초과 |Fz|={abs(f[2]):.2f} N > {args.th:.0f} N'
                    stop_motion()
                    break
                if travel > args.max_travel:
                    reason = f'최대 하강 초과 {travel:.2f} mm > {args.max_travel:.0f} mm'
                    stop_motion()
                    break
                if z < args.z_min:
                    reason = f'Z 하한 도달 z={z:.2f} < {args.z_min:.0f}'
                    stop_motion()
                    break
                if D.check_motion() == 0:
                    reason = f'목표 Z 도달 (z={z:.2f}) — 접촉 없이 정지'
                    break
                D.wait(args.poll)
            sample('정지', t_start)
    except KeyboardInterrupt:
        reason = 'Ctrl+C 중단'
        print('\nCtrl+C — 정지 시도')
        try:
            stop_motion()
        except Exception:
            pass
    finally:
        for fn in (getattr(D, 'release_force', None), getattr(D, 'release_compliance_ctrl', None)):
            try:
                if fn:
                    fn()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()

    print(f'\n정지 사유: {reason}')
    if hard_stop:
        print('⚠ 안전정지(DR_SSTOP)로 정지했을 수 있음 — 펜던트에서 리셋 후 이동할 것.')

    with open(csv_path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['tag', 't_s', 'x_mm', 'y_mm', 'z_mm',
                    'fx_n', 'fy_n', 'fz_n', 'mx_nm', 'my_nm', 'mz_nm'])
        w.writerows(rows)
    print(f'CSV 저장 완료: {csv_path} ({len(rows)} 행)')


if __name__ == '__main__':
    main()