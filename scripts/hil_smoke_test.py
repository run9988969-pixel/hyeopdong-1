#!/usr/bin/env python3
"""실물 M0609 + RG2 HIL 스모크 테스트 스크립트 (v2.0 Phase 5 진입 전 검증).

기본 실행(--fk-only)은 읽기 전용이며 로봇을 절대 움직이지 않습니다.
모션 테스트는 --motion 플래그를 명시할 때만 실행되며, 각 단계 전 사용자 확인(y/s/q)을 받습니다.

사용 예:
  # 1) 읽기 전용: URDF FK ↔ DRCF get_current_posx 오차 및 실측 TCP 오프셋 역산
  python3 scripts/hil_smoke_test.py

  # 2) 실기 저속 모션 검증 (ZYZ 짐벌락 amovel · amovesj + check_motion · 250ms 조그 워치독)
  python3 scripts/hil_smoke_test.py --motion
"""
import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request

import numpy as np


def _http_json(url: str, method: str = 'GET', body: dict | None = None, timeout: float = 30.0):
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        raw = e.read().decode('utf-8', errors='replace')
        try:
            return e.code, json.loads(raw)
        except ValueError:
            return e.code, {'ok': False, 'error': raw}


def _rot_z(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_y(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _zyz_to_rot(a_deg: float, b_deg: float, c_deg: float) -> np.ndarray:
    return _rot_z(a_deg) @ _rot_y(b_deg) @ _rot_z(c_deg)


def _posx_to_mat(posx: list[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _zyz_to_rot(posx[3], posx[4], posx[5])
    T[:3, 3] = np.array(posx[:3], dtype=float) / 1000.0
    return T


def _geodesic_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(R1.T @ R2))
    val = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    return math.degrees(math.acos(val))


def _rot_to_rpy_deg(R: np.ndarray) -> tuple[float, float, float]:
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    return tuple(math.degrees(v) for v in (rx, ry, rz))


def _ask(prompt: str) -> str:
    while True:
        ans = input(f'{prompt} [y=실행 / s=건너뛰기 / q=종료]: ').strip().lower()
        if ans in ('y', 's', 'q'):
            return ans


def test_fk_vs_drcf(monitor_url: str) -> bool:
    print('\n=== [Test 1] URDF FK ↔ DRCF get_current_posx 교차 검증 (읽기 전용) ===')
    from m0609_monitor.core.robot import ARM, Robot

    st, state = _http_json(f'{monitor_url}/api/state', timeout=5.0)
    if st != 200:
        print(f'[FAIL] 모니터 상태 조회 실패 (HTTP {st}): {state}')
        return False
    q = state.get('q')
    posx = state.get('posx')
    if not q or any(v is None for v in q):
        print('[FAIL] 관절각(q)을 받지 못했습니다. 브링업과 모니터 연결을 확인하세요.')
        return False
    if not posx or len(posx) != 6:
        print('[FAIL] DRCF posx를 받지 못했습니다. 드라이버 서비스 응답을 확인하세요.')
        return False

    robot = Robot()
    q_rad = {name: math.radians(float(val)) for name, val in zip(ARM, q)}
    fk = robot.fk(q_rad)
    # 주의: my_m0609_rg2.urdf.xacro의 tool0는 Y축 -90° 회전되어 있으므로 DRCF 플랜지 기준인 link_6 사용
    T_flange = fk['link_6']
    T_drcf = _posx_to_mat(posx)

    # 실측 TCP 오프셋 역산: T_link6_to_tcp = inv(T_link6) @ T_drcf
    T_off = np.linalg.inv(T_flange) @ T_drcf
    off_mm = T_off[:3, 3] * 1000.0
    off_rpy = _rot_to_rpy_deg(T_off[:3, :3])

    print(f'현재 관절각 q (deg) : {[round(v, 2) for v in q]}')
    print(f'DRCF posx (mm, deg) : {[round(v, 2) for v in posx]}')
    print(f'역산된 link_6→TCP   : dXYZ = [{off_mm[0]:+.2f}, {off_mm[1]:+.2f}, {off_mm[2]:+.2f}] mm, '
          f'RPY = [{off_rpy[0]:+.2f}, {off_rpy[1]:+.2f}, {off_rpy[2]:+.2f}] deg')

    passed = False
    for label, xyz_m, rz_cand in (
        ('문서 가정(Z=208.4, Rz=+30°)', [0.0, 0.0, 0.2084], 30.0),
        ('문서 가정(Z=208.4, Rz=-30°)', [0.0, 0.0, 0.2084], -30.0),
        ('문서 가정(Z=208.4, Rz=  0°)', [0.0, 0.0, 0.2084], 0.0),
    ):
        T_cand = np.eye(4)
        T_cand[:3, :3] = _rot_z(rz_cand)
        T_cand[:3, 3] = xyz_m
        T_fk_tcp = T_flange @ T_cand
        pos_err = float(np.linalg.norm((T_fk_tcp[:3, 3] - T_drcf[:3, 3]) * 1000.0))
        ori_err = _geodesic_deg(T_fk_tcp[:3, :3], T_drcf[:3, :3])
        mark = 'PASS' if (pos_err <= 1.0 and ori_err <= 0.5) else '    '
        if mark == 'PASS':
            passed = True
        print(f'  [{mark}] {label} → 위치 오차 {pos_err:6.2f} mm, 자세 오차 {ori_err:6.2f}°')

    if passed:
        print('[PASS] URDF FK ↔ DRCF posx 정합성 기준(≤ 1.0 mm, ≤ 0.5°) 충족')
    else:
        print('[WARN] 기준(≤ 1.0 mm, ≤ 0.5°) 초과 — 위 역산 오프셋과 제어기 활성 TCP 설정을 확인하세요.')
    return passed


def run_motion_tests(arbiter_url: str, monitor_url: str):
    st, arb = _http_json(f'{arbiter_url}/status', timeout=5.0)
    if st != 200:
        print(f'[FAIL] Arbiter({arbiter_url}) 연결 실패: {arb}')
        return
    print(f'\nArbiter 상태: packml={arb.get("packml_state")}, dsr_state={arb.get("dsr_state")}, '
          f'estop={arb.get("estop_latched")}, lease={arb.get("lease")}')
    if arb.get('estop_latched') or arb.get('packml_state') != 'IDLE' or arb.get('dsr_state') != 1:
        print('[STOP] 모션 테스트는 PackML=IDLE · dsr_state=1(STANDBY) · E-STOP 해제 상태에서만 실행할 수 있습니다.')
        return

    # DEV Lease 획득
    st, acq = _http_json(
        f'{arbiter_url}/lease/acquire', method='POST',
        body={'owner_id': 'hil_smoke', 'role': 'DEV', 'auth_role': 'dev', 'ttl_sec': 120.0},
        timeout=5.0,
    )
    if st != 200 or not acq.get('ok'):
        print(f'[STOP] DEV Lease 획득 실패 (현재 HMI 제어권이 잡혀 있다면 먼저 반납하세요): {acq}')
        return
    token = acq['record']['token']
    print(f'DEV Lease 획득 완료 (owner=hil_smoke, ttl=120s)')

    try:
        # ---- Test 2: ZYZ 짐벌락 amovel ----
        print('\n=== [Test 2] ZYZ 짐벌락(B≈±180°) amovel 도달 판정 ===')
        print('동작: 현재 위치에서 공중 +Z 15 mm 상승 후 -Z 15 mm 복귀 (vel=20 mm/s)')
        ans = _ask('Test 2를 실행할까요?')
        if ans == 'q':
            return
        if ans == 'y':
            for dz in (+15.0, -15.0):
                t0 = time.monotonic()
                sc, res = _http_json(
                    f'{arbiter_url}/command/move_line', method='POST',
                    body={
                        'owner': 'hil_smoke', 'caller': 'manual',
                        'pos': [0.0, 0.0, dz, 0.0, 0.0, 0.0],
                        'vel': 20.0, 'acc': 40.0, 'coord_ref': 'base', 'mode': 'rel',
                    },
                    timeout=30.0,
                )
                dt = time.monotonic() - t0
                print(f'  dz={dz:+5.1f} mm → HTTP {sc}, ok={res.get("ok")}, {dt:.2f}s, msg={res.get("message")}')
                if not res.get('ok'):
                    break

        # ---- Test 3: amovesj(sync_type=1) + check_motion ----
        print('\n=== [Test 3] amovesj(sync_type=1) + check_motion 완료 전이 ===')
        _, ms = _http_json(f'{monitor_url}/api/state', timeout=5.0)
        q0 = ms.get('q')
        if not q0 or any(v is None for v in q0):
            print('[SKIP] 현재 관절각 q를 읽을 수 없어 Test 3을 건너뜁니다.')
        else:
            q_mid = list(q0)
            q_mid[5] = q0[5] + (5.0 if q0[5] < 300.0 else -5.0)
            print(f'동작: 손목 J6만 {q0[5]:.1f}° → {q_mid[5]:.1f}° → {q0[5]:.1f}° 3점 스플라인 회전 (vel=20 deg/s)')
            ans = _ask('Test 3을 실행할까요?')
            if ans == 'q':
                return
            if ans == 'y':
                t0 = time.monotonic()
                sc, res = _http_json(
                    f'{arbiter_url}/command/move_joint_path', method='POST',
                    body={
                        'owner': 'hil_smoke', 'caller': 'manual',
                        'waypoints_deg': [q0, q_mid, q0],
                        'vel': 20.0, 'acc': 40.0, 'check_start': True,
                    },
                    timeout=30.0,
                )
                dt = time.monotonic() - t0
                print(f'  move_joint_path → HTTP {sc}, ok={res.get("ok")}, {dt:.2f}s, msg={res.get("message")}')

        # ---- Test 4: Hold-to-Run 250 ms 워치독 ----
        print('\n=== [Test 4] Hold-to-Run 250 ms 워치독 정지 검증 ===')
        print('동작: Base +Z 방향 5% 속도로 0.32초(4프레임) 조그 후 정지 신호 없이 전송 중단 → 자동 정지 확인')
        ans = _ask('Test 4를 실행할까요?')
        if ans == 'q':
            return
        if ans == 'y':
            _, before = _http_json(f'{monitor_url}/api/state', timeout=5.0)
            z0 = (before.get('posx') or [None, None, None])[2]
            seq = int(time.time() * 1000)
            jog_ok = True
            for i in range(4):
                seq += 1
                sc, jres = _http_json(
                    f'{arbiter_url}/command/jog_hold', method='POST',
                    body={
                        'owner': 'hil_smoke',
                        'axis': 8, 'ref': 0, 'speed_pct': 5.0,
                        'deadman_pressed': True, 'seq': seq,
                    },
                    timeout=2.0,
                )
                if sc != 200 or not jres.get('ok'):
                    print(f'  jog_hold #{i+1} 실패 → HTTP {sc}, res={jres}')
                    jog_ok = False
                    break
                time.sleep(0.08)
            print('  하트비트 중단 — 0.45초 대기하며 워치독 자동 정지 확인...')
            time.sleep(0.45)
            _, after1 = _http_json(f'{monitor_url}/api/state', timeout=5.0)
            time.sleep(0.35)
            _, after2 = _http_json(f'{monitor_url}/api/state', timeout=5.0)
            z1 = (after1.get('posx') or [None, None, None])[2]
            z2 = (after2.get('posx') or [None, None, None])[2]
            moved = abs(z1 - z0) if (z0 is not None and z1 is not None) else 0.0
            drift = abs(z2 - z1) if (z1 is not None and z2 is not None) else None
            print(f'  Z 변화: 시작={z0} → +0.45s={z1} → +0.80s={z2} (이동={moved:.2f} mm, 추가 드리프트={drift})')
            if jog_ok and moved > 0.2 and drift is not None and drift < 0.3:
                print('  [PASS] 이동 후 하트비트 중단 → 워치독 자동 정지 확인 완료')
            else:
                print('  [WARN] 이동 또는 정지 여부 확인 필요 (jog_ok=%s, moved=%.2f mm)' % (jog_ok, moved))
    finally:
        _http_json(
            f'{arbiter_url}/lease/release', method='POST',
            body={'owner_id': 'hil_smoke', 'token': token},
            timeout=5.0,
        )
        print('\nDEV Lease 자동 반납 완료.')


def main():
    ap = argparse.ArgumentParser(description='M0609 + RG2 실기 HIL 스모크 테스트')
    ap.add_argument('--monitor-url', default='http://127.0.0.1:8609', help='웹 모니터 URL (기본 http://127.0.0.1:8609)')
    ap.add_argument('--arbiter-url', default='http://127.0.0.1:8608', help='Arbiter URL (기본 http://127.0.0.1:8608)')
    ap.add_argument('--motion', action='store_true', help='공중 저속 모션 테스트(Test 2~4)까지 실행')
    args = ap.parse_args()

    test_fk_vs_drcf(args.monitor_url)
    if args.motion:
        run_motion_tests(args.arbiter_url, args.monitor_url)
    else:
        print('\n(읽기 전용 모드 완료. 저속 모션 테스트까지 실행하려면 --motion 옵션을 붙이세요.)')


if __name__ == '__main__':
    main()
