#!/usr/bin/env python3
"""RG2 손가락 각도(gripper_rad) 측정 — 그랩 이탈 감지(v2) 기준값 정하기 (12/16).

로봇·그리퍼를 움직이지 않는다. 읽기만 한다.
그리퍼 열기/닫기는 HMI 수동 제어나 펜던트로 사람이 한다.

FSM(GatewaySkills)이 보는 값과 같은 /cell/arbiter/status 의 gripper_rad 를 읽고,
비교용으로 드라이버 joint_states 의 rg2_finger_joint 도 같이 읽어 갱신 속도를 잰다.

  python3 tools/grip_rad_probe.py               ← 메뉴로 상황별 측정
  python3 tools/grip_rad_probe.py --ns dsr01    ← joint_states 네임스페이스 (기본 dsr01)

메뉴
  1 빈 손 닫힘   2 열림   3 2x2 잡음   4 3x2 잡음   5 slope 잡음   6 직접 이름
  s 빠짐 기록: 블록을 잡은 채 시작 → 손으로 블록을 빼면 값이 어떻게 변하는지 시간순 기록
  r 요약(권장 drop_margin_rad 계산)   q 끝

결과는 tools/grip_rad_probe_log.jsonl 에 한 줄씩 덧붙인다. 설정 파일은 바꾸지 않는다.
"""
import argparse
import json
import statistics
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from hyeopdong_interfaces.msg import ArbiterStatus

LOG = Path(__file__).resolve().parent / 'grip_rad_probe_log.jsonl'
EMPTY_THR = -0.35          # config/assembly_rules.json empty_close_threshold_rad 기본값
MENU = {'1': '빈 손 닫힘', '2': '열림', '3': '2x2', '4': '3x2', '5': 'slope'}


class Probe(Node):
    def __init__(self, ns):
        super().__init__('grip_rad_probe')
        self.lock = threading.Lock()
        self.arb = []      # (t, rad, fresh)
        self.js = []       # (t, rad)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ArbiterStatus, '/cell/arbiter/status', self._on_arb, qos)
        topic = f'/{ns}/joint_states' if ns else '/joint_states'
        self.create_subscription(JointState, topic, self._on_js, 10)

    def _on_arb(self, msg):
        with self.lock:
            self.arb.append((time.monotonic(), float(msg.gripper_rad), bool(msg.gripper_fresh)))

    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            if n == 'rg2_finger_joint':
                with self.lock:
                    self.js.append((time.monotonic(), float(p)))

    def clear(self):
        with self.lock:
            self.arb.clear()
            self.js.clear()

    def take(self):
        with self.lock:
            return list(self.arb), list(self.js)


def rate(samples):
    if len(samples) < 2:
        return 0.0
    return (len(samples) - 1) / max(1e-6, samples[-1][0] - samples[0][0])


def stats(vals):
    if not vals:
        return None
    return {'n': len(vals), 'mean': statistics.fmean(vals), 'min': min(vals), 'max': max(vals),
            'std': statistics.pstdev(vals) if len(vals) > 1 else 0.0}


def fmt(st):
    if st is None:
        return '값 없음'
    return f"평균 {st['mean']:+.4f}  최소 {st['min']:+.4f}  최대 {st['max']:+.4f}  흔들림 {st['std']:.4f}  ({st['n']}개)"


def measure(probe, label, sec):
    input(f'\n[{label}] 그리퍼를 그 상태로 만든 뒤 Enter (손대지 말고 {sec:.0f}초 기다림) ')
    probe.clear()
    time.sleep(sec)
    arb, js = probe.take()
    a_vals = [r for _, r, f in arb if f]
    stale = sum(1 for _, _, f in arb if not f)
    row = {
        'ts': time.strftime('%Y-%m-%d %H:%M:%S'), 'label': label, 'sec': sec,
        'arbiter': stats(a_vals), 'arbiter_hz': rate(arb), 'arbiter_stale': stale,
        'joint_states': stats([r for _, r in js]), 'joint_states_hz': rate(js),
    }
    print(f'  아비터 상태  ({row["arbiter_hz"]:.1f} Hz): {fmt(row["arbiter"])}'
          + (f'  ※ fresh=False {stale}개' if stale else ''))
    print(f'  joint_states ({row["joint_states_hz"]:.1f} Hz): {fmt(row["joint_states"])}')
    if not arb:
        print('  ※ /cell/arbiter/status 를 못 받음 — cell_bringup 이 떠 있는지 확인')
    with LOG.open('a', encoding='utf-8') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    return row


def slip_trace(probe, sec):
    input('\n[빠짐 기록] 블록을 잡은 상태에서 Enter → 바로 손으로 블록을 빼세요 '
          f'({sec:.0f}초 동안 기록) ')
    probe.clear()
    time.sleep(sec)
    arb, js = probe.take()
    src = js if js else [(t, r) for t, r, _ in arb]
    name = 'joint_states' if js else '아비터 상태'
    if not src:
        print('  값 없음')
        return None
    t0 = src[0][0]
    print(f'  {name} 시간순 (0.1초 간격으로 줄임):')
    last = -1.0
    for t, r in src:
        if t - t0 >= last + 0.1:
            print(f'    {t - t0:5.2f} s  {r:+.4f}')
            last = t - t0
    start, end = src[0][1], src[-1][1]
    # 변화의 10%→90% 걸린 시간
    span = end - start
    t10 = t90 = None
    for t, r in src:
        frac = (r - start) / span if abs(span) > 1e-6 else 0.0
        if t10 is None and frac >= 0.1:
            t10 = t
        if t90 is None and frac >= 0.9:
            t90 = t
    dt = (t90 - t10) if (t10 is not None and t90 is not None) else None
    print(f'  시작 {start:+.4f} → 끝 {end:+.4f} (변화 {span:+.4f})'
          + (f', 10→90% {dt:.2f} s' if dt is not None else ''))
    row = {'ts': time.strftime('%Y-%m-%d %H:%M:%S'), 'label': '빠짐 기록', 'source': name,
           'start': start, 'end': end, 'change': span, 't10_90': dt,
           'trace': [(round(t - t0, 3), round(r, 4)) for t, r in src]}
    with LOG.open('a', encoding='utf-8') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    return row


def summary(rows):
    got = {r['label']: r['arbiter']['mean'] for r in rows if r.get('arbiter')}
    if not got:
        print('\n아직 측정한 값이 없습니다.')
        return
    print('\n요약 (아비터 상태 평균):')
    for k, v in got.items():
        print(f'  {k:10s} {v:+.4f}')
    empty = got.get('빈 손 닫힘')
    blocks = {k: v for k, v in got.items() if k not in ('빈 손 닫힘', '열림')}
    if empty is None or not blocks:
        print('  권장값 계산에는 "빈 손 닫힘"과 블록 하나 이상이 필요합니다.')
        return
    print(f'  현재 빈 집기 기준 empty_close_threshold_rad = {EMPTY_THR:+.3f}'
          + ('  ✓ 빈 손보다 열린 쪽' if EMPTY_THR > empty else '  ✗ 빈 손이 기준보다 덜 닫힘 → 기준 조정 필요'))
    for k, v in blocks.items():
        ok = v > EMPTY_THR
        print(f'  {k}: 빈 손과 차이 {v - empty:+.4f} rad'
              + ('' if ok else '  ✗ 블록을 잡아도 빈 집기 기준 이하 → 오탐'))
    gap = min(v - empty for v in blocks.values())
    print(f'  가장 좁은 차이 {gap:.4f} rad → drop_margin_rad 권장 ≈ {gap / 2:.3f} '
          '(블록 잡음과 빈 손의 중간, 흔들림보다 충분히 커야 함)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ns', default='dsr01', help='joint_states 네임스페이스 (기본 dsr01, 없으면 "")')
    ap.add_argument('--sec', type=float, default=3.0, help='상황별 측정 시간 s (기본 3)')
    ap.add_argument('--slip-sec', type=float, default=5.0, help='빠짐 기록 시간 s (기본 5)')
    args = ap.parse_args()

    rclpy.init()
    probe = Probe(args.ns)
    ex = SingleThreadedExecutor()
    ex.add_node(probe)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    rows = []
    try:
        while True:
            print('\n1 빈 손 닫힘  2 열림  3 2x2  4 3x2  5 slope  6 직접 이름  s 빠짐 기록  r 요약  q 끝')
            k = input('> ').strip().lower()
            if k == 'q':
                break
            if k in MENU:
                rows.append(measure(probe, MENU[k], args.sec))
            elif k == '6':
                name = input('이름: ').strip() or '기타'
                rows.append(measure(probe, name, args.sec))
            elif k == 's':
                slip_trace(probe, args.slip_sec)
            elif k == 'r':
                summary(rows)
        summary(rows)
        print(f'\n기록: {LOG}')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        probe.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
