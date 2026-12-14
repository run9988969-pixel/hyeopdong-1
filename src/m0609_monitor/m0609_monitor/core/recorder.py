"""화면에 나오는 값을 CSV로 저장한다. 로봇에는 아무 요청도 하지 않는다.

기록 하나가 폴더 하나다:  <log_dir>/20261211_193012[_메모]/
  data.csv    한 줄 = 한 시점의 값 (약 20 Hz)
  events.csv  기록하는 동안 생긴 알람과 상태 변화, 메모 (level = memo), ROS 노드 켜짐/꺼짐 (level = node)
  memo.txt    시작할 때와 기록 중에 적은 메모 (실행한 프로그램 이름 등)

새 값이 아니면 빈칸으로 둔다. *_age_s는 그 값을 받은 뒤 지난 시간(초)이다.
"""
import csv
import math
import os
import re
import time
from datetime import datetime

from .robot import ARM
from .state import STATES

FIELDS = ['time', 'unix_s', 'elapsed_s', 'source', 'connected', 'moving',
          'state_code', 'state', 'state_age_s',
          'tcp_x_mm', 'tcp_y_mm', 'tcp_z_mm', 'tcp_a_deg', 'tcp_b_deg', 'tcp_c_deg',
          'tcp_from_controller', 'speed_mm_s',
          'j1_deg', 'j2_deg', 'j3_deg', 'j4_deg', 'j5_deg', 'j6_deg', 'gripper_joint_rad',
          'fx_n', 'fy_n', 'fz_n', 'mx_nm', 'my_nm', 'mz_nm', 'force_n', 'force_age_s',
          'ext_j1_nm', 'ext_j2_nm', 'ext_j3_nm', 'ext_j4_nm', 'ext_j5_nm', 'ext_j6_nm', 'ext_torque_age_s']
FLUSH_SEC = 1.0
MEMO_MAX = 100          # 메모 한 줄의 최대 글자 수
SLUG_MAX = 40           # 폴더 이름에 붙이는 메모의 최대 글자 수


def clean_memo(text):
    """줄바꿈, 제어 문자를 없애고 길이를 자른다"""
    text = ''.join(c if c.isprintable() else ' ' for c in str(text or ''))
    return ' '.join(text.split())[:MEMO_MAX]


def slug(memo):
    """폴더 이름에 써도 안전한 부분만 남긴다. 예: 'ros2 run rokey simple_move' -> 'ros2_run_rokey_simple_move'"""
    s = re.sub(r'[^0-9A-Za-z가-힣._-]+', '_', memo).strip('._-')
    return s[:SLUG_MAX].rstrip('._-')


def stamp(unix):
    return datetime.fromtimestamp(unix).isoformat(sep=' ', timespec='milliseconds')


def row(s, unix, elapsed):
    """Snapshot 하나를 CSV 한 줄(dict)로 바꾼다"""
    r = {'time': stamp(unix), 'unix_s': f'{unix:.3f}', 'elapsed_s': f'{elapsed:.3f}',
         'source': 'demo' if s.demo else s.system or 'unknown',
         'connected': int(s.connected), 'moving': int(s.moving)}
    if not s.connected:
        return r
    if math.isfinite(s.state_age) and s.state is not None:
        r['state_age_s'] = f'{s.state_age:.3f}'
        if s.state_fresh:
            r['state_code'] = s.state
            r['state'] = STATES.get(s.state, (f'UNKNOWN_{s.state}',))[0].replace('STATE_', '')
    if s.tcp is not None:
        r.update(zip(('tcp_x_mm', 'tcp_y_mm', 'tcp_z_mm'), (f'{v * 1000:.2f}' for v in s.tcp[:3, 3])))
        r.update(zip(('tcp_a_deg', 'tcp_b_deg', 'tcp_c_deg'), (f'{v:.2f}' for v in s.abc)))
        r['tcp_from_controller'] = int(s.tcp_calibrated)
        r['speed_mm_s'] = f'{s.speed:.1f}'
    for i, name in enumerate(ARM, 1):
        if name in s.q:
            r[f'j{i}_deg'] = f'{math.degrees(s.q[name]):.3f}'
    if 'rg2_finger_joint' in s.q:
        r['gripper_joint_rad'] = f"{s.q['rg2_finger_joint']:.4f}"
    if s.force is not None:
        r['force_age_s'] = f'{s.force_age:.3f}'
        if s.force_fresh:
            r.update(zip(('fx_n', 'fy_n', 'fz_n', 'mx_nm', 'my_nm', 'mz_nm'), (f'{v:.3f}' for v in s.force)))
            r['force_n'] = f'{s.force_mag:.3f}'
    if s.ext_torque is not None:
        r['ext_torque_age_s'] = f'{s.ext_torque_age:.3f}'
        if s.ext_torque_fresh:
            r.update((f'ext_j{i}_nm', f'{v:.3f}') for i, v in enumerate(s.ext_torque, 1))
    return r


class Recorder:
    def __init__(self, log_dir):
        self.log_dir = os.path.expanduser(log_dir)
        self.path = None            # 지금(또는 마지막) 기록 폴더
        self.on = False
        self._files = []

    @property
    def elapsed(self):
        return time.monotonic() - self._t0 if self.on else 0.0

    def start(self, s, memo=''):
        """s: 시작할 때의 Snapshot, memo: 실행한 프로그램 이름 등. 실패하면 OSError"""
        if self.on:
            return
        memo = clean_memo(memo)
        name = time.strftime('%Y%m%d_%H%M%S') + ('_' + slug(memo) if slug(memo) else '')
        base = path = os.path.join(self.log_dir, name)
        n = 2
        while os.path.exists(path):         # 예전 기록을 덮어쓰지 않는다
            path, n = f'{base}_{n}', n + 1
        os.makedirs(path)
        self.path = path
        try:
            self._data = self._open('data.csv', FIELDS)
            self._events = self._open('events.csv', ['time', 'unix_s', 'level', 'text'])
            self._memo = open(os.path.join(path, 'memo.txt'), 'w', encoding='utf-8')
            self._files.append(self._memo)
        except OSError:
            self._close()
            raise
        self._last = {k: getattr(s, k)[0] if getattr(s, k) else None for k in ('events', 'node_events')}
        self._t0 = self._t_flush = time.monotonic()
        self.on = True
        self.add_memo(memo or '(메모 없음)', '시작')
        try:
            self._write_event(time.time(), 'node', '기록 시작 시 실행 중: ' + (', '.join(s.nodes) or '없음'))
        except OSError:
            self.stop()
            raise

    def add_memo(self, memo, kind='메모'):
        """기록 중에 메모를 남긴다. 빈 메모는 무시. 저장에 실패하면 기록을 멈추고 OSError"""
        memo = clean_memo(memo)
        if not self.on or not memo:
            return False
        unix = time.time()
        try:
            self._write_event(unix, 'memo', f'{kind}: {memo}')
            self._memo.write(f'{stamp(unix)}  {kind}: {memo}\n')
            for f in self._files:
                f.flush()
        except OSError:
            self.stop()
            raise
        return True

    def write(self, s):
        """화면이 갱신될 때마다 부른다. 저장에 실패하면 기록을 멈추고 OSError"""
        if not self.on:
            return
        try:
            unix = time.time() - (time.monotonic() - s.now)
            self._data.writerow(row(s, unix, s.now - self._t0))
            new = False
            for key in ('events', 'node_events'):
                fresh = []
                for e in getattr(s, key):       # 최신이 앞에 있다
                    if e is self._last[key]:
                        break
                    fresh.append(e)
                for e in reversed(fresh):
                    self._write_event(e.unix, e.level, e.text)
                if fresh:
                    self._last[key], new = fresh[0], True
            if new or s.now - self._t_flush > FLUSH_SEC:    # 갑자기 꺼져도 최대 1초만 잃는다
                self._t_flush = s.now
                for f in self._files:
                    f.flush()
        except OSError:
            self.stop()
            raise

    def _write_event(self, unix, level, text):
        self._events.writerow({'time': stamp(unix), 'unix_s': f'{unix:.3f}', 'level': level, 'text': text})

    def stop(self):
        self.on = False
        self._close()

    def _open(self, name, fields):
        # utf-8-sig: 엑셀에서 한글이 깨지지 않게 한다
        f = open(os.path.join(self.path, name), 'w', encoding='utf-8-sig', newline='')
        self._files.append(f)
        w = csv.DictWriter(f, fields)
        w.writeheader()
        return w

    def _close(self):
        for f in self._files:
            try:
                f.close()
            except OSError:
                pass
        self._files = []
