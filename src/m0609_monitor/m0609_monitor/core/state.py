"""로봇 상태 저장소.

데이터 소스(ROS 또는 데모)가 on_*()로 값을 넣고, 화면은 snapshot()으로 한 시점의 값을 꺼낸다.
패널과 레이어는 Snapshot만 보면 되고 ROS를 몰라도 된다.
"""
import threading
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .nodes import is_system
from .robot import ARM, FLANGE, Reach, posx_matrix, zyz_deg

# 코드: (이름, 한국어, 등급)   등급: ok 정상 / warn 주의 / stop 멈춤
STATES = {
    0: ('STATE_INITIALIZING', '초기화 중', 'warn'),
    1: ('STATE_STANDBY', '대기 중', 'ok'),
    2: ('STATE_MOVING', '정상 동작 중', 'ok'),
    3: ('STATE_SAFE_OFF', '서보 꺼짐', 'stop'),
    4: ('STATE_TEACHING', '직접 교시 중', 'ok'),
    5: ('STATE_SAFE_STOP', '안전 정지', 'stop'),
    6: ('STATE_EMERGENCY_STOP', '비상 정지', 'stop'),
    7: ('STATE_HOMING', '원점 이동 중', 'ok'),
    8: ('STATE_RECOVERY', '복구 모드', 'warn'),
    9: ('STATE_SAFE_STOP2', '안전 정지 2', 'stop'),
    10: ('STATE_SAFE_OFF2', '서보 꺼짐 2', 'stop'),
    15: ('STATE_NOT_READY', '준비 안 됨', 'warn'),
}
ALARM_LEVELS = {1: 'info', 2: 'warn', 3: 'err'}
ALARM_GROUPS = {1: '시스템', 2: '모션', 3: '티치펜던트', 4: '인버터', 5: '안전 제어기'}
MOVING_EPS = np.radians(0.02)


@dataclass
class Event:
    clock: str
    level: str      # info / warn / err
    text: str
    unix: float = field(default_factory=time.time)


@dataclass
class StopRecord:
    clock: str
    name: str
    tcp: object         # (x, y, z) mm 또는 None
    force: object       # N 또는 None (그때 외력 값이 없었음)


@dataclass
class Snapshot:
    now: float
    connected: bool = False
    demo: bool = False
    system: object = None           # 'real' / 'virtual' / None(확인 안 됨)
    q: dict = field(default_factory=dict)       # 관절각 rad (그리퍼 포함)
    gripper_rad: object = None      # RG2 rg2_finger_joint (rad) 또는 None
    gripper_fresh: bool = False
    moving: bool = False
    fk: dict = field(default_factory=dict)      # 링크 → 4x4 (m)
    tcp: object = None              # 4x4 (m)
    tcp_calibrated: bool = False    # 제어기 TCP 값으로 보정됐는지
    abc: object = None              # 도
    posx: object = None             # [X, Y, Z, A, B, C] (mm, 도) — 정지 시 제어기 실측값
    posx_fresh: bool = False
    speed: float = 0.0              # mm/s
    reach: object = None
    state: object = None            # 코드
    state_fresh: bool = False
    state_age: float = float('inf')
    force: object = None            # [Fx Fy Fz Mx My Mz]
    force_fresh: bool = False
    force_age: float = float('inf')
    ext_torque: object = None       # 외력으로 J1~J6에 생긴 토크 (Nm)
    ext_torque_fresh: bool = False
    ext_torque_age: float = float('inf')
    force_history: list = field(default_factory=list)   # (시각, |F|)
    info: dict = field(default_factory=dict)    # tcp_name, mode, speed_mode
    events: list = field(default_factory=list)
    nodes: list = field(default_factory=list)       # 지금 보이는 ROS 노드
    programs: list = field(default_factory=list)    # 그중 system_nodes가 아닌 것
    node_events: list = field(default_factory=list)
    last_stop: object = None
    last_alarm: object = None       # Event
    comm: dict = field(default_factory=dict)    # 통신 상태 (joint_hz, rtt_ms, loss_pct, streams 등)
    extra: dict = field(default_factory=dict)   # 추가 모듈이 넣는 값

    @property
    def force_mag(self):
        return None if self.force is None else float(np.linalg.norm(self.force[:3]))

    @property
    def grade(self):
        """화면 등급: lost / unknown / ok / warn / stop"""
        if not self.connected:
            return 'lost'
        if self.state is None:
            return 'unknown'
        g = STATES.get(self.state, ('', '', 'warn'))[2]
        # 멈춤은 오래된 값이어도 계속 표시하고, 정상은 최신일 때만 정상이라고 한다
        return g if self.state_fresh or g == 'stop' else 'unknown'


class Store:
    def __init__(self, robot, cfg, demo=False):
        self.robot, self.cfg, self.demo = robot, cfg, demo
        self._lock = threading.RLock()
        self._q, self._t_joint = {}, 0.0
        self._t_gripper = 0.0
        self._t_moved = 0.0
        self._state, self._t_state = None, 0.0
        self._force, self._t_force = None, 0.0
        self._ext, self._t_ext = None, 0.0
        self._hist = deque(maxlen=2000)
        self._system, self._info = None, {}
        self._tcp_offset, self._posx, self._t_posx = None, None, 0.0
        self._track = deque(maxlen=60)
        self._events = deque(maxlen=200)
        self._node_events = deque(maxlen=200)
        self._nodes = ()
        self._last_stop = self._last_alarm = None
        self._over_force = False
        self._was_connected = False
        self._joint_ts = deque(maxlen=60)
        self._poll_metrics = deque(maxlen=40)   # (monotonic_t, ok, rtt_ms)
        self._disconnects = 0
        self.extra = {}

    # ---- 입력 -------------------------------------------------------------
    def on_joints(self, names, positions):
        now = time.monotonic()
        new = {n: p for n, p in zip(names, positions) if np.isfinite(p)}
        with self._lock:
            arm = all(n in new for n in ARM)
            if any(n.startswith('rg2_') for n in new):
                # joint_state_publisher의 재전송: 그리퍼 값만 쓴다 (팔 값은 늦은 복사본)
                new = {n: p for n, p in new.items() if n.startswith('rg2_')}
                if 'rg2_finger_joint' in new:
                    self._t_gripper = now
                arm = False
            if arm:
                if any(abs(new[n] - self._q.get(n, new[n])) > MOVING_EPS / 10 for n in ARM):
                    self._t_moved = now
                self._t_joint = now
                self._joint_ts.append(now)
            self._q.update(new)

    def on_state(self, code):
        with self._lock:
            old, self._state, self._t_state = self._state, int(code), time.monotonic()
            if self._state == old:
                return
            name, ko, grade = STATES.get(self._state, (f'코드 {code}', f'알 수 없는 상태 {code}', 'warn'))
            if grade == 'stop':
                self._record_stop(ko)
            self._log({'stop': 'err', 'warn': 'warn'}.get(grade, 'info'), f'{ko} ({name.replace("STATE_", "")})')

    def on_force(self, values):
        now = time.monotonic()
        with self._lock:
            self._force, self._t_force = [float(v) for v in values], now
            mag = float(np.linalg.norm(self._force[:3]))
            self._hist.append((now, mag))
            limit = self.cfg['warn_force_n']
            if mag > limit and not self._over_force:
                self._over_force = True
                self._log('warn', f'외력 {mag:.0f} N, 경고 기준 {limit:.0f} N 초과')
            elif mag < limit * 0.9:
                self._over_force = False

    def on_ext_torque(self, values):
        with self._lock:
            self._ext, self._t_ext = [float(v) for v in values], time.monotonic()

    def on_posx(self, posx):
        now = time.monotonic()
        with self._lock:
            self._posx, self._t_posx = [float(v) for v in posx[:6]], now
            # 멈춰 있을 때만 플랜지→TCP 변환을 구한다 (움직이는 중에는 시각이 안 맞음)
            if now - self._t_moved > 0.5 and all(n in self._q for n in ARM):
                flange = self.robot.fk(self._q)[FLANGE]
                self._tcp_offset = np.linalg.inv(flange) @ posx_matrix(self._posx)

    def on_system(self, code):
        with self._lock:
            self._system = {0: 'real', 1: 'virtual'}.get(int(code))

    def on_info(self, **kw):
        with self._lock:
            self._info.update(kw)

    def on_alarm(self, level, group, code, params):
        with self._lock:
            lv = ALARM_LEVELS.get(level, 'err')
            name = self.cfg.get('alarm_codes', {}).get(group, {}).get(code)
            detail = ', '.join(p for p in [name, *params] if p)
            text = f'알람 {ALARM_GROUPS.get(group, f"그룹 {group}")} {code}' + (f' ({detail})' if detail else '')
            self._log(lv, text)
            if lv != 'info':
                self._last_alarm = self._events[0]

    def on_disconnected(self):
        with self._lock:
            self._log('err', '드라이버가 로봇과의 연결 끊김을 알림')

    def on_nodes(self, nodes, texts=()):
        """nodes: 지금 보이는 노드 이름, texts: 켜짐/꺼짐 문장"""
        with self._lock:
            self._nodes = tuple(nodes)
            for t in texts:
                self._node_events.appendleft(Event(time.strftime('%H:%M:%S'), 'node', t))

    def on_poll_metric(self, ok, rtt_ms=None):
        """드라이버 서비스 폴링 응답 지연(ms) 및 성공/실패를 기록한다."""
        now = time.monotonic()
        val = None if (not ok or rtt_ms is None or not np.isfinite(rtt_ms)) else max(0.0, float(rtt_ms))
        with self._lock:
            self._poll_metrics.append((now, bool(ok), val))

    def set_extra(self, key, value):
        with self._lock:
            self.extra[key] = value

    # ---- 내부 -------------------------------------------------------------
    def _log(self, level, text):
        self._events.appendleft(Event(time.strftime('%H:%M:%S'), level, text))

    def _record_stop(self, ko):
        now = time.monotonic()
        recent = [m for t, m in self._hist if now - t < 1.5]
        pos = None
        if all(n in self._q for n in ARM):
            pos = tuple(self._tcp(self.robot.fk(self._q))[:3, 3] * 1000)
        self._last_stop = StopRecord(time.strftime('%H:%M:%S'), ko, pos, max(recent) if recent else None)

    def _tcp(self, fk):
        return fk[FLANGE] if self._tcp_offset is None else fk[FLANGE] @ self._tcp_offset

    # ---- 출력 -------------------------------------------------------------
    def snapshot(self):
        now, cfg = time.monotonic(), self.cfg
        with self._lock:
            connected = now - self._t_joint < cfg['lost_sec'] and self._t_joint > 0
            if connected != self._was_connected:
                self._was_connected = connected
                if not connected:
                    self._disconnects += 1
                self._log('info' if connected else 'err', '로봇 연결됨' if connected else '로봇 연결 끊김')
                if not connected:       # 다시 연결됐을 때 예전 값을 믿지 않는다
                    self._system = self._state = self._tcp_offset = self._force = self._ext = None
                    self._t_state = self._t_force = self._t_ext = self._t_posx = 0.0
                    self._info.clear()
                    self._track.clear()
                    self._joint_ts.clear()
            s = Snapshot(now=now, connected=connected, demo=self.demo, system=self._system, q=dict(self._q),
                         moving=connected and now - self._t_moved < 0.3, state=self._state, force=self._force, ext_torque=self._ext,
                         force_history=[h for h in self._hist if now - h[0] < 31], info=dict(self._info),
                         events=list(self._events)[:20], last_stop=self._last_stop,
                         nodes=list(self._nodes), node_events=list(self._node_events)[:20],
                         last_alarm=self._last_alarm, extra=dict(self.extra))
            s.state_age, s.force_age = now - self._t_state, now - self._t_force
            s.state_fresh = s.state is not None and s.state_age < cfg['stale_sec']
            s.force_fresh = s.force is not None and s.force_age < cfg['stale_sec']
            s.gripper_rad = self._q.get('rg2_finger_joint')
            s.gripper_fresh = self._t_gripper > 0 and (now - self._t_gripper) < 2.0
            s.ext_torque_age = now - self._t_ext
            s.programs = [n for n in s.nodes if not is_system(n, cfg.get('system_nodes', ()))]
            s.ext_torque_fresh = s.ext_torque is not None and s.ext_torque_age < cfg['stale_sec']
            raw_posx = self._posx if self._posx is not None and now - self._t_posx < cfg['stale_sec'] else None
            posx = self._posx if now - self._t_posx < 0.5 else None
            offset, still = self._tcp_offset, now - self._t_moved > 0.5

            # 통신 상태 집계 (최근 2초 joint_states 수신 주기 + 최근 40회 서비스 RTT/손실률)
            recent_j = [t for t in self._joint_ts if now - t <= 2.0]
            if len(recent_j) >= 2 and (recent_j[-1] - recent_j[0]) > 0.01:
                joint_hz = (len(recent_j) - 1) / (recent_j[-1] - recent_j[0])
            else:
                joint_hz = 0.0
            joint_age_ms = (now - self._t_joint) * 1000.0 if self._t_joint > 0 else None
            polls = list(self._poll_metrics)
            ok_rtts = [r for _, ok, r in polls if ok and r is not None]
            loss_pct = (sum(1 for _, ok, _ in polls if not ok) / len(polls) * 100.0) if polls else 0.0
            s.comm = {
                'joint_hz': round(joint_hz, 1),
                'joint_age_ms': None if joint_age_ms is None else round(joint_age_ms, 0),
                'disconnects': self._disconnects,
                'rtt_ms': round(ok_rtts[-1], 1) if ok_rtts else None,
                'rtt_avg_ms': round(sum(ok_rtts) / len(ok_rtts), 1) if ok_rtts else None,
                'loss_pct': round(loss_pct, 1),
                'poll_count': len(polls),
                'rtt_history': [round(r, 1) for r in ok_rtts[-30:]],
                'streams': {
                    'joint_states': {
                        'status': 'ok' if connected else 'lost',
                        'hz': round(joint_hz, 1),
                        'age_ms': None if joint_age_ms is None else round(joint_age_ms, 0),
                    },
                    'robot_state': {
                        'status': 'ok' if s.state_fresh else ('lost' if not connected else 'stale'),
                        'age_ms': None if self._t_state <= 0 else round(s.state_age * 1000.0, 0),
                    },
                    'tool_force': {
                        'status': 'ok' if s.force_fresh else ('lost' if not connected else 'stale'),
                        'age_ms': None if self._t_force <= 0 else round(s.force_age * 1000.0, 0),
                    },
                    'ext_torque': {
                        'status': 'ok' if s.ext_torque_fresh else ('lost' if not connected else 'stale'),
                        'age_ms': None if self._t_ext <= 0 else round(s.ext_torque_age * 1000.0, 0),
                    },
                },
            }
        s.fk = self.robot.fk(s.q)
        s.posx_fresh = raw_posx is not None
        if all(n in s.q for n in ARM):
            s.tcp = s.fk[FLANGE] if offset is None else s.fk[FLANGE] @ offset
            s.tcp_calibrated = offset is not None
            # 멈춰 있으면 제어기 값을 그대로 보여 준다 (티치펜던트와 같은 숫자)
            s.abc = tuple(posx[3:6]) if posx and still and s.tcp_calibrated else zyz_deg(s.tcp[:3, :3])
            if raw_posx is not None and still and s.tcp_calibrated:
                s.posx = list(raw_posx)
            else:
                s.posx = [*(s.tcp[:3, 3] * 1000).tolist(), *[float(a) for a in s.abc]]
            s.reach = Reach(self.robot, s.fk, s.tcp, cfg['floor_z_mm'] / 1000)
        elif raw_posx is not None:
            s.posx = list(raw_posx)
        if s.tcp is not None:
            p = s.tcp[:3, 3].copy()
            with self._lock:
                self._track.append((now, p))
                old = next(((t, x) for t, x in self._track if now - t < 0.25), None)
            if old and now - old[0] > 0.05 and s.moving:
                s.speed = float(np.linalg.norm(p - old[1]) / (now - old[0]) * 1000)
        return s
