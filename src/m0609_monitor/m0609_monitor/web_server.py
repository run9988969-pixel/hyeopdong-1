"""브라우저로 보는 모니터.

  ros2 run m0609_monitor monitor --web                    이 PC에서만 보기 (http://localhost:8609)
  ros2 run m0609_monitor monitor --web --host 0.0.0.0     같은 네트워크의 다른 기기에서도 보기

보기 전용이다. 로봇을 움직이는 요청은 없고, 기록 시작/정지는 이 PC의 브라우저에서만 할 수 있다.
"""
import argparse
import json
import math
import os
import signal
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from .core import config
from .core.control_gate import ControlGate
from .core.recorder import Recorder, stamp
from .core.robot import ARM, Robot
from .core.state import STATES, Store
from .core.station_config import default_station_path, load_station, save_station

STATIC = os.path.join(os.path.dirname(__file__), 'web_static')
TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8'}
LOCAL = ('127.0.0.1', 'localhost', '::1')
MAX_STREAMS = 16
MAX_BODY = 2048          # 메모 요청 본문의 최대 크기 (바이트)
LOOP_HZ, SEND_HZ = 20, 10


def num(v, nd=3):
    return round(float(v), nd) if v is not None and math.isfinite(v) else None


def nums(vs, nd=3):
    return None if vs is None else [num(v, nd) for v in vs]


def event(e):
    return {'clock': e.clock, 'level': e.level, 'text': e.text}


def snapshot_dict(s, links, unix):
    """Snapshot을 브라우저로 보낼 dict로 바꾼다"""
    st = STATES.get(s.state, (f'코드 {s.state}', '알 수 없는 상태', 'warn'))
    d = {
        'clock': stamp(unix)[:-2], 't': num(s.now), 'connected': s.connected, 'demo': s.demo, 'system': s.system,
        'grade': s.grade, 'state': s.state, 'state_name': st[0], 'state_ko': st[1],
        'state_fresh': s.state_fresh, 'state_age': num(s.state_age, 1), 'moving': s.moving, 'speed': num(s.speed, 1),
        'q': [num(math.degrees(s.q[n]), 2) if n in s.q else None for n in ARM],
        'fk': {n: nums(s.fk[n].T.ravel(), 5) for n in links if n in s.fk} if s.q else None,   # 열 우선 (three.js)
        'tcp': None if s.tcp is None else nums(s.tcp.T.ravel(), 5), 'abc': nums(s.abc, 2), 'tcp_calibrated': s.tcp_calibrated,
        'posx': nums(s.posx, 3), 'posx_fresh': s.posx_fresh,
        'force': nums(s.force), 'force_mag': num(s.force_mag), 'force_fresh': s.force_fresh, 'force_age': num(s.force_age, 3),
        'ext_torque': nums(s.ext_torque), 'ext_torque_fresh': s.ext_torque_fresh, 'ext_torque_age': num(s.ext_torque_age, 1),
        'info': s.info, 'events': [event(e) for e in s.events[:8]],
        'nodes': len(s.nodes), 'programs': s.programs, 'node_events': [event(e) for e in s.node_events[:4]],
        'last_alarm': event(s.last_alarm) if s.last_alarm else None,
        'last_stop': None, 'reach': None}
    if s.last_stop:
        p = s.last_stop
        d['last_stop'] = {'clock': p.clock, 'name': p.name, 'force': num(p.force, 1), 'tcp': nums(p.tcp, 0)}
    if s.reach is not None:
        r = s.reach
        d['reach'] = {'ratio': num(r.ratio), 'distance': num(r.distance), 'center': nums(r.center, 4),
                      'margins': {k: [num(m), bool(f)] for k, (m, f) in r.margins.items()}}
    return d


def build_model(robot):
    """→ (모양 목록, 메쉬 바이너리). 메쉬: 점 수, 삼각형 수, 점, 법선, 삼각형 번호 (little-endian)"""
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    from .scene.primitives import load_mesh
    meshes, ids, visuals = [], {}, []
    for link, origin, path, scale in robot.visuals:
        name = os.path.basename(path)
        if (path, scale) not in ids:
            tri = vtk.vtkTriangleFilter()
            tri.SetInputData(load_mesh(path, scale))
            tri.Update()
            poly = tri.GetOutput()
            pos = vtk_to_numpy(poly.GetPoints().GetData()).astype('<f4')
            nor = vtk_to_numpy(poly.GetPointData().GetNormals()).astype('<f4')
            idx = vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype('<u4')
            ids[path, scale] = len(meshes)
            meshes.append(struct.pack('<II', len(pos), len(idx)) + pos.tobytes() + nor.tobytes() + idx.tobytes())
        color = '#c9cdd0' if '_2_0' in name or '_2_2' in name else '#e9ebec'
        if link.startswith('rg2'):
            color = '#3c4247' if 'finger' in link else '#aeb5ba'
        visuals.append({'link': link, 'mesh': ids[path, scale], 'origin': nums(np.asarray(origin).T.ravel(), 6), 'color': color})
    return visuals, meshes


class Hub:
    """값을 모아 두고 접속한 브라우저들에 나눠 준다"""

    def __init__(self, cfg, robot, store, cmd=None, gate=None):
        self.cfg, self.robot, self.store = cfg, robot, store
        self.cmd = cmd
        self.gate = gate or ControlGate(enabled=False)
        self.station_path = default_station_path(cfg)
        self.station = load_station(self.station_path)
        self.rec = Recorder(cfg['log_dir'])
        self.note, self.error = '', False
        self.visuals, self.meshes = build_model(robot)
        self.links = sorted({v['link'] for v in self.visuals})
        self.cond = threading.Condition()
        self.lock = threading.Lock()        # 기록 시작/정지와 쓰기가 겹치지 않게
        self.seq, self.data, self.streams = 0, b'{}', 0
        self.closed, self.last = False, None
        self.files = {}
        for base, _, names in os.walk(STATIC):
            for n in names:
                ext = os.path.splitext(n)[1]
                if ext in TYPES:
                    with open(os.path.join(base, n), 'rb') as f:
                        rel = os.path.relpath(os.path.join(base, n), STATIC).replace(os.sep, '/')
                        self.files['/' + rel] = (TYPES[ext], f.read())
        self.files['/'] = self.files['/index.html']
        self.files['/api/model'] = ('application/json', json.dumps({
            'visuals': self.visuals, 'r_max': robot.r_max, 'limits': [num(abs(hi), 0) for _, hi in robot.limits_deg],
            'ns': cfg['namespace'], 'warn_force': cfg['warn_force_n'], 'warn_margin': cfg['warn_margin_mm'],
            'floor': cfg['floor_z_mm'] / 1000}).encode())
        for i, m in enumerate(self.meshes):
            self.files[f'/mesh/{i}'] = ('application/octet-stream', m)

    def tick(self, send):
        s = self.last = self.store.snapshot()
        with self.lock:
            try:
                self.rec.write(s)
            except OSError as e:
                self.note, self.error = f'기록 중단: {e.strerror}', True
            rec = {'on': self.rec.on, 'sec': int(self.rec.elapsed), 'note': self.note, 'error': self.error}
        if not send:
            return
        d = snapshot_dict(s, self.links, time.time())
        d['rec'] = rec
        d['control'] = self.gate.status()
        d['audit'] = self.cmd.audit_log(15) if self.cmd is not None else []
        d['operation'] = (
            self.cmd.operation_status() if self.cmd is not None else {
                'speed_pct': None, 'estop_latched': False, 'estop_reason': None,
                'op_mode': 'manual', 'auto_owner': None, 'busy': False,
            }
        )
        data = json.dumps(d, ensure_ascii=False, allow_nan=False).encode()
        with self.cond:
            self.seq, self.data = self.seq + 1, data
            self.cond.notify_all()

    def record(self, on, memo=''):
        with self.lock:
            if on and not self.rec.on and self.last is not None:
                try:
                    self.rec.start(self.last, memo)
                    self.note, self.error = f'기록 중: {self._short()}', False
                except OSError as e:
                    self.note, self.error = f'기록을 시작할 수 없음: {e.strerror}', True
            elif not on and self.rec.on:
                self.rec.stop()
                self.note, self.error = f'저장됨: {self._short()}', False

    def memo(self, memo):
        with self.lock:
            try:
                if self.rec.add_memo(memo):
                    self.note, self.error = f'메모 추가됨: {memo.strip()[:100]}', False
            except OSError as e:
                self.note, self.error = f'기록 중단: {e.strerror}', True

    def _short(self):
        home = os.path.expanduser('~') + os.sep      # 다른 기기에 사용자 이름이 보이지 않게
        return '~/' + self.rec.path[len(home):] if self.rec.path.startswith(home) else self.rec.path

    def get_station(self):
        with self.lock:
            return {'path': self._short_path(self.station_path), 'data': self.station}

    def reload_station(self):
        with self.lock:
            self.station = load_station(self.station_path)
            return {'path': self._short_path(self.station_path), 'data': self.station}

    def save_station_data(self, data):
        with self.lock:
            tcp_name = self.last.info.get('tcp_name') if self.last is not None else None
            save_station(self.station_path, data, tcp_name=tcp_name)
            self.station = load_station(self.station_path)
            return {'path': self._short_path(self.station_path), 'data': self.station}

    @staticmethod
    def _short_path(path):
        cwd = os.getcwd()
        if path.startswith(cwd + os.sep):
            return os.path.relpath(path, cwd)
        home = os.path.expanduser('~') + os.sep
        return '~/' + path[len(home):] if path.startswith(home) else path

    def close(self):
        with self.lock:
            self.rec.stop()
        with self.cond:
            self.closed = True
            self.cond.notify_all()


class Handler(BaseHTTPRequestHandler):
    hub = None
    timeout = 15            # 멈춘 브라우저가 연결을 계속 잡고 있지 않게

    def log_message(self, *a):
        pass

    def _head(self, code, kind, length=None):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        if length is not None:
            self.send_header('Content-Length', str(length))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
        self.end_headers()

    def _reply(self, code, kind, body):
        self._head(code, kind, len(body))
        self.wfile.write(body)

    def _reply_json(self, code, obj):
        self._reply(code, 'application/json', json.dumps(obj, ensure_ascii=False).encode())

    def _read_json(self):
        length = int(self.headers.get('Content-Length') or 0)
        if length <= 0:
            return {}
        if length > 1024 * 1024:
            raise ValueError('요청 본문이 너무 큽니다')
        raw = self.rfile.read(length)
        return json.loads(raw.decode('utf-8'))

    def do_GET(self):
        path = self.path.split('?')[0]
        try:
            if path == '/api/stream':
                self._stream()
            elif path == '/api/me':
                token = self.headers.get('X-Control-Token')
                is_local = self._is_local()
                has_ctrl, _ = self.hub.gate.verify(token)
                st = self.hub.gate.status()
                self._reply_json(200, {
                    'can_record': is_local or has_ctrl,
                    'is_local': is_local,
                    'control_enabled': st['enabled'],
                    'has_control': has_ctrl,
                    'owner': st['owner'],
                    'role': st['role'],
                    'seq': st['seq'],
                    'hints': self.hub.gate.hints(),
                    'demo': self.hub.store.demo,
                })
            elif path == '/api/station':
                self._reply_json(200, self.hub.get_station())
            elif path == '/api/audit':
                self._reply_json(200, {'entries': self.hub.cmd.audit_log(30) if self.hub.cmd else []})
            elif path in self.hub.files:        # 미리 읽어 둔 파일만 보낸다
                self._reply(200, *self.hub.files[path])
            else:
                self._reply(404, 'text/plain', b'not found')
        except (ConnectionError, TimeoutError):
            pass

    def do_POST(self):
        path = self.path.split('?')[0]
        try:
            if self.headers.get('X-Monitor') != '1':
                self._reply_json(403, {'error': 'forbidden'})
                return
            is_local = self._is_local()
            token = self.headers.get('X-Control-Token')

            if path in ('/api/record/start', '/api/record/stop', '/api/record/memo'):
                has_ctrl, _ = self.hub.gate.verify(token)
                if not (is_local or has_ctrl):
                    self._reply_json(403, {'error': '로컬 PC 또는 제어권 보유자만 기록을 제어할 수 있습니다'})
                    return
                memo = self._memo()
                if memo is None:
                    self._reply_json(400, {'error': 'bad request'})
                    return
                if path.endswith('memo'):
                    self.hub.memo(memo)
                else:
                    self.hub.record(path.endswith('start'), memo)
                self._reply_json(200, {})
            elif path == '/api/control/acquire':
                try:
                    body = self._read_json()
                except Exception as e:
                    self._reply_json(400, {'error': f'잘못된 JSON: {e}'})
                    return
                code, ok, tok, msg, seq = self.hub.gate.acquire(
                    pin=body.get('pin', ''),
                    operator=body.get('operator', 'operator'),
                    role=body.get('role', 'operator'),
                    is_local=is_local,
                    force=bool(body.get('force', False)),
                )
                if ok:
                    self.hub.tick(send=True)
                self._reply_json(code, {
                    'ok': ok, 'token': tok, 'owner': self.hub.gate.owner,
                    'role': self.hub.gate.role, 'seq': seq, 'message': msg,
                })
            elif path == '/api/control/release':
                ok, msg, seq = self.hub.gate.release(token)
                if ok:
                    self.hub.tick(send=True)
                self._reply_json(200 if ok else 403, {'ok': ok, 'seq': seq, 'message': msg})
            elif path == '/api/control/heartbeat':
                ok = self.hub.gate.touch(token)
                self._reply_json(200 if ok else 403, {'ok': ok, 'seq': self.hub.gate.seq})
            elif path == '/api/estop':
                ok, reason = self.hub.gate.verify(token, is_local=is_local, allow_local_estop=True)
                if not ok or self.hub.cmd is None:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                who = self.hub.gate.owner or ('local' if is_local else 'hmi')
                cmd_ok, msg = self.hub.cmd.estop(owner=who)
                self.hub.tick(send=True)
                self._reply_json(200 if cmd_ok else 503, {'ok': cmd_ok, 'message': msg})
            elif path == '/api/estop/clear':
                ok, reason = self.hub.gate.verify(token)
                if not ok or self.hub.cmd is None:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                who = self.hub.gate.owner or 'hmi'
                cmd_ok, msg = self.hub.cmd.clear_estop(owner=who)
                self.hub.tick(send=True)
                self._reply_json(200 if cmd_ok else 400, {'ok': cmd_ok, 'message': msg})
            elif path == '/api/manual/servo_off':
                ok, reason = self.hub.gate.verify(token, is_local=is_local, allow_local_estop=True)
                if not ok or self.hub.cmd is None:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                who = self.hub.gate.owner or ('local' if is_local else 'hmi')
                cmd_ok, msg = self.hub.cmd.servo_off(owner=who)
                self.hub.tick(send=True)
                self._reply_json(200 if cmd_ok else 503, {'ok': cmd_ok, 'message': msg})
            elif path == '/api/demo/resume':
                ok, reason = self.hub.gate.verify(token, is_local=is_local, allow_local_estop=True)
                if not ok or self.hub.cmd is None:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                who = self.hub.gate.owner or ('local' if is_local else 'hmi')
                cmd_ok, msg = self.hub.cmd.reset_demo_estop(owner=who)
                self.hub.tick(send=True)
                self._reply_json(200 if cmd_ok else 400, {'ok': cmd_ok, 'message': msg})
            elif path.startswith('/api/manual/'):
                ok, reason = self.hub.gate.verify(token)
                if not ok or self.hub.cmd is None:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                try:
                    body = self._read_json()
                except Exception as e:
                    self._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
                    return
                who = self.hub.gate.owner or 'hmi'
                action = path[len('/api/manual/'):]
                if action == 'reset_safety':
                    cur_state = self.hub.last.state if self.hub.last is not None else None
                    cmd_ok, msg = self.hub.cmd.reset_safety(owner=who, robot_state=cur_state)
                    data = {}
                elif action == 'step_jog':
                    cmd_ok, msg, data = self.hub.cmd.step_jog(
                        owner=who,
                        dx=body.get('dx', 0.0), dy=body.get('dy', 0.0),
                        dz=body.get('dz', 0.0), drz=body.get('drz', 0.0),
                        vel=body.get('vel', 30.0),
                    )
                elif action == 'retract_z':
                    cmd_ok, msg, data = self.hub.cmd.retract_z(
                        owner=who, dz=body.get('dz', 50.0), vel=body.get('vel', 30.0))
                elif action == 'move_home':
                    cur_z = (self.hub.last.posx[2] if self.hub.last is not None and self.hub.last.posx else None)
                    cmd_ok, msg = self.hub.cmd.move_home(
                        owner=who, current_z=cur_z,
                        safe_z=body.get('safe_z', 120.0), vel_j=body.get('vel_j', 25.0),
                    )
                    data = {}
                elif action == 'robot_mode':
                    moving = bool(self.hub.last is not None and self.hub.last.moving)
                    cmd_ok, msg = self.hub.cmd.set_robot_mode(
                        owner=who, mode=body.get('mode', ''), moving=moving)
                    data = {}
                elif action == 'speed':
                    cmd_ok, msg = self.hub.cmd.set_speed(owner=who, percent=body.get('percent'))
                    data = {}
                elif action == 'gripper':
                    cmd_ok, msg, data = self.hub.cmd.gripper(owner=who, action=body.get('action', 'open'))
                else:
                    self._reply_json(404, {'ok': False, 'error': f'알 수 없는 수동 명령: {action}'})
                    return
                self.hub.tick(send=True)
                locked = (
                    not cmd_ok and (
                        bool(data.get('locked'))
                        or ('잠금 상태' in msg)
                        or ('자동 공정' in msg and '수동 제어' in msg)
                    )
                )
                code = 200 if cmd_ok else (423 if locked else 400)
                self._reply_json(code, {'ok': cmd_ok, 'message': msg, 'data': data})
            elif path == '/api/station':
                ok, reason = self.hub.gate.verify(token)
                if not ok:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                try:
                    body = self._read_json()
                    saved = self.hub.save_station_data(body.get('data', body))
                except Exception as e:
                    self._reply_json(400, {'ok': False, 'error': f'저장 실패: {e}'})
                    return
                self._reply_json(200, {'ok': True, **saved})
            elif path == '/api/station/reload':
                ok, reason = self.hub.gate.verify(token)
                if not ok:
                    self._reply_json(403, {'ok': False, 'error': reason})
                    return
                self._reply_json(200, {'ok': True, **self.hub.reload_station()})
            else:
                self._reply(404, 'text/plain', b'not found')
        except (ConnectionError, TimeoutError):
            pass

    def _memo(self):
        """본문 {"memo": "..."}에서 메모를 꺼낸다. 본문이 없으면 빈 메모, 잘못되면 None"""
        try:
            n = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            return None
        if n == 0:
            return ''
        if not 0 < n <= MAX_BODY:
            return None
        try:
            memo = json.loads(self.rfile.read(n).decode('utf-8')).get('memo', '')
        except (ValueError, AttributeError):
            return None
        return memo if isinstance(memo, str) else None

    def _is_local(self):
        host = (self.headers.get('Host') or '').rsplit(':', 1)[0].strip('[]')
        return self.client_address[0] in LOCAL and host in LOCAL

    def _stream(self):
        hub = self.hub
        with hub.cond:
            full = hub.streams >= MAX_STREAMS
            hub.streams += not full
        if full:
            return self._reply(503, 'text/plain', b'too many viewers')
        try:
            self._head(200, 'text/event-stream')
            seq = -1
            while True:
                with hub.cond:
                    hub.cond.wait_for(lambda: hub.seq != seq or hub.closed, timeout=5)
                    if hub.closed:
                        return
                    seq, data = hub.seq, hub.data
                self.wfile.write(b'data: ' + data + b'\n\n')
                self.wfile.flush()
        finally:
            with hub.cond:
                hub.streams -= 1


def main():
    ap = argparse.ArgumentParser(description='M0609 + RG2 웹 모니터')
    ap.add_argument('--web', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--demo', action='store_true', help='로봇 없이 예시 데이터로 실행')
    ap.add_argument('--ns', help='로봇 네임스페이스 (기본: 설정 파일)')
    ap.add_argument('--node-name', help='ROS 2 노드 이름 (다른 모니터와 동시 실행 시 충돌 방지)')
    ap.add_argument('--config', help='설정 파일 경로')
    ap.add_argument('--station-config', help='티칭 좌표 파일 경로 (기본: config/station.yaml)')
    ap.add_argument('--enable-control', action='store_true', help='웹 제어 채널(E-STOP·수동제어·티칭 저장) 활성화')
    ap.add_argument('--pin', help='작업자 제어권 PIN (미지정 시 4자리 자동 생성)')
    ap.add_argument('--admin-pin', help='관리자 비상 회수 PIN (미지정 시 9+<작업자PIN>)')
    ap.add_argument('--control-timeout', type=float, default=300.0,
                    help='브라우저 연결 끊김 후 제어권 자동 반납 시간(초, 0이면 무제한, 기본 300)')
    ap.add_argument('--host', default='127.0.0.1', help='0.0.0.0이면 같은 네트워크의 다른 기기에서도 볼 수 있음')
    ap.add_argument('--port', type=int, default=8609)
    args, _ = ap.parse_known_args()
    cfg = config.load(args.config)
    cfg['node_name'] = args.node_name or 'm0609_monitor_web'
    if args.ns:
        cfg['namespace'] = args.ns.strip('/')
    if args.station_config:
        cfg['station_config'] = args.station_config

    robot = Robot()
    store = Store(robot, cfg, demo=args.demo)
    if args.demo:
        from .core.demo_source import DemoSource as Source
    else:
        from .core.ros_source import RosSource as Source
    source = Source(store, cfg)
    gate = ControlGate(
        enabled=args.enable_control, pin=args.pin, admin_pin=args.admin_pin,
        idle_timeout_sec=max(0.0, args.control_timeout),
    )
    cmd = None
    if args.enable_control:
        from .core.command_client import CommandClient
        cmd = CommandClient(source, cfg)
    hub = Hub(cfg, robot, store, cmd=cmd, gate=gate)
    Handler.hub = hub
    try:
        server = ThreadingHTTPServer((args.host, args.port), Handler)
    except OSError as e:
        sys.exit(f'{args.port}번 포트를 열 수 없습니다 ({e.strerror}). --port 로 다른 번호를 지정하세요.')
    server.daemon_threads = True

    source.start()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'웹 모니터: http://localhost:{args.port}   (끄기: Ctrl+C)', flush=True)
    if gate.enabled:
        print(f'제어 모드 활성  작업자 PIN: {gate.pin}  |  관리자(비상회수) PIN: {gate.admin_pin}', flush=True)
    if args.host not in LOCAL:
        print('같은 네트워크에 있는 누구나 볼 수 있습니다. 다른 기기에서는 http://<이 PC의 IP>:%d' % args.port, flush=True)

    n = 0
    try:
        while not stop.is_set():
            t = time.monotonic()
            hub.tick(send=n % (LOOP_HZ // SEND_HZ) == 0)
            n += 1
            stop.wait(max(0.0, 1 / LOOP_HZ - (time.monotonic() - t)))
    finally:
        hub.close()
        server.shutdown()
        source.stop()


if __name__ == '__main__':
    main()
