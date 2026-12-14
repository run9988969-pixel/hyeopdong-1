"""브라우저 기반 M0609 + RG2 작업자 웹 HMI 서버 진입점.

  ros2 run m0609_monitor monitor --web                    이 PC에서만 보기 (http://localhost:8609)
  ros2 run m0609_monitor monitor --web --host 0.0.0.0     같은 네트워크의 다른 기기에서도 보기
  ros2 run m0609_monitor monitor --web --enable-control   제어권(PIN)·E-STOP·수동제어·티칭 활성화
"""
import argparse
import json
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from .core import config
from .core.control_gate import ControlGate
from .core.robot import Robot
from .core.state import Store
from .web.hub import Hub, STATIC, TYPES, build_model, event, num, nums, snapshot_dict
from .web.routes_gateway import build_state_payload, handle_gateway_post
from .web.routes_manual import handle_manual_post
from .web.routes_station import handle_station_and_session_post

LOCAL = ('127.0.0.1', 'localhost', '::1')
MAX_STREAMS = 16
MAX_BODY = 2048          # 메모 요청 본문의 최대 크기 (바이트)
LOOP_HZ, SEND_HZ = 20, 10

__all__ = ['Handler', 'Hub', 'STATIC', 'TYPES', 'build_model', 'event', 'main', 'num', 'nums', 'snapshot_dict']


class Handler(BaseHTTPRequestHandler):
    hub = None
    timeout = 15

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
        return json.loads(self.rfile.read(length).decode('utf-8'))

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
                qs = parse_qs(urlsplit(self.path).query)
                fname = (qs.get('file') or [None])[0]
                try:
                    self._reply_json(200, self.hub.get_station(filename=fname))
                except ValueError as e:
                    self._reply_json(400, {'ok': False, 'error': str(e)})
            elif path == '/api/state':
                self._reply_json(200, build_state_payload(self.hub))
            elif path == '/api/audit':
                self._reply_json(200, {'entries': self.hub.cmd.audit_log(30) if self.hub.cmd else []})
            elif path in self.hub.files:
                self._reply(200, *self.hub.get_static_file(path))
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
            if handle_station_and_session_post(self, path, token, is_local):
                return
            if handle_manual_post(self, path, token, is_local):
                return
            if handle_gateway_post(self, path, token, is_local):
                return
            self._reply(404, 'text/plain', b'not found')
        except (ConnectionError, TimeoutError):
            pass

    def _memo(self):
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
