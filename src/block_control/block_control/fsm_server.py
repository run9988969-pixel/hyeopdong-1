"""BlockFSM HTTP 제어 서버 (127.0.0.1:8612 기본).

엔드포인트:
  GET  /health
  GET  /api/status
  GET  /api/orders
  GET  /api/orders/<id>
  POST /api/orders           (256 KB 제한)
  POST /api/start
  POST /api/pause
  POST /api/resume
  POST /api/cancel
  POST /api/brick_decision
  POST /api/confirm_pickup
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import signal
import sys
import threading
from typing import Optional
import urllib.parse

from .block_fsm import MAX_ORDER_PAYLOAD_BYTES, BlockFSM
from .state_db import StateDB
from .station_loader import StationLoader


class _ThreadedHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 64


def _make_handler(fsm: BlockFSM):
    class FsmHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10

        def log_message(self, *a):
            pass

        def _reply_json(self, code: int, obj: dict) -> None:
            body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(int(code))
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self, max_bytes: int = MAX_ORDER_PAYLOAD_BYTES) -> tuple[Optional[dict], Optional[int], Optional[str]]:
            try:
                length = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                return None, 400, '잘못된 Content-Length 헤더'
            if length < 0:
                return None, 400, '음수 Content-Length'
            if length > max_bytes:
                return None, 413, f'요청 본문이 최대 크기({max_bytes} bytes)를 초과합니다'
            if length == 0:
                return {}, None, None
            raw = self.rfile.read(length)
            try:
                parsed = json.loads(raw.decode('utf-8'))
            except Exception as e:
                return None, 400, f'잘못된 JSON: {e}'
            if not isinstance(parsed, dict):
                return None, 400, 'JSON 객체가 필요합니다'
            return parsed, None, None

        def do_GET(self):
            path = self.path.split('?')[0]
            try:
                if path == '/health':
                    self._reply_json(200, {'ok': True, 'fsm_state': fsm.state})
                    return
                if path == '/api/status':
                    self._reply_json(200, fsm.status())
                    return
                if path == '/api/orders':
                    qs = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
                    st = (qs.get('status') or [None])[0]
                    limit = int((qs.get('limit') or ['100'])[0])
                    self._reply_json(200, {'ok': True, 'orders': fsm.state_db.list_orders(status=st, limit=limit)})
                    return
                if path.startswith('/api/orders/'):
                    oid = urllib.parse.unquote(path[len('/api/orders/'):]).strip('/')
                    order = fsm.state_db.get_order(oid)
                    if order is None:
                        self._reply_json(404, {'ok': False, 'error': f'주문을 찾을 수 없습니다: {oid}'})
                    else:
                        self._reply_json(200, {'ok': True, 'order': order})
                    return
                self._reply_json(404, {'ok': False, 'error': 'not found'})
            except (ConnectionError, TimeoutError):
                pass
            except Exception as e:
                self._reply_json(500, {'ok': False, 'error': str(e)})

        def do_POST(self):
            path = self.path.split('?')[0]
            body, err_code, err_msg = self._read_json(max_bytes=MAX_ORDER_PAYLOAD_BYTES)
            if err_code is not None:
                self._reply_json(err_code, {'ok': False, 'error': err_msg})
                return
            assert body is not None

            try:
                if path == '/api/orders':
                    _, code, payload = fsm.submit_order(body)
                    self._reply_json(code, payload)
                    return

                if path == '/api/start':
                    _, code, payload = fsm.start_order(order_id=body.get('order_id'))
                    self._reply_json(code, payload)
                    return

                if path == '/api/pause':
                    _, code, payload = fsm.pause_order()
                    self._reply_json(code, payload)
                    return

                if path == '/api/resume':
                    _, code, payload = fsm.resume_order(order_id=body.get('order_id'))
                    self._reply_json(code, payload)
                    return

                if path == '/api/cancel':
                    _, code, payload = fsm.cancel_order(order_id=body.get('order_id'))
                    self._reply_json(code, payload)
                    return

                if path == '/api/confirm_pickup':
                    _, code, payload = fsm.confirm_pickup(order_id=body.get('order_id'))
                    self._reply_json(code, payload)
                    return

                if path == '/api/brick_decision':
                    oid = body.get('order_id')
                    step_order = body.get('step_order')
                    action = body.get('action')
                    if not oid or step_order is None or not action:
                        self._reply_json(400, {'ok': False, 'error': 'order_id, step_order, action 필드가 필요합니다'})
                        return
                    _, code, payload = fsm.brick_decision(
                        str(oid),
                        int(step_order),
                        str(action),
                        gripper_cleared=bool(body.get('gripper_cleared', False)),
                        regrasp_station_cleared=bool(body.get('regrasp_station_cleared', False)),
                        gripper_open_verified=bool(body.get('gripper_open_verified', False)),
                    )
                    self._reply_json(code, payload)
                    return

                self._reply_json(404, {'ok': False, 'error': 'not found'})
            except (ConnectionError, TimeoutError):
                pass
            except Exception as e:
                self._reply_json(500, {'ok': False, 'error': str(e)})

    return FsmHandler


class FsmHTTPServer:
    """BlockFSM HTTP 서버 래퍼 (ephemeral port 0 지원)."""

    def __init__(self, fsm: BlockFSM, host: str = '127.0.0.1', port: int = 8612):
        self.fsm = fsm
        self.host = str(host)
        self.httpd = _ThreadedHTTPServer((self.host, int(port)), _make_handler(fsm))
        self.port = int(self.httpd.server_address[1])
        self._thread: Optional[threading.Thread] = None

    @property
    def url(self) -> str:
        return f'http://{self.host}:{self.port}'

    def start(self) -> 'FsmHTTPServer':
        self.fsm.start_watcher()
        self._thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        self.fsm.stop_watcher()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='BlockFSM HTTP 서버 (기본 127.0.0.1:8612)')
    ap.add_argument('--host', default='127.0.0.1', help='바인딩 호스트 (기본 127.0.0.1)')
    ap.add_argument('--port', type=int, default=8612, help='포트 (기본 8612)')
    ap.add_argument('--db', default=None, help='SQLite DB 경로 (기본 ~/.local/share/hyeopdong1/assembly_state.db)')
    ap.add_argument('--station', default=None, help='station.yaml 경로')
    ap.add_argument('--arbiter-url', default='http://127.0.0.1:8608', help='Arbiter URL (기본 http://127.0.0.1:8608)')
    ap.add_argument('--mock', action='store_true', help='로컬 RobotGateway(MockBackend)로 실행')
    args, _ = ap.parse_known_args(argv)

    db = StateDB(args.db)
    station = StationLoader(station_path=args.station) if args.station else StationLoader()
    if args.mock:
        from robot_gateway import RobotGateway
        from robot_gateway.backends.mock_backend import MockBackend
        gw = RobotGateway(MockBackend())
        arbiter_url = None
    else:
        from robot_gateway.arbiter_proxy import RemoteGatewayProxy
        gw = RemoteGatewayProxy(base_url=args.arbiter_url)
        arbiter_url = args.arbiter_url

    fsm = BlockFSM(db, gateway=gw, station_loader=station, arbiter_url=arbiter_url)
    srv = FsmHTTPServer(fsm, host=args.host, port=args.port)
    srv.start()

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    print(f'block_fsm 실행 중: {srv.url} (db={db.path})', flush=True)
    try:
        while not stop.is_set():
            stop.wait(0.5)
    finally:
        srv.stop()
        db.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
