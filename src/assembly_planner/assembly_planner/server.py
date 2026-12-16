"""Optional HTTP/1.1 server exposing /health, /api/plan/check, and /api/plan."""

from __future__ import annotations

import argparse
import json
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from .config_loader import get_rules_path
from .planner import AssemblyPlanner


class PlannerHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer with daemon threads and attached AssemblyPlanner."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        server_address: tuple[str, int],
        planner: AssemblyPlanner,
        rules_path: Path | None = None,
    ) -> None:
        self.planner = planner
        self.rules_path = rules_path
        super().__init__(server_address, PlannerRequestHandler)


class PlannerRequestHandler(BaseHTTPRequestHandler):
    """HTTP/1.1 JSON request handler with explicit Content-Length and 10s socket timeout."""

    protocol_version = 'HTTP/1.1'
    timeout = 10

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send_json(self, status: int, payload: dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict[str, Any] | list[Any]:
        length_header = self.headers.get('Content-Length')
        if length_header is None:
            raise ValueError('Missing Content-Length header')
        length = int(length_header)
        if length < 0 or length > 10 * 1024 * 1024:
            raise ValueError(f'Invalid Content-Length: {length}')
        raw = self.rfile.read(length) if length > 0 else b'{}'
        data = json.loads(raw.decode('utf-8'))
        if not isinstance(data, (dict, list)):
            raise ValueError('JSON body must be an object or array')
        return data

    def do_OPTIONS(self) -> None:  # noqa: N802
        self.send_response(HTTPStatus.NO_CONTENT)
        self.send_header('Content-Length', '0')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split('?', 1)[0]
        if path == '/health':
            server: PlannerHTTPServer = self.server  # type: ignore[assignment]
            rules_file = str(get_rules_path(server.rules_path))
            self._send_json(
                HTTPStatus.OK,
                {
                    'status': 'ok',
                    'service': 'assembly_planner',
                    'rules_path': rules_file,
                },
            )
            return
        self._send_json(HTTPStatus.NOT_FOUND, {'error': f'Not found: {path}'})

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split('?', 1)[0]
        if path not in ('/api/plan/check', '/api/plan'):
            self._send_json(HTTPStatus.NOT_FOUND, {'error': f'Not found: {path}'})
            return

        try:
            payload = self._read_json_body()
        except Exception as exc:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {'error': f'Invalid request body: {exc}'},
            )
            return

        server: PlannerHTTPServer = self.server  # type: ignore[assignment]
        try:
            if path == '/api/plan/check':
                result = server.planner.check(payload)
            else:
                result = server.planner.plan(payload)
        except Exception as exc:
            self._send_json(
                HTTPStatus.INTERNAL_SERVER_ERROR,
                {'error': str(exc)},
            )
            return

        self._send_json(HTTPStatus.OK, result)


def create_server(
    host: str = '127.0.0.1',
    port: int = 8611,
    rules_path: str | Path | None = None,
) -> PlannerHTTPServer:
    """Create a configured PlannerHTTPServer bound to (host, port)."""
    resolved = Path(rules_path).resolve() if rules_path is not None else None
    planner = AssemblyPlanner(rules_path=resolved)
    return PlannerHTTPServer((host, port), planner=planner, rules_path=resolved)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Assembly Planner HTTP/1.1 Server')
    parser.add_argument('--host', default='127.0.0.1', help='Bind host (default: 127.0.0.1)')
    parser.add_argument('--port', type=int, default=8611, help='Bind port (default: 8611)')
    parser.add_argument('--rules', default=None, help='Optional path to assembly_rules.json')
    args = parser.parse_args(argv)

    server = create_server(host=args.host, port=args.port, rules_path=args.rules)
    host, port = server.server_address[:2]
    print(f'assembly_planner listening on http://{host}:{port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
