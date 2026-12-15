"""독립 실행 안전·제어 Arbiter 데몬 (127.0.0.1:8608 루프백 전용).

웹 HMI(:8609)와 프로세스 경계를 분리해 HMI가 재시작되어도
PackML 상태 · E-STOP 래치 · 단일 Lease · ROS 2 드라이버 연결을 무중단 유지한다.
보안 경계: 기본 바인딩은 127.0.0.1(루프백) 전용이며, LAN 외부 접근은 :8609 RBAC 관문만 허용한다.
"""
import argparse
from datetime import datetime
import json
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .backends.mock_backend import FaultInjectableMockBackend
from .gateway import RobotGateway

LOOPBACK_HOSTS = ('127.0.0.1', 'localhost', '::1')
ARM_JOINTS = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6')
DEFAULT_ERROR_LOG_PATH = '~/m0609_logs/dsr_errors.jsonl'


class ErrorLogWriter:
    """--debug 활성화 시 /<ns>/error 수신 이력을 JSONL 파일에 영구 누적 기록한다."""

    def __init__(self, path: str, namespace: str = 'dsr01'):
        self.path = Path(os.path.expanduser(path))
        self.namespace = namespace
        self._lock = threading.Lock()

    def write(self, level: int, group: int, code: int,
              msg1: str = '', msg2: str = '', msg3: str = '',
              packml_state: str | None = None, dsr_state: int | None = None,
              q_deg: list[float] | None = None) -> bool:
        entry = {
            'ts': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            'unix_s': round(time.time(), 3),
            'ns': self.namespace,
            'level': int(level),
            'group': int(group),
            'code': int(code),
            'msg1': str(msg1 or ''),
            'msg2': str(msg2 or ''),
            'msg3': str(msg3 or ''),
            'packml_state': packml_state,
            'dsr_state': dsr_state,
            'q_deg': [round(float(v), 2) for v in q_deg] if q_deg is not None else None,
        }
        line = json.dumps(entry, ensure_ascii=False) + '\n'
        try:
            with self._lock:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                with self.path.open('a', encoding='utf-8') as fp:
                    fp.write(line)
                    fp.flush()
            return True
        except OSError:
            return False


def _rec_dict(rec):
    if rec is None:
        return None
    return {
        'owner_id': rec.owner_id,
        'role': rec.role,
        'auth_role': rec.auth_role,
        'token': rec.token,
        'seq': rec.seq,
        'acquired_at': rec.acquired_at,
        'expires_at': rec.expires_at,
        'ttl_sec': rec.ttl_sec,
    }


class _ArbiterHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 64


def _make_handler(gateway: RobotGateway):
    class ArbiterHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10  # Keep-Alive 유휴 소켓 대기 10s (모션 완료 대기는 핸들러 내부 60s로 분리)

        def log_message(self, *a):
            pass

        def _reply_json(self, code: int, obj: dict):
            body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict:
            length = int(self.headers.get('Content-Length') or 0)
            if length <= 0:
                return {}
            if length > 1024 * 1024:
                raise ValueError('요청 본문이 너무 큽니다')
            return json.loads(self.rfile.read(length).decode('utf-8'))

        def do_GET(self):
            path = self.path.split('?')[0]
            try:
                if path == '/health':
                    self._reply_json(200, {'ok': True, 'packml_state': gateway.packml_state})
                elif path == '/status':
                    self._reply_json(200, gateway.status())
                elif path == '/audit':
                    qs = parse_qs(urlsplit(self.path).query)
                    limit = int((qs.get('limit') or ['30'])[0])
                    self._reply_json(200, {'entries': gateway.audit_log(limit=limit)})
                elif path == '/lease/status':
                    st = gateway.leases.status_dict()
                    st['record'] = _rec_dict(gateway.leases.current)
                    self._reply_json(200, st)
                else:
                    self._reply_json(404, {'ok': False, 'error': 'not found'})
            except (ConnectionError, TimeoutError):
                pass

        def do_POST(self):
            path = self.path.split('?')[0]
            try:
                body = self._read_json()
            except Exception as e:
                self._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
                return

            try:
                # 루프백 전용 내부 동기화 보고 (block_fsm / moveit_planner 전용, :8609 외부 미노출)
                if path == '/internal/sync_status':
                    kw = {}
                    if 'db_synced' in body:
                        kw['db_synced'] = bool(body['db_synced'])
                    if 'scene_synced' in body:
                        kw['scene_synced'] = bool(body['scene_synced'])
                    if 'interrupted_block' in body:
                        kw['interrupted_block'] = body['interrupted_block']
                    gateway.packml.update_sync_status(**kw)
                    self._reply_json(200, {'ok': True, 'status': gateway.status()})
                    return

                # 단일 Lease 원격 관리
                if path == '/lease/acquire':
                    code, ok, rec, msg = gateway.leases.acquire(
                        owner_id=body.get('owner_id', 'operator'),
                        role=body.get('role', 'HMI_MANUAL'),
                        auth_role=body.get('auth_role', 'operator'),
                        ttl_sec=body.get('ttl_sec'),
                        preempt=bool(body.get('preempt', False)),
                    )
                    self._reply_json(code, {'ok': ok, 'record': _rec_dict(rec), 'message': msg, 'seq': gateway.leases.seq})
                    return

                if path == '/lease/validate':
                    allowed_lr = body.get('allowed_lease_roles')
                    allowed_ar = body.get('allowed_auth_roles')
                    ok, rec, reason = gateway.leases.validate(
                        body.get('token'),
                        allowed_lease_roles=tuple(allowed_lr) if allowed_lr is not None else None,
                        allowed_auth_roles=tuple(allowed_ar) if allowed_ar is not None else None,
                        touch=bool(body.get('touch', True)),
                    )
                    self._reply_json(200, {'ok': ok, 'record': _rec_dict(rec), 'reason': reason})
                    return

                if path == '/lease/renew':
                    ok = gateway.leases.renew(body.get('token'), ttl_sec=body.get('ttl_sec'))
                    self._reply_json(200, {'ok': ok, 'seq': gateway.leases.seq})
                    return

                if path == '/lease/release':
                    ok, msg, seq = gateway.leases.release(body.get('token'))
                    self._reply_json(200, {'ok': ok, 'message': msg, 'seq': seq})
                    return

                if path == '/lease/upgrade':
                    ok, rec, msg = gateway.leases.upgrade_role(
                        body.get('token'),
                        body.get('new_role', 'AUTO'),
                        owner_id=body.get('owner_id'),
                        ttl_sec=body.get('ttl_sec'),
                    )
                    self._reply_json(200, {'ok': ok, 'record': _rec_dict(rec), 'message': msg})
                    return

                if path == '/lease/dev_mode':
                    gateway.leases.dev_enabled = bool(body.get('enabled', True))
                    self._reply_json(200, {'ok': True, 'dev_enabled': gateway.leases.dev_enabled})
                    return

                if path == '/transition':
                    res = gateway.transition(
                        owner=body.get('owner', 'hmi'),
                        command=body.get('command', ''),
                        reason=body.get('reason'),
                        moving=bool(body.get('moving', False)),
                    )
                    self._reply_json(200, {'ok': res.ok, 'message': res.message, 'data': res.data})
                    return

                if path.startswith('/command/'):
                    action = path[len('/command/'):]
                    res = _dispatch_command(gateway, action, body)
                    self._reply_json(200, {'ok': res.ok, 'message': res.message, 'data': res.data})
                    return

                self._reply_json(404, {'ok': False, 'error': 'not found'})
            except (ConnectionError, TimeoutError):
                pass
            except Exception as e:
                self._reply_json(500, {'ok': False, 'error': str(e)})

    return ArbiterHandler


def _dispatch_command(gw: RobotGateway, action: str, body: dict):
    from .backend import CommandResult
    if action == 'estop':
        return gw.estop(owner=body.get('owner', 'hmi'), reason=body.get('reason'))
    if action == 'servo_off':
        return gw.servo_off(owner=body.get('owner', 'hmi'), reason=body.get('reason'))
    if action == 'clear_estop':
        return gw.clear_estop(owner=body.get('owner', 'hmi'))
    if action == 'reset_demo_estop':
        return gw.reset_demo_estop(owner=body.get('owner', 'hmi'))
    if action == 'reset_safety':
        return gw.reset_safety(owner=body.get('owner', 'hmi'), robot_state=body.get('robot_state'))
    if action == 'release_force_if_active':
        released = gw.release_force_if_active()
        return CommandResult(True, 'force released' if released else 'noop', {'released': released})
    if action == 'step_jog':
        return gw.step_jog(
            owner=body.get('owner', 'hmi'),
            dx=body.get('dx', 0.0), dy=body.get('dy', 0.0),
            dz=body.get('dz', 0.0), drz=body.get('drz', 0.0),
            drx=body.get('drx', 0.0), dry=body.get('dry', 0.0),
            vel=body.get('vel', 30.0), coord_ref=body.get('coord_ref', 'base'),
        )
    if action == 'jog_hold':
        return gw.jog_hold(
            owner=body.get('owner', 'hmi'),
            axis=body.get('axis', 6), ref=body.get('ref', 0),
            speed_pct=body.get('speed_pct', 20.0),
            deadman_pressed=bool(body.get('deadman_pressed', False)),
            seq=body.get('seq', 0), session_key=body.get('session_key'),
        )
    if action == 'retract_z':
        return gw.retract_z(owner=body.get('owner', 'hmi'), dz=body.get('dz', 50.0), vel=body.get('vel', 30.0))
    if action == 'move_home':
        return gw.move_home(
            owner=body.get('owner', 'hmi'),
            current_z=body.get('current_z'), safe_z=body.get('safe_z', 120.0), vel_j=body.get('vel_j', 25.0),
        )
    if action == 'set_robot_mode':
        return gw.set_robot_mode(
            owner=body.get('owner', 'hmi'), mode=body.get('mode', 'auto'), moving=bool(body.get('moving', False)),
        )
    if action == 'set_speed':
        return gw.set_speed(owner=body.get('owner', 'hmi'), percent=body.get('percent', 100))
    if action == 'gripper':
        return gw.gripper(owner=body.get('owner', 'hmi'), action=body.get('action', 'open'), caller=body.get('caller', 'manual'))
    if action == 'acquire_auto_lease':
        return gw.acquire_auto_lease(owner=body.get('owner', 'fsm'), token=body.get('token'), ttl_sec=body.get('ttl_sec'))
    if action == 'release_auto_lease':
        return gw.release_auto_lease(
            owner=body.get('owner', 'fsm'), token=body.get('token'), keep_manual=bool(body.get('keep_manual', False)),
        )
    if action == 'move_line':
        return gw.move_line(
            owner=body.get('owner', 'fsm'), pos=body.get('pos'),
            vel=body.get('vel', 60.0), acc=body.get('acc', 80.0),
            coord_ref=body.get('coord_ref', 'base'), mode=body.get('mode', 'abs'),
            user_coord_id=body.get('user_coord_id'), caller=body.get('caller', 'auto'),
        )
    if action == 'move_joint':
        return gw.move_joint(
            owner=body.get('owner', 'fsm'), pos_deg=body.get('pos_deg'),
            vel=body.get('vel', 30.0), acc=body.get('acc', 40.0),
            mode=body.get('mode', 'abs'), caller=body.get('caller', 'auto'),
        )
    if action == 'move_joint_path':
        return gw.move_joint_path(
            owner=body.get('owner', 'fsm'), waypoints_deg=body.get('waypoints_deg'),
            vel=body.get('vel', 30.0), acc=body.get('acc', 40.0),
            caller=body.get('caller', 'auto'), check_start=bool(body.get('check_start', True)),
        )
    if action == 'follow_joint_path':
        return gw.follow_joint_path(
            owner=body.get('owner', 'planner'), path_deg=body.get('path_deg'),
            vel=body.get('vel', 20.0), acc=body.get('acc', 40.0),
            caller=body.get('caller', 'auto'), check_start=bool(body.get('check_start', True)),
        )
    if action == 'force_control':
        return gw.force_control(
            owner=body.get('owner', 'fsm'), enable=bool(body.get('enable', True)),
            f_target=body.get('f_target'), f_dir=body.get('f_dir'), stiffness=body.get('stiffness'),
            coord_ref=body.get('coord_ref', 'base'), user_coord_id=body.get('user_coord_id'),
            mod=body.get('mod', 0), caller=body.get('caller', 'auto'),
        )
    return CommandResult(False, f'알 수 없는 Arbiter 명령: {action}')


class ArbiterServer:
    """독립 Arbiter HTTP 서버 + 20 Hz 워치독 루프."""

    def __init__(self, gateway: RobotGateway, host: str = '127.0.0.1', port: int = 8608,
                 allow_non_loopback: bool = False):
        if not allow_non_loopback and host not in LOOPBACK_HOSTS:
            raise ValueError(
                f'보안 경계 위반: Arbiter는 루프백(127.0.0.1) 전용으로만 바인딩할 수 있습니다 (요청: {host})'
            )
        self.gateway = gateway
        self.host = host
        self._stop = threading.Event()
        self.httpd = _ArbiterHTTPServer((host, int(port)), _make_handler(gateway))
        self.port = self.httpd.server_address[1]
        self._srv_thread = None
        self._wd_thread = None

    @property
    def url(self) -> str:
        return f'http://{self.host}:{self.port}'

    def _watchdog_loop(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                self.gateway.tick_watchdog()
            except Exception:
                pass
            self._stop.wait(max(0.0, 0.05 - (time.monotonic() - t0)))

    def start(self):
        self._srv_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self._srv_thread.start()
        self._wd_thread = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._wd_thread.start()
        return self

    def stop(self):
        self._stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._wd_thread is not None:
            self._wd_thread.join(timeout=1.0)


def _create_ros_gateway(namespace: str, controller: str, error_logger: ErrorLogWriter | None = None):
    import rclpy
    from dsr_msgs2.msg import RobotDisconnection, RobotError
    from dsr_msgs2.srv import GetRobotState
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from sensor_msgs.msg import JointState

    from .backends.doosan_backend import DoosanBackend

    rclpy.init(args=None)
    node = rclpy.create_node('m0609_arbiter', namespace=namespace)
    safety_grp = MutuallyExclusiveCallbackGroup()
    io_grp = ReentrantCallbackGroup()

    q_lock = threading.Lock()
    latest_q = {}

    def _on_joints(msg):
        if any(n.startswith('rg2_') for n in msg.name):
            return
        with q_lock:
            for n, p in zip(msg.name, msg.position):
                if n in ARM_JOINTS and math.isfinite(p):
                    latest_q[n] = math.degrees(float(p))

    def _read_q():
        with q_lock:
            if not all(n in latest_q for n in ARM_JOINTS):
                return None
            return [latest_q[n] for n in ARM_JOINTS]

    backend = DoosanBackend(
        node, controller=controller,
        safety_cb_group=safety_grp, io_cb_group=io_grp,
        joint_reader=_read_q,
    )
    gw = RobotGateway(backend)

    def _on_error(m):
        lvl, grp, code = int(m.level), int(m.group), int(m.code)
        msgs = (m.msg1, m.msg2, m.msg3)
        backend.notify_error(lvl, grp, code, ', '.join(x for x in msgs if x))
        gw.on_safety_alarm(lvl, grp, code, msgs)
        if error_logger is not None:
            st = gw.status()
            error_logger.write(
                level=lvl, group=grp, code=code,
                msg1=m.msg1, msg2=m.msg2, msg3=m.msg3,
                packml_state=st.get('packml_state'),
                dsr_state=st.get('dsr_state'),
                q_deg=_read_q(),
            )

    node.create_subscription(JointState, 'joint_states', _on_joints, 10, callback_group=io_grp)
    node.create_subscription(RobotError, 'error', _on_error, 10, callback_group=safety_grp)
    node.create_subscription(
        RobotDisconnection, 'robot_disconnection',
        lambda _m: gw.on_disconnected(),
        10, callback_group=safety_grp,
    )

    state_cli = node.create_client(GetRobotState, f'{controller}/system/get_robot_state', callback_group=safety_grp)
    pending = {'fut': None, 'sent': 0.0, 'last_ok': 0.0}

    def _poll_state():
        now = time.monotonic()
        if pending['fut'] is not None:
            if state_cli.service_is_ready() and (now - pending['sent']) < 5.0:
                return
            try:
                state_cli.remove_pending_request(pending['fut'])
            except Exception:
                pass
            pending['fut'] = None
            # 드라이버 응답 타임아웃 시 낡은 dsr_state 캐시를 즉시 무효화해 거짓 E-STOP 해제를 차단
            backend.notify_dsr_state(None)
            gw.on_driver_unresponsive()
        if not state_cli.service_is_ready():
            if pending['last_ok'] > 0.0 and (now - pending['last_ok']) > 5.0:
                backend.notify_dsr_state(None)
                gw.on_driver_unresponsive()
            return
        fut = state_cli.call_async(GetRobotState.Request())
        pending['fut'] = fut
        pending['sent'] = now

        def _done(f):
            if pending['fut'] is not f:
                return
            pending['fut'] = None
            try:
                res = f.result()
                if res is not None and res.success:
                    st = int(res.robot_state)
                    pending['last_ok'] = time.monotonic()
                    backend.notify_dsr_state(st)
                    gw.on_robot_state_sample(st)
            except Exception:
                pass

        fut.add_done_callback(_done)

    node.create_timer(0.5, _poll_state, callback_group=safety_grp)  # 2.0 Hz

    # ROS 2 Jazzy rclpy의 MultiThreadedExecutor는 100 Hz joint_states 구독 시
    # wait_set/ThreadPool 스핀 버그로 CPU 100% 및 GIL 1~2초 블로킹을 유발한다.
    # 모든 ROS 콜백이 비차단(call_async + done_callback)이고 대기는 HTTP 스레드에서 수행되므로
    # SingleThreadedExecutor가 105 Hz 무손실 · CPU ~7%로 안전·고속 동작한다.
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin():
        try:
            executor.spin()
        except (ExternalShutdownException, Exception):
            pass

    th = threading.Thread(target=_spin, daemon=True)
    th.start()

    def _shutdown():
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)

    return gw, _shutdown


def main():
    ap = argparse.ArgumentParser(description='m0609_arbiter 독립 안전·제어 데몬 (127.0.0.1:8608)')
    ap.add_argument('--host', default='127.0.0.1', help='바인딩 호스트 (기본 127.0.0.1 루프백 전용)')
    ap.add_argument('--port', type=int, default=8608, help='포트 (기본 8608)')
    ap.add_argument('--allow-non-loopback', action='store_true', help='디버그 전용: 비루프백 바인딩 허용')
    ap.add_argument('--mock', action='store_true', help='ROS 2 없이 FaultInjectableMockBackend로 실행')
    ap.add_argument('--ns', default='dsr01', help='로봇 네임스페이스 (기본 dsr01)')
    ap.add_argument('--controller', default='dsr_controller2', help='컨트롤러 이름 (기본 dsr_controller2)')
    ap.add_argument('--debug', action='store_true',
                    help=f'디버그 모드: /<ns>/error 수신 이력을 JSONL 파일({DEFAULT_ERROR_LOG_PATH})에 영구 저장')
    ap.add_argument('--error-log-path', default=DEFAULT_ERROR_LOG_PATH,
                    help=f'--debug 사용 시 에러 로그 저장 경로 (기본 {DEFAULT_ERROR_LOG_PATH})')
    args, _ = ap.parse_known_args()

    ns = args.ns.strip('/')
    error_logger = ErrorLogWriter(args.error_log_path, namespace=ns) if args.debug else None

    shutdown_ros = None
    if args.mock:
        gw = RobotGateway(FaultInjectableMockBackend())
    else:
        gw, shutdown_ros = _create_ros_gateway(ns, args.controller, error_logger=error_logger)

    try:
        srv = ArbiterServer(gw, host=args.host, port=args.port, allow_non_loopback=args.allow_non_loopback)
    except (OSError, ValueError) as e:
        if shutdown_ros:
            shutdown_ros()
        sys.exit(f'Arbiter 시작 실패: {e}')

    srv.start()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    mode_tag = 'Mock' if args.mock else f'ROS2 (/{ns}/{args.controller})'
    debug_tag = f'  [error-log: {error_logger.path}]' if error_logger is not None else ''
    print(f'm0609_arbiter 실행 중: {srv.url}  [{mode_tag}]{debug_tag}  (끄기: Ctrl+C)', flush=True)
    try:
        while not stop.is_set():
            stop.wait(0.5)
    finally:
        srv.stop()
        if shutdown_ros:
            shutdown_ros()


if __name__ == '__main__':
    main()
