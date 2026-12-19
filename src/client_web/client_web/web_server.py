"""Least-privilege ROS 2 client web server for block ordering and live spectating."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any, Callable
from urllib.parse import unquote, urlparse
import uuid

from assembly_planner.planner import AssemblyPlanner

from .robot_model import RobotModelProvider
from .scene_geometry import SceneGeometry
from .scene_tracker import SceneTracker

MAX_BODY_BYTES = 256 * 1024  # 256 KB strict limit
DEFAULT_HOST = '0.0.0.0'
DEFAULT_PORT = 8610

PUBLIC_ORDER_KEYS = (
    'order_id',
    'status',
    'completed_blocks',
    'total_blocks',
    'queue_position',
    'current_step_order',
    'created_at',
    'updated_at',
)

STATIC_DIR = Path(__file__).resolve().parent / 'web_static'
OVERLAY_SCRIPT_TAG = '<script type="module" src="/order_overlay.js"></script>'
_BODY_CLOSE_RE = re.compile(r'</body>', re.IGNORECASE)


class FsmUnavailableError(RuntimeError):
    """Raised when the FSM submit_order service cannot be reached or times out."""


def _find_repo_root() -> Path:
    """Locate repository root containing block_world_game/index.html."""
    here = Path(__file__).resolve()
    for candidate in (here.parent, *here.parents):
        if (candidate / 'block_world_game' / 'index.html').is_file():
            return candidate
    cwd = Path.cwd().resolve()
    for candidate in (cwd, *cwd.parents):
        if (candidate / 'block_world_game' / 'index.html').is_file():
            return candidate
    return here.parents[3] if len(here.parents) > 3 else cwd


def _sanitize_order_item(raw: Any, fallback_pos: int | None = None) -> dict[str, Any] | None:
    """Keep ONLY safe, public spectator fields from an order summary item."""
    if not isinstance(raw, dict):
        return None
    order_id = str(raw.get('order_id', '')).strip()
    if not order_id:
        return None
    out: dict[str, Any] = {'order_id': order_id}
    for key in PUBLIC_ORDER_KEYS:
        if key == 'order_id':
            continue
        if key in raw and raw[key] is not None:
            val = raw[key]
            if key in ('completed_blocks', 'total_blocks', 'queue_position', 'current_step_order'):
                try:
                    out[key] = int(val)
                except (TypeError, ValueError):
                    continue
            else:
                out[key] = str(val)
    if 'queue_position' not in out and fallback_pos is not None:
        out['queue_position'] = fallback_pos
    out.setdefault('status', 'QUEUED')
    out.setdefault('completed_blocks', 0)
    out.setdefault('total_blocks', 0)
    return out


def _parse_sanitized_orders(orders_summary_json: str) -> list[dict[str, Any]]:
    """Parse FsmStatus.orders_summary_json and strip all internal/sensitive fields."""
    if not orders_summary_json:
        return []
    try:
        parsed = json.loads(orders_summary_json)
    except (ValueError, TypeError):
        return []
    if isinstance(parsed, dict):
        items = parsed.get('orders', [])
    elif isinstance(parsed, list):
        items = parsed
    else:
        return []
    if not isinstance(items, list):
        return []
    result: list[dict[str, Any]] = []
    for idx, item in enumerate(items):
        sanitized = _sanitize_order_item(item, fallback_pos=idx)
        if sanitized is not None:
            result.append(sanitized)
    return result


def _inject_overlay_script(html: str) -> str:
    """Inject order_overlay.js right before </body> without modifying disk files."""
    if OVERLAY_SCRIPT_TAG in html:
        return html
    if _BODY_CLOSE_RE.search(html):
        return _BODY_CLOSE_RE.sub(f'{OVERLAY_SCRIPT_TAG}\n</body>', html, count=1)
    return f'{html}\n{OVERLAY_SCRIPT_TAG}\n'


def _extract_design_payload(payload: Any) -> dict[str, Any] | list[dict[str, Any]]:
    """Extract MapDesign dict or block list from request JSON."""
    if isinstance(payload, list):
        return payload
    if isinstance(payload, dict):
        if isinstance(payload.get('design'), (dict, list)):
            return payload['design']
        if isinstance(payload.get('map_design'), (dict, list)):
            return payload['map_design']
        return payload
    raise ValueError('Design payload must be a JSON object or block array')


class _PublicStateCache:
    """Thread-safe sanitized spectator state cache with SSE notification support."""

    def __init__(self) -> None:
        self._cond = threading.Condition(threading.Lock())
        self._seq = 0
        self._packml_state = 'UNKNOWN'
        self._joint_deg = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._fsm_state = 'UNKNOWN'
        self._active_order_id = ''
        self._current_step_order = 0
        self._completed_blocks = 0
        self._total_blocks = 0
        self._active_block_id = ''
        self._substep = ''
        self._placed_count = 0
        self._queued_count = 0
        self._orders: list[dict[str, Any]] = []
        self._gripper_rad = 0.0
        # 3D 관전용 블록 목록: 관절 각도처럼 자주 바뀌지 않으므로 scene_seq 가 바뀔 때만 따로 보낸다.
        self._scene: dict[str, Any] = {'order_id': '', 'source': 'none', 'board_version': 0, 'steps': []}
        self._scene_seq = 0

    def update_arbiter(
        self, packml_state: str, joint_deg: list[float], gripper_rad: float | None = None
    ) -> None:
        cleaned_joints = [round(float(v), 3) for v in list(joint_deg)[:6]]
        while len(cleaned_joints) < 6:
            cleaned_joints.append(0.0)
        with self._cond:
            self._packml_state = str(packml_state or 'UNKNOWN')
            self._joint_deg = cleaned_joints
            if gripper_rad is not None:
                try:
                    self._gripper_rad = round(float(gripper_rad), 4)
                except (TypeError, ValueError):
                    pass
            self._seq += 1
            self._cond.notify_all()

    def set_scene(self, scene: dict[str, Any]) -> None:
        with self._cond:
            self._scene = dict(scene)
            self._scene_seq += 1
            self._seq += 1
            self._cond.notify_all()

    def scene(self) -> tuple[int, dict[str, Any]]:
        with self._cond:
            return self._scene_seq, dict(self._scene)

    def update_fsm(
        self,
        *,
        fsm_state: str,
        active_order_id: str,
        current_step_order: int,
        completed_blocks: int,
        total_blocks: int,
        active_block_id: str,
        substep: str,
        placed_count: int,
        queued_count: int,
        orders: list[dict[str, Any]],
    ) -> None:
        with self._cond:
            self._fsm_state = str(fsm_state or 'UNKNOWN')
            self._active_order_id = str(active_order_id or '')
            self._current_step_order = int(current_step_order)
            self._completed_blocks = int(completed_blocks)
            self._total_blocks = int(total_blocks)
            self._active_block_id = str(active_block_id or '')
            self._substep = str(substep or '')
            self._placed_count = int(placed_count)
            self._queued_count = int(queued_count)
            self._orders = [dict(o) for o in orders]
            self._seq += 1
            self._cond.notify_all()

    def snapshot(self, *, fsm_connected: bool) -> dict[str, Any]:
        with self._cond:
            cell_state = (
                self._packml_state
                if self._packml_state and self._packml_state != 'UNKNOWN'
                else self._fsm_state
            )
            return {
                'fsm_connected': bool(fsm_connected),
                'cell_state': cell_state,
                'packml_state': self._packml_state,
                'fsm_state': self._fsm_state,
                'active_order_id': self._active_order_id,
                'current_step_order': self._current_step_order,
                'completed_blocks': self._completed_blocks,
                'total_blocks': self._total_blocks,
                'active_block_id': self._active_block_id,
                'substep': self._substep,
                'placed_count': self._placed_count,
                'queued_count': self._queued_count,
                'joint_deg': list(self._joint_deg),
                'gripper_rad': self._gripper_rad,
                'orders': [dict(o) for o in self._orders],
                'scene_seq': self._scene_seq,
                'seq': self._seq,
                'timestamp': round(time.time(), 3),
            }

    def get_order(self, order_id: str, *, fsm_connected: bool) -> dict[str, Any] | None:
        snap = self.snapshot(fsm_connected=fsm_connected)
        for item in snap['orders']:
            if item.get('order_id') == order_id:
                merged = dict(item)
                merged['cell_state'] = snap['cell_state']
                merged['fsm_state'] = snap['fsm_state']
                merged['packml_state'] = snap['packml_state']
                merged['joint_deg'] = snap['joint_deg']
                if order_id == snap['active_order_id']:
                    merged['completed_blocks'] = snap['completed_blocks']
                    merged['total_blocks'] = snap['total_blocks'] or merged.get('total_blocks', 0)
                    merged['current_step_order'] = snap['current_step_order']
                    merged['active_block_id'] = snap['active_block_id']
                    merged['substep'] = snap['substep']
                return merged
        if snap['active_order_id'] and order_id == snap['active_order_id']:
            return {
                'order_id': order_id,
                'status': snap['fsm_state'],
                'completed_blocks': snap['completed_blocks'],
                'total_blocks': snap['total_blocks'],
                'queue_position': 0,
                'current_step_order': snap['current_step_order'],
                'active_block_id': snap['active_block_id'],
                'substep': snap['substep'],
                'cell_state': snap['cell_state'],
                'fsm_state': snap['fsm_state'],
                'packml_state': snap['packml_state'],
                'joint_deg': snap['joint_deg'],
            }
        return None

    def wait_for_update(
        self,
        last_seq: int,
        timeout: float,
        *,
        fsm_connected_fn: Callable[[], bool],
    ) -> tuple[int, dict[str, Any] | None]:
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout=timeout)
            if self._seq == last_seq:
                return last_seq, None
            new_seq = self._seq
        return new_seq, self.snapshot(fsm_connected=fsm_connected_fn())

    def wake_all(self) -> None:
        with self._cond:
            self._cond.notify_all()


class StandaloneBridge:
    """In-memory backend for --standalone mode and unit tests without ROS 2."""

    def __init__(
        self,
        submit_fn: Callable[[dict[str, Any], str], dict[str, Any]] | None = None,
        *,
        geometry: SceneGeometry | None = None,
        demo: bool = False,
        demo_planner: Any = None,
        demo_speed: float = 1.0,
    ) -> None:
        self._cache = _PublicStateCache()
        self._submit_fn = submit_fn
        self._orders: list[dict[str, Any]] = []
        self._lock = threading.Lock()
        self.geometry = geometry or SceneGeometry()
        self.tracker = SceneTracker(self.geometry)
        self._demo = None
        if demo:
            from .demo import DemoAssembler

            self._demo = DemoAssembler(
                planner=demo_planner or AssemblyPlanner(),
                geometry=self.geometry,
                update_arbiter=lambda st, q, g: self._cache.update_arbiter(st, q, g),
                update_fsm=self._demo_update_fsm,
                set_steps=self._demo_set_steps,
                speed=demo_speed,
            )
        self._cache.update_arbiter('IDLE', [0.0, 0.0, 90.0, 0.0, 90.0, 0.0], 0.6)
        self._cache.update_fsm(
            fsm_state='IDLE',
            active_order_id='',
            current_step_order=0,
            completed_blocks=0,
            total_blocks=0,
            active_block_id='',
            substep='WAITING',
            placed_count=0,
            queued_count=0,
            orders=[],
        )

    @property
    def fsm_connected(self) -> bool:
        return True

    def submit_order(
        self,
        design: dict[str, Any] | list[dict[str, Any]],
        map_design_json: str,
        requester: str = 'client_web',
        timeout_sec: float = 10.0,
    ) -> dict[str, Any]:
        del requester, timeout_sec
        if self._submit_fn is not None:
            return self._submit_fn(design, map_design_json)
        blocks = design if isinstance(design, list) else list(design.get('blocks', []))
        order_id = f'ord-{uuid.uuid4().hex[:8]}'
        with self._lock:
            pos = len(self._orders)
            entry = {
                'order_id': order_id,
                'status': 'QUEUED',
                'completed_blocks': 0,
                'total_blocks': len(blocks),
                'queue_position': pos,
            }
            self._orders.append(entry)
            orders_copy = [dict(o) for o in self._orders]
        self._cache.update_fsm(
            fsm_state='QUEUED',
            active_order_id=orders_copy[0]['order_id'],
            current_step_order=0,
            completed_blocks=0,
            total_blocks=orders_copy[0]['total_blocks'],
            active_block_id='',
            substep='STANDALONE_QUEUED',
            placed_count=0,
            queued_count=len(orders_copy),
            orders=orders_copy,
        )
        if self._demo is not None:
            self._demo.enqueue(order_id, design)
        return {
            'ok': True,
            'http_equiv_code': 201,
            'order_id': order_id,
            'total_blocks': len(blocks),
            'message': 'Order accepted (standalone demo)' if self._demo else 'Order accepted (standalone mode)',
        }

    # ---- --demo 가짜 조립 콜백 -------------------------------------------
    def _demo_set_steps(self, order_id: str, steps: list[dict[str, Any]]) -> None:
        self.tracker.set_from_service(order_id, steps)
        self._cache.set_scene(self.tracker.scene())

    def _demo_update_fsm(self, *, holding_block: Any = None, **kw: Any) -> None:
        del holding_block
        oid = kw['active_order_id']
        with self._lock:
            for o in self._orders:
                if o['order_id'] == oid:
                    o['completed_blocks'] = int(kw['completed_blocks'])
                    o['status'] = 'DONE' if kw['fsm_state'] == 'WAITING_PICKUP' else 'RUNNING'
            if kw['fsm_state'] == 'WAITING_PICKUP':
                self._orders = [o for o in self._orders if o['order_id'] != oid]
            for i, o in enumerate(self._orders):
                o['queue_position'] = i
            orders_copy = [dict(o) for o in self._orders]
        self._cache.update_fsm(queued_count=len(orders_copy), orders=orders_copy, **kw)

    def get_scene(self) -> tuple[int, dict[str, Any]]:
        return self._cache.scene()

    def stop(self) -> None:
        if self._demo is not None:
            self._demo.stop()

    def get_public_snapshot(self) -> dict[str, Any]:
        return self._cache.snapshot(fsm_connected=self.fsm_connected)

    def get_order(self, order_id: str) -> dict[str, Any] | None:
        return self._cache.get_order(order_id, fsm_connected=self.fsm_connected)

    def wait_for_update(
        self, last_seq: int, timeout: float = 1.0
    ) -> tuple[int, dict[str, Any] | None]:
        return self._cache.wait_for_update(
            last_seq, timeout, fsm_connected_fn=lambda: self.fsm_connected
        )

    def wake_all(self) -> None:
        self._cache.wake_all()


try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from hyeopdong_interfaces.msg import ArbiterStatus, FsmStatus, StationConfig
    from hyeopdong_interfaces.srv import SubmitOrder

    try:  # 새 읽기 전용 서비스: 예전 빌드(인터페이스에 없음)에서도 client_web 은 계속 동작해야 한다.
        from hyeopdong_interfaces.srv import GetOrderSteps
    except ImportError:  # pragma: no cover - 오래된 hyeopdong_interfaces 빌드
        GetOrderSteps = None  # type: ignore[assignment,misc]

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - only when ROS 2 environment is absent
    _ROS_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]
    Context = Any  # type: ignore[assignment,misc]


class ClientRosBridge(Node):  # type: ignore[misc]
    """Least-privilege ROS 2 bridge.

    Creates ONLY:
      - ServiceClient `/cell/fsm/submit_order` (SubmitOrder)
      - ServiceClient `/cell/fsm/get_order_steps` (GetOrderSteps, 읽기 전용 — 관전 3D 블록)
      - Subscription `/cell/fsm/status` (FsmStatus, RELIABLE + TRANSIENT_LOCAL)
      - Subscription `/cell/arbiter/status` (ArbiterStatus, RELIABLE + TRANSIENT_LOCAL)
      - Subscription `/cell/station/config` (StationConfig, 읽기 전용 — 판 위치)

    Zero motion, transition, estop, or lease clients are created or imported.
    """

    def __init__(
        self,
        *,
        node_name: str = 'client_web_bridge',
        context: Context | None = None,
        submit_fn: Callable[[dict[str, Any], str], dict[str, Any]] | None = None,
        geometry: SceneGeometry | None = None,
        watch_store: str | Path | None = None,
    ) -> None:
        if not _ROS_AVAILABLE:
            raise RuntimeError('ROS 2 (rclpy / hyeopdong_interfaces) is not available')
        super().__init__(node_name, context=context)
        self._cache = _PublicStateCache()
        self._submit_fn = submit_fn
        self.geometry = geometry or SceneGeometry()
        self.tracker = SceneTracker(self.geometry, store_path=watch_store)
        self._steps_lock = threading.Lock()
        self._steps_key: tuple[Any, ...] | None = None
        self._steps_pending = False
        self._steps_dirty = False
        self._steps_sent_at = 0.0
        self._steps_future: Any = None
        # 서비스가 응답하지 않거나 실패하면 이 시각까지 대신 기록(fallback)으로 보여 준다.
        self._service_retry_at = 0.0
        self._last_fsm: dict[str, Any] = {}

        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Strictly ONLY these ROS 2 interfaces (주문 제출 1개 + 나머지는 전부 읽기 전용):
        self._submit_client = self.create_client(SubmitOrder, '/cell/fsm/submit_order')
        self._steps_client = (
            self.create_client(GetOrderSteps, '/cell/fsm/get_order_steps')
            if GetOrderSteps is not None
            else None
        )
        # FSM 은 단계를 한꺼번에 넘길 때가 있어(script 모드: PICKING→…→VERIFYING 이 한순간) 깊이 1 이면
        # 블록이 실린 메시지를 놓친다 → 받는 쪽 대기열을 넉넉히.
        fsm_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
        )
        self._fsm_sub = self.create_subscription(
            FsmStatus, '/cell/fsm/status', self._on_fsm_status, fsm_qos
        )
        self._arbiter_sub = self.create_subscription(
            ArbiterStatus, '/cell/arbiter/status', self._on_arbiter_status, status_qos
        )
        self._station_sub = self.create_subscription(
            StationConfig, '/cell/station/config', self._on_station_config, status_qos
        )
        # 응답 없는 서비스 호출을 정리하고, 다시 시도할 때를 놓치지 않게 1초마다 확인.
        self._scene_timer = self.create_timer(1.0, self._scene_tick)

    def _on_arbiter_status(self, msg: ArbiterStatus) -> None:
        # Read-only spectator fields ONLY: joint_deg[6], gripper_rad and packml_state.
        # Explicitly discard all lease tokens, owners, roles, pins, estop reasons, etc.
        self._cache.update_arbiter(
            packml_state=str(msg.packml_state),
            joint_deg=list(msg.joint_deg)[:6],
            gripper_rad=float(msg.gripper_rad),
        )

    def _on_station_config(self, msg: StationConfig) -> None:
        # 판 위치만 쓴다 (실제 셀 기준점과 화면을 맞춤). 다른 값은 화면에 내보내지 않는다.
        if self.geometry.apply_station_json(str(msg.station_yaml_json), float(msg.plate_top_z_mm)):
            self._steps_key = None
            self._refresh_scene()

    # ---- 3D 블록 목록 ---------------------------------------------------
    STEPS_TIMEOUT_S = 3.0      # 서비스 응답을 기다리는 최대 시간
    STEPS_RETRY_S = 10.0       # 실패 후 서비스를 다시 써 보기까지 시간

    def _use_service(self) -> bool:
        cli = self._steps_client
        return (
            cli is not None
            and time.monotonic() >= self._service_retry_at
            and cli.service_is_ready()
        )

    def _apply_fallback(self) -> None:
        f = self._last_fsm
        self.tracker.on_fsm_fallback(
            order_id=str(f.get('order_id', '')),
            completed_blocks=int(f.get('completed_blocks', 0)),
            holding_block_json=str(f.get('holding_block_json', '')),
            substep=str(f.get('substep', '')),
            step_order=int(f.get('current_step_order', 0)),
        )
        self._cache.set_scene(self.tracker.scene())

    def _service_failed(self) -> None:
        self._service_retry_at = time.monotonic() + self.STEPS_RETRY_S
        self._steps_key = None
        self._apply_fallback()

    def _scene_tick(self) -> None:
        with self._steps_lock:
            fut = self._steps_future
            stuck = (
                self._steps_pending
                and fut is not None
                and time.monotonic() - self._steps_sent_at > self.STEPS_TIMEOUT_S
            )
            if stuck:
                self._steps_pending = False
                self._steps_dirty = False
                self._steps_future = None
        if stuck:
            # 응답이 오지 않는 호출(네트워크·Discovery 문제 등)은 버리고 대신 기록으로 보여 준다.
            try:
                self._steps_client.remove_pending_request(fut)
            except Exception:
                pass
            self._service_failed()
            return
        if self._last_fsm and self._steps_key is None:
            self._refresh_scene()

    def _refresh_scene(self) -> None:
        f = self._last_fsm
        if not f:
            return
        use_service = self._use_service()
        # 대신 기록은 늘 해 둔다 (서비스가 될 때는 화면에 쓰지 않고 기록만).
        self.tracker.on_fsm_fallback(
            order_id=str(f['order_id']),
            completed_blocks=int(f['completed_blocks']),
            holding_block_json=str(f['holding_block_json']),
            substep=str(f['substep']),
            step_order=int(f['current_step_order']),
            apply=not use_service,
        )
        if not use_service:
            # 서비스가 없거나(메인 PC 가 새 빌드 전) 응답하지 않으면 진행 기록으로 대신 쌓는다.
            self._steps_key = None
            self._cache.set_scene(self.tracker.scene())
            return
        key = (
            f['order_id'], f['completed_blocks'], f['current_step_order'],
            f['fsm_state'], f['substep'], self.geometry.version,
        )
        if key == self._steps_key:
            return
        self._steps_key = key
        with self._steps_lock:
            if self._steps_pending:
                self._steps_dirty = True
                return
            self._steps_pending = True
            self._steps_sent_at = time.monotonic()
        req = GetOrderSteps.Request()
        req.order_id = str(f['order_id'])
        fut = self._steps_client.call_async(req)
        with self._steps_lock:
            self._steps_future = fut
        fut.add_done_callback(self._on_steps_done)

    def _on_steps_done(self, fut: Any) -> None:
        with self._steps_lock:
            if fut is not self._steps_future:
                return          # 이미 시간 초과로 버린 호출
            self._steps_future = None
        try:
            resp = fut.result()
        except Exception:
            resp = None
        if resp is not None and bool(resp.ok):
            self.tracker.set_from_steps_json(str(resp.order_id), str(resp.steps_json))
            self._cache.set_scene(self.tracker.scene())
        elif resp is not None and not str(self._last_fsm.get('order_id', '')):
            self.tracker.clear()
            self._cache.set_scene(self.tracker.scene())
        else:
            self._service_failed()
        with self._steps_lock:
            self._steps_pending = False
            again, self._steps_dirty = self._steps_dirty, False
        if again:
            self._steps_key = None
            self._refresh_scene()

    def get_scene(self) -> tuple[int, dict[str, Any]]:
        return self._cache.scene()

    def stop(self) -> None:
        return

    def _on_fsm_status(self, msg: FsmStatus) -> None:
        sanitized_orders = _parse_sanitized_orders(str(msg.orders_summary_json))
        self._cache.update_fsm(
            fsm_state=str(msg.fsm_state),
            active_order_id=str(msg.active_order_id),
            current_step_order=int(msg.current_step_order),
            completed_blocks=int(msg.completed_blocks),
            total_blocks=int(msg.total_blocks),
            active_block_id=str(msg.active_block_id),
            substep=str(msg.substep),
            placed_count=int(msg.placed_count),
            queued_count=int(msg.queued_count),
            orders=sanitized_orders,
        )
        self._last_fsm = {
            'order_id': str(msg.active_order_id),
            'completed_blocks': int(msg.completed_blocks),
            'current_step_order': int(msg.current_step_order),
            'fsm_state': str(msg.fsm_state),
            'substep': str(msg.substep),
            'holding_block_json': str(msg.holding_block_json),
        }
        self._refresh_scene()

    @property
    def fsm_connected(self) -> bool:
        if self._submit_fn is not None:
            return True
        return bool(self._submit_client.service_is_ready())

    def submit_order(
        self,
        design: dict[str, Any] | list[dict[str, Any]],
        map_design_json: str,
        requester: str = 'client_web',
        timeout_sec: float = 10.0,
    ) -> dict[str, Any]:
        if self._submit_fn is not None:
            return self._submit_fn(design, map_design_json)

        wait_sec = min(float(timeout_sec), 1.5)
        if not self._submit_client.wait_for_service(timeout_sec=wait_sec):
            raise FsmUnavailableError('FSM /cell/fsm/submit_order service unavailable')

        req = SubmitOrder.Request()
        req.map_design_json = map_design_json
        req.requester = requester

        done_evt = threading.Event()
        future = self._submit_client.call_async(req)
        future.add_done_callback(lambda _fut: done_evt.set())

        if not done_evt.wait(timeout=timeout_sec):
            raise FsmUnavailableError('FSM /cell/fsm/submit_order request timed out')

        exc = future.exception()
        if exc is not None:
            raise FsmUnavailableError(f'FSM /cell/fsm/submit_order failed: {exc}')

        resp = future.result()
        if resp is None:
            raise FsmUnavailableError('FSM /cell/fsm/submit_order returned empty response')

        return {
            'ok': bool(resp.ok),
            'http_equiv_code': int(resp.http_equiv_code),
            'order_id': str(resp.order_id),
            'total_blocks': int(resp.total_blocks),
            'message': str(resp.message),
        }

    def get_public_snapshot(self) -> dict[str, Any]:
        return self._cache.snapshot(fsm_connected=self.fsm_connected)

    def get_order(self, order_id: str) -> dict[str, Any] | None:
        return self._cache.get_order(order_id, fsm_connected=self.fsm_connected)

    def wait_for_update(
        self, last_seq: int, timeout: float = 1.0
    ) -> tuple[int, dict[str, Any] | None]:
        return self._cache.wait_for_update(
            last_seq, timeout, fsm_connected_fn=lambda: self.fsm_connected
        )

    def wake_all(self) -> None:
        self._cache.wake_all()


class ClientWebHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer holding shared bridge, planner, and shutdown event."""

    allow_reuse_address = True
    daemon_threads = True

    def handle_error(self, request: Any, client_address: Any) -> None:
        exc = sys.exc_info()[1]
        if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError, TimeoutError)):
            return
        super().handle_error(request, client_address)

    def __init__(
        self,
        server_address: tuple[str, int],
        *,
        bridge: ClientRosBridge | StandaloneBridge,
        planner: AssemblyPlanner | None = None,
        repo_root: Path | None = None,
        static_dir: Path | None = None,
        sse_heartbeat_sec: float = 5.0,
        robot_model: RobotModelProvider | None = None,
        design_root: Path | None = None,
    ) -> None:
        self.bridge = bridge
        self.planner = planner or AssemblyPlanner()
        self.repo_root = repo_root or _find_repo_root()
        self.design_root = design_root or (self.repo_root / 'db' / 'data')
        self.static_dir = static_dir or STATIC_DIR
        self.sse_heartbeat_sec = float(sse_heartbeat_sec)
        self.shutdown_event = threading.Event()
        self.robot_model = robot_model or RobotModelProvider()
        super().__init__(server_address, ClientWebRequestHandler)

    def shutdown(self) -> None:
        self.shutdown_event.set()
        self.bridge.wake_all()
        stop = getattr(self.bridge, 'stop', None)
        if callable(stop):
            stop()
        super().shutdown()


class ClientWebRequestHandler(BaseHTTPRequestHandler):
    """HTTP/SSE handler for block_world_game + ordering + spectator dashboard."""

    protocol_version = 'HTTP/1.1'
    server: ClientWebHTTPServer

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send_bytes(
        self,
        status: int,
        body: bytes,
        content_type: str,
        extra_headers: dict[str, str] | None = None,
    ) -> None:
        # Deliberately omit restrictive CSP (block_world_game loads Three.js from
        # cdn.jsdelivr.net via importmap, Google Fonts, and inline styles/scripts).
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Cache-Control', 'no-store')
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _send_json(
        self,
        status: int,
        data: dict[str, Any],
        extra_headers: dict[str, str] | None = None,
    ) -> None:
        body = json.dumps(data, ensure_ascii=False).encode('utf-8')
        self._send_bytes(status, body, 'application/json; charset=utf-8', extra_headers)

    def _read_json_body(self) -> tuple[Any | None, int | None, str | None]:
        raw_len = self.headers.get('Content-Length')
        if raw_len is not None:
            try:
                content_length = int(raw_len)
            except ValueError:
                return None, HTTPStatus.BAD_REQUEST, 'Invalid Content-Length header'
            if content_length < 0:
                return None, HTTPStatus.BAD_REQUEST, 'Negative Content-Length header'
            if content_length > MAX_BODY_BYTES:
                return None, HTTPStatus.REQUEST_ENTITY_TOO_LARGE, 'Payload exceeds 256 KB limit'
            raw = self.rfile.read(content_length)
        else:
            raw = self.rfile.read(MAX_BODY_BYTES + 1)
            if len(raw) > MAX_BODY_BYTES:
                return None, HTTPStatus.REQUEST_ENTITY_TOO_LARGE, 'Payload exceeds 256 KB limit'

        if len(raw) > MAX_BODY_BYTES:
            return None, HTTPStatus.REQUEST_ENTITY_TOO_LARGE, 'Payload exceeds 256 KB limit'
        if not raw:
            return None, HTTPStatus.BAD_REQUEST, 'Empty request body'
        try:
            parsed = json.loads(raw.decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            return None, HTTPStatus.BAD_REQUEST, 'Malformed JSON payload'
        return parsed, None, None

    def _serve_static(self, filename: str, content_type: str) -> None:
        path = self.server.static_dir / filename
        if not path.is_file():
            self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Asset not found'})
            return
        self._send_bytes(HTTPStatus.OK, path.read_bytes(), content_type)

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path

        if path == '/' or path == '/index.html':
            index_path = self.server.repo_root / 'block_world_game' / 'index.html'
            if not index_path.is_file():
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {'ok': False, 'error': 'block_world_game/index.html not found'},
                )
                return
            html = index_path.read_text(encoding='utf-8')
            injected = _inject_overlay_script(html)
            self._send_bytes(
                HTTPStatus.OK,
                injected.encode('utf-8'),
                'text/html; charset=utf-8',
            )
            return

        if path == '/order_overlay.js':
            self._serve_static('order_overlay.js', 'application/javascript; charset=utf-8')
            return

        if path in ('/watch', '/watch.html'):
            self._serve_static('watch.html', 'text/html; charset=utf-8')
            return

        if path == '/watch.js':
            self._serve_static('watch.js', 'application/javascript; charset=utf-8')
            return

        if path == '/watch3d.js':
            self._serve_static('watch3d.js', 'application/javascript; charset=utf-8')
            return

        if path in ('/vendor/three.module.min.js', '/vendor/OrbitControls.js'):
            self._serve_static(path.lstrip('/'), 'application/javascript; charset=utf-8')
            return

        # ---- 3D 관전용 (읽기 전용) ----
        if path == '/api/watch/robot':
            self._send_json(HTTPStatus.OK, {'ok': True, **self.server.robot_model.model()})
            return

        if path.startswith('/api/watch/mesh/'):
            try:
                idx = int(path[len('/api/watch/mesh/'):])
            except ValueError:
                idx = -1
            if 'gzip' in (self.headers.get('Accept-Encoding') or ''):
                data = self.server.robot_model.mesh_gzip(idx)
                extra = {'Content-Encoding': 'gzip'}
            else:
                data = self.server.robot_model.mesh(idx)
                extra = None
            if data is None:
                self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Mesh not found'})
                return
            self._send_bytes(HTTPStatus.OK, data, 'application/octet-stream', extra)
            return

        if path == '/api/watch/board':
            self._send_json(HTTPStatus.OK, {'ok': True, **self.server.bridge.geometry.board()})
            return

        if path == '/api/watch/scene':
            scene_seq, scene = self.server.bridge.get_scene()
            self._send_json(HTTPStatus.OK, {'ok': True, 'scene_seq': scene_seq, **scene})
            return

        if path == '/health':
            self._send_json(
                HTTPStatus.OK,
                {
                    'ok': True,
                    'fsm_connected': bool(self.server.bridge.fsm_connected),
                },
            )
            return

        if path == '/api/orders':
            snap = self.server.bridge.get_public_snapshot()
            self._send_json(HTTPStatus.OK, {'ok': True, **snap})
            return

        if path.startswith('/api/orders/'):
            order_id = unquote(path[len('/api/orders/'):]).strip('/')
            if not order_id or '/' in order_id:
                self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Order not found'})
                return
            order = self.server.bridge.get_order(order_id)
            if order is None:
                self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Order not found'})
                return
            self._send_json(HTTPStatus.OK, {'ok': True, 'order': order})
            return

        if path == '/api/watch/stream':
            self._handle_sse_stream()
            return

        self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Not found'})

    def _handle_sse_stream(self) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Connection', 'keep-alive')
        self.send_header('X-Accel-Buffering', 'no')
        self.end_headers()

        last_scene_seq = -1

        def _send_scene_if_changed() -> None:
            # 블록 목록은 바뀔 때만 'scene' 이벤트로 보낸다 (관절 각도 갱신마다 보내지 않음).
            nonlocal last_scene_seq
            scene_seq, scene = self.server.bridge.get_scene()
            if scene_seq == last_scene_seq:
                return
            last_scene_seq = scene_seq
            body = json.dumps({'scene_seq': scene_seq, **scene}, ensure_ascii=False)
            self.wfile.write(f"event: scene\ndata: {body}\n\n".encode('utf-8'))

        try:
            snap = self.server.bridge.get_public_snapshot()
            last_seq = int(snap.get('seq', 0))
            payload = f"event: snapshot\ndata: {json.dumps(snap, ensure_ascii=False)}\n\n"
            self.wfile.write(payload.encode('utf-8'))
            _send_scene_if_changed()
            self.wfile.flush()

            last_heartbeat = time.monotonic()
            while not self.server.shutdown_event.is_set():
                new_seq, updated = self.server.bridge.wait_for_update(
                    last_seq, timeout=min(0.5, self.server.sse_heartbeat_sec)
                )
                if self.server.shutdown_event.is_set():
                    break
                if updated is not None:
                    last_seq = new_seq
                    msg = f"event: snapshot\ndata: {json.dumps(updated, ensure_ascii=False)}\n\n"
                    self.wfile.write(msg.encode('utf-8'))
                    if int(updated.get('scene_seq', -1)) != last_scene_seq:
                        _send_scene_if_changed()
                    self.wfile.flush()
                    last_heartbeat = time.monotonic()
                elif time.monotonic() - last_heartbeat >= self.server.sse_heartbeat_sec:
                    self.wfile.write(b': keepalive\n\n')
                    self.wfile.flush()
                    last_heartbeat = time.monotonic()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def _handle_save_design(self, payload: Any) -> None:
        if not isinstance(payload, dict) or 'game_json' not in payload:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {'ok': False, 'error': '요청 형식 오류: game_json 필드가 필요합니다'},
            )
            return
        gj = payload['game_json']
        if not isinstance(gj, str):
            gj = json.dumps(gj, ensure_ascii=False)

        db_dir = self.server.repo_root / 'db'
        tools_dir = db_dir / 'tools'
        if not (tools_dir / 'design_server.py').is_file():
            self._send_json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {'ok': False, 'error': '도면 DB 모듈(db/tools/design_server.py)을 찾을 수 없습니다'},
            )
            return

        for p in (str(db_dir), str(tools_dir)):
            if p not in sys.path:
                sys.path.insert(0, p)
        try:
            import design_server as _design_server  # type: ignore[import-not-found]
            res = _design_server.save_to_folder(
                self.server.design_root,
                gj,
                payload.get('filename'),
                payload.get('name'),
            )
        except Exception as exc:  # noqa: BLE001
            self._send_json(
                HTTPStatus.INTERNAL_SERVER_ERROR,
                {'ok': False, 'error': f'저장 실패: {exc}'},
            )
            return

        if res.get('ok'):
            self._send_json(HTTPStatus.CREATED, res)
        else:
            self._send_json(HTTPStatus.UNPROCESSABLE_ENTITY, res)

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path not in ('/api/plan/check', '/api/orders', '/api/designs'):
            self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Not found'})
            return

        payload, err_code, err_msg = self._read_json_body()
        if err_code is not None:
            extra = None
            if err_code == HTTPStatus.REQUEST_ENTITY_TOO_LARGE:
                self.close_connection = True
                extra = {'Connection': 'close'}
            self._send_json(err_code, {'ok': False, 'error': err_msg}, extra_headers=extra)
            return

        if path == '/api/designs':
            self._handle_save_design(payload)
            return

        try:
            design = _extract_design_payload(payload)
            plan = self.server.planner.plan(design)
        except (ValueError, KeyError, TypeError) as exc:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {'ok': False, 'error': f'Invalid block design: {exc}'},
            )
            return

        if path == '/api/plan/check':
            self._send_json(
                HTTPStatus.OK,
                {
                    'ok': True,
                    'robot_ready': bool(plan['robot_ready']),
                    'total_blocks': len(plan['blocks']),
                    'violations': plan['violations'],
                    'ungrippable': plan['ungrippable'],
                },
            )
            return

        # POST /api/orders
        total_blocks = len(plan['blocks'])
        if total_blocks == 0:
            self._send_json(
                HTTPStatus.UNPROCESSABLE_ENTITY,
                {
                    'ok': False,
                    'error': 'Design contains no blocks',
                    'robot_ready': False,
                    'total_blocks': 0,
                    'violations': [],
                    'ungrippable': [],
                },
            )
            return

        if not plan['robot_ready']:
            self._send_json(
                HTTPStatus.UNPROCESSABLE_ENTITY,
                {
                    'ok': False,
                    'error': 'Design failed server-side assembly check',
                    'robot_ready': False,
                    'total_blocks': total_blocks,
                    'violations': plan['violations'],
                    'ungrippable': plan['ungrippable'],
                },
            )
            return

        map_design_json = json.dumps(design, ensure_ascii=False)
        try:
            res = self.server.bridge.submit_order(
                design, map_design_json, requester='client_web'
            )
        except FsmUnavailableError as exc:
            self._send_json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {'ok': False, 'error': str(exc)},
            )
            return

        if not res.get('ok', False):
            raw_code = int(res.get('http_equiv_code', HTTPStatus.UNPROCESSABLE_ENTITY))
            status_code = raw_code if 400 <= raw_code <= 599 else HTTPStatus.UNPROCESSABLE_ENTITY
            self._send_json(
                status_code,
                {
                    'ok': False,
                    'order_id': str(res.get('order_id', '')),
                    'message': str(res.get('message', 'Order rejected by FSM')),
                },
            )
            return

        self._send_json(
            HTTPStatus.CREATED,
            {
                'ok': True,
                'order_id': str(res.get('order_id', '')),
                'total_blocks': int(res.get('total_blocks', total_blocks)),
                'message': str(res.get('message', 'Order submitted')),
            },
        )


def create_server(
    host: str = DEFAULT_HOST,
    port: int = DEFAULT_PORT,
    *,
    bridge: ClientRosBridge | StandaloneBridge | None = None,
    standalone: bool = False,
    submit_fn: Callable[[dict[str, Any], str], dict[str, Any]] | None = None,
    repo_root: Path | None = None,
    sse_heartbeat_sec: float = 5.0,
    planner: Any = None,
    robot_model: RobotModelProvider | None = None,
    design_root: Path | None = None,
) -> ClientWebHTTPServer:
    """Create a configured ClientWebHTTPServer instance."""
    if bridge is None:
        if standalone or not _ROS_AVAILABLE:
            bridge = StandaloneBridge(submit_fn=submit_fn)
        else:
            bridge = ClientRosBridge(submit_fn=submit_fn)
    return ClientWebHTTPServer(
        (host, port),
        bridge=bridge,
        planner=planner,
        repo_root=repo_root,
        sse_heartbeat_sec=sse_heartbeat_sec,
        robot_model=robot_model,
        design_root=design_root,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description='Least-privilege client web server for block ordering and spectating.'
    )
    parser.add_argument('--host', default=DEFAULT_HOST, help=f'Bind host (default {DEFAULT_HOST})')
    parser.add_argument(
        '--port', type=int, default=DEFAULT_PORT, help=f'Bind port (default {DEFAULT_PORT})'
    )
    parser.add_argument(
        '--standalone',
        action='store_true',
        help='Run without ROS 2 using an in-memory order queue',
    )
    parser.add_argument(
        '--planner',
        choices=['team', 'script'],
        default='team',
        help='team: assembly_planner (기본) / script: block_world_game 규칙·드라이런 (block_fsm_node --skills script 와 같이)',
    )
    parser.add_argument(
        '--demo',
        action='store_true',
        help='--standalone 과 함께: 주문하면 가짜 로봇이 블록을 쌓는 모습을 /watch 3D 로 보여 줌 (로봇 통신 없음)',
    )
    parser.add_argument('--demo-speed', type=float, default=1.0, help='--demo 진행 속도 배율 (기본 1.0)')
    args, _unknown = parser.parse_known_args(argv)
    planner = None
    if args.planner == 'script':
        from block_control.script_skills import ScriptPlanner
        planner = ScriptPlanner()

    ros_executor = None
    ros_thread = None
    ros_ctx = None
    bridge: ClientRosBridge | StandaloneBridge

    if args.demo and not args.standalone:
        parser.error('--demo 는 --standalone 과 함께만 쓸 수 있어요 (실제 셀에 가짜 값을 섞지 않음)')
    if args.standalone:
        bridge = StandaloneBridge(demo=args.demo, demo_planner=planner, demo_speed=args.demo_speed)
    else:
        if not _ROS_AVAILABLE:
            raise RuntimeError('ROS 2 packages unavailable; pass --standalone to run without ROS 2')
        ros_ctx = Context()
        rclpy.init(args=argv, context=ros_ctx)
        bridge = ClientRosBridge(
            context=ros_ctx,
            # 서버를 다시 켜도 그 전에 본 블록을 이어서 보여 주는 기록 (포트마다 따로)
            watch_store=Path.home() / '.local' / 'share' / 'hyeopdong1' / f'client_web_watch_{args.port}.json',
        )
        ros_executor = SingleThreadedExecutor(context=ros_ctx)
        ros_executor.add_node(bridge)
        ros_thread = threading.Thread(
            target=ros_executor.spin, name='client_web_ros_spin', daemon=True
        )
        ros_thread.start()

    server = create_server(args.host, args.port, bridge=bridge, planner=planner)
    stop_ev = threading.Event()

    def _on_sig(*_a: Any) -> None:
        stop_ev.set()

    import signal as _signal
    _signal.signal(_signal.SIGINT, _on_sig)
    _signal.signal(_signal.SIGTERM, _on_sig)

    http_thread = threading.Thread(
        target=server.serve_forever, name='client_web_http', daemon=True
    )
    http_thread.start()
    try:
        print(
            f'[client_web] Serving on http://{args.host}:{args.port} '
            f'(mode={("standalone+demo" if args.demo else "standalone") if args.standalone else "ros2"})',
            flush=True,
        )
        while not stop_ev.is_set():
            stop_ev.wait(timeout=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        if ros_executor is not None:
            ros_executor.shutdown()
        if isinstance(bridge, ClientRosBridge):
            bridge.destroy_node()
        if ros_ctx is not None:
            rclpy.try_shutdown(context=ros_ctx)
        if ros_thread is not None:
            ros_thread.join(timeout=2.0)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
