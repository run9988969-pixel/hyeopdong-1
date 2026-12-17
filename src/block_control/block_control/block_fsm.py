"""11-상태 조립 공정 FSM (BlockFSM).

상태:
  IDLE, PLANNING, PICKING, REGRASPING, PLACING, VERIFYING,
  PAUSED_REFILL, PAUSED_VERIFY, WAITING_PICKUP, DONE, ABORTED

핵심 불변식:
  - submit_order: <= 256 KB, 큐 < 20, 서버측 planner.plan() 실행, QUEUED 저장 (자동 시작 금지).
  - start_order: WAITING_PICKUP/비-IDLE/미해결 중단 단계 존재 시 409 거부 (unresolved > 0이면 db_synced=True 절대 보고 금지).
  - START_AUTO 실패 시 즉시 AUTO Lease 반납 후 IDLE 복귀.
  - REFILL / VERIFY_FAIL 시 Arbiter HOLD + AUTO Lease 임시 반납 + PAUSED_REFILL / PAUSED_VERIFY.
  - 전체 완료 시 DONE -> FINISH -> AUTO Lease 반납 -> WAITING_PICKUP (placed_blocks 유지) -> confirm_pickup()으로만 IDLE 복귀.
  - 5 Hz 감시 스레드(poll_once): Arbiter ABORTED 감지 즉시 활성 단계 UNKNOWN_INTERRUPTED + sync_reporter(False, False, interrupted).
"""
import copy
import json
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
import urllib.request

from .gateway_skills import GatewayAdapter, GatewaySkills
from .skills import ABORT, REFILL, VERIFY_FAIL, AssemblySkills
from .state_db import StateDB
from .station_loader import StationLoader

IDLE = 'IDLE'
PLANNING = 'PLANNING'
PICKING = 'PICKING'
REGRASPING = 'REGRASPING'
PLACING = 'PLACING'
VERIFYING = 'VERIFYING'
PAUSED_REFILL = 'PAUSED_REFILL'
PAUSED_VERIFY = 'PAUSED_VERIFY'
WAITING_PICKUP = 'WAITING_PICKUP'
DONE = 'DONE'
ABORTED = 'ABORTED'

ALL_STATES = (
    IDLE, PLANNING, PICKING, REGRASPING, PLACING, VERIFYING,
    PAUSED_REFILL, PAUSED_VERIFY, WAITING_PICKUP, DONE, ABORTED,
)
ACTIVE_STATES = frozenset({PLANNING, PICKING, REGRASPING, PLACING, VERIFYING})

MAX_ORDER_PAYLOAD_BYTES = 256 * 1024
MAX_QUEUED_ORDERS = 20


def _make_default_sync_reporter(gateway: Any, arbiter_url: Optional[str] = None) -> Callable[[bool, bool, Optional[dict]], None]:
    def _report(db_synced: bool, scene_synced: bool, interrupted_block: Optional[dict]) -> None:
        raw_gw = gateway.gw if isinstance(gateway, GatewayAdapter) else gateway
        if raw_gw is not None and hasattr(raw_gw, 'packml') and hasattr(raw_gw.packml, 'update_sync_status'):
            raw_gw.packml.update_sync_status(
                db_synced=bool(db_synced),
                scene_synced=bool(scene_synced),
                interrupted_block=interrupted_block,
            )
            return
        if arbiter_url:
            url = str(arbiter_url).rstrip('/') + '/internal/sync_status'
            payload = json.dumps({
                'db_synced': bool(db_synced),
                'scene_synced': bool(scene_synced),
                'interrupted_block': interrupted_block,
            }, ensure_ascii=False).encode('utf-8')
            req = urllib.request.Request(
                url, data=payload, headers={'Content-Type': 'application/json'}, method='POST',
            )
            try:
                with urllib.request.urlopen(req, timeout=2.0):
                    pass
            except Exception:
                pass
    return _report


class BlockFSM:
    """11-상태 조립 공정 FSM (스레드 안전 · 5 Hz Arbiter 감시 · SQLite WAL 연동)."""

    def __init__(
        self,
        state_db: StateDB,
        *,
        planner: Any = None,
        gateway: Any = None,
        skills_factory: Optional[Callable[[StationLoader, Callable[[], Dict[str, Any]]], AssemblySkills]] = None,
        sync_reporter: Optional[Callable[[bool, bool, Optional[dict]], None]] = None,
        state_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        station_loader: Optional[StationLoader] = None,
        arbiter_url: Optional[str] = None,
        owner: str = 'block_fsm',
        poll_hz: float = 5.0,
        on_progress: Optional[Callable[[Dict[str, Any]], None]] = None,
    ):
        self.state_db = state_db
        self._planner = planner
        self.owner = str(owner)
        self.poll_hz = max(0.5, float(poll_hz))
        self.station_loader = station_loader if station_loader is not None else StationLoader()
        self._state_provider = state_provider
        self._on_progress = on_progress
        self.gateway: Optional[GatewayAdapter] = None
        if gateway is not None:
            self.gateway = (
                gateway
                if isinstance(gateway, GatewayAdapter)
                else GatewayAdapter(gateway, owner=self.owner, caller='auto', state_provider=self._get_cached_or_live_state)
            )
        self._skills_factory = skills_factory
        self._sync_reporter = sync_reporter or _make_default_sync_reporter(gateway, arbiter_url=arbiter_url)

        self._lock = threading.RLock()
        self._cache_lock = threading.Lock()
        self._stop_watcher = threading.Event()
        self._stop_worker = threading.Event()
        # v3 B7: 협조적 일시정지 요청 플래그 — 파지/배치 구간 중 설정되면
        # 워커가 현재 블록 완료(스텝 COMPLETED) 후 블록 경계에서 일시정지 진입.
        self._pause_requested = threading.Event()
        self._watcher_thread: Optional[threading.Thread] = None
        self._worker_thread: Optional[threading.Thread] = None

        self.state: str = IDLE
        self.active_order_id: Optional[str] = None
        self.active_step: Optional[Dict[str, Any]] = None
        self.placed_blocks: List[Dict[str, Any]] = []
        self.alert: Optional[str] = None
        self.state_history: List[str] = [IDLE]
        self.cached_state: Dict[str, Any] = {
            'q': None,
            'system': 'virtual',
            'gripper_rad': None,
            'gripper_fresh': False,
            'packml_state': 'IDLE',
            'safe_home_ok': True,
        }

        # 기동 시 SQLite WAL 크래시 복구
        self.state_db.recover_on_startup()
        interrupted = self.state_db.get_interrupted_steps()
        if interrupted:
            self._set_state(ABORTED, alert='미해결 중단 단계 존재 (재기동 복구 필요)')
            self._report_sync(False, False, interrupted[0])

    # ---- 내부 헬퍼 ----------------------------------------------------------
    def _get_planner(self):
        if self._planner is None:
            from assembly_planner import AssemblyPlanner
            self._planner = AssemblyPlanner()
        return self._planner

    def _notify_progress(self) -> None:
        cb = self._on_progress
        if cb is None:
            return
        try:
            cb(self.status())
        except Exception:
            pass

    def _set_state(self, new_state: str, alert: Optional[str] = None) -> None:
        with self._lock:
            self.state = new_state
            self.alert = alert
            if not self.state_history or self.state_history[-1] != new_state:
                self.state_history.append(new_state)
        self._notify_progress()

    def _report_sync(self, db_synced: bool, scene_synced: bool, interrupted_block: Optional[dict]) -> None:
        # 불변식: 미해결 중단 단계가 남아 있으면 db_synced=True 절대 보고 금지
        if db_synced and self.state_db.unresolved_interrupted_count() > 0:
            return
        try:
            self._sync_reporter(bool(db_synced), bool(scene_synced), interrupted_block)
        except Exception:
            pass

    def _get_cached_or_live_state(self) -> Dict[str, Any]:
        with self._cache_lock:
            return dict(self.cached_state)

    def _make_skills(self) -> AssemblySkills:
        if self._skills_factory is not None:
            return self._skills_factory(self.station_loader, self._get_cached_or_live_state)
        return GatewaySkills(
            self.station_loader,
            state_provider=self._get_cached_or_live_state,
        )

    def _acquire_and_start_arbiter(self, *, prefer_resume: bool = False) -> Tuple[bool, int, str]:
        if self.gateway is None:
            return True, 200, 'OK'

        # v3 B6-3 (타 주문 시작 분기): HELD 상태에서 동일 일시정지 주문 재개가 아니면
        # STOP_AUTO → IDLE 선행 후 START_AUTO (START_AUTO는 IDLE에서만 허용).
        # STOP_AUTO가 보유 AUTO lease도 반납하므로 lease 획득 전에 실행해야 한다.
        st0 = self.gateway.status()
        pstate0 = str(st0.get('packml_state') or 'IDLE').upper()
        if pstate0 == 'HELD' and not prefer_resume:
            res_stop = self.gateway.transition(command='STOP_AUTO', reason='order_switch', owner=self.owner)
            if not res_stop.ok:
                return False, 423, f'STOP_AUTO 거부: {res_stop.message}'

        lease = self.gateway.acquire_auto_lease(owner=self.owner)
        if not lease.ok:
            return False, 423, f'AUTO Lease 획득 실패: {lease.message}'

        st = self.gateway.status()
        pstate = str(st.get('packml_state') or 'IDLE').upper()
        if pstate == 'EXECUTE':
            return True, 200, 'OK'

        cmd = 'RESUME' if (prefer_resume and pstate == 'HELD') else 'START_AUTO'
        res = self.gateway.transition(command=cmd, owner=self.owner)
        if not res.ok:
            # 실패 시 즉시 AUTO Lease 반납 (안전 불변식)
            self.gateway.release_auto_lease(owner=self.owner)
            code = int(res.data.get('http_code', 409)) if isinstance(res.data, dict) else 409
            return False, code, f'{cmd} 거부: {res.message}'
        return True, 200, 'OK'

    def _release_lease_safely(self) -> None:
        if self.gateway is not None:
            try:
                self.gateway.release_auto_lease(owner=self.owner)
            except Exception:
                pass

    def _stop_auto_if_no_paused(self) -> None:
        """v3 B6-2: PAUSED 주문 취소/삭제 후 남은 일시정지 주문이 없으면 HELD → IDLE (STOP_AUTO).

        재개할 주문이 없는데 PackML이 HELD에 영구 정체되는 데드락을 방지한다.
        best-effort — 실패 시 HELD 유지 (작업자는 주문 재개/취소 또는 HELD 탈출 수단으로 처리 가능).
        """
        if self.gateway is None:
            return
        try:
            if self.state_db.list_orders(status='PAUSED', limit=1):
                return  # 일시정지 주문 잔존 — HELD 유지 (재개 가능)
            st = self.gateway.status()
            if str(st.get('packml_state') or '').upper() != 'HELD':
                return
            self.gateway.transition(command='STOP_AUTO', reason='paused_order_removed', owner=self.owner)
        except Exception:
            pass

    # ---- 5 Hz 감시 스레드 ---------------------------------------------------
    def poll_once(self) -> Dict[str, Any]:
        raw: Dict[str, Any] = {}
        try:
            if self._state_provider is not None:
                got = self._state_provider()
                if isinstance(got, dict):
                    raw = got
            elif self.gateway is not None:
                raw = self.gateway.status()
        except Exception:
            raw = {}

        with self._cache_lock:
            for k in ('q', 'system', 'gripper_rad', 'gripper_fresh', 'packml_state', 'safe_home_ok'):
                if k in raw:
                    self.cached_state[k] = raw[k]
            # 추가 필드(pose 등)도 보존
            for k, v in raw.items():
                if k not in self.cached_state:
                    self.cached_state[k] = v
            pstate = str(self.cached_state.get('packml_state') or '').upper()

        with self._lock:
            active_now = self.state in ACTIVE_STATES
            oid = self.active_order_id

        if pstate == 'ABORTED' and active_now:
            self._handle_external_abort(oid, reason='Arbiter ABORTED 감지')

        return self._get_cached_or_live_state()

    def _handle_external_abort(self, order_id: Optional[str], reason: str) -> None:
        self._stop_worker.set()
        interrupted = self.state_db.mark_active_interrupted(order_id=order_id, reason=reason)
        if order_id is not None:
            order = self.state_db.get_order(order_id)
            if order is not None and order['status'] == 'RUNNING':
                self.state_db.set_order_status(order_id, 'ABORTED', last_error=reason)
        first = interrupted[0] if interrupted else None
        self._set_state(ABORTED, alert=reason)
        self._report_sync(False, False, first)

    def start_watcher(self) -> None:
        if self._watcher_thread is not None and self._watcher_thread.is_alive():
            return
        self._stop_watcher.clear()

        def _loop():
            period = 1.0 / self.poll_hz
            while not self._stop_watcher.is_set():
                t0 = time.monotonic()
                try:
                    self.poll_once()
                except Exception:
                    pass
                self._stop_watcher.wait(max(0.0, period - (time.monotonic() - t0)))

        self._watcher_thread = threading.Thread(target=_loop, daemon=True)
        self._watcher_thread.start()

    def stop_watcher(self) -> None:
        self._stop_watcher.set()
        self._stop_worker.set()
        if self._watcher_thread is not None:
            self._watcher_thread.join(timeout=1.0)
        if self._worker_thread is not None:
            self._worker_thread.join(timeout=2.0)

    def wait_worker(self, timeout: float = 5.0) -> None:
        th = self._worker_thread
        if th is not None and th.is_alive():
            th.join(timeout=timeout)

    # ---- 공개 API -----------------------------------------------------------
    def status(self) -> Dict[str, Any]:
        with self._cache_lock:
            cached_copy = copy.deepcopy(self.cached_state)
        with self._lock:
            interrupted = self.state_db.get_interrupted_steps()
            return {
                'fsm_state': self.state,
                'active_order_id': self.active_order_id,
                'active_step': copy.deepcopy(self.active_step),
                'placed_count': len(self.placed_blocks),
                'placed_ids': [b.get('id') for b in self.placed_blocks],
                'alert': self.alert,
                'queued_count': self.state_db.queued_count(),
                'unresolved_interrupted_count': len(interrupted),
                'interrupted_steps': interrupted,
                'cached_state': cached_copy,
            }

    def submit_order(self, map_design: Any) -> Tuple[bool, int, Dict[str, Any]]:
        if not isinstance(map_design, dict):
            return False, 400, {'ok': False, 'error': 'map_design은 JSON 객체여야 합니다'}

        raw_bytes = json.dumps(map_design, ensure_ascii=False).encode('utf-8')
        if len(raw_bytes) > MAX_ORDER_PAYLOAD_BYTES:
            return False, 413, {'ok': False, 'error': f'주문 페이로드가 256 KB 한도를 초과합니다 ({len(raw_bytes)} bytes)'}

        if self.state_db.queued_count() >= MAX_QUEUED_ORDERS:
            return False, 429, {'ok': False, 'error': f'대기 큐가 가득 찼습니다 (최대 {MAX_QUEUED_ORDERS}건)'}

        try:
            plan = self._get_planner().plan(map_design)
        except Exception as e:
            return False, 422, {'ok': False, 'error': f'조립 계획 생성 실패: {e}'}

        if not isinstance(plan, dict) or not plan.get('robot_ready'):
            return False, 422, {
                'ok': False,
                'error': '로봇 조립 불가 도면입니다 (robot_ready=False)',
                'violations': (plan or {}).get('violations', []) if isinstance(plan, dict) else [],
                'ungrippable': (plan or {}).get('ungrippable', []) if isinstance(plan, dict) else [],
            }

        order = self.state_db.create_order(map_design, plan)
        return True, 201, {'ok': True, 'order': order}

    def start_order(self, order_id: Optional[str] = None, *, blocking: bool = False) -> Tuple[bool, int, Dict[str, Any]]:
        with self._lock:
            if self.state == WAITING_PICKUP:
                return False, 409, {'ok': False, 'error': '완성품 수거 대기(WAITING_PICKUP) 중입니다 — confirm_pickup 먼저 호출하세요'}
            if self.state != IDLE:
                return False, 409, {'ok': False, 'error': f'IDLE 상태에서만 시작할 수 있습니다 (현재: {self.state})'}
            if self.state_db.unresolved_interrupted_count() > 0:
                return False, 409, {'ok': False, 'error': '미해결 중단 단계(UNKNOWN_INTERRUPTED)가 남아 있습니다 — brick_decision으로 먼저 해결하세요'}

            target_order = None
            if order_id is not None:
                target_order = self.state_db.get_order(order_id)
                if target_order is None:
                    return False, 404, {'ok': False, 'error': f'주문을 찾을 수 없습니다: {order_id}'}
                if target_order['status'] not in ('QUEUED', 'PAUSED'):
                    return False, 409, {'ok': False, 'error': f"시작할 수 없는 주문 상태입니다: {target_order['status']}"}
            else:
                paused = self.state_db.list_orders(status='PAUSED', limit=1)
                queued = self.state_db.list_orders(status='QUEUED', limit=1)
                cand = paused[0] if paused else (queued[0] if queued else None)
                if cand is None:
                    return False, 404, {'ok': False, 'error': '실행할 대기/일시정지 주문이 없습니다'}
                target_order = self.state_db.get_order(cand['order_id'])

            oid = target_order['order_id']  # type: ignore[index]
            prefer_resume = (target_order['status'] == 'PAUSED')  # type: ignore[index]
            # 네트워크/ROS 아비터 호출 중 self._lock 점유 금지 (데드락 방지) — 상태만 먼저 예약
            self.state = PLANNING
            self.alert = None

        self.station_loader.reload_if_changed()
        # 미해결 중단 단계 == 0 이 검증되었으므로 동기화 완료 보고
        self._report_sync(True, True, None)

        ok_arb, code_arb, msg_arb = self._acquire_and_start_arbiter(prefer_resume=prefer_resume)
        if not ok_arb:
            self._set_state(IDLE, alert=msg_arb)
            return False, code_arb, {'ok': False, 'error': msg_arb}

        with self._lock:
            self.active_order_id = oid
            self.placed_blocks = self.state_db.get_placed_blocks(oid)
            self.state_db.set_order_status(oid, 'RUNNING')
            self._set_state(PLANNING)
            self._stop_worker.clear()
            # v3 B7: stale 협조 일시정지 플래그 정리 (이전 실행에서 잔존 가능)
            self._pause_requested.clear()

        if blocking:
            self._run_order(oid)
        else:
            self._worker_thread = threading.Thread(target=self._run_order, args=(oid,), daemon=True)
            self._worker_thread.start()

        return True, 200, {'ok': True, 'order_id': oid, 'fsm_state': self.state}

    def pause_order(self, *, cooperative: bool = True, cancel_motion=None) -> Tuple[bool, int, Dict[str, Any]]:
        with self._lock:
            if self.state not in ACTIVE_STATES:
                return False, 409, {'ok': False, 'error': f'실행 중인 공정이 없습니다 (현재: {self.state})'}
            # v3 B7 (협조적 블록 경계 정지): 파지·배치 구간(PICKING/REGRASPING/PLACING) 중에는
            # 즉시 정지하지 않고 pause_requested를 설정해 현재 블록 완료(빈 그리퍼 + 안전 배치)
            # 후 일시정지 진입시킨다. 즉시 정지가 필요하면 상단 1클릭 E-STOP(별도 메커니즘) 사용.
            # VERIFYING/PLANNING은 즉시 일시정지(기존 동작 유지).
            # 불변식: _stop_worker가 이미 설정됨(abort/cancel/shutdown)으면 협조를 무시하고
            # 즉시 정지 — 안전 우선. cooperative=False는 lifecycle halt 등 명시적 즉시 정지용.
            if cooperative and not self._stop_worker.is_set() and self.state in (PICKING, REGRASPING, PLACING):
                self._pause_requested.set()
                return True, 202, {
                    'ok': True,
                    'cooperative': True,
                    'fsm_state': self.state,
                    'message': '현재 블록 완료 후 일시정지 예정 (즉시 정지는 상단 E-STOP)',
                }
            oid = self.active_order_id
            step = self.active_step
            pause_state = self.state
            self._stop_worker.set()

        # v3 B7 결함수정(결함 2-b): 즉시 경로에서 join 전에 모션을 먼저 취소한다.
        # 워커는 모션 phase 중 _stop_worker를 검사하지 않고(루프 상단만 검사) 취소하지 않으면
        # join이 모션 길이만큼(최대 2초) 블로킹된다. 협조 경로는 위에서 조기 return하므로
        # 여기는 즉시 경로에서만 도달한다. cancel_motion은 선택 인자(lifecycle halt 등
        # cooperative=False 호출부는 None — 기존 동작 불변).
        if cancel_motion is not None:
            try:
                cancel_motion()
            except Exception:
                pass

        if self._worker_thread is not None and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=2.0)

        if self.gateway is not None:
            self.gateway.transition(command='HOLD', reason='operator_pause', owner=self.owner)
            self._release_lease_safely()

        if oid is not None:
            if step is not None:
                # v3 B7 결함수정(결함 2-a): VERIFYING 중에는 블록이 이미 배치되어 있으므로
                # substep을 IDLE로 리셋하면 재개 시 pick→transport→place가 재실행되어
                # 이미 놓인 블록 위에 재배치(2중 배치) 위험이 있다. VERIFYING substep을
                # 유지해 resume_verify_only 설계와 정합화(재개 시 verify만 재실행).
                # PLANNING 등 미배치 상태는 기존대로 IDLE.
                pause_substep = 'VERIFYING' if pause_state == VERIFYING else 'IDLE'
                self.state_db.reset_step_for_pause(oid, int(step['step_order']), substep=pause_substep, reason='operator_pause')
            else:
                self.state_db.set_order_status(oid, 'PAUSED', last_error='operator_pause')

        with self._lock:
            self.active_order_id = None
            self.active_step = None
        self._set_state(IDLE, alert='작업자 일시정지')
        return True, 200, {'ok': True, 'fsm_state': self.state}

    def _cooperative_pause(self, order_id: str) -> None:
        """v3 B7: 협조 정지(현재 블록 완료) 후 일시정지 진입 — packml HELD + 주문 PAUSED + FSM IDLE.

        워커 스레드가 블록 경계(스텝 COMPLETED + placed_blocks 반영)에서 호출한다.
        현재 스텝은 리셋되지 않고 COMPLETED 유지 — 재개는 기존 작업자 일시정지와 동일한
        경로(start_order → PAUSED 주문 → 아비터 RESUME)이며 수습 작업 없이 다음 블록으로 진행.
        """
        if self.gateway is not None:
            self.gateway.transition(command='HOLD', reason='operator_pause', owner=self.owner)
            self._release_lease_safely()
        self.state_db.set_order_status(order_id, 'PAUSED', last_error='operator_pause')
        with self._lock:
            self.active_order_id = None
            self.active_step = None
        self._set_state(IDLE, alert='작업자 일시정지 (현재 블록 완료 후)')

    def resume_order(self, order_id: Optional[str] = None, *, blocking: bool = False) -> Tuple[bool, int, Dict[str, Any]]:
        with self._lock:
            if self.state == IDLE:
                need_start = True
            else:
                need_start = False
                if self.state not in (PAUSED_REFILL, PAUSED_VERIFY):
                    return False, 409, {'ok': False, 'error': f'재개할 수 없는 상태입니다: {self.state}'}
                oid = order_id or self.active_order_id
                if oid is None:
                    return False, 404, {'ok': False, 'error': '재개할 주문 ID가 없습니다'}
                if self.state_db.unresolved_interrupted_count() > 0:
                    return False, 409, {'ok': False, 'error': '미해결 중단 단계가 남아 있습니다'}
                prev_state = self.state
                self.state = PLANNING
                self.alert = None

        if need_start:
            return self.start_order(order_id=order_id, blocking=blocking)

        # 네트워크/ROS 아비터 호출은 self._lock 밖에서 수행 (Executor 데드락 방지)
        ok_arb, code_arb, msg_arb = self._acquire_and_start_arbiter(prefer_resume=True)
        if not ok_arb:
            self._set_state(prev_state, alert=msg_arb)
            return False, code_arb, {'ok': False, 'error': msg_arb}

        with self._lock:
            self.state_db.set_order_status(oid, 'RUNNING')
            self._set_state(PLANNING)
            self._stop_worker.clear()
            # v3 B7: stale 협조 일시정지 플래그 정리 (예: 파지 중 요청 후 블록 실패→PAUSED_VERIFY→재개)
            self._pause_requested.clear()

        if blocking:
            self._run_order(oid)
        else:
            self._worker_thread = threading.Thread(target=self._run_order, args=(oid,), daemon=True)
            self._worker_thread.start()
        return True, 200, {'ok': True, 'order_id': oid, 'fsm_state': self.state}

    def cancel_order(self, order_id: Optional[str] = None) -> Tuple[bool, int, Dict[str, Any]]:
        with self._lock:
            oid = order_id or self.active_order_id
            if oid is None:
                return False, 404, {'ok': False, 'error': '취소할 주문이 없습니다'}
            order = self.state_db.get_order(oid)
            if order is None:
                return False, 404, {'ok': False, 'error': f'주문을 찾을 수 없습니다: {oid}'}
            is_active = (oid == self.active_order_id)
            if is_active:
                self._stop_worker.set()
                # v3 B7: 취소된 주문의 협조 일시정지 요청 무효화
                self._pause_requested.clear()

        if is_active and self._worker_thread is not None and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=2.0)

        if is_active and self.gateway is not None:
            self.gateway.transition(command='STOP_AUTO', reason='order_cancelled', owner=self.owner)
            self._release_lease_safely()

        self.state_db.set_order_status(oid, 'CANCELLED', last_error='operator_cancel')
        # v3 B6-2: PAUSED 주문이 취소되어 남은 일시정지 주문이 없으면 HELD → IDLE 동기화
        self._stop_auto_if_no_paused()
        remaining_interrupted = self.state_db.unresolved_interrupted_count()
        if is_active:
            with self._lock:
                self.active_order_id = None
                self.active_step = None
                self.placed_blocks = []
                self._set_state(IDLE if remaining_interrupted == 0 else ABORTED, alert='주문 취소됨')
        elif self.state == ABORTED and remaining_interrupted == 0:
            with self._lock:
                self.active_order_id = None
                self.active_step = None
                self._set_state(IDLE, alert='취소된 주문의 중단 단계 정리 완료')
        if remaining_interrupted == 0:
            self._report_sync(True, True, None)
        return True, 200, {'ok': True, 'order_id': oid, 'status': 'CANCELLED'}

    def delete_order(self, order_id: str) -> Tuple[bool, int, Dict[str, Any]]:
        oid = str(order_id or '').strip()
        if not oid:
            return False, 400, {'ok': False, 'error': '삭제할 order_id가 필요합니다'}
        with self._lock:
            if oid == self.active_order_id and self.state in ACTIVE_STATES:
                return False, 409, {'ok': False, 'error': '실행 중인 주문은 삭제할 수 없습니다 — 먼저 취소하세요'}
            order = self.state_db.get_order(oid)
            if order is None:
                return False, 404, {'ok': False, 'error': f'주문을 찾을 수 없습니다: {oid}'}
            if order.get('status') == 'RUNNING':
                return False, 409, {'ok': False, 'error': 'RUNNING 상태 주문은 삭제할 수 없습니다'}

        deleted = self.state_db.delete_order(oid)
        if not deleted:
            return False, 409, {'ok': False, 'error': f'주문 삭제 실패: {oid}'}

        # v3 B6-2: PAUSED 주문이 삭제되어 남은 일시정지 주문이 없으면 HELD → IDLE 동기화
        self._stop_auto_if_no_paused()
        remaining = self.state_db.unresolved_interrupted_count()
        with self._lock:
            if self.active_order_id == oid:
                self.active_order_id = None
                self.active_step = None
            if self.state == ABORTED and remaining == 0:
                self._set_state(IDLE, alert='삭제된 주문의 중단 단계 정리 완료')
        if remaining == 0:
            self._report_sync(True, True, None)
        return True, 200, {'ok': True, 'order_id': oid, 'status': 'DELETED'}

    def prune_orders(self) -> Tuple[bool, int, Dict[str, Any]]:
        count = self.state_db.prune_orders(('CANCELLED', 'DONE'))
        return True, 200, {'ok': True, 'deleted_count': count, 'status': f'PRUNED:{count}'}

    def confirm_pickup(self, order_id: Optional[str] = None) -> Tuple[bool, int, Dict[str, Any]]:
        with self._lock:
            if self.state != WAITING_PICKUP:
                return False, 409, {'ok': False, 'error': f'WAITING_PICKUP 상태에서만 수거 확인할 수 있습니다 (현재: {self.state})'}
            if order_id is not None and order_id != self.active_order_id:
                return False, 409, {'ok': False, 'error': f'활성 주문({self.active_order_id})과 일치하지 않습니다'}
            oid = self.active_order_id
            if oid is not None:
                self.state_db.set_order_status(oid, 'DONE')
            self.active_order_id = None
            self.active_step = None
            self.placed_blocks = []
            self._set_state(IDLE)
            return True, 200, {'ok': True, 'order_id': oid, 'fsm_state': IDLE}

    def brick_decision(
        self,
        order_id: str,
        step_order: int,
        action: str,
        *,
        gripper_cleared: bool = False,
        regrasp_station_cleared: bool = False,
        gripper_open_verified: bool = False,
        blocking: bool = False,
        auto_resume: bool = True,
    ) -> Tuple[bool, int, Dict[str, Any]]:
        ok, code, msg = self.state_db.apply_decision(
            order_id,
            int(step_order),
            action,
            gripper_cleared=bool(gripper_cleared),
            regrasp_station_cleared=bool(regrasp_station_cleared),
            gripper_open_verified=bool(gripper_open_verified),
        )
        if not ok:
            return False, code, {'ok': False, 'error': msg}

        act = str(action or '').strip().upper()
        if act in ('RETRY', 'SKIP'):
            if self.state_db.unresolved_interrupted_count() == 0:
                self._report_sync(True, True, None)
                with self._lock:
                    if self.state == ABORTED:
                        self.active_order_id = None
                        self.active_step = None
                        self._set_state(IDLE)
            return True, 200, {'ok': True, 'message': msg, 'fsm_state': self.state}

        if act in ('REFILL_DONE', 'VERIFY_RETRY', 'VERIFY_SKIP'):
            with self._lock:
                should_resume = (
                    self.state in (PAUSED_REFILL, PAUSED_VERIFY)
                    and order_id == self.active_order_id
                )
            if should_resume:
                if auto_resume:
                    ok_r, code_r, res_r = self.resume_order(order_id=order_id, blocking=blocking)
                    if not ok_r:
                        return False, code_r, res_r
                    return True, 200, {'ok': True, 'message': msg, 'fsm_state': self.state}

                # auto_resume=False (ROS 2 RunOrder Action lifecycle rule)
                next_step = self.state_db.get_next_pending_step(order_id)
                if next_step is None:
                    if self.gateway is not None:
                        st_gw = self.gateway.status()
                        if str(st_gw.get('packml_state') or '').upper() in ('EXECUTE', 'HELD'):
                            self.gateway.transition(command='FINISH', owner=self.owner)
                            self._release_lease_safely()
                    self.state_db.set_order_status(order_id, 'WAITING_PICKUP')
                    with self._lock:
                        self.active_step = None
                    self._set_state(WAITING_PICKUP)
                else:
                    self.state_db.set_order_status(order_id, 'PAUSED')
                    with self._lock:
                        self.active_order_id = None
                        self.active_step = None
                    self._set_state(IDLE)
                return True, 200, {'ok': True, 'message': msg, 'fsm_state': self.state}

        return True, 200, {'ok': True, 'message': msg, 'fsm_state': self.state}

    # ---- 작업자 실행 루프 ---------------------------------------------------
    def _run_order(self, order_id: str) -> None:
        skills = self._make_skills()
        if self.gateway is not None:
            skills.begin(self.gateway, self.owner)
        try:
            while not self._stop_worker.is_set():
                step = self.state_db.get_next_pending_step(order_id)
                if step is None:
                    # 모든 단계 완료/스킵 → DONE → FINISH → Lease 반납 → WAITING_PICKUP
                    self.active_step = None
                    self._set_state(DONE)
                    if self.gateway is not None:
                        self.gateway.transition(command='FINISH', owner=self.owner)
                        self._release_lease_safely()
                    self.state_db.set_order_status(order_id, 'WAITING_PICKUP')
                    self._set_state(WAITING_PICKUP)
                    return

                self.active_step = step
                step_order = int(step['step_order'])
                task = step['block']
                resume_verify_only = (step['substep'] == 'VERIFYING')

                if resume_verify_only:
                    phases = [
                        (VERIFYING, 'VERIFYING', lambda t=task: skills.press_and_verify(t)),
                    ]
                else:
                    phases = [
                        (PICKING, 'PICKING', lambda t=task: skills.pick(t)),
                    ]
                    if (task.get('regrasp') or task.get('needs_regrasp')) and hasattr(skills, 'regrasp'):
                        phases.append((REGRASPING, 'REGRASPING', lambda t=task: skills.regrasp(t)))
                    phases.extend([
                        (PLACING, 'TRANSPORT', lambda t=task: skills.transport(t, list(self.placed_blocks))),
                        (PLACING, 'PLACING', lambda t=task: skills.place(t)),
                        (VERIFYING, 'VERIFYING', lambda t=task: skills.press_and_verify(t)),
                    ])

                step_ok = True
                for fsm_st, substep_name, fn in phases:
                    if self._stop_worker.is_set():
                        return

                    # 각 단계 실행 전 최신 상태 폴링 및 E-STOP/ABORT 체크
                    self.poll_once()
                    if self.state == ABORTED or self._stop_worker.is_set():
                        return
                    if self.gateway is not None:
                        ok_chk, reason_chk = self.gateway.check_auto_ok(self.owner)
                        if not ok_chk:
                            self._handle_external_abort(order_id, reason=reason_chk)
                            self._release_lease_safely()
                            return

                    self.state_db.mark_step_in_progress(order_id, step_order, substep_name)
                    with self._lock:
                        if self.active_step is not None:
                            self.active_step['substep'] = substep_name
                    self._notify_progress()
                    self._set_state(fsm_st)

                    try:
                        res = fn()
                    except Exception as e:
                        self._handle_external_abort(order_id, reason=f'{substep_name} 예외: {e}')
                        self._release_lease_safely()
                        return

                    if self._stop_worker.is_set() or self.state == ABORTED:
                        return

                    if res.ok:
                        continue

                    step_ok = False
                    if res.kind == REFILL:
                        self.state_db.reset_step_for_pause(order_id, step_order, substep='IDLE', reason=res.message)
                        if self.gateway is not None:
                            self.gateway.transition(command='HOLD', reason=res.message, owner=self.owner)
                            self._release_lease_safely()
                        self._set_state(PAUSED_REFILL, alert=res.message)
                        return

                    if res.kind == VERIFY_FAIL:
                        self.state_db.reset_step_for_pause(order_id, step_order, substep='VERIFYING', reason=res.message)
                        if self.gateway is not None:
                            self.gateway.transition(command='HOLD', reason=res.message, owner=self.owner)
                            self._release_lease_safely()
                        self._set_state(PAUSED_VERIFY, alert=res.message)
                        return

                    # ABORT 또는 기타 실패
                    self._handle_external_abort(order_id, reason=res.message)
                    self._release_lease_safely()
                    return

                if step_ok:
                    self.state_db.mark_step_completed(order_id, step_order)
                    with self._lock:
                        self.placed_blocks.append(task)
                    self._notify_progress()
                    # v3 B7: 파지 구간 일시정지 요청 → 블록 경계(현재 블록 완료·빈 그리퍼)에서 일시정지
                    if self._pause_requested.is_set():
                        self._pause_requested.clear()
                        self._cooperative_pause(order_id)
                        return
        finally:
            try:
                skills.end()
            except Exception:
                pass
