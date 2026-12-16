"""ROS 2 Native FSM 브리지(FsmRosBridge): /cell/fsm/* 토픽·서비스·액션 클라이언트.

- /cell/fsm/status (RELIABLE + TRANSIENT_LOCAL) 구독으로 0-ms 캐시 반환.
- 모든 서비스·액션 호출은 call_async / send_goal_async + threading.Event만 사용
  (rclpy.spin_until_future_complete 절대 금지).
- 단위 테스트용으로 node=None + backend=<stub> 주입을 지원한다.
"""
import json
import threading
import time
from typing import Any, Optional, Tuple


def offline_process_status() -> dict:
    """block_fsm_node 미연결 시 반환하는 기본 상태 딕셔너리."""
    return {
        'connected': False,
        'fsm_state': 'OFFLINE',
        'active_order_id': '',
        'current_step_order': -1,
        'completed_blocks': 0,
        'total_blocks': 0,
        'active_block_id': '',
        'substep': '',
        'holding_block': None,
        'placed_count': 0,
        'queued_count': 0,
        'unresolved_count': 0,
        'interrupted_steps': [],
        'orders': [],
        'station_version': 0,
        'alert': '',
        'discard_retries': None,
    }


FSM_NODE_NAME = 'block_fsm_node'
DISCARD_PARAM = 'discard_retries'
DISCARD_REFRESH_SEC = 5.0


def _safe_json_loads(raw: str, default: Any):
    if not raw:
        return default
    try:
        return json.loads(raw)
    except ValueError:
        return default


def _decode_fsm_status(msg) -> dict:
    holding = _safe_json_loads(getattr(msg, 'holding_block_json', ''), None)
    interrupted = _safe_json_loads(getattr(msg, 'interrupted_steps_json', ''), [])
    orders = _safe_json_loads(getattr(msg, 'orders_summary_json', ''), [])
    if not isinstance(interrupted, list):
        interrupted = []
    if not isinstance(orders, list):
        orders = []
    return {
        'connected': True,
        'fsm_state': str(getattr(msg, 'fsm_state', '') or 'IDLE'),
        'active_order_id': str(getattr(msg, 'active_order_id', '') or ''),
        'current_step_order': int(getattr(msg, 'current_step_order', -1)),
        'completed_blocks': int(getattr(msg, 'completed_blocks', 0)),
        'total_blocks': int(getattr(msg, 'total_blocks', 0)),
        'active_block_id': str(getattr(msg, 'active_block_id', '') or ''),
        'substep': str(getattr(msg, 'substep', '') or ''),
        'holding_block': holding if isinstance(holding, dict) else None,
        'placed_count': int(getattr(msg, 'placed_count', 0)),
        'queued_count': int(getattr(msg, 'queued_count', 0)),
        'unresolved_count': int(getattr(msg, 'unresolved_count', 0)),
        'interrupted_steps': interrupted,
        'orders': orders,
        'station_version': int(getattr(msg, 'station_version', 0)),
        'alert': str(getattr(msg, 'alert', '') or ''),
    }


class FsmRosBridge:
    """웹 HMI ↔ block_fsm_node(/cell/fsm/*) ROS 2 브리지."""

    def __init__(
        self,
        node=None,
        callback_group=None,
        backend=None,
        *,
        ctrl_timeout: float = 5.0,
        goal_timeout: float = 3.0,
    ):
        self._node = node
        self._backend = backend
        self.ctrl_timeout = float(ctrl_timeout)
        self.goal_timeout = float(goal_timeout)

        self._status_lock = threading.Lock()
        self._cached_status: Optional[dict] = None

        self._goal_lock = threading.Lock()
        self._goal_handle = None
        self._active_goal_order_id: str = ''

        self._status_sub = None
        self._submit_cli = None
        self._cancel_cli = None
        self._brick_cli = None
        self._pickup_cli = None
        self._calib_cli = None
        self._run_action_cli = None
        self._param_get_cli = None
        self._param_set_cli = None
        self._ros_types = {}

        # 버리고 재시도(discard_retries) 파라미터 캐시. None = 아직 모름.
        self._discard_lock = threading.Lock()
        self._discard_retries: Optional[int] = None
        self._discard_ts: float = 0.0
        self._discard_pending: bool = False

        if self._backend is None and node is not None:
            from rclpy.action import ActionClient
            from rclpy.callback_groups import ReentrantCallbackGroup
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

            from hyeopdong_interfaces.action import RunOrder
            from hyeopdong_interfaces.msg import FsmStatus
            from hyeopdong_interfaces.srv import (
                BrickDecision,
                CancelOrder,
                ConfirmPickup,
                SaveCalibration,
                SubmitOrder,
            )
            from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
            from rcl_interfaces.srv import GetParameters, SetParameters

            self._ros_types = {
                'RunOrder': RunOrder,
                'FsmStatus': FsmStatus,
                'SubmitOrder': SubmitOrder,
                'CancelOrder': CancelOrder,
                'BrickDecision': BrickDecision,
                'ConfirmPickup': ConfirmPickup,
                'SaveCalibration': SaveCalibration,
                'GetParameters': GetParameters,
                'SetParameters': SetParameters,
                'ParamMsg': ParamMsg,
                'ParameterType': ParameterType,
                'ParameterValue': ParameterValue,
            }
            cb_group = callback_group if callback_group is not None else ReentrantCallbackGroup()
            self._cb_group = cb_group

            status_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._status_sub = node.create_subscription(
                FsmStatus,
                '/cell/fsm/status',
                self._on_status_msg,
                status_qos,
                callback_group=cb_group,
            )
            self._submit_cli = node.create_client(
                SubmitOrder, '/cell/fsm/submit_order', callback_group=cb_group
            )
            self._cancel_cli = node.create_client(
                CancelOrder, '/cell/fsm/cancel_order', callback_group=cb_group
            )
            self._brick_cli = node.create_client(
                BrickDecision, '/cell/fsm/brick_decision', callback_group=cb_group
            )
            self._pickup_cli = node.create_client(
                ConfirmPickup, '/cell/fsm/confirm_pickup', callback_group=cb_group
            )
            self._calib_cli = node.create_client(
                SaveCalibration, '/cell/station/save_calibration', callback_group=cb_group
            )
            self._param_get_cli = node.create_client(
                GetParameters, f'/{FSM_NODE_NAME}/get_parameters', callback_group=cb_group
            )
            self._param_set_cli = node.create_client(
                SetParameters, f'/{FSM_NODE_NAME}/set_parameters', callback_group=cb_group
            )
            self._run_action_cli = ActionClient(
                node, RunOrder, '/cell/fsm/run_order', callback_group=cb_group
            )

    def _on_status_msg(self, msg) -> None:
        decoded = _decode_fsm_status(msg)
        with self._status_lock:
            self._cached_status = decoded

    def process_status(self) -> dict:
        if self._backend is not None:
            st = dict(self._backend.process_status())
            if hasattr(self._backend, 'get_discard_retries'):
                st['discard_retries'] = self._backend.get_discard_retries()
            else:
                st.setdefault('discard_retries', None)
            return st
        with self._status_lock:
            if self._cached_status is None:
                return offline_process_status()
            st = dict(self._cached_status)
        self._refresh_discard_async()
        with self._discard_lock:
            st['discard_retries'] = self._discard_retries
        return st

    # ---- 버리고 재시도 on/off (block_fsm_node의 discard_retries 파라미터) ----
    def _refresh_discard_async(self) -> None:
        """캐시가 오래됐으면 GetParameters를 비동기로 요청한다 (process_status를 막지 않음)."""
        cli = self._param_get_cli
        if cli is None:
            return
        now = time.monotonic()
        with self._discard_lock:
            if self._discard_pending or (now - self._discard_ts) < DISCARD_REFRESH_SEC:
                return
            self._discard_pending = True
            self._discard_ts = now
        try:
            if not cli.service_is_ready():
                with self._discard_lock:
                    self._discard_pending = False
                    self._discard_retries = None
                return
            req = self._ros_types['GetParameters'].Request()
            req.names = [DISCARD_PARAM]
            fut = cli.call_async(req)
            fut.add_done_callback(self._on_discard_get_done)
        except Exception:
            with self._discard_lock:
                self._discard_pending = False

    def _on_discard_get_done(self, fut) -> None:
        val: Optional[int] = None
        try:
            resp = fut.result()
            if resp is not None and resp.values:
                pv = resp.values[0]
                if int(pv.type) == int(self._ros_types['ParameterType'].PARAMETER_INTEGER):
                    val = int(pv.integer_value)
        except Exception:
            val = None
        with self._discard_lock:
            self._discard_pending = False
            self._discard_retries = val
            self._discard_ts = time.monotonic()

    def set_discard_retries(self, retries: int) -> Tuple[int, dict]:
        retries = int(retries)
        if retries < 0:
            return 400, {'ok': False, 'error': 'discard_retries는 0 이상이어야 합니다'}
        if self._backend is not None:
            if not hasattr(self._backend, 'set_discard_retries'):
                return 503, {'ok': False, 'error': 'FSM 백엔드가 버리기 설정을 지원하지 않습니다'}
            return self._backend.set_discard_retries(retries)
        if self._param_set_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}
        T = self._ros_types
        pv = T['ParameterValue']()
        pv.type = T['ParameterType'].PARAMETER_INTEGER
        pv.integer_value = retries
        pm = T['ParamMsg']()
        pm.name = DISCARD_PARAM
        pm.value = pv
        req = T['SetParameters'].Request()
        req.parameters = [pm]
        resp = self._call_service(self._param_set_cli, req)
        if resp is None:
            return 503, {'ok': False, 'error': 'block_fsm_node 파라미터 서비스 연결 실패'}
        res = resp.results[0] if resp.results else None
        if res is None or not res.successful:
            reason = str(getattr(res, 'reason', '') or '거부됨')
            return 400, {'ok': False, 'error': f'버리기 설정 실패: {reason}'}
        with self._discard_lock:
            self._discard_retries = retries
            self._discard_ts = time.monotonic()
        return 200, {
            'ok': True,
            'discard_retries': retries,
            'message': f'버리고 재시도 {"켜짐" if retries > 0 else "꺼짐"}',
        }

    def _call_service(self, client, req, timeout: Optional[float] = None):
        if client is None:
            return None
        t_out = float(timeout if timeout is not None else self.ctrl_timeout)
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=min(t_out, 2.0)):
                return None
        evt = threading.Event()
        fut = client.call_async(req)
        fut.add_done_callback(lambda _f: evt.set())
        if not evt.wait(timeout=t_out):
            try:
                client.remove_pending_request(fut)
            except Exception:
                pass
            return None
        try:
            return fut.result()
        except Exception:
            return None

    def submit_order(self, map_design_dict, requester: str = 'operator') -> Tuple[int, dict]:
        if self._backend is not None:
            return self._backend.submit_order(map_design_dict, requester)
        if self._submit_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}
        SubmitOrder = self._ros_types['SubmitOrder']
        req = SubmitOrder.Request()
        if isinstance(map_design_dict, str):
            req.map_design_json = map_design_dict
        else:
            req.map_design_json = json.dumps(map_design_dict, ensure_ascii=False)
        req.requester = str(requester or 'operator')
        resp = self._call_service(self._submit_cli, req)
        if resp is None:
            return 503, {'ok': False, 'error': 'FSM submit_order 서비스 연결 실패'}
        code = int(resp.http_equiv_code or (200 if resp.ok else 400))
        return code, {
            'ok': bool(resp.ok),
            'order_id': str(resp.order_id or ''),
            'total_blocks': int(resp.total_blocks),
            'order': _safe_json_loads(resp.order_json, None),
            'violations': _safe_json_loads(resp.violations_json, []),
            'message': str(resp.message or ''),
        }

    def start_order(self, order_id: str) -> Tuple[int, dict]:
        oid = str(order_id or '').strip()
        if not oid:
            return 400, {'ok': False, 'error': 'order_id가 필요합니다'}
        if self._backend is not None:
            return self._backend.start_order(oid)
        if self._run_action_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}

        if not self._run_action_cli.server_is_ready():
            if not self._run_action_cli.wait_for_server(timeout_sec=min(self.goal_timeout, 2.0)):
                return 503, {'ok': False, 'error': 'FSM RunOrder 액션 서버에 연결할 수 없습니다'}

        RunOrder = self._ros_types['RunOrder']
        goal = RunOrder.Goal()
        goal.order_id = oid

        send_evt = threading.Event()
        send_fut = self._run_action_cli.send_goal_async(goal)
        send_fut.add_done_callback(lambda _f: send_evt.set())
        if not send_evt.wait(timeout=self.goal_timeout):
            return 504, {'ok': False, 'error': 'RunOrder 목표 수락 타임아웃'}

        try:
            goal_handle = send_fut.result()
        except Exception as e:
            return 500, {'ok': False, 'error': f'RunOrder 목표 전송 오류: {e}'}

        if goal_handle is None or not goal_handle.accepted:
            return 409, {'ok': False, 'error': 'FSM이 주문 실행을 거부했습니다 (상태 또는 다른 주문 실행 중)'}

        with self._goal_lock:
            self._goal_handle = goal_handle
            self._active_goal_order_id = oid

        # 완료 시 핸들 자동 정리 (블로킹 없이 비동기 콜백만 등록)
        def _clear_on_done(_fut, gh=goal_handle):
            with self._goal_lock:
                if self._goal_handle is gh:
                    self._goal_handle = None
                    self._active_goal_order_id = ''

        try:
            res_fut = goal_handle.get_result_async()
            res_fut.add_done_callback(_clear_on_done)
        except Exception:
            pass

        return 200, {'ok': True, 'order_id': oid, 'message': f'주문 {oid} 실행이 시작되었습니다'}

    def _cancel_active_goal(self, timeout: float = 2.0) -> Tuple[bool, str]:
        with self._goal_lock:
            gh = self._goal_handle
        if gh is None:
            return False, '활성 RunOrder 목표가 없습니다'
        evt = threading.Event()
        fut = gh.cancel_goal_async()
        fut.add_done_callback(lambda _f: evt.set())
        if not evt.wait(timeout=timeout):
            return False, '일시정지(CancelGoal) 응답 타임아웃'
        return True, '일시정지(CancelGoal) 요청이 전송되었습니다'

    def pause_order(self) -> Tuple[int, dict]:
        if self._backend is not None:
            return self._backend.pause_order()
        if self._run_action_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}
        ok, msg = self._cancel_active_goal(timeout=self.ctrl_timeout)
        if not ok:
            return 409, {'ok': False, 'error': msg}
        return 200, {'ok': True, 'message': msg}

    def cancel_order(self, order_id: str, reason: str = '') -> Tuple[int, dict]:
        oid = str(order_id or '').strip()
        if self._backend is not None:
            return self._backend.cancel_order(oid, reason)
        if self._cancel_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}

        with self._goal_lock:
            should_cancel_goal = (
                self._goal_handle is not None
                and (not oid or self._active_goal_order_id == oid)
            )
        if should_cancel_goal:
            self._cancel_active_goal(timeout=2.0)

        CancelOrder = self._ros_types['CancelOrder']
        req = CancelOrder.Request()
        req.order_id = oid
        req.reason = str(reason or '')
        resp = self._call_service(self._cancel_cli, req)
        if resp is None:
            return 503, {'ok': False, 'error': 'FSM cancel_order 서비스 연결 실패'}
        code = int(resp.http_equiv_code or (200 if resp.ok else 400))
        return code, {
            'ok': bool(resp.ok),
            'new_order_status': str(resp.new_order_status or ''),
            'message': str(resp.message or ''),
        }

    def brick_decision(
        self,
        order_id: str,
        decision: str,
        step_order: int = -1,
        gripper_cleared: bool = False,
        regrasp_station_cleared: bool = False,
        gripper_open_verified: bool = False,
    ) -> Tuple[int, dict]:
        if self._backend is not None:
            return self._backend.brick_decision(
                order_id=order_id,
                decision=decision,
                step_order=step_order,
                gripper_cleared=gripper_cleared,
                regrasp_station_cleared=regrasp_station_cleared,
                gripper_open_verified=gripper_open_verified,
            )
        if self._brick_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}
        BrickDecision = self._ros_types['BrickDecision']
        req = BrickDecision.Request()
        req.order_id = str(order_id or '')
        req.decision = str(decision or '').strip().upper()
        req.step_order = int(step_order)
        req.gripper_cleared = bool(gripper_cleared)
        req.regrasp_station_cleared = bool(regrasp_station_cleared)
        req.gripper_open_verified = bool(gripper_open_verified)
        resp = self._call_service(self._brick_cli, req)
        if resp is None:
            return 503, {'ok': False, 'error': 'FSM brick_decision 서비스 연결 실패'}
        code = int(resp.http_equiv_code or (200 if resp.ok else 400))
        return code, {
            'ok': bool(resp.ok),
            'new_fsm_state': str(resp.new_fsm_state or ''),
            'new_order_status': str(resp.new_order_status or ''),
            'unresolved_count': int(resp.unresolved_count),
            'message': str(resp.message or ''),
        }

    def confirm_pickup(self, order_id: str, operator_id: str = 'operator') -> Tuple[int, dict]:
        if self._backend is not None:
            return self._backend.confirm_pickup(order_id, operator_id)
        if self._pickup_cli is None:
            return 503, {'ok': False, 'error': 'FSM 브리지가 오프라인 상태입니다'}
        ConfirmPickup = self._ros_types['ConfirmPickup']
        req = ConfirmPickup.Request()
        req.order_id = str(order_id or '')
        req.operator_id = str(operator_id or 'operator')
        resp = self._call_service(self._pickup_cli, req)
        if resp is None:
            return 503, {'ok': False, 'error': 'FSM confirm_pickup 서비스 연결 실패'}
        code = int(resp.http_equiv_code or (200 if resp.ok else 400))
        return code, {
            'ok': bool(resp.ok),
            'new_fsm_state': str(resp.new_fsm_state or ''),
            'message': str(resp.message or ''),
        }

    def notify_station_calibration(self, filename: str, station_data: dict) -> bool:
        """station.yaml 저장 후 /cell/station/save_calibration에 비동기(best-effort) 통지."""
        if self._backend is not None:
            if hasattr(self._backend, 'notify_station_calibration'):
                return bool(self._backend.notify_station_calibration(filename, station_data))
            return False
        if self._calib_cli is None:
            return False
        try:
            if not self._calib_cli.service_is_ready():
                return False
            SaveCalibration = self._ros_types['SaveCalibration']
            req = SaveCalibration.Request()
            req.filename = str(filename or 'station.yaml')
            req.station_yaml_json = json.dumps(station_data, ensure_ascii=False)
            self._calib_cli.call_async(req)
            return True
        except Exception:
            return False
