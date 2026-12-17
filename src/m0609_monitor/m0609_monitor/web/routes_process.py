"""공정 관리(Process/FSM) REST API 라우터 (/api/process/*).

- RBAC: operator 또는 admin 권한 필수 (유효한 X-Control-Token 또는 X-Pin/body pin 검증, viewer는 403).
- POST /api/process/start Lease Handoff:
  - unlocked -> 즉시 start_order()
  - 호출자 본인의 토큰이 보유한 HMI_MANUAL Lease -> release() 후 start_order()
  - 타 사용자 / DEV / AUTO Lease -> 409 Conflict (절대 탈취 금지)
"""
from typing import Optional, Tuple

from ..core.cell_state import check_start_preflight

VALID_DECISIONS = ('RETRY', 'SKIP', 'REFILL_DONE', 'VERIFY_RETRY', 'VERIFY_SKIP')


def _authorize_process_caller(handler, hub, token: Optional[str], body: dict) -> Tuple[bool, int, str, str, Optional[object]]:
    """operator/admin 권한을 검증한다.

    Returns:
        (ok, http_code, reason, caller_id, lease_record_or_None)
    """
    gate = hub.gate
    if not gate.enabled:
        return False, 403, '제어 기능이 비활성 상태입니다 (--enable-control 필요)', '', None

    if token:
        ok_v, _code_v, _reason_v, rec = gate.verify_role(
            token, allowed_roles=('operator', 'admin'), touch=False,
        )
        if ok_v and rec is not None:
            return True, 200, 'OK', str(rec.owner_id or rec.auth_role or 'operator'), rec

    pin = handler.headers.get('X-Pin')
    if pin is None and isinstance(body, dict):
        pin = body.get('pin')
    pin_str = '' if pin is None else str(pin).strip()
    if pin_str:
        ok_adm, _ = gate._check_pin(pin_str, 'admin', 'HMI_MANUAL', False)
        if ok_adm:
            caller = str(body.get('operator_id') or body.get('requester') or 'admin').strip() or 'admin'
            return True, 200, 'OK', caller, None
        ok_op, _ = gate._check_pin(pin_str, 'operator', 'HMI_MANUAL', False)
        if ok_op:
            caller = str(body.get('operator_id') or body.get('requester') or 'operator').strip() or 'operator'
            return True, 200, 'OK', caller, None
        return False, 403, 'PIN이 일치하지 않습니다', '', None

    return False, 403, '공정 제어는 작업자(operator) 또는 관리자(admin) 권한이 필요합니다', '', None


def handle_process_post(handler, path: str, token: Optional[str], is_local: bool) -> bool:
    """/api/process/* POST 경로를 처리한다. 처리했으면 True."""
    if not path.startswith('/api/process/'):
        return False

    hub = handler.hub
    try:
        body = handler._read_json()
        if not isinstance(body, dict):
            handler._reply_json(400, {'ok': False, 'error': 'JSON 객체가 필요합니다'})
            return True
    except Exception as e:
        handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
        return True

    ok_auth, code_auth, reason_auth, caller_id, token_rec = _authorize_process_caller(handler, hub, token, body)
    if not ok_auth:
        handler._reply_json(code_auth, {'ok': False, 'error': reason_auth})
        return True

    bridge = getattr(hub, 'fsm_bridge', None)
    if bridge is None:
        handler._reply_json(503, {'ok': False, 'error': 'FSM 브리지가 연결되지 않았습니다'})
        return True

    if path == '/api/process/orders':
        if 'map_design' in body:
            map_design = body['map_design']
        else:
            map_design = {k: v for k, v in body.items() if k not in ('pin', 'requester')}
        requester = str(body.get('requester') or caller_id or 'operator')
        code, payload = bridge.submit_order(map_design, requester)
        if code == 200 and payload.get('ok'):
            hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/start':
        order_id = str(body.get('order_id') or '').strip()
        if not order_id:
            handler._reply_json(400, {'ok': False, 'error': 'order_id가 필요합니다', 'error_code': 'E_FSM_INVALID_ARG'})
            return True

        # Pre-flight (v3 §S2): HMI_MANUAL lease를 반납하기 전에 check_start_preflight를 수행한다.
        # 위반 시 lease를 건드리지 않고 409 + error_code 반환. 서버는 클릭 시점에 권위적으로
        # 재검증한다(프론트 gates.process.can_start_new 자문 신뢰 안 함) → TOCTOU 방어.
        gw_st = {}
        if hub.cmd is not None and hasattr(hub.cmd, 'gateway'):
            try:
                gw_st = hub.cmd.gateway.status()
            except Exception:
                gw_st = {}
        demo = bool(hub.last.demo) if hub.last is not None else False
        try:
            proc_st = bridge.process_status()
        except Exception:
            proc_st = {}
        ok_pf, pf_code, pf_msg = check_start_preflight({**gw_st, 'demo': demo}, proc_st, order_id)
        if not ok_pf:
            handler._reply_json(409, {'ok': False, 'error': pf_msg, 'error_code': pf_code})
            return True

        # CRITICAL Lease Handoff:
        # 1) unlocked -> 바로 시작
        # 2) 호출자 본인의 토큰이 보유한 HMI_MANUAL Lease -> 선반납 후 시작 (TOCTOU: 실패 시 복구)
        # 3) 타 사용자 / DEV / AUTO Lease -> 409 Conflict (탈취 금지)
        cur = hub.gate.leases.current
        released_for_caller = False
        released_owner_id = None
        released_auth_role = None
        if cur is not None:
            owns_hmi_manual = (
                token_rec is not None
                and cur.role == 'HMI_MANUAL'
                and token_rec.role == 'HMI_MANUAL'
                and (
                    (cur.token and token and cur.token == token)
                    or (token_rec.seq == cur.seq and token_rec.owner_id == cur.owner_id)
                )
            )
            if owns_hmi_manual:
                released_owner_id = cur.owner_id
                released_auth_role = token_rec.auth_role
                ok_rel, msg_rel, _ = hub.gate.release(token)
                if not ok_rel:
                    handler._reply_json(409, {'ok': False, 'error': f'HMI 수동 제어권 반납 실패: {msg_rel}', 'error_code': 'E_GW_LEASE_LOCKED'})
                    return True
                released_for_caller = True
                if hub.cmd is not None and hasattr(hub.cmd, 'gateway'):
                    try:
                        hub.cmd.gateway.release_force_if_active()
                    except Exception:
                        pass
            else:
                handler._reply_json(
                    409,
                    {
                        'ok': False,
                        'error': f'다른 주체({cur.owner_id}, {cur.role})가 제어권을 점유 중입니다 — 반납 후 공정을 시작하세요',
                        'error_code': 'E_GW_LEASE_CONFLICT',
                    },
                )
                return True

        code, payload = bridge.start_order(order_id)

        # TOCTOU 복구 (v3 §S2): 선반납했는데 시작이 실패했으면 작업자 HMI_MANUAL Lease를 재획득한다.
        # 레이스 #1 (타인 선점 보호): 그 사이 타인이 제어권을 획득했으면 강제 선점하지 않는다
        #   (acquire preempt=False 기본값) → lease_restored: false.
        # 레이스 #2 (10 Hz SSE 틱 소실 방어): 복구 성공 시 token/seq/owner/role을 응답에 실어
        #   프론트 controlPanel.setToken(...)이 원자적으로 복원한다.
        if released_for_caller and (code != 200 or not (isinstance(payload, dict) and payload.get('ok'))):
            re_code, re_ok, re_rec, re_msg = hub.gate.leases.acquire(
                owner_id=released_owner_id or caller_id,
                role='HMI_MANUAL',
                auth_role=released_auth_role or 'operator',
                ttl_sec=hub.gate.idle_timeout_sec,
            )
            payload = dict(payload) if isinstance(payload, dict) else {'ok': False}
            if re_ok and re_rec is not None:
                payload['token'] = re_rec.token
                payload['lease_restored'] = True
                payload['seq'] = re_rec.seq
                payload['owner'] = re_rec.owner_id
                # v3 결함수정(결함 4): role은 auth 역할(admin/operator)로 전달한다.
                # 기존 re_rec.role은 lease 역할('HMI_MANUAL')이라 control.js setToken이
                # me.role로 저장 → 관리자가 복구 후 '작업자'로 표시되는 버그.
                # /api/control/acquire의 role 규약(=auth 역할)과 일치시키고,
                # lease 역할은 lease_role 필드로 분리해 /api/lease/acquire 계약과 통일.
                payload['role'] = re_rec.auth_role
                payload['lease_role'] = re_rec.role
                payload['message'] = (
                    (payload.get('message') or payload.get('error') or '')
                    + f' — 시작 실패로 제어권을 복구했습니다 ({re_msg})'
                )
            else:
                payload['lease_restored'] = False
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/pause':
        code, payload = bridge.pause_order()
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/cancel':
        order_id = str(body.get('order_id') or '').strip()
        reason = str(body.get('reason') or '').strip()
        code, payload = bridge.cancel_order(order_id, reason)
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/delete':
        order_id = str(body.get('order_id') or '').strip()
        code, payload = bridge.cancel_order(order_id, '__DELETE__')
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/prune':
        code, payload = bridge.cancel_order('', '__PRUNE__')
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/brick_decision':
        order_id = str(body.get('order_id') or '').strip()
        decision = str(body.get('decision') or '').strip().upper()
        if decision not in VALID_DECISIONS:
            handler._reply_json(
                400,
                {'ok': False, 'error': f'지원하지 않는 decision입니다: {decision} (허용: {", ".join(VALID_DECISIONS)})'},
            )
            return True
        try:
            step_order = int(body.get('step_order', -1))
        except (TypeError, ValueError):
            handler._reply_json(400, {'ok': False, 'error': 'step_order는 정수여야 합니다'})
            return True

        gripper_cleared = bool(body.get('gripper_cleared', False))
        regrasp_station_cleared = bool(body.get('regrasp_station_cleared', False))
        gripper_open_verified = bool(
            hub.last is not None
            and hub.last.system == 'real'
            and hub.last.gripper_fresh
            and hub.last.gripper_rad is not None
            and hub.last.gripper_rad < 0.25
        )
        code, payload = bridge.brick_decision(
            order_id=order_id,
            decision=decision,
            step_order=step_order,
            gripper_cleared=gripper_cleared,
            regrasp_station_cleared=regrasp_station_cleared,
            gripper_open_verified=gripper_open_verified,
        )
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    if path == '/api/process/confirm_pickup':
        order_id = str(body.get('order_id') or '').strip()
        operator_id = str(body.get('operator_id') or caller_id or 'operator').strip()
        code, payload = bridge.confirm_pickup(order_id=order_id, operator_id=operator_id)
        hub.tick(send=True)
        handler._reply_json(code, payload)
        return True

    return False
