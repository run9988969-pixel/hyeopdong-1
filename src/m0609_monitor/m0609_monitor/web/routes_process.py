"""공정 관리(Process/FSM) REST API 라우터 (/api/process/*).

- RBAC: operator 또는 admin 권한 필수 (유효한 X-Control-Token 또는 X-Pin/body pin 검증, viewer는 403).
- POST /api/process/discard: 끼움 실패 시 버리고 재시도 on/off (block_fsm_node discard_retries 파라미터).
- POST /api/process/start Lease Handoff:
  - unlocked -> 즉시 start_order()
  - 호출자 본인의 토큰이 보유한 HMI_MANUAL Lease -> release() 후 start_order()
  - 타 사용자 / DEV / AUTO Lease -> 409 Conflict (절대 탈취 금지)
"""
from typing import Optional, Tuple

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
            handler._reply_json(400, {'ok': False, 'error': 'order_id가 필요합니다'})
            return True

        # 아비터가 비상정지(ABORTED) 잠금 상태면 HMI 제어권을 반납하지 않고 즉시 안내
        if hub.cmd is not None and hasattr(hub.cmd, 'gateway'):
            try:
                gw_st = hub.cmd.gateway.status()
                if gw_st.get('estop_latched') or str(gw_st.get('packml_state') or '').upper() in ('ABORTED', 'ABORTING'):
                    handler._reply_json(
                        409,
                        {
                            'ok': False,
                            'error': '아비터가 비상정지(ABORTED) 잠금 상태입니다 — [수동 제어] 탭에서 비상정지 해제 후 다시 시작하세요',
                        },
                    )
                    return True
            except Exception:
                pass

        # CRITICAL Lease Handoff:
        # 1) unlocked -> 바로 시작
        # 2) 호출자 본인의 토큰이 보유한 HMI_MANUAL Lease -> 선반납 후 시작
        # 3) 타 사용자 / DEV / AUTO Lease -> 409 Conflict (탈취 금지)
        cur = hub.gate.leases.current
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
                ok_rel, msg_rel, _ = hub.gate.release(token)
                if not ok_rel:
                    handler._reply_json(409, {'ok': False, 'error': f'HMI 수동 제어권 반납 실패: {msg_rel}'})
                    return True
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
                    },
                )
                return True

        code, payload = bridge.start_order(order_id)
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

    if path == '/api/process/discard':
        # 버리고 재시도 on/off: {"enabled": true|false} 또는 {"retries": n}
        if 'retries' in body:
            try:
                retries = int(body.get('retries'))
            except (TypeError, ValueError):
                handler._reply_json(400, {'ok': False, 'error': 'retries는 정수여야 합니다'})
                return True
        elif 'enabled' in body:
            retries = 1 if bool(body.get('enabled')) else 0
        else:
            handler._reply_json(400, {'ok': False, 'error': 'enabled 또는 retries가 필요합니다'})
            return True
        if retries < 0:
            handler._reply_json(400, {'ok': False, 'error': 'retries는 0 이상이어야 합니다'})
            return True
        code, payload = bridge.set_discard_retries(retries)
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
