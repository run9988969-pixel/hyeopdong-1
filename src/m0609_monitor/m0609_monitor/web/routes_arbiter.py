"""단일 Lease · PackML 전이 · 관리자 설정(DEV 모드) REST API 라우터."""


def handle_arbiter_post(handler, path, token, is_local):
    """/api/lease/*, /api/transition, /api/admin/* POST 경로를 처리한다. 처리했으면 True."""
    if not (
        path.startswith('/api/lease/')
        or path == '/api/transition'
        or path.startswith('/api/admin/')
    ):
        return False

    hub = handler.hub

    if path == '/api/lease/acquire':
        try:
            body = handler._read_json()
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
            return True
        code, ok, rec, msg, seq = hub.gate.acquire_lease(
            pin=body.get('pin', ''),
            client_id=body.get('client_id') or body.get('operator') or 'operator',
            auth_role=body.get('auth_role') or body.get('role') or 'operator',
            lease_role=body.get('lease_role', 'HMI_MANUAL'),
            ttl_sec=body.get('ttl_sec'),
            preempt=bool(body.get('preempt', False)),
            is_local=is_local,
        )
        if ok:
            hub.tick(send=True)
        handler._reply_json(code, {
            'ok': ok,
            'token': rec.token if rec else None,
            'owner': rec.owner_id if rec else hub.gate.owner,
            'auth_role': rec.auth_role if rec else hub.gate.role,
            'lease_role': rec.role if rec else None,
            'seq': seq,
            'message': msg,
        })
        return True

    if path == '/api/lease/renew':
        try:
            body = handler._read_json()
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
            return True
        ok = hub.gate.touch(token, ttl_sec=body.get('ttl_sec'))
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': hub.gate.seq})
        return True

    if path == '/api/lease/release':
        ok_v, _, _, rec = hub.gate.verify_role(token, touch=False)
        ok, msg, seq = hub.gate.release(token)
        if ok and hub.cmd is not None:
            gw = hub.cmd.gateway
            gw.release_force_if_active()
            # v3 B6-1 (이중 해제 경로 일치): AUTO lease 해제 시 EXECUTE만 STOP_AUTO로 전이하고
            # HELD는 유지한다 (gateway.release_auto_lease와 동일 계약).
            if rec is not None and rec.role == 'AUTO' and gw.packml_state == 'EXECUTE':
                gw.transition(owner=rec.owner_id, command='STOP_AUTO')
            hub.tick(send=True)
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': seq, 'message': msg})
        return True

    if path == '/api/transition':
        ok_v, code_v, reason, rec = hub.gate.verify_role(token, is_local=is_local, allow_local_estop=False)
        if not ok_v or hub.cmd is None:
            handler._reply_json(code_v, {'ok': False, 'error': reason})
            return True
        try:
            body = handler._read_json()
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
            return True
        # 안전 가드 신뢰 경계: safe_home_ok/db_synced/scene_synced는 클라이언트 입력을 절대 받지 않고 무시!
        command = body.get('command', '')
        why = body.get('reason')
        who = rec.owner_id if rec else (hub.gate.owner or 'hmi')
        moving = bool(hub.last is not None and hub.last.moving)
        res = hub.cmd.transition(owner=who, command=command, reason=why, moving=moving)
        hub.tick(send=True)
        http_code = 200 if res.ok else int(res.data.get('http_code') or (423 if res.data.get('locked') else (409 if res.data.get('conflict') else 400)))
        handler._reply_json(http_code, {'ok': res.ok, 'message': res.message, 'data': res.data})
        return True

    if path == '/api/admin/dev_mode':
        ok_v, code_v, reason, rec = hub.gate.verify_role(token, allowed_roles=('admin',))
        if not ok_v or hub.cmd is None:
            handler._reply_json(code_v, {'ok': False, 'error': reason})
            return True
        try:
            body = handler._read_json()
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
            return True
        enabled = bool(body.get('enabled', True))
        hub.gate.leases.dev_enabled = enabled
        hub.tick(send=True)
        handler._reply_json(200, {
            'ok': True,
            'dev_enabled': enabled,
            'message': f'DEV 모드 {"허용" if enabled else "차단"} 설정 완료',
        })
        return True

    return False
