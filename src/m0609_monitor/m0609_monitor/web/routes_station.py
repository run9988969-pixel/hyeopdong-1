"""제어권 · 기록 · 티칭 좌표(station.yaml) REST API 라우터."""


def handle_station_and_session_post(handler, path, token, is_local):
    """기록 · 제어권 · station.yaml POST 경로를 처리한다. 처리했으면 True."""
    hub = handler.hub

    if path in ('/api/record/start', '/api/record/stop', '/api/record/memo'):
        has_ctrl, _ = hub.gate.verify(token)
        # v3 S5: 기존 로컬/토큰 외에 X-Pin 헤더(작업자/관리자 PIN) 허용 —
        # AUTO 중 원격 작업자도 기록 정지·메모 가능 (게이트 비활성 시 PIN은 항상 거부).
        has_pin = False
        pin_hdr = handler.headers.get('X-Pin')
        if not (is_local or has_ctrl) and pin_hdr:
            pin_str = str(pin_hdr).strip()
            if pin_str:
                ok_op, _ = hub.gate._check_pin(pin_str, 'operator', 'HMI_MANUAL', False)
                ok_adm, _ = hub.gate._check_pin(pin_str, 'admin', 'HMI_MANUAL', False)
                has_pin = bool(ok_op or ok_adm)
        if not (is_local or has_ctrl or has_pin):
            handler._reply_json(403, {'error': '로컬 PC · 제어권 보유자 또는 유효한 PIN으로만 기록을 제어할 수 있습니다'})
            return True
        memo = handler._memo()
        if memo is None:
            handler._reply_json(400, {'error': 'bad request'})
            return True
        if path.endswith('memo'):
            hub.memo(memo)
        else:
            hub.record(path.endswith('start'), memo)
        handler._reply_json(200, {})
        return True

    if path == '/api/control/acquire':
        try:
            body = handler._read_json()
        except Exception as e:
            handler._reply_json(400, {'error': f'잘못된 JSON: {e}'})
            return True
        code, ok, tok, msg, seq = hub.gate.acquire(
            pin=body.get('pin', ''),
            operator=body.get('operator', 'operator'),
            role=body.get('role', 'operator'),
            is_local=is_local,
            force=bool(body.get('force', False)),
        )
        if ok:
            hub.tick(send=True)
        handler._reply_json(code, {
            'ok': ok, 'token': tok, 'owner': hub.gate.owner,
            'role': hub.gate.role, 'seq': seq, 'message': msg,
        })
        return True

    if path == '/api/control/release':
        ok, msg, seq = hub.gate.release(token)
        if ok:
            if hub.cmd is not None:
                hub.cmd.gateway.release_force_if_active()
            hub.tick(send=True)
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': seq, 'message': msg})
        return True

    if path == '/api/control/heartbeat':
        ok = hub.gate.touch(token)
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': hub.gate.seq})
        return True

    if path == '/api/station':
        # v2 RBAC: station.yaml 저장은 제어 활성화 시 관리자(admin) 전용 (403)
        if hub.gate.enabled:
            ok_adm, code_adm, reason_adm, _ = hub.gate.verify_role(token, allowed_roles=('admin',))
            if not ok_adm:
                handler._reply_json(code_adm, {'ok': False, 'error': f'티칭 파일 저장은 관리자(admin) 전용입니다: {reason_adm}'})
                return True
        try:
            body = handler._read_json()
            filename = body.get('filename')
            payload = body.get('data', body)
            saved = hub.save_station_data(payload, filename=filename)
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'저장 실패: {e}'})
            return True
        handler._reply_json(200, {'ok': True, **saved})
        return True

    if path == '/api/station/reload':
        try:
            body = handler._read_json()
            filename = body.get('filename')
            reloaded = hub.reload_station(filename=filename)
        except Exception as e:
            handler._reply_json(400, {'ok': False, 'error': f'불러오기 실패: {e}'})
            return True
        handler._reply_json(200, {'ok': True, **reloaded})
        return True

    return False
