"""제어권 · 기록 · 티칭 좌표(station.yaml) REST API 라우터."""


def handle_station_and_session_post(handler, path, token, is_local):
    """기록 · 제어권 · station.yaml POST 경로를 처리한다. 처리했으면 True."""
    hub = handler.hub

    if path in ('/api/record/start', '/api/record/stop', '/api/record/memo'):
        has_ctrl, _ = hub.gate.verify(token)
        if not (is_local or has_ctrl):
            handler._reply_json(403, {'error': '로컬 PC 또는 제어권 보유자만 기록을 제어할 수 있습니다'})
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
            hub.tick(send=True)
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': seq, 'message': msg})
        return True

    if path == '/api/control/heartbeat':
        ok = hub.gate.touch(token)
        handler._reply_json(200 if ok else 403, {'ok': ok, 'seq': hub.gate.seq})
        return True

    if path == '/api/station':
        # 좌표 티칭은 로봇을 움직이지 않으므로 제어권 없이도 저장 가능 (단, 안전한 파일명만 허용)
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
