"""비상정지 · 서보 차단 · 수동 제어(스텝/Hold-to-Run 조그) REST API 라우터."""


def handle_manual_post(handler, path, token, is_local):
    """수동/비상 제어 POST 경로를 처리한다. 처리했으면 True, 해당 경로가 아니면 False."""
    hub = handler.hub

    if path == '/api/estop':
        # 읽기 전용 모드 가드: --enable-control 비활성(!gate.enabled) 또는 명령 클라이언트 없음(hub.cmd is None)이면 403.
        # (프론트 버튼도 !me.control_enabled로 비활성 — v3 S1 읽기 전용 가드, 백엔드 403 유지)
        if not hub.gate.enabled or hub.cmd is None:
            handler._reply_json(403, {'ok': False, 'error': '제어 기능이 비활성 상태입니다 (읽기 전용 모드)'})
            return True
        # ISO 13850 "정지는 상시 가능": E-STOP은 제어권(lease)과 무관하게 항상 허용.
        # X-Monitor:1 검증은 web_server.do_POST 업스트림에서 이미 수행 (CSRF 방어 유지).
        # 신원 위조 방지: 헤더 토큰이 유효할 때만 rec.owner_id, 무인증/무효 토큰이면 local:<ip>/remote:<ip>로 감사 기록.
        ok_tok, rec_tok, _ = hub.gate.leases.validate(token, touch=False)
        if ok_tok and rec_tok is not None:
            who = rec_tok.owner_id
        else:
            ip = handler.client_address[0] if handler.client_address else 'unknown'
            who = ('local:' if is_local else 'remote:') + str(ip)
        cmd_ok, msg = hub.cmd.estop(owner=who)
        hub.tick(send=True)
        handler._reply_json(200 if cmd_ok else 503, {'ok': cmd_ok, 'message': msg})
        return True

    if path == '/api/estop/clear':
        ok, reason = hub.gate.verify(token)
        if not ok or hub.cmd is None:
            handler._reply_json(403, {'ok': False, 'error': reason})
            return True
        who = hub.gate.owner or 'hmi'
        res = hub.cmd.gateway.clear_estop(owner=who)
        hub.tick(send=True)
        code = 200 if res.ok else (409 if res.data.get('conflict') else 400)
        handler._reply_json(code, {'ok': res.ok, 'message': res.message, 'data': res.data})
        return True

    if path == '/api/manual/servo_off':
        ok, reason = hub.gate.verify(token, is_local=is_local, allow_local_estop=True)
        if not ok or hub.cmd is None:
            handler._reply_json(403, {'ok': False, 'error': reason})
            return True
        who = hub.gate.owner or ('local' if is_local else 'hmi')
        cmd_ok, msg = hub.cmd.servo_off(owner=who)
        hub.tick(send=True)
        handler._reply_json(200 if cmd_ok else 503, {'ok': cmd_ok, 'message': msg})
        return True

    if path == '/api/demo/resume':
        ok, reason = hub.gate.verify(token, is_local=is_local, allow_local_estop=True)
        if not ok or hub.cmd is None:
            handler._reply_json(403, {'ok': False, 'error': reason})
            return True
        who = hub.gate.owner or ('local' if is_local else 'hmi')
        cmd_ok, msg = hub.cmd.reset_demo_estop(owner=who)
        hub.tick(send=True)
        handler._reply_json(200 if cmd_ok else 400, {'ok': cmd_ok, 'message': msg})
        return True

    if not path.startswith('/api/manual/'):
        return False

    ok, reason = hub.gate.verify(token)
    if not ok or hub.cmd is None:
        handler._reply_json(403, {'ok': False, 'error': reason})
        return True
    try:
        body = handler._read_json()
    except Exception as e:
        handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
        return True

    who = hub.gate.owner or 'hmi'
    action = path[len('/api/manual/'):]
    data = {}
    skip_broadcast = False

    if action == 'reset_safety':
        cur_state = hub.last.state if hub.last is not None else None
        res = hub.cmd.gateway.reset_safety(owner=who, robot_state=cur_state)
        cmd_ok, msg, data = res.ok, res.message, res.data
    elif action == 'step_jog':
        cmd_ok, msg, data = hub.cmd.step_jog(
            owner=who,
            dx=body.get('dx', 0.0), dy=body.get('dy', 0.0),
            dz=body.get('dz', 0.0), drz=body.get('drz', 0.0),
            drx=body.get('drx', 0.0), dry=body.get('dry', 0.0),
            vel=body.get('vel', 30.0),
            coord_ref=body.get('coord_ref', 'base'),
        )
    elif action == 'jog_hold':
        cmd_ok, msg, data = hub.cmd.jog_hold(
            owner=who,
            axis=body.get('axis', 6),
            ref=body.get('ref', 0),
            speed_pct=body.get('speed_pct', 20.0),
            deadman_pressed=bool(body.get('deadman_pressed', False)),
            seq=body.get('seq', 0),
            session_key=body.get('session_key') or token,
        )
        if cmd_ok and data.get('action') in ('keepalive', 'drop_stale', 'noop'):
            skip_broadcast = True
    elif action == 'retract_z':
        cmd_ok, msg, data = hub.cmd.retract_z(
            owner=who, dz=body.get('dz', 50.0), vel=body.get('vel', 30.0))
    elif action == 'move_home':
        cur_z = (hub.last.posx[2] if hub.last is not None and hub.last.posx else None)
        cmd_ok, msg = hub.cmd.move_home(
            owner=who, current_z=cur_z,
            safe_z=body.get('safe_z', 120.0), vel_j=body.get('vel_j', 25.0),
        )
    elif action == 'robot_mode':
        moving = bool(hub.last is not None and hub.last.moving)
        cmd_ok, msg = hub.cmd.set_robot_mode(
            owner=who, mode=body.get('mode', ''), moving=moving)
    elif action == 'speed':
        cmd_ok, msg = hub.cmd.set_speed(owner=who, percent=body.get('percent'))
    elif action == 'gripper':
        cmd_ok, msg, data = hub.cmd.gripper(owner=who, action=body.get('action', 'open'))
    else:
        handler._reply_json(404, {'ok': False, 'error': f'알 수 없는 수동 명령: {action}'})
        return True

    if not skip_broadcast:
        hub.tick(send=True)
    locked = (
        not cmd_ok and (
            bool(data.get('locked'))
            or ('잠금 상태' in msg)
            or ('자동 공정' in msg and '수동 제어' in msg)
        )
    )
    conflict = not cmd_ok and bool(data.get('conflict'))
    code = 200 if cmd_ok else (423 if locked else (409 if conflict else 400))
    handler._reply_json(code, {'ok': cmd_ok, 'message': msg, 'data': data})
    return True
