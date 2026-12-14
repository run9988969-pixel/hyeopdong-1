"""개발 · 단위테스트 · 스킬 실행용 범용 RobotGateway REST API 라우터.

팀원 노트북의 파지·배치·MoveIt·커스텀 알고리즘이 메인 PC의 robot_gateway를
동일한 안전 경계(AUTO Lease · E-STOP 래치 · 감사 로그) 아래 원격 호출할 수 있게 한다.
"""
import time

from .hub import snapshot_dict


def build_state_payload(hub):
    """제어 루프 피드백용 경량 현재 상태 JSON을 생성한다 (GET /api/state)."""
    s = hub.last if hub.last is not None else hub.store.snapshot()
    d = snapshot_dict(s, hub.links, time.time())
    return {
        'clock': d['clock'],
        'connected': d['connected'],
        'demo': d['demo'],
        'system': d['system'],
        'grade': d['grade'],
        'state': d['state'],
        'state_name': d['state_name'],
        'state_ko': d['state_ko'],
        'moving': d['moving'],
        'speed': d['speed'],
        'q': d['q'],
        'posx': d['posx'],
        'posx_fresh': d['posx_fresh'],
        'tcp_calibrated': d['tcp_calibrated'],
        'force': d['force'],
        'force_mag': d['force_mag'],
        'force_fresh': d['force_fresh'],
        'ext_torque': d['ext_torque'],
        'info': d['info'],
        'operation': (
            hub.cmd.operation_status() if hub.cmd is not None else {
                'speed_pct': None, 'estop_latched': False, 'estop_reason': None,
                'op_mode': 'manual', 'auto_owner': None, 'busy': False,
            }
        ),
        'comm': d.get('comm', {}),
    }


def _reply_gateway_result(handler, res):
    hub = handler.hub
    hub.tick(send=True)
    locked = not res.ok and bool(res.data.get('locked'))
    code = 200 if res.ok else (423 if locked else 400)
    handler._reply_json(code, {'ok': res.ok, 'message': res.message, 'data': res.data})


def handle_gateway_post(handler, path, token, _is_local):
    """/api/auto/* 및 /api/gateway/* POST 경로를 처리한다. 처리했으면 True."""
    if not (path.startswith('/api/auto/') or path.startswith('/api/gateway/')):
        return False

    hub = handler.hub
    ok, reason = hub.gate.verify(token)
    if not ok or hub.cmd is None:
        handler._reply_json(403, {'ok': False, 'error': reason})
        return True
    try:
        body = handler._read_json()
    except Exception as e:
        handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
        return True

    gw = hub.cmd.gateway
    who = str(body.get('owner') or hub.gate.owner or 'auto_client')

    if path == '/api/auto/acquire':
        res = gw.acquire_auto_lease(owner=who)
        _reply_gateway_result(handler, res)
        return True

    if path == '/api/auto/release':
        res = gw.release_auto_lease(owner=who)
        _reply_gateway_result(handler, res)
        return True

    action = path[len('/api/gateway/'):]
    caller = 'auto' if gw.op_mode == 'auto' else 'manual'
    owner_for_call = gw.auto_owner if (caller == 'auto' and gw.auto_owner == who) else who

    if action == 'move_line':
        res = gw.move_line(
            owner=owner_for_call,
            pos=body.get('pos'),
            vel=body.get('vel', 60.0),
            acc=body.get('acc', 80.0),
            coord_ref=body.get('coord_ref', 'base'),
            mode=body.get('mode', 'abs'),
            user_coord_id=body.get('user_coord_id'),
            caller=caller,
        )
    elif action == 'move_joint':
        res = gw.move_joint(
            owner=owner_for_call,
            pos_deg=body.get('pos_deg'),
            vel=body.get('vel', 30.0),
            acc=body.get('acc', 40.0),
            mode=body.get('mode', 'abs'),
            caller=caller,
        )
    elif action == 'move_joint_path':
        res = gw.move_joint_path(
            owner=owner_for_call,
            waypoints_deg=body.get('waypoints_deg'),
            vel=body.get('vel', 30.0),
            acc=body.get('acc', 40.0),
            caller=caller,
        )
    elif action == 'force':
        res = gw.force_control(
            owner=owner_for_call,
            enable=body.get('enable', True),
            f_target=body.get('f_target'),
            f_dir=body.get('f_dir'),
            stiffness=body.get('stiffness'),
            coord_ref=body.get('coord_ref', 'base'),
            user_coord_id=body.get('user_coord_id'),
            mod=body.get('mod', 0),
            caller=caller,
        )
    elif action == 'gripper':
        res = gw.gripper(owner=owner_for_call, action=body.get('action', 'open'), caller=caller)
    else:
        handler._reply_json(404, {'ok': False, 'error': f'알 수 없는 게이트웨이 명령: {action}'})
        return True

    _reply_gateway_result(handler, res)
    return True
