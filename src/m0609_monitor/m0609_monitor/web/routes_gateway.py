"""개발 · 단위테스트 · 스킬 실행용 범용 RobotGateway REST API 라우터."""
import time

from ..core.rbac import RbacPolicy
from .hub import snapshot_dict


def build_state_payload(hub, role='admin'):
    """제어 루프 피드백용 경량 현재 상태 JSON을 생성하고 역할별 RBAC Read 필터를 적용한다 (GET /api/state)."""
    s = hub.last if hub.last is not None else hub.store.snapshot()
    d = snapshot_dict(s, hub.links, time.time())
    op = (
        hub.cmd.operation_status() if hub.cmd is not None else {
            'speed_pct': None, 'estop_latched': False, 'estop_reason': None,
            'op_mode': 'manual', 'auto_owner': None, 'busy': False,
            'packml_state': 'IDLE', 'safe_home_ok': True, 'lease': hub.gate.status(),
        }
    )
    payload = {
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
        'gripper_rad': d.get('gripper_rad'),
        'gripper_fresh': d.get('gripper_fresh', False),
        'posx': d['posx'],
        'posx_fresh': d['posx_fresh'],
        'tcp_calibrated': d['tcp_calibrated'],
        'force': d['force'],
        'force_mag': d['force_mag'],
        'force_fresh': d['force_fresh'],
        'ext_torque': d['ext_torque'],
        'info': d['info'],
        'operation': op,
        'packml_state': op.get('packml_state', 'IDLE'),
        'safe_home_ok': op.get('safe_home_ok', True),
        'lease': op.get('lease', hub.gate.status()),
        'comm': d.get('comm', {}),
    }
    return RbacPolicy.filter_read(role, payload, endpoint='state')


def _reply_gateway_result(handler, res):
    hub = handler.hub
    hub.tick(send=True)
    locked = not res.ok and bool(res.data.get('locked'))
    conflict = not res.ok and bool(res.data.get('conflict'))
    code = 200 if res.ok else (423 if locked else (409 if conflict else 400))
    handler._reply_json(code, {'ok': res.ok, 'message': res.message, 'data': res.data})


def handle_gateway_post(handler, path, token, _is_local):
    """/api/auto/* 및 /api/gateway/* POST 경로를 처리한다. 처리했으면 True."""
    if not (path.startswith('/api/auto/') or path.startswith('/api/gateway/')):
        return False

    hub = handler.hub
    ok_v, code_v, reason, rec = hub.gate.verify_role(token)
    if not ok_v or hub.cmd is None:
        # E-STOP으로 AUTO/DEV Lease가 회수된 직후 후속 모션 요청은 423(GatewayLockedError)으로 명확히 반환
        if hub.cmd is not None and token and hub.cmd.gateway.estop_latched and path.startswith('/api/gateway/'):
            handler._reply_json(
                423,
                {'ok': False, 'message': '비상정지(E-STOP) 잠금으로 실행 권한이 회수되었습니다', 'data': {'locked': True}},
            )
            return True
        handler._reply_json(code_v, {'ok': False, 'error': reason})
        return True
    try:
        body = handler._read_json()
    except Exception as e:
        handler._reply_json(400, {'ok': False, 'error': f'잘못된 JSON: {e}'})
        return True

    gw = hub.cmd.gateway
    who = str(body.get('owner') or (rec.owner_id if rec else None) or hub.gate.owner or 'auto_client')

    if path == '/api/auto/acquire':
        res = gw.acquire_auto_lease(owner=who, token=token, ttl_sec=body.get('ttl_sec'))
        _reply_gateway_result(handler, res)
        return True

    if path == '/api/auto/release':
        res = gw.release_auto_lease(owner=who, token=token, keep_manual=True)
        _reply_gateway_result(handler, res)
        return True

    action = path[len('/api/gateway/'):]
    lease_role = rec.role if rec is not None else 'HMI_MANUAL'
    if lease_role == 'AUTO' or gw.op_mode == 'auto':
        caller = 'auto'
    elif lease_role == 'DEV':
        caller = 'dev'
    else:
        caller = 'manual'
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
            check_start=bool(body.get('check_start', True)),
        )
    elif action == 'follow_joint_path':
        pts = body.get('path_deg') if body.get('path_deg') is not None else body.get('waypoints_deg')
        res = gw.follow_joint_path(
            owner=owner_for_call,
            path_deg=pts,
            vel=body.get('vel', 20.0),
            acc=body.get('acc', 40.0),
            caller=caller,
            check_start=bool(body.get('check_start', True)),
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
    elif action == 'force_down':
        res = gw.force_down(
            owner=owner_for_call,
            push_n=body.get('push_n', 15.0),
            threshold_n=body.get('threshold_n', 10.0),
            hold_sec=body.get('hold_sec', 0.0),
            timeout_sec=body.get('timeout_sec', 10.0),
            min_travel_mm=body.get('min_travel_mm', 0.0),
            stiffness=body.get('stiffness'),
            caller=caller,
        )
    elif action == 'wiggle_place':
        res = gw.wiggle_place(
            owner=owner_for_call,
            target_z_max_mm=body.get('target_z_max_mm', 0.0),
            push_n=body.get('push_n', 20.0),
            amp=body.get('amp'),
            period=body.get('period'),
            timeout_sec=body.get('timeout_sec', 5.0),
            periodic_ref=body.get('periodic_ref', 'tool'),
            stiffness=body.get('stiffness'),
            caller=caller,
        )
    elif action == 'slide_to':
        res = gw.slide_to(
            owner=owner_for_call,
            target_pose_base=body.get('target_pose_base'),
            vel=body.get('vel', 5.0),
            force_limit_n=body.get('force_limit_n', 5.0),
            push_n=body.get('push_n', 5.0),
            timeout_sec=body.get('timeout_sec', 8.0),
            stiffness=body.get('stiffness'),
            caller=caller,
        )
    elif action == 'gripper':
        res = gw.gripper(owner=owner_for_call, action=body.get('action', 'open'), caller=caller)
    else:
        handler._reply_json(404, {'ok': False, 'error': f'알 수 없는 게이트웨이 명령: {action}'})
        return True

    _reply_gateway_result(handler, res)
    return True
