"""로봇 셀 상태 단일 해석기 (순수·무상태) — v3 §3 `core/cell_state`.

`Hub.tick(send=True)`가 4개 입력 딕셔너리를 읽어 `derive_cell_state()`를 호출하고
SSE 페이로드에 `d['cell_state']`를 탑재한다. 프론트(app.js/safety.js/process.js)는
이 단일 해석기의 출력만 소비한다(구 `status_model.js` 분류 로직 대체).

설계 원칙:
- 무상태·무부수: 동일 입력 → 동일 출력 (parity 테스트 가능, 스냅샷 단위 검증).
- 불변 티어 문구/구조는 구 분류기(`web_static/panels/status_model.js`)를 따라 parity를 유지하고,
  의도적 변경 6건은 v3 스펙을 따른다
  (상세: `docs/archive/group_bc_revised_execution_plan.md` §3 Stage 2).
- `check_start_preflight()`는 `/api/process/start`의 lease 반납 선행 검사(S2) 단일 구현.
"""
from typing import Any, Dict, List, Optional, Tuple

# process.js ACTIVE_FSM 통일 기준 (일시정지·주문 시작 버튼 제어)
ACTIVE_FSM = frozenset({'PLANNING', 'PICKING', 'REGRASPING', 'PLACING', 'VERIFYING', 'RUNNING'})

# PackML 중단(래치) 상태
_ABORTED_STATES = frozenset({'ABORTED', 'ABORTING'})

# DsrState 핵심 값
_DSR_SERVO_OFF = 3
_DSR_SAFE_STOP = 5
_DSR_HW_ESTOP = 6
_DSR_RECOVERY = 8
_DSR_LIMIT_STOP = (9, 10)
_DSR_NOT_READY = (0, 15)


def _safe_int(v: Any, default: int = 0) -> int:
    """비정수·None 입력에도 SSE projection이 깨지지 않도록 하는 방어 변환."""
    try:
        return int(v)
    except (TypeError, ValueError):
        return default


# ---------------------------------------------------------------------------
# 입력 추출 (v3 §3.1 입력 계약 — 누락 시 기본값)
# ---------------------------------------------------------------------------
def _inputs(snap_d: Dict[str, Any], operation: Dict[str, Any],
            process: Dict[str, Any], control: Dict[str, Any]) -> Dict[str, Any]:
    snap_d = snap_d or {}
    operation = operation or {}
    process = process or {}
    control = control or {}
    info = snap_d.get('info') or {}

    # auth_dsr_state: operation['dsr_state'] 우선, 없으면 snap_d['state']
    dsr = operation.get('dsr_state')
    if dsr is None:
        dsr = snap_d.get('state')

    return {
        'connected': bool(snap_d.get('connected', False)),
        'demo': bool(snap_d.get('demo', False)),
        'robot_mode': info.get('mode'),
        'moving': bool(snap_d.get('moving', False)),
        'dsr_state': dsr,
        'estop_latched': bool(operation.get('estop_latched', False)),
        'estop_reason': operation.get('estop_reason') or '',
        'driver_unresponsive': bool(operation.get('driver_unresponsive', False)),
        'op_mode': operation.get('op_mode', 'manual'),
        'packml_state': operation.get('packml_state', 'IDLE'),
        'safe_home_ok': bool(operation.get('safe_home_ok', True)),
        # process
        'proc_connected': bool(process.get('connected', False)),
        'fsm_state': process.get('fsm_state') or 'OFFLINE',
        'active_order_id': process.get('active_order_id') or '',
        'unresolved_count': _safe_int(process.get('unresolved_count')),
        'orders': process.get('orders') or [],
        # control
        'control_enabled': bool(control.get('enabled', False)),
        'control_locked': bool(control.get('locked', False)),
        'control_owner': control.get('owner'),
        'lease_role': control.get('lease_role'),
    }


# ---------------------------------------------------------------------------
# 14단계 우선순위 분류 → (status, recovery)
#   status: key/level/icon/title/subtitle/banner/pill/can_jump_manual
#   recovery: None 또는 dict(kind/heading/need_hazard_ack/steps/buttons/primary_btn)
# ---------------------------------------------------------------------------
def _classify(i: Dict[str, Any]) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
    connected = i['connected']
    demo = i['demo']
    dsr = i['dsr_state']
    latched = i['estop_latched']
    packml = i['packml_state']
    robot_mode = i['robot_mode']
    moving = i['moving']
    safe_home = i['safe_home_ok']
    driver_unresp = i['driver_unresponsive']
    op_mode = i['op_mode']
    why = f" ({i['estop_reason']})" if i['estop_reason'] else ''
    aborted = latched or packml in _ABORTED_STATES

    # 1) 연결 끊김
    if not connected and not demo:
        return {
            'key': 'disconnected', 'level': 'lost', 'icon': '○',
            'title': '로봇 연결 끊김',
            'subtitle': '드라이버 신호가 들어오지 않습니다 — 브링업·네트워크 설정을 확인하세요.',
            'banner': '○ 로봇과 연결되지 않음 — 브링업 및 네트워크 상태를 확인하세요',
            'pill': '연결 끊김', 'can_jump_manual': False,
        }, None

    # 2) 물리 안전정지: hw_estop(6) → limit_stop(9,10) → servo_off(3) → safe_stop(5)
    if dsr == _DSR_HW_ESTOP:
        return {
            'key': 'hw_estop', 'level': 'stop', 'icon': '■',
            'title': '물리 비상정지 버튼 눌림 (EMERGENCY_STOP)',
            'subtitle': '제어박스 또는 티칭펜던트의 빨간 비상정지 버튼을 먼저 시계방향으로 돌려 해제하세요.',
            'banner': '■ 물리 E-STOP 버튼 눌림 — 제어박스/TP 빨간 버튼을 먼저 돌려 해제하세요',
            'pill': '물리 E-STOP', 'can_jump_manual': True,
        }, {
            'kind': 'hw_estop', 'heading': '물리 비상정지 복구 순서', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '현장 제어박스·TP의 빨간 비상정지 버튼을 시계방향으로 돌려 해제 (자동 감지됨)'},
                {'state': 'next', 'text': '해제 후 아래 [안전정지·서보 리셋] 버튼 클릭'},
                {'state': 'next', 'text': '서보 복구 후 [✓ 복구 종료 (IDLE)] 클릭'},
            ],
            'buttons': ['reset'], 'primary_btn': None,
        }
    if dsr in _DSR_LIMIT_STOP:
        label = 'SAFE_STOP2(9)' if dsr == 9 else 'SAFE_OFF2(10)'
        return {
            'key': 'limit_stop', 'level': 'stop', 'icon': '■',
            'title': f'관절·영역 한계 위반 정지 ({label})',
            'subtitle': '리셋으로 복구 모드(RECOVERY)에 진입한 뒤, 수동 조그로 한계 영역에서 벗어나야 합니다.',
            'banner': f'■ 한계 위반 정지 ({label}) — [안전정지·서보 리셋] 후 탈출 조그 필요',
            'pill': '한계 위반 정지', 'can_jump_manual': True,
        }, {
            'kind': 'limit_stop', 'heading': '한계 위반 복구 순서 (3단계)', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '주변 간섭을 확인한 뒤 [안전정지·서보 리셋] 클릭 → 복구 모드(RECOVERY) 진입'},
                {'state': 'next', 'text': '아래 조그 또는 [+50mm 수직 후퇴]로 한계 영역 안쪽으로 탈출'},
                {'state': 'next', 'text': '탈출 완료 후 [✓ 복구 종료 (IDLE)] 클릭'},
            ],
            'buttons': ['grip_open', 'reset'], 'primary_btn': 'reset',
        }
    if dsr == _DSR_SERVO_OFF:
        return {
            'key': 'servo_off', 'level': 'stop', 'icon': '⚡',
            'title': '서보 전원 차단됨 (SAFE_OFF)',
            'subtitle': '모터 전원이 꺼져 모든 이동이 거부됩니다 — 장애물 제거 후 서보를 다시 켜세요.',
            'banner': '⚡ 서보 차단 상태 (SAFE_OFF) — 원인 해결 후 [안전정지·서보 리셋] 필요',
            'pill': '서보 OFF', 'can_jump_manual': True,
        }, {
            'kind': 'servo_off', 'heading': '서보 차단 복구 순서 (2단계)', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '필요 시 [그리퍼 열기]로 끼임을 해소한 뒤 [안전정지·서보 리셋] 클릭 (서보 ON · IDLE 복귀)'},
                {'state': 'next', 'text': '리셋 후 연속 조그(Hold-to-Run) 또는 [+50mm 수직 후퇴] · [⌂ 안전 홈 복귀]로 안전 자세 확보'},
            ],
            'buttons': ['grip_open', 'reset'], 'primary_btn': 'reset',
        }
    if dsr == _DSR_SAFE_STOP:
        return {
            'key': 'safe_stop', 'level': 'stop', 'icon': '■',
            'title': '충돌·외력 안전정지 (SAFE_STOP)',
            'subtitle': '충돌이나 외력 초과로 제어기가 정지했습니다 — 끼임을 먼저 풀고 리셋하세요.',
            'banner': '■ 충돌·외력 안전정지 (SAFE_STOP) — 끼임 해소 후 [안전정지·서보 리셋] 필요',
            'pill': '안전정지', 'can_jump_manual': True,
        }, {
            'kind': 'safe_stop', 'heading': '충돌 안전정지 복구 순서 (2단계)', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '블록 끼임·과압 시 먼저 [그리퍼 열기]로 장력을 푼 뒤 [안전정지·서보 리셋] 클릭 (IDLE 복귀)'},
                {'state': 'next', 'text': '리셋 후 외력을 보며 연속 조그(Hold-to-Run) 또는 [+50mm 수직 후퇴]로 천천히 이탈'},
            ],
            'buttons': ['grip_open', 'reset'], 'primary_btn': 'reset',
        }

    # 3) 리셋 진행 중 (CLEARING)
    if packml == 'CLEARING':
        return {
            'key': 'clearing', 'level': 'warn', 'icon': '▲',
            'title': '안전 복구 리셋 진행 중 (CLEARING)',
            'subtitle': '제어기가 서보를 켜고 상태를 전환하는 중입니다. 잠시만 기다려주세요.',
            'banner': '▲ 안전정지·서보 리셋 진행 중 (CLEARING)...',
            'pill': '리셋 중', 'can_jump_manual': False,
        }, {
            'kind': 'clearing', 'heading': '안전 복구 진행 중', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '제어기 상태 전환(STANDBY/RECOVERY) 응답 대기 중...'},
            ],
            'buttons': [], 'primary_btn': None,
        }

    # 4) 안전 알람 · 드라이버 무응답 ABORTED 래치 (SW 해제 불가)
    #    [의도적 변경 1] buttons: 옛 ['reset'] → ['grip_open', 'reset'] (v3 스펙)
    if aborted and (driver_unresp or (dsr is None and not demo)):
        return {
            'key': 'alarm_unresponsive', 'level': 'stop', 'icon': '■',
            'title': '안전 알람 · 드라이버 응답 없음 (ABORTED)',
            'subtitle': f'드라이버 상태를 확인할 수 없어 SW 해제가 차단되었습니다{why} — TP·메인 PC 브링업을 확인하세요.',
            'banner': f'■ 안전 알람 · 드라이버 무응답{why} — TP/브링업 확인 후 [안전정지·서보 리셋] 필요',
            'pill': '알람 · 무응답', 'can_jump_manual': True,
        }, {
            'kind': 'alarm_unresponsive', 'heading': '안전 알람 · 드라이버 무응답 조치 순서', 'need_hazard_ack': True,
            'steps': [
                {'state': 'now', 'text': '제어기·티칭펜던트(TP)의 빨간 불 및 알람 코드(예: 인버터·엔코더 오류)를 확인하세요'},
                {'state': 'next', 'text': '원인 해결 후 아래 [안전정지·서보 리셋]을 시도하세요 (타임아웃 시 메인 PC 브링업 재시작 필요)'},
                {'state': 'next', 'text': '드라이버가 정상 응답하면 [✓ 복구 종료 (IDLE)]로 복귀'},
            ],
            'buttons': ['grip_open', 'reset'], 'primary_btn': 'reset',
        }

    # 5) [의도적 변경 2] dsr=8 && 래치 → dsr_recovery_latched (옛: sw_estop 우선)
    if aborted and dsr == _DSR_RECOVERY:
        return {
            'key': 'dsr_recovery_latched', 'level': 'stop', 'icon': '■',
            'title': '비상정지 잠금 + 드라이버 복구 모드 (RECOVERY)',
            'subtitle': f'안전정지 래치와 드라이버 복구 모드(RECOVERY)가 동시에 감지되었습니다{why} — 탈출 조그 후 [복구 종료]가 필요합니다.',
            # v3 결함수정(결함 3·chg2 문구): 노출 버튼은 clear_estop([비상정지 해제])이므로
            # 안내 문구도 [비상정지 해제]를 참조해야 한다(구 [안전정지·서보 리셋]은 reset 버튼
            # 명명이나 이 분기는 reset을 노출하지 않음). 순서도 스텝(해제→조그→복구 종료)과
            # 일치시켜 배너의 뒤바뀐 "탈출 조그 후 해제" 서술을 교정한다.
            'banner': f'■ 비상정지 잠금 + RECOVERY(8){why} — [비상정지 해제] → 탈출 조그 → [복구 종료] 순서 필요',
            'pill': '잠금 + 복구 모드', 'can_jump_manual': True,
        }, {
            'kind': 'dsr_recovery_latched', 'heading': '비상정지 + 복구 모드 동시 해제 순서', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '원인 확인 후 [비상정지 해제]로 래치를 해제하세요 (드라이버 RECOVERY 유지)'},
                {'state': 'next', 'text': '[수동 제어 활성화] 후 조그·[+50mm 수직 후퇴]로 한계 영역을 탈출하세요'},
                {'state': 'next', 'text': '탈출 완료 후 [✓ 복구 종료 (IDLE)] 클릭'},
            ],
            'buttons': ['grip_open', 'clear_estop'], 'primary_btn': 'clear_estop',
        }

    # 6) 소프트웨어 E-STOP 잠금 (ABORTED / ABORTING, 드라이버는 정상·dsr≠8)
    if aborted:
        drv_ready = dsr == 1
        return {
            'key': 'sw_estop', 'level': 'stop', 'icon': '■',
            'title': '비상정지 잠금 중 (드라이버 STANDBY 복귀됨)' if drv_ready else '비상정지(E-STOP) 잠금 중',
            'subtitle': (
                f'로봇 드라이버는 대기(STANDBY)로 복귀했습니다. 아비터 안전 잠금만 남아 있습니다{why} — [비상정지 해제]를 누르면 즉시 복귀합니다.'
                if drv_ready else
                f'서보 ON 상태로 즉시 급정지되었습니다{why} — 원인 확인 후 잠금을 해제하세요.'
            ),
            'banner': (
                f'■ 드라이버 정상(STANDBY) · 아비터 잠금 유지 중{why} — [비상정지 해제] 클릭 시 즉시 복귀'
                if drv_ready else
                f'■ 비상정지(E-STOP) 잠금 중{why} — 원인 확인 후 [비상정지 해제] 필요'
            ),
            'pill': '잠금 해제 대기' if drv_ready else 'E-STOP 잠금', 'can_jump_manual': True,
        }, {
            'kind': 'sw_estop', 'heading': '비상정지 잠금 해제 순서', 'need_hazard_ack': False,
            'steps': [
                {'state': 'done', 'text': '드라이버 STANDBY(1) 복귀 확인됨 (아비터 안전 잠금만 유지 중)' if drv_ready else '서보 ON 유지 급정지 완료 (후속 모션·자동 공정 차단됨)'},
                {'state': 'now', 'text': '정지 원인을 확인한 뒤 아래 [비상정지 해제] 클릭'},
                {'state': 'next', 'text': '해제 직후 [+50mm 수직 후퇴] · 조그로 즉시 복구 가능'},
            ],
            'buttons': ['grip_open', 'clear_estop'], 'primary_btn': 'clear_estop',
        }

    # 7) [의도적 변경 3] 비래치 응답 대기 (driver_unresponsive 또는 dsr None) — 옛은 dsr===null만
    if (driver_unresp or dsr is None) and not demo:
        return {
            'key': 'driver_waiting', 'level': 'warn', 'icon': '▲',
            'title': '드라이버 응답 대기 (상태 확인 중)',
            'subtitle': '관절 토픽은 수신 중이지만 dsr_controller2 서비스 응답이 아직 없습니다.',
            'banner': '▲ 드라이버(dsr_controller2) 서비스 응답 대기 중 — 브링업·제어기 상태를 확인하세요',
            'pill': '상태 확인 중', 'can_jump_manual': False,
        }, None

    # 8) [의도적 변경 4] 제어기 초기화/미준비 (dsr 0 또는 15) — 옛은 idle_ready fallback
    if dsr in _DSR_NOT_READY:
        return {
            'key': 'dsr_not_ready', 'level': 'warn', 'icon': '▲',
            'title': '제어기 미준비 (초기화 진행)',
            'subtitle': f'드라이버가 아직 준비되지 않았습니다 (DsrState={dsr}) — 제어기 초기화 완료 후 대기하세요.',
            'banner': f'▲ 제어기 미준비 (DsrState={dsr}) — 초기화 완료 대기',
            'pill': '제어기 미준비', 'can_jump_manual': False,
        }, None

    # 9) 제어기 한계 탈출 모드 (DsrState=8 RECOVERY, 비래치)
    if dsr == _DSR_RECOVERY:
        return {
            'key': 'dsr_recovery', 'level': 'warn', 'icon': '▲',
            'title': '한계 탈출 복구 모드 (RECOVERY)',
            'subtitle': '조그와 +50mm 수직 후퇴만 허용됩니다 — 한계 영역을 벗어난 뒤 복구를 종료하세요.',
            'banner': '▲ 제어기 복구 모드 (RECOVERY) — 조그/후퇴로 한계 영역 탈출 후 [✓ 복구 종료] 클릭',
            'pill': '탈출 복구 중', 'can_jump_manual': True,
        }, {
            'kind': 'dsr_recovery', 'heading': '한계 영역 탈출 순서', 'need_hazard_ack': False,
            'steps': [
                {'state': 'done', 'text': '안전정지 리셋 및 RECOVERY(8) 진입 완료'},
                {'state': 'now', 'text': '[수동 제어 활성화] 체크 후 아래 조그 · [+50mm 수직 후퇴]로 한계 영역 탈출 (홈/자동 잠김)'},
                {'state': 'next', 'text': '안전 영역으로 돌아오면 아래 [✓ 복구 종료 (IDLE)] 클릭'},
            ],
            'buttons': ['exit_recovery'], 'primary_btn': 'exit_recovery',
        }

    # 10) PackML 수동 복구 상태 (MANUAL_RECOVERY)
    if packml == 'MANUAL_RECOVERY':
        return {
            'key': 'manual_recovery', 'level': 'warn', 'icon': '▲',
            'title': '수동 복구 작업 중 (MANUAL_RECOVERY)',
            'subtitle': (
                '안전 자세가 확인되었습니다 — [✓ 복구 종료 (IDLE)]를 눌러 정상 대기로 돌아가세요.'
                if safe_home else
                '필요 시 수직 후퇴·안전 홈 복귀로 자세를 정리한 뒤 [✓ 복구 종료 (IDLE)]를 누르세요.'
            ),
            'banner': '▲ 수동 복구 중 (MANUAL_RECOVERY) — 자세 정리 후 [✓ 복구 종료 (IDLE)] 클릭',
            'pill': '수동 복구 중', 'can_jump_manual': True,
        }, {
            'kind': 'manual_recovery', 'heading': '수동 복구 마무리 순서', 'need_hazard_ack': False,
            'steps': [
                {'state': 'done', 'text': '제어기 리셋 완료 (서보 ON · STANDBY)'},
                {
                    'state': 'done' if safe_home else 'now',
                    'text': '기준 홈 자세 확인됨 (safe_home_ok)' if safe_home else '필요 시 [수동 제어 활성화] 후 [+50mm 수직 후퇴] · [⌂ 안전 홈 복귀] 실행',
                },
                {
                    'state': 'now' if safe_home else 'next',
                    'text': '정리가 끝났으면 아래 [✓ 복구 종료 (IDLE)] 클릭해 정상 대기 복귀',
                },
            ],
            'buttons': ['exit_recovery'], 'primary_btn': 'exit_recovery',
        }

    # 11) 자동 공정 일시정지 (HELD)
    #     [의도적 변경 5] buttons: 옛 [] → ['enter_manual', 'stop_auto'] (HELD 탈출 수단, v3 B6-4)
    if packml == 'HELD':
        return {
            'key': 'held', 'level': 'warn', 'icon': '▲',
            'title': '자동 공정 일시정지 (HELD)',
            'subtitle': '감속 정지 및 힘제어 해제 상태입니다 — 공정 재개(RESUME) 또는 수동 복구 전환이 가능합니다.',
            'banner': '▲ 자동 공정 일시정지 (HELD) — 재개 또는 종료 대기 중',
            'pill': '일시정지 (HELD)', 'can_jump_manual': True,
        }, {
            'kind': 'held', 'heading': '자동 공정 일시정지 상태', 'need_hazard_ack': False,
            'steps': [
                {'state': 'done', 'text': '감속 정지 및 힘/순응제어 자동 해제 완료'},
                {'state': 'now', 'text': '공정 이상이 없으면 자동 공정을 재개(RESUME)하거나 종료(STOP_AUTO)하세요'},
            ],
            'buttons': ['enter_manual', 'stop_auto'], 'primary_btn': None,
        }

    # 12) 자동 공정 실행 중 (EXECUTE 단독)
    #     [의도적 변경 6] 옛 `opMode === 'auto'` 단독 조건 제거 → packml EXECUTE만
    if packml == 'EXECUTE':
        return {
            'key': 'execute', 'level': 'info', 'icon': '●',
            'title': '자동 공정 실행 중 (EXECUTE)',
            'subtitle': '블록 조립 공정이 자동 실행 중입니다 — 수동 조작은 잠겨 있으며 긴급 시 상단 [■ E-STOP]을 누르세요.',
            'banner': '', 'pill': '자동 실행 중', 'can_jump_manual': False,
        }, None

    # 13) 직접교시 모드 (robotMode=0)
    if robot_mode == 0:
        return {
            'key': 'direct_teach', 'level': 'warn', 'icon': '✋',
            'title': '직접교시 모드 (손 조작 활성)',
            'subtitle': '로봇 손목의 직접교시 버튼을 누른 채 손으로 움직일 수 있습니다 — PC 조그·홈은 잠겨 있습니다.',
            'banner': '✋ 직접교시(손 조작) 모드 활성 — 손목 버튼으로 손 조작 가능 · PC 조그/홈 차단됨 (복귀 시 [PC 원격제어] 클릭)',
            'pill': '직접교시 (손)', 'can_jump_manual': True,
        }, {
            'kind': 'direct_teach', 'heading': '직접교시(손 조작) 진행 중', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '로봇 손목 버튼을 누른 채 손으로 원하는 위치에 맞추고, 필요 시 티칭 좌표를 캡처하세요'},
                {'state': 'next', 'text': '손 조작을 끝내고 로봇에서 떨어진 뒤 아래 [PC 원격제어] 버튼을 눌러 복귀하세요'},
            ],
            'buttons': [], 'primary_btn': None,
        }

    # 14) 정상 대기(IDLE) — 홈 미복귀 / 완전 정상
    if not safe_home:
        return {
            'key': 'idle_not_home', 'level': 'ok', 'icon': '●',
            'title': '수동 이동 중 (IDLE)' if moving else '정상 대기 · 홈 미복귀 (IDLE)',
            'subtitle': '수동 조그·티칭은 바로 가능하지만, 자동 공정 시작 전 [⌂ 안전 홈 복귀]가 필요합니다.',
            'banner': '', 'pill': '이동 중' if moving else '대기 · 홈 미복귀', 'can_jump_manual': False,
        }, {
            'kind': 'not_home', 'heading': '자동 공정 전 확인', 'need_hazard_ack': False,
            'steps': [
                {'state': 'now', 'text': '현재 홈 자세에서 벗어나 있습니다 — 자동 공정을 시작하려면 아래 [⌂ 안전 홈 복귀]를 실행하세요.'},
            ],
            'buttons': [], 'primary_btn': None,
        }
    return {
        'key': 'idle_ready', 'level': 'ok', 'icon': '●',
        'title': '이동 중 (IDLE)' if moving else '정상 대기 · 이동 가능 (IDLE)',
        'subtitle': '조작하려면 상단 [제어권 획득]을 누르세요 (보기·좌표 티칭 캡처는 제어권 없이 가능).',
        'banner': '', 'pill': '이동 중' if moving else '정상 대기', 'can_jump_manual': False,
    }, None


# ---------------------------------------------------------------------------
# gates (인터락) — estop / manual_motion / process
# ---------------------------------------------------------------------------
def _gates(i: Dict[str, Any], status: Dict[str, Any]) -> Dict[str, Any]:
    dsr = i['dsr_state']
    packml = i['packml_state']
    latched = i['estop_latched']
    key = status['key']
    ctrl_enabled = i['control_enabled']

    # estop 게이트: control.enabled이면 항상 허용 (ISO 13850 — S1)
    estop_gate = {'allowed': bool(ctrl_enabled)}

    # manual_motion 게이트
    stopped_or_latched = key in ('hw_estop', 'limit_stop', 'servo_off', 'safe_stop',
                                 'alarm_unresponsive', 'dsr_recovery_latched', 'sw_estop', 'clearing')
    reason = ''
    allow_arm = ctrl_enabled and not stopped_or_latched
    # 조그·후퇴·그리퍼 닫기: 안전정지/래치/복구모드/HELD(auto)에서 물리 차단
    allow_motion = ctrl_enabled and not stopped_or_latched and dsr not in _DSR_NOT_READY
    if dsr == _DSR_RECOVERY:
        allow_motion = ctrl_enabled  # RECOVERY(8): 탈출 조그·후퇴만 허용 (is_motion_allowed와 일치)
    allow_home = ctrl_enabled and not stopped_or_latched and dsr != _DSR_RECOVERY and dsr not in _DSR_NOT_READY
    allow_grip_open = bool(ctrl_enabled) and (stopped_or_latched or dsr == _DSR_RECOVERY)  # 정지/래치 중 그리퍼 열기 예외
    allow_direct_teach = ctrl_enabled and not stopped_or_latched and packml not in ('EXECUTE', 'HELD')
    allow_pc_mode = ctrl_enabled and not stopped_or_latched
    if not allow_motion:
        reason = '안전정지·래치 또는 복구 모드 상태에서는 수동 이동이 차단됩니다'
    manual_motion = {
        'allowed': bool(allow_motion),
        'allow_arm': bool(allow_arm),
        'allow_home': bool(allow_home),
        'allow_grip_open_override': bool(allow_grip_open),
        'allow_direct_teach': bool(allow_direct_teach),
        'allow_pc_mode': bool(allow_pc_mode),
        'reason': reason,
    }

    # process 게이트
    fsm_state = i['fsm_state']
    proc_connected = i['proc_connected']
    unresolved = i['unresolved_count']
    can_start_new = proc_connected and fsm_state == 'IDLE' and unresolved == 0 and i['safe_home_ok']
    can_resume = proc_connected and packml == 'HELD' and fsm_state in ('IDLE', 'PAUSED')
    can_pause = proc_connected and fsm_state in ACTIVE_FSM
    p_reason = ''
    if not proc_connected:
        p_reason = 'FSM(아비터) 미연결'
    elif unresolved > 0:
        p_reason = '미해결 중단 단계가 남아 있습니다'
    elif not can_start_new and fsm_state == 'IDLE' and not i['safe_home_ok']:
        p_reason = '안전 홈 복귀 필요 (safe_home_ok)'
    process_gate = {
        'can_start_new': bool(can_start_new),
        'can_resume_paused': bool(can_resume),
        'can_pause': bool(can_pause),
        'reason': p_reason,
    }

    return {'estop': estop_gate, 'manual_motion': manual_motion, 'process': process_gate}


# ---------------------------------------------------------------------------
# fsm 배지/카드
# ---------------------------------------------------------------------------
def _fsm(i: Dict[str, Any]) -> Dict[str, Any]:
    connected = i['proc_connected']
    state = i['fsm_state'] or 'OFFLINE'
    is_active = state in ACTIVE_FSM
    if not connected:
        badge = 'offline'
    elif state in ('ABORTED',):
        badge = 'stop'
    elif is_active:
        badge = 'running'
    elif state in ('PAUSED', 'PAUSED_REFILL', 'PAUSED_VERIFY'):
        badge = 'warn'
    elif state == 'WAITING_PICKUP':
        badge = 'pickup'
    else:
        badge = 'idle'
    intervention = 'none'
    if state in ('PAUSED_REFILL',):
        intervention = 'refill'
    elif state in ('PAUSED_VERIFY',):
        intervention = 'verify'
    elif i['unresolved_count'] > 0:
        intervention = 'interrupted'
    return {
        'connected': bool(connected),
        'state': state,
        'is_active': bool(is_active),
        'badge_class': badge,
        'show_home_warn': bool(connected and state == 'IDLE' and not i['safe_home_ok']),
        'show_pickup_card': bool(connected and state == 'WAITING_PICKUP'),
        'intervention': intervention,
    }


# ---------------------------------------------------------------------------
# 공개 API: derive_cell_state
# ---------------------------------------------------------------------------
def derive_cell_state(snap_d: Dict[str, Any], operation: Dict[str, Any],
                      process: Dict[str, Any], control: Dict[str, Any]) -> Dict[str, Any]:
    """4개 입력 딕셔너리 → cell_state 스키마(status/recovery/gates/fsm). 순수 함수."""
    i = _inputs(snap_d, operation, process, control)
    status, recovery = _classify(i)
    return {
        'status': status,
        'recovery': recovery,
        'gates': _gates(i, status),
        'fsm': _fsm(i),
    }


# ---------------------------------------------------------------------------
# 공개 API: check_start_preflight (S2 — /api/process/start lease 반납 선행 검사)
# ---------------------------------------------------------------------------
def check_start_preflight(cell_state: Dict[str, Any], process: Dict[str, Any],
                          order_id: str) -> Tuple[bool, str, str]:
    """주문 시작 사전 조건 검사 (단일 구현 — v3 §3.3/§S2, 계획서 §4). -> (ok, error_code, reason)

    routes_process.py가 HMI_MANUAL lease를 반납하기 전에 호출한다 — 위반 시 lease를
    건드리지 않고 409 Conflict를 반환한다. 서버는 클릭 시점에 이 검사를 권위적으로
    재실행한다(프론트 `gates.process.can_start_new` 자문 결과를 신뢰하지 않음) → TOCTOU 방어.

    Args:
        cell_state: 로봇/게이트웨이 원시 상태 딕셔너리 (**SSE projection 객체가 아님**) —
            `estop_latched` / `dsr_state` / `driver_unresponsive` / `packml_state` /
            `safe_home_ok` / `demo` 를 읽는다. (routes_process.py는 `gateway.status()` + demo를 전달)
        process: 공정 상태 딕셔너리(`fsm_bridge.process_status()`) —
            `connected` / `fsm_state` / `unresolved_count` / `orders`({order_id,status} 리스트)를 읽는다.
        order_id: 시작할 주문 ID.

    v3 에러 코드(§3.3): E_FSM_OFFLINE / E_GW_ESTOP_LATCHED(비상정지·ABORTED 잠금) /
        E_DRV_UNRESPONSIVE / E_FSM_UNRESOLVED_STEPS / E_FSM_INVALID_STATE /
        E_ORDER_NOT_STARTABLE / E_GW_SAFE_HOME_REQ
    """
    cell_state = cell_state or {}
    process = process or {}
    packml = str(cell_state.get('packml_state') or 'IDLE').upper()

    # 1) FSM 연결됨
    if not process.get('connected', False):
        return False, 'E_FSM_OFFLINE', 'FSM(아비터)에 연결되어 있지 않습니다 — block_fsm_node 상태를 확인하세요'

    # 2) 비상정지/ABORTED 잠금 (v3 §3.3: E_GW_ESTOP_LATCHED는 비상정지·ABORTED 잠금 모두 커버)
    if cell_state.get('estop_latched', False) or packml in ('ABORTED', 'ABORTING'):
        return False, 'E_GW_ESTOP_LATCHED', '아비터가 비상정지(ABORTED) 잠금 상태입니다 — [수동 제어] 탭에서 비상정지 해제 후 다시 시작하세요'

    # 3) 드라이버 응답 정상 — 무응답 플래그가 권위 지표 (mark_driver_unresponsive: 폴링 타임아웃/치명 알람).
    #    dsr_state is None은 '폴링 전 초기/대기' 상태일 수 있어_hard 차단하지 않는다(wip 동일: dsr=None 허용).
    #    실제 안전정지 상태(DsrState) 차단은 아비터(권위) + cell_state 분류(자문 UI)가 담당.
    if cell_state.get('driver_unresponsive', False):
        return False, 'E_DRV_UNRESPONSIVE', '드라이버(dsr_controller2) 응답이 없습니다 — 브링업 및 제어기 상태를 확인하세요'

    # 4) 미해결 중단 단계 없음
    unresolved = _safe_int(process.get('unresolved_count'))
    if unresolved > 0:
        return False, 'E_FSM_UNRESOLVED_STEPS', f'미해결 중단 단계가 {unresolved}건 남아 있습니다 — RETRY 또는 SKIP으로 먼저 해결하세요'

    # 5) fsm_state가 IDLE/PAUSED (WAITING_PICKUP 등 실행 중 상태도 비허용)
    fsm_state = str(process.get('fsm_state') or 'OFFLINE').upper()
    if fsm_state not in ('IDLE', 'PAUSED'):
        return False, 'E_FSM_INVALID_STATE', f'주문 시작은 IDLE/PAUSED 상태에서만 가능합니다 (현재: {fsm_state})'

    # 6) 대상 주문이 QUEUED(신규) 또는 PAUSED(이어하기)
    oid = str(order_id or '').strip()
    order = next((o for o in (process.get('orders') or [])
                  if str((o or {}).get('order_id') or '') == oid), None)
    order_status = str((order or {}).get('status') or '').upper()
    if order_status not in ('QUEUED', 'PAUSED'):
        return False, 'E_ORDER_NOT_STARTABLE', f'대상 주문이 없거나 시작할 수 없는 상태입니다 (order_id={oid}, 상태: {order_status or "없음"})'

    # 7) safe_home_ok 조건부 면제: HELD + 대상 주문 PAUSED(이어하기)일 때만 면제, 신규(IDLE)는 강제
    resume_paused = (packml == 'HELD' and order_status == 'PAUSED')
    if not resume_paused and not cell_state.get('safe_home_ok', True) and not cell_state.get('demo', False):
        return False, 'E_GW_SAFE_HOME_REQ', '로봇이 안전 홈 자세에 있지 않습니다 — [수동 제어] 탭에서 [안전 홈 복귀] 후 다시 시작하세요'

    return True, '', 'OK'
