"""3역할 RBAC(viewer / operator / admin + DEV) Read/Write 정책 모듈."""
from typing import Optional


class RbacPolicy:
    """GET /api/stream 및 GET /api/state 공통 Read 필드 필터링 및 역할 판별."""

    @staticmethod
    def resolve_role(gate, token: Optional[str], *, is_local: bool = False) -> str:
        """요청 토큰과 게이트 설정을 바탕으로 실효 Read 역할('viewer'|'operator'|'dev'|'admin')을 반환한다."""
        if gate is None or not getattr(gate, 'enabled', False):
            # 제어 비활성(--web 단독 읽기 전용 모니터)일 때는 로컬 PC에서 전체 관제 텔레메트리 표시
            return 'admin' if is_local else 'viewer'
        if not token:
            return 'viewer'
        ok, _, _, rec = gate.verify_role(token, allowed_roles=('operator', 'admin', 'system'), touch=False)
        if not ok or rec is None:
            return 'viewer'
        if rec.auth_role == 'admin':
            return 'admin'
        if rec.role in ('DEV', 'AUTO'):
            return 'dev'
        return 'operator'

    @staticmethod
    def filter_read(role: str, payload: dict, *, endpoint: str = 'stream') -> dict:
        """역할별 Read 필드 필터링(docs/design/v2_detailed_design.md §4.1 ①)."""
        r = str(role or 'viewer').lower()
        if r == 'admin':
            return dict(payload)

        out = dict(payload)
        if r == 'dev':
            # DEV / AUTO 토큰: 제어 피드백용 force/ext_torque/comm 포함, 관리자 전용 audit/nodes 제외
            if 'audit' in out:
                out['audit'] = []
            if 'nodes' in out:
                out['nodes'] = 0
            if 'programs' in out:
                out['programs'] = []
            if 'node_events' in out:
                out['node_events'] = []
            if 'planning_scene' in out:
                out['planning_scene'] = None
            return out

        if r == 'operator':
            # 작업자: force_mag/last_alarm/last_stop/events/rec 유지, 6축 상세·통신진단·노드·감사 제외
            if 'force' in out:
                out['force'] = None
            if 'ext_torque' in out:
                out['ext_torque'] = None
            if 'ext_torque_fresh' in out:
                out['ext_torque_fresh'] = False
            if 'reach' in out:
                out['reach'] = None
            if 'comm' in out:
                out['comm'] = {}
            if 'nodes' in out:
                out['nodes'] = 0
            if 'programs' in out:
                out['programs'] = []
            if 'node_events' in out:
                out['node_events'] = []
            if 'audit' in out:
                out['audit'] = []
            if 'planning_scene' in out:
                out['planning_scene'] = None
            return out

        # viewer (미인증): 기본 관전 필드(clock, connected, state, q, fk, tcp, posx, info, control, operation, progress)만 허용
        for key, empty in (
            ('force', None),
            ('force_mag', None),
            ('force_fresh', False),
            ('force_age', None),
            ('ext_torque', None),
            ('ext_torque_fresh', False),
            ('ext_torque_age', None),
            ('reach', None),
            ('comm', {}),
            ('events', []),
            ('nodes', 0),
            ('programs', []),
            ('node_events', []),
            ('audit', []),
            ('last_alarm', None),
            ('last_stop', None),
            ('rec', None),
            ('planning_scene', None),
        ):
            if key in out:
                out[key] = empty
        return out
