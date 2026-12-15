"""3역할 RBAC(viewer / operator / admin + DEV) Read/Write 정책 모듈.

내부 HMI(:8609)는 팀원·운영자·관리자 전용 관제 화면이므로(외부 고객은 :8610 분리),
로봇 안전·센서·통신 텔레메트리(force, ext_torque, reach, comm, events)는 읽기 전용(viewer)에도
기본 개방하고, 민감 정보(감사 로그 audit, 실행 프로세스 명령 programs/node_events, planning_scene)와
모든 쓰기 제어(Write)만 역할(PIN)으로 엄격히 제한한다.
"""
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
        # 관리자 전용 민감 필드(감사 로그 · 실행 프로세스 상세 · 경로 계획 장면)는 비관리자에게 공통 차단
        for key, empty in (
            ('audit', []),
            ('programs', []),
            ('node_events', []),
            ('planning_scene', None),
        ):
            if key in out:
                out[key] = empty

        if r in ('operator', 'dev'):
            # operator / DEV / AUTO: 로봇 전체 텔레메트리 + 기록 상태(rec) 허용
            return out

        # viewer (미인증): 로봇 전체 텔레메트리(force/ext_torque/reach/comm/events/last_alarm/last_stop) 개방,
        # 기록 상태(rec)만 비노출
        if 'rec' in out:
            out['rec'] = None
        return out
