"""상황인지 물리 힘 주입 목업 백엔드 (mock_sil_design 결정 2).

``FaultInjectableMockBackend``을 상속해 기존 결함 주입 훅을 유지하면서, ``force_down``
호출의 파라미터로 상황을 판정하고 월드 상태(레인 재고)를 참조해 접촉/레인 빔 거동을
시뮬레이션한다.

상황 판정(확정 — 파라미터 추론):
  - ``min_travel_mm > 0``  → 접촉 감지(pick/calibrate)
  - ``min_travel_mm == 0`` → 힘 램프(press)
  - ``wiggle_place`` / ``slide_to`` → place (상속 구현 사용)

레인 컨텍스트: ``WorldState.active_lane`` (게이트웨이 스킬이 pick 전 설정).
이 백엔드는 월드 상태를 *읽기*만 한다(접촉/레인 빔 판정). 파지·배치 갱신
(``pick_block``/``place_block``)은 조립 라이프사이클을 아는 ``GatewaySkills``(단계 3)가 주도한다.
실물 모듈(``DoosanBackend``)은 수정하지 않는다 — 결함 주입은 목업 백엔드에 국한된다.

하강량 상수는 게이트웨이 접근 거리와 일치해야 ``delta_z`` 판정이 정확하다(결합 주의):
  - ``CONTACT_DESCENT_MM``(30) ↔ ``gateway_skills.LANE_FORCE_START_MM``(30):
    pick은 ``exp_contact + 30``에서 시작해 30 하강 → ``contact_z = exp_contact`` (Δ≈0 성공).
  - ``LANE_EMPTY_EXTRA_MM``(15): 레인 빔은 45 하강 → Δ=-15 < ``-LANE_EMPTY_MM``(-8) → REFILL.
  - ``PRESS_DESCENT_MM``(12) ↔ press 접근 거리(``exp_z + 12``): 12 하강 → ``exp_z`` 도달.
테스트로 이 규칙을 고정해 fragile함을 방어한다.
"""
from __future__ import annotations

from typing import Optional

from ..backend import CommandResult
from ..sim_world_state import WorldState
from .mock_backend import FaultInjectableMockBackend


class PhysicsMockBackend(FaultInjectableMockBackend):
    """상황인지 힘 프로파일 + 월드 상태 연동 목업 백엔드 (L2 결함 주입·물리 시뮬레이션)."""

    name = 'physics_mock'

    # 상황별 하강량 — 게이트웨이 접근 거리와 일치해야 한다(위 모듈 docstring 참고).
    CONTACT_DESCENT_MM = 30.0     # pick 접촉 감지: LANE_FORCE_START_MM와 일치
    LANE_EMPTY_EXTRA_MM = 15.0    # 레인 빔: 접촉 지점보다 더 하강 → delta_z < -LANE_EMPTY_MM → REFILL
    PRESS_DESCENT_MM = 12.0       # press 힘 램프: 접근 거리(exp_z + 12)와 일치

    def __init__(self, demo_source=None, world_state: Optional[WorldState] = None):
        super().__init__(demo_source=demo_source)
        self.world_state = world_state if world_state is not None else WorldState()

    @staticmethod
    def _classify_force_down(min_travel_mm: float) -> str:
        """``force_down`` 파라미터로 상황 판정(확정 메커니즘)."""
        return 'contact_detect' if float(min_travel_mm) > 0.0 else 'force_ramp'

    def force_down(
        self,
        push_n: float = 15.0,
        threshold_n: float = 10.0,
        hold_sec: float = 0.0,
        timeout_sec: float = 10.0,
        min_travel_mm: float = 0.0,
        stiffness=None,
    ) -> CommandResult:
        situation = self._classify_force_down(min_travel_mm)
        # 튜플 형식은 부모(FaultInjectableMockBackend)와 동일하게 유지 — 소비자 호환.
        # 상황(situation) 판정 결과는 반환값 data['situation']으로 노출한다.
        self.force_calls.append(('force_down', push_n, threshold_n, hold_sec, min_travel_mm))

        # --- 기존 결함 훅 (FaultInjectableMockBackend와 동일 동작) ---
        if min_travel_mm > 0.0 and abs(self.force_down_bias_n) > 10.0:
            return CommandResult(
                False,
                f'힘 센서 초기 바이어스 초과 (Fz={self.force_down_bias_n:.2f} N > 10.0 N)',
                data={'error_code': 'FORCE_BIAS'},
            )
        self.comp_active = True
        self.force_active = True
        try:
            if self._wait_motion():
                return CommandResult(False, 'force_down 중단됨 (취소 감지)', data={'locked': True})
            if self.force_down_timeout:
                return CommandResult(
                    False,
                    f'force_down 접촉 타임아웃 ({push_n:.1f} N, {timeout_sec:.1f} s)',
                    data={'error_code': 'FORCE_TIMEOUT', 'condition_met': False},
                )

            z0 = float(self.pose[2])
            # --- 접촉 z: override(결함 주입/시나리오) 우선, 없으면 상황별 ---
            ov = self.force_down_z_override
            if callable(ov):
                z1 = float(ov(self, push_n, threshold_n))
            elif isinstance(ov, list) and ov:
                z1 = float(ov.pop(0))
            elif ov is not None:
                z1 = float(ov)
            elif situation == 'contact_detect':
                lane = self.world_state.active_lane
                if lane is not None and self.world_state.is_lane_empty(lane):
                    z1 = z0 - self.CONTACT_DESCENT_MM - self.LANE_EMPTY_EXTRA_MM   # 레인 빔
                else:
                    z1 = z0 - self.CONTACT_DESCENT_MM                              # 블록 접촉
            else:  # force_ramp (press)
                z1 = z0 - self.PRESS_DESCENT_MM
            z1 = round(z1, 3)
            self.pose[2] = z1
            travel = round(z0 - self.pose[2], 3)

            if situation == 'contact_detect' and min_travel_mm > 0.0 and travel < min_travel_mm:
                return CommandResult(
                    False,
                    f'힘 센서 오검출 (하강 {travel:+.2f} mm < 최소 {min_travel_mm:.2f} mm)',
                    data={'error_code': 'FORCE_FALSE_TRIGGER', 'contact_z_mm': self.pose[2], 'travel_mm': travel},
                )
            return CommandResult(
                True,
                f'force_down 완료 ({situation}, push={push_n:.1f}N, z={self.pose[2]:.2f}mm)',
                data={
                    'condition_met': True,
                    'contact_z_mm': float(self.pose[2]),
                    'travel_mm': travel,
                    'situation': situation,
                    'final_pose': list(self.pose),
                    'pose': list(self.pose),
                },
            )
        finally:
            self.release_calls.extend(['release_force', 'release_compliance_ctrl'])
            self.force_active = False
            self.comp_active = False