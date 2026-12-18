"""PhysicsMockBackend 단위 테스트 — 상황인지 힘 주입 + 월드 상태 연동 (L2, ROS 없음).

확정 메커니즘(mock_sil_design 결정 2):
  - 상황 판정 = force_down 파라미터 추론 (min_travel_mm > 0 → 접촉 감지, = 0 → 힘 램프).
  - 레인 컨텍스트 = WorldState.active_lane (게이트웨이 스킬이 pick 전 설정).
  - 결함 주입 훅은 FaultInjectableMockBackend와 동일하게 유지.
하강량 상수는 게이트웨이 접근 거리와 일치해야 delta_z 판정이 정확하므로 값을 고정해 규칙을 방어한다.
"""
import threading
import time

import pytest

from robot_gateway import RobotGateway
from robot_gateway.backends.physics_mock_backend import PhysicsMockBackend
from robot_gateway.sim_world_state import WorldState


# ---- 상황 판정 (파라미터 추론 규칙 고정) ------------------------------------
def test_classify_force_down_by_min_travel():
    # pick/보드 보정(접촉 실측): min_travel > 0 → contact_detect
    assert PhysicsMockBackend._classify_force_down(1.0) == 'contact_detect'
    assert PhysicsMockBackend._classify_force_down(0.5) == 'contact_detect'
    # press(힘 램프): min_travel == 0 → force_ramp
    assert PhysicsMockBackend._classify_force_down(0.0) == 'force_ramp'


def test_descent_constants_pinned():
    # 게이트웨이 접근 거리와 일치해야 delta_z 판정이 정확함 (값 고정 = 규칙 방어).
    # CONTACT_DESCENT_MM ↔ gateway_skills.LANE_FORCE_START_MM(30)
    # PRESS_DESCENT_MM ↔ press 접근 거리(exp_z + 12)
    assert PhysicsMockBackend.CONTACT_DESCENT_MM == 30.0
    assert PhysicsMockBackend.LANE_EMPTY_EXTRA_MM == 15.0
    assert PhysicsMockBackend.PRESS_DESCENT_MM == 12.0


# ---- contact_detect: 블록 있음 → 접촉 성공 (Δ≈0) ---------------------------
def test_contact_detect_block_present_lands_at_exp_contact():
    backend = PhysicsMockBackend()
    ws = backend.world_state
    ws.spawn_lane('2x2/red', 2)
    ws.active_lane = '2x2/red'
    # GatewaySkills는 pick 시 exp_contact + LANE_FORCE_START_MM(30)에서 force_down을 부른다.
    exp_contact = 100.0
    backend.pose[2] = exp_contact + PhysicsMockBackend.CONTACT_DESCENT_MM
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is True
    assert r.data['situation'] == 'contact_detect'
    assert r.data['contact_z_mm'] == pytest.approx(exp_contact)   # Δ≈0 → 성공
    assert r.data['travel_mm'] == pytest.approx(PhysicsMockBackend.CONTACT_DESCENT_MM)


# ---- contact_detect: 레인 빔 → 추가 하강 (Δ < -LANE_EMPTY_MM → REFILL) -----
def test_contact_detect_lane_empty_descends_extra_for_refill():
    backend = PhysicsMockBackend()
    ws = backend.world_state
    ws.active_lane = '2x2/red'          # 레인 재고 없음 = 빔
    exp_contact = 100.0
    backend.pose[2] = exp_contact + PhysicsMockBackend.CONTACT_DESCENT_MM
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is True
    assert r.data['situation'] == 'contact_detect'
    delta_z = r.data['contact_z_mm'] - exp_contact
    assert delta_z < -8.0               # LANE_EMPTY_MM=8 → GatewaySkills가 REFILL 판정
    assert r.data['travel_mm'] == pytest.approx(
        PhysicsMockBackend.CONTACT_DESCENT_MM + PhysicsMockBackend.LANE_EMPTY_EXTRA_MM)


# ---- contact_detect: active_lane 없으면 블록 접촉 경로 (기본값) ------------
def test_contact_detect_without_active_lane_treats_as_block():
    backend = PhysicsMockBackend()
    backend.pose[2] = 200.0
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is True
    assert r.data['contact_z_mm'] == pytest.approx(200.0 - PhysicsMockBackend.CONTACT_DESCENT_MM)


# ---- force_ramp (press): PRESS_DESCENT_MM 하강 + exp_z 도달 ----------------
def test_force_ramp_press_descends_to_exp_z():
    backend = PhysicsMockBackend()
    exp_z = 150.0
    backend.pose[2] = exp_z + PhysicsMockBackend.PRESS_DESCENT_MM   # press 접근 exp_z + 12
    r = backend.force_down(push_n=30.0, threshold_n=22.5, hold_sec=0.6)   # min_travel=0
    assert r.ok is True
    assert r.data['situation'] == 'force_ramp'
    assert r.data['contact_z_mm'] == pytest.approx(exp_z)


# ---- 결함 훅 유지: BIAS / TIMEOUT / override / FALSE_TRIGGER ---------------
def test_fault_hooks_bias_timeout_override_false_trigger():
    backend = PhysicsMockBackend()

    # 1) 초기 바이어스 > 10N + min_travel>0 → FORCE_BIAS (pose 불변)
    backend.pose[2] = 100.0
    backend.force_down_bias_n = 12.5
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is False and r.data.get('error_code') == 'FORCE_BIAS'
    assert backend.pose[2] == 100.0
    backend.force_down_bias_n = 0.0

    # 2) 접촉 타임아웃 → FORCE_TIMEOUT
    backend.force_down_timeout = True
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is False and r.data.get('error_code') == 'FORCE_TIMEOUT'
    backend.force_down_timeout = False

    # 3) z_override(float)가 상황별 하강량보다 우선
    backend.pose[2] = 100.0
    backend.force_down_z_override = 90.0
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is True and r.data['contact_z_mm'] == pytest.approx(90.0)
    backend.force_down_z_override = None

    # 4) 최소 이동량 미달 → FORCE_FALSE_TRIGGER
    backend.pose[2] = 100.0
    backend.force_down_z_override = 99.8      # 0.2mm만 하강 < min_travel 1.0
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is False and r.data.get('error_code') == 'FORCE_FALSE_TRIGGER'
    backend.force_down_z_override = None


# ---- 취소 감지 → 중단 + 힘/순응 해제 보장 ----------------------------------
def test_cancelled_force_down_aborts_and_releases():
    backend = PhysicsMockBackend()
    backend.set_cancel_checker(lambda: True)
    r = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is False
    assert r.data.get('locked') is True
    assert backend.force_active is False and backend.comp_active is False


# ---- 월드 상태 공유: 주입한 WorldState의 active_lane가 거동을 지배 ----------
def test_shared_world_state_active_lane_drives_lane_beam():
    ws = WorldState()
    backend = PhysicsMockBackend(world_state=ws)
    assert backend.world_state is ws
    exp_contact = 100.0

    # 레인 빔(재고 없음) → 추가 하강
    backend.pose[2] = exp_contact + 30.0
    ws.active_lane = '2x2/red'
    r_beam = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r_beam.data['contact_z_mm'] - exp_contact < -8.0

    # 레인 보충 후 → 블록 접촉(Δ≈0)
    backend.pose[2] = exp_contact + 30.0
    ws.spawn_lane('2x2/red', 1)
    r_block = backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r_block.data['contact_z_mm'] == pytest.approx(exp_contact)


# ---- force_calls는 부모(FaultInjectableMockBackend) 5-튜플 형식 유지 --------
def test_force_calls_recorded_parent_format():
    backend = PhysicsMockBackend()
    backend.force_down(push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert len(backend.force_calls) == 1
    name, push_n, th, hold, travel = backend.force_calls[0]   # 부모 형식 그대로 언팩
    assert name == 'force_down' and push_n == 8.0 and travel == 1.0


# ---- 게이트웨이 경유 스모크 (lease + 파라미터 통과) ------------------------
def test_physics_mock_through_gateway():
    backend = PhysicsMockBackend()
    gw = RobotGateway(backend)
    assert gw.acquire_auto_lease(owner='fsm').ok is True
    backend.world_state.spawn_lane('2x2/red', 1)
    backend.world_state.active_lane = '2x2/red'
    backend.pose[2] = 130.0            # exp_contact(100) + 30
    r = gw.force_down(owner='fsm', push_n=8.0, threshold_n=6.0, min_travel_mm=1.0)
    assert r.ok is True
    assert r.data['condition_met'] is True
    assert r.data['contact_z_mm'] == pytest.approx(100.0)