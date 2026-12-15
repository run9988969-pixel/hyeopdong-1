"""house_build 용 MoveIt 운반: 집으러 갈 때(빈손)와 놓으러 갈 때(블록 든 채) 놓인 블록을 피한다.

계획은 팀 저장소 feat/moveit-avoid 의 avoid_path.AvoidPlannerProcess 를 그대로 쓴다.
  - move_group 을 격리된 도메인(187, localhost) 하위 프로세스로 띄움 → 로봇에는 명령하지 않음
  - 장면: 판 + 이번 실행에서 놓은 블록(사방·위로 margin 부풀림) + 손가락(+든 블록)
  - 막힌 게 없으면 관절 공간 직선, 막히면 RRTConnect 5회 중 최단
실행(movesj)은 house_build 가 한다. 판 좌표는 house_build 의 PLATE_TEACHING 과 같게 맞춘다.
"""
import copy
import json
import os
import sys
import tempfile
from pathlib import Path

# MoveIt 계획 서버(avoid_path.py)는 feat/moveit-avoid 브랜치에 있다. 다른 위치면 AVOID_DIR 환경변수로 지정
AVOID_DIR = Path(os.environ.get("AVOID_DIR", Path.home() / "co_op_3_ws" / "hyeopdong-1_moveit" / "block_world_game" / "robot"))
BASE_CONFIG = AVOID_DIR.parent / "tools" / "robot_config.json"

STUD_PITCH_MM = 15.95
BRICK_HEIGHT_MM = 19.0
MAX_POINTS = 60          # avoid_path 와 같은 한도
MAX_STEP_DEG = 20.0      # 이웃 경유점 사이 관절 변화 상한 (계획기는 10° 이하로 줌)
START_TOL_DEG = 2.0      # 경로 첫 점과 현재 관절각 차이 상한


class TransitError(Exception):
    """계획 실패 또는 경로 검사 실패. 호출한 쪽이 기존 clearance 경로로 돌아간다."""


class MoveItTransit:
    def __init__(self, plate_teaching, *, seated_top, log, margin=10.0, grip_c=30.3):
        if not BASE_CONFIG.is_file():
            raise TransitError(f"계획 설정이 없습니다: {BASE_CONFIG}")
        origin, point_x, point_y = plate_teaching
        cfg = json.loads(BASE_CONFIG.read_text(encoding="utf-8"))
        cfg = copy.deepcopy(cfg)
        tp = cfg["teach_points_base"]
        # avoid_path 의 판 좌표계: P3 원점, P1 = +X, P4 = +Y (house_build 의 set_user_cart_coord2 와 같은 순서)
        tp["P3"], tp["P1"], tp["P4"] = list(origin[:3]), list(point_x[:3]), list(point_y[:3])
        tp["abc"]["P3"], tp["abc"]["P1"], tp["abc"]["P4"] = list(origin[3:]), list(point_x[3:]), list(point_y[3:])
        tp.pop("P2", None)
        tp["abc"].pop("P2", None)
        # house_build 좌표: 다 꽂힌 블록 윗면 = 놓는 z + seated_top → 판 윗면(블록 바닥) = seated_top - 19
        cfg["plate_top_z"] = seated_top - BRICK_HEIGHT_MM
        cfg["grasp_from_top_mm"] = seated_top
        cfg["pitch_mm"] = STUD_PITCH_MM
        self.seated_top, self.grip_c, self.log = seated_top, grip_c, log
        self._tmp = tempfile.TemporaryDirectory(prefix="house_moveit_")
        cfg_path = Path(self._tmp.name) / "plan_config.json"
        cfg_path.write_text(json.dumps(cfg, ensure_ascii=False), encoding="utf-8")

        if str(AVOID_DIR) not in sys.path:
            sys.path.insert(0, str(AVOID_DIR))
        from avoid_path import AvoidPlannerProcess
        log.info("MoveIt 계획 서버 시작 (격리 도메인 187, 로봇과 분리)")
        self.planner = AvoidPlannerProcess(cfg_path, margin=margin)
        self.margin = margin
        self.placed = []

    def task(self, number, brick, x, y, z, place_c, approach_z, rotation=0):
        """house_build 단계 → avoid_path 작업 dict (판 좌표 mm, x·y 는 블록 중심)"""
        # 2x3: 회전 0° = X 2칸 × Y 3칸 (도면에서 X 로 2칸 간격으로 나란히 놓임), 90° = X 3칸 × Y 2칸
        if brick == "2x2":
            cells = [2, 2]
        else:
            cells = [2, 3] if int(rotation) == 0 else [3, 2]
        return {
            "order": number, "type": brick,
            "place": [x, y, z, 0.0, 180.0, place_c],
            "approach_z": approach_z,
            "size_cells": cells,
            "block_top_z": z + self.seated_top,
            "height_mm": BRICK_HEIGHT_MM,
            "grip": "x" if abs(place_c - self.grip_c) < 1e-6 else "y",
        }

    def plan(self, q_now, task, *, held, goal_base_posx=None, extra=(), label=""):
        """현재 관절각(deg)에서 목표까지 경로(deg 목록). goal_base_posx 가 있으면 그 베이스 자세(수직) 위로.
        extra: 이번 계획에만 더할 장애물 (예: 픽업 자리에 올려 둔 다음 블록)."""
        goal_lane = None if goal_base_posx is None else {"posx": [float(v) for v in goal_base_posx], "dz": 0.0}
        ans = self.planner.plan([float(v) for v in q_now], task, self.placed + list(extra),
                                held=held, goal_lane=goal_lane)
        if not ans.get("ok"):
            raise TransitError(f"{label} 계획 실패: {ans.get('error')}")
        path, info = ans["path_deg"], ans["info"]
        if len(path) < 2 or len(path) > MAX_POINTS:
            raise TransitError(f"{label} 경유점 수 {len(path)} (2~{MAX_POINTS})")
        if max(abs(a - b) for a, b in zip(path[0], q_now)) > START_TOL_DEG:
            raise TransitError(f"{label} 경로 첫 점이 현재 자세와 {START_TOL_DEG}° 넘게 다름")
        step = max(max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(path, path[1:]))
        if step > MAX_STEP_DEG:
            raise TransitError(f"{label} 이웃 경유점 관절 변화 {step:.1f}° > {MAX_STEP_DEG}°")
        self.log.info(
            f"MoveIt {label}: {info['how']} · 경유점 {info['points']}개 · TCP {info['tcp_path_mm']:.0f} mm · "
            f"최고 판 z {info['max_tcp_z_user']:.0f} mm · 피할 블록 {len(self.placed) + len(extra)}개"
        )
        return path

    def add_placed(self, task):
        self.placed.append(task)

    def close(self):
        try:
            self.planner.close()
        finally:
            self._tmp.cleanup()
