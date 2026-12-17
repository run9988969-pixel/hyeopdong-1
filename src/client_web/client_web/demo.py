"""--standalone --demo 전용: 로봇·FSM 없이 관전 화면을 확인하는 가짜 조립 시뮬레이터.

주문이 들어오면 assembly_planner 순서대로 블록을 하나씩 실제 공정과 같은 순서로 움직인다.
  공급대(레인) 위 → 손 벌리고 내려감 → 집기 → 들어 올림 → 놓을 곳 위 → 내려감 → 놓기 → 올라감
- 관절 각도: m0609_chain.json 순기구학 + 수치 역기구학 (TCP = 플랜지 + 208.4 mm, 손은 아래 방향)
- 손목(J6): 손가락이 닫히는 방향(플랜지 x 축)을 블록의 잡는 면(grip x/y)에 맞춘다.
- 집게 값: URDF rg2_finger_joint (클수록 닫힘). 블록 폭에 맞는 값을 손가락 간격 표에서 찾는다.
실제 로봇과 통신하지 않는다 (화면 확인용).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Callable

import numpy as np

from .robot_model import CHAIN_JSON

HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
DEFAULT_PICK_MM = (420.0, -280.0, 46.0)   # 레인 정보가 없을 때 쓰는 공급 위치 (TCP, Base mm)
APPROACH_MM = 80.0                        # 집기·놓기 전에 위에서 멈추는 높이
ARM = [f'joint_{i}' for i in range(1, 7)]


def _rot(axis: np.ndarray, ang: float) -> np.ndarray:
    a = axis / (np.linalg.norm(axis) or 1.0)
    x, y, z = a
    c, s, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    M = np.eye(4)
    M[:3, :3] = [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                 [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                 [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]
    return M


class Chain:
    def __init__(self, path: Path = CHAIN_JSON, tcp_mm: float = 208.4) -> None:
        data = json.loads(path.read_text(encoding='utf-8'))
        self.roots = data.get('roots', ['world'])
        self.tcp_m = float(tcp_mm) / 1000.0
        self.joints = []
        for j in data['joints']:
            self.joints.append({**j, 'O': np.array(j['origin'], float).reshape(4, 4).T,
                                'A': None if j['axis'] is None else np.array(j['axis'], float)})
        table = (data.get('rg2') or {}).get('table') or [[-0.56, 104.0, 190.0], [0.785, -1.5, 233.6]]
        self._gap = sorted((float(gap), float(g)) for g, gap, _tip in table)
        lim = data.get('limits_deg') or []
        self.j6_limits = tuple(lim[5]) if len(lim) >= 6 else (-360.0, 360.0)

    def finger_value_for_gap(self, gap_mm: float) -> float:
        """손가락 안쪽 간격(mm) → rg2_finger_joint 값 (표 선형 보간)."""
        pts = self._gap
        if gap_mm <= pts[0][0]:
            return pts[0][1]
        for (g0, v0), (g1, v1) in zip(pts, pts[1:]):
            if gap_mm <= g1:
                t = (gap_mm - g0) / ((g1 - g0) or 1.0)
                return round(v0 + (v1 - v0) * t, 4)
        return pts[-1][1]

    def fk(self, q_rad: dict[str, float]) -> dict[str, np.ndarray]:
        out = {r: np.eye(4) for r in self.roots}
        for j in self.joints:
            if j['parent'] not in out:
                continue
            M = out[j['parent']] @ j['O']
            if j['type'] in ('revolute', 'continuous') and j['A'] is not None:
                ang = q_rad.get(j['name'], 0.0)
                if j.get('mimic'):
                    m = j['mimic']
                    ang = q_rad.get(m['joint'], 0.0) * m['multiplier'] + m['offset']
                M = M @ _rot(j['A'], ang)
            out[j['child']] = M
        return out

    def flange(self, q_deg: list[float]) -> np.ndarray:
        return self.fk({n: math.radians(v) for n, v in zip(ARM, q_deg)})['link_6']

    def tcp(self, q_deg: list[float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """→ (TCP 위치 m, 손 방향 z, 손가락 닫힘 방향 x)"""
        T = self.flange(q_deg)
        z = T[:3, 2]
        return T[:3, 3] + z * self.tcp_m, z, T[:3, 0]

    def ik_down(
        self,
        target_mm: tuple[float, float, float],
        seed_deg: list[float],
        close_dir: tuple[float, float, float] | None = None,
    ) -> list[float]:
        """TCP 를 target 에, 손은 아래(-Z), 손가락 닫힘 방향을 close_dir 에 맞춤. J4=0 고정."""
        tgt = np.array(target_mm, float) / 1000.0
        q = np.array(seed_deg, float)
        q[0] = math.degrees(math.atan2(tgt[1], tgt[0]))
        q[3] = 0.0
        free = [0, 1, 2, 4]

        def err(qq: np.ndarray) -> np.ndarray:
            p, z, _x = self.tcp(list(qq))
            return np.r_[p - tgt, 0.3 * (z - np.array([0.0, 0.0, -1.0]))]

        for _ in range(80):
            e = err(q)
            if np.linalg.norm(e) < 1e-4:
                break
            J = np.zeros((6, len(free)))
            for k, i in enumerate(free):
                dq = q.copy()
                dq[i] += 0.05
                J[:, k] = (err(dq) - e) / 0.05
            step = np.linalg.solve(J.T @ J + 1e-4 * np.eye(len(free)), -J.T @ e)
            for k, i in enumerate(free):
                q[i] += float(np.clip(step[k], -8.0, 8.0))
        # 손목: J6 만 돌리면 TCP 위치는 그대로, 손가락 닫힘 방향만 돈다.
        if close_dir is not None:
            _p, z, x = self.tcp(list(q))
            d = np.array(close_dir, float)
            d = d - z * (d @ z)
            if np.linalg.norm(d) > 1e-6:
                d /= np.linalg.norm(d)
                ang = math.degrees(math.atan2(float(np.cross(x, d) @ z), float(x @ d)))
                ang = (ang + 90.0) % 180.0 - 90.0  # 손가락은 양쪽 대칭 → ±180° 같은 자세, 덜 도는 쪽
                cand = q[5] + ang
                lo, hi = self.j6_limits
                while cand > hi:
                    cand -= 180.0
                while cand < lo:
                    cand += 180.0
                q[5] = cand
        return [round(float(v), 2) for v in q]


class DemoAssembler:
    """가짜 조립 진행. update_fsm / update_arbiter / set_steps 콜백으로 화면 상태를 바꾼다."""

    def __init__(
        self,
        *,
        planner: Any,
        geometry: Any,
        update_arbiter: Callable[[str, list[float], float], None],
        update_fsm: Callable[..., None],
        set_steps: Callable[[str, list[dict[str, Any]]], None],
        speed: float = 1.0,
    ) -> None:
        self.planner, self.geometry = planner, geometry
        self._update_arbiter, self._update_fsm, self._set_steps = update_arbiter, update_fsm, set_steps
        self.speed = max(0.1, float(speed))
        board = geometry.board()
        self.chain = Chain(tcp_mm=float(board.get('tcp_mm', 208.4)))
        self.lanes = {ln['key']: ln for ln in board.get('lanes') or []}
        self.up = np.array(board.get('up') or [0.0, 0.0, 1.0], float)
        self.open_g = self.chain.finger_value_for_gap(80.0)
        self._queue: list[tuple[str, Any]] = []
        self._cv = threading.Condition()
        self._stop = False
        self._q = list(HOME_DEG)
        self._g = self.open_g
        self._thread = threading.Thread(target=self._run, name='client_web_demo', daemon=True)
        self._thread.start()

    def enqueue(self, order_id: str, design: Any) -> None:
        with self._cv:
            self._queue.append((order_id, design))
            self._cv.notify_all()

    def stop(self) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify_all()

    # ---- 내부 -------------------------------------------------------------
    def _move(self, target_deg: list[float], sec: float, grip: float | None = None) -> None:
        start, g0 = list(self._q), self._g
        g1 = g0 if grip is None else grip
        n = max(2, int(sec * 20 / self.speed))
        for k in range(1, n + 1):
            if self._stop:
                return
            t = k / n
            s = t * t * (3 - 2 * t)
            self._q = [a + (b - a) * s for a, b in zip(start, target_deg)]
            self._g = g0 + (g1 - g0) * s
            self._update_arbiter('EXECUTE', self._q, self._g)
            time.sleep(0.05)

    def _run(self) -> None:
        while True:
            with self._cv:
                while not self._queue and not self._stop:
                    self._cv.wait(timeout=0.5)
                if self._stop:
                    return
                order_id, design = self._queue.pop(0)
            try:
                self._assemble(order_id, design)
            except Exception as exc:  # 데모라서 멈추지 않고 다음 주문으로
                print(f'[client_web demo] {order_id} failed: {exc}', flush=True)

    def _tcp_target(self, box: dict[str, Any], lift_mm: float = 0.0) -> tuple[float, float, float]:
        """블록 상자 → 잡는 TCP 위치 (윗면에서 grasp_from_top 아래) + 위로 lift."""
        c = np.array(box['center_mm'], float)
        h = float(box['size_mm'][2])
        grasp = float(box.get('grasp_from_top_mm', 13.5))
        p = c + self.up * (h / 2.0 - grasp + lift_mm)
        return (float(p[0]), float(p[1]), float(p[2]))

    @staticmethod
    def _grip_dir(box: dict[str, Any]) -> tuple[float, float, float]:
        """손가락이 닫히는 방향 = 블록의 잡는 면 축 (grip x → 상자 x 축, 그 밖 → y 축)."""
        axis = box['axis_x'] if (box.get('block') or {}).get('grip') == 'x' else box['axis_y']
        return (float(axis[0]), float(axis[1]), float(axis[2]))

    def _assemble(self, order_id: str, design: Any) -> None:
        plan = self.planner.plan(design)
        blocks = sorted(plan.get('blocks') or [], key=lambda b: int(b.get('order', 0)))
        steps = [{'step_order': i + 1, 'block_id': str(b.get('id', i + 1)), 'status': 'PENDING',
                  'substep': 'IDLE', 'block': b} for i, b in enumerate(blocks)]
        total = len(steps)

        def push(state: str, idx: int, substep: str, done: int) -> None:
            self._set_steps(order_id, steps)
            cur = steps[idx] if 0 <= idx < total else None
            self._update_fsm(fsm_state=state, active_order_id=order_id,
                             current_step_order=cur['step_order'] if cur else 0,
                             completed_blocks=done, total_blocks=total,
                             active_block_id=cur['block_id'] if cur else '', substep=substep,
                             placed_count=done, holding_block=cur['block'] if cur else None)

        push('PLANNING', -1, 'PLANNING', 0)
        time.sleep(0.6 / self.speed)
        for i, st in enumerate(steps):
            box = self.geometry.block_box(st['block'])
            if box is None:
                continue
            b = st['block']
            lane = self.lanes.get(f"{b.get('type')}/{b.get('color')}")
            width = float(box['size_mm'][0] if (b.get('grip') == 'x') else box['size_mm'][1])
            close_g = self.chain.finger_value_for_gap(width - 0.5)
            open_g = self.chain.finger_value_for_gap(width + 18.0)

            # 1) 공급대에서 집기
            st['status'], st['substep'] = 'IN_PROGRESS', 'PICKING'
            push('PICKING', i, 'PICKING', i)
            if lane is not None:
                pick = self._tcp_target(lane)
                pick_dir = self._grip_dir(lane)
            else:
                pick, pick_dir = DEFAULT_PICK_MM, (1.0, 0.0, 0.0)
            above_pick = self.chain.ik_down((pick[0], pick[1], pick[2] + APPROACH_MM), self._q, pick_dir)
            at_pick = self.chain.ik_down(pick, above_pick, pick_dir)
            self._move(above_pick, 1.0, open_g)
            self._move(at_pick, 0.6)
            self._move(at_pick, 0.35, close_g)          # 손가락 닫기

            # 2) 옮겨서 놓기
            st['substep'] = 'TRANSPORT'
            push('PLACING', i, 'TRANSPORT', i)
            place_dir = self._grip_dir(box)
            place = self._tcp_target(box)
            above = self.chain.ik_down((place[0], place[1], place[2] + APPROACH_MM), above_pick, place_dir)
            down = self.chain.ik_down(place, above, place_dir)
            self._move(above_pick, 0.5)
            self._move(above, 1.1)
            st['substep'] = 'PLACING'
            push('PLACING', i, 'PLACING', i)
            self._move(down, 0.7)
            st['status'], st['substep'] = 'COMPLETED', 'IDLE'
            push('VERIFYING', i, 'VERIFYING', i + 1)
            self._move(down, 0.3, open_g)               # 손가락 벌려 놓기
            self._move(above, 0.5)
        self._move(list(HOME_DEG), 1.2, self.open_g)
        push('WAITING_PICKUP', -1, 'WAITING_PICKUP', total)
        self._update_arbiter('IDLE', self._q, self._g)
