"""관전 화면(/watch) 블록 목록 관리 (읽기 전용).

블록 목록을 만드는 방법은 두 가지다.
  1) service : FSM 의 /cell/fsm/get_order_steps 결과 (정확 — 페이지를 중간에 열어도 전부 보임)
  2) fallback: 서비스를 못 쓸 때, FsmStatus 의 holding_block_json·completed_blocks 를 보며
               '끝난 블록'을 하나씩 기록해 쌓는다 (이 서버가 켜진 뒤의 블록만 보임)
"""

from __future__ import annotations

import json
import threading
from typing import Any

from .scene_geometry import SceneGeometry

MAX_STEPS = 400  # 24x24 판 최대치를 넉넉히 넘는 안전 상한


def _block_key(block: dict[str, Any]) -> str:
    if block.get('id') is not None:
        return f"id:{block.get('id')}"
    return f"{block.get('type')}:{block.get('x')}:{block.get('y')}:{block.get('layer')}"


class SceneTracker:
    """주문 단계 → 화면용 블록 상자 목록. 스레드 안전."""

    def __init__(self, geometry: SceneGeometry) -> None:
        self.geometry = geometry
        self._lock = threading.Lock()
        self._order_id = ''
        self._source = 'none'
        self._steps: list[dict[str, Any]] = []
        # fallback 기록
        self._fb_order = ''
        self._fb_done: list[dict[str, Any]] = []
        self._fb_done_keys: set[str] = set()
        self._fb_holding: dict[str, Any] | None = None

    # ---- 1) 서비스 결과 -----------------------------------------------------
    def set_from_service(self, order_id: str, steps: list[dict[str, Any]]) -> None:
        boxes = self.geometry.boxes_for_steps(list(steps)[:MAX_STEPS])
        with self._lock:
            self._order_id = str(order_id or '')
            self._source = 'service'
            self._steps = boxes

    def set_from_steps_json(self, order_id: str, steps_json: str) -> bool:
        try:
            steps = json.loads(steps_json or '[]')
        except (TypeError, ValueError):
            return False
        if not isinstance(steps, list):
            return False
        self.set_from_service(order_id, steps)
        return True

    # ---- 2) 대신 기록 (서비스 없을 때) ------------------------------------
    def on_fsm_fallback(
        self,
        *,
        order_id: str,
        completed_blocks: int,
        holding_block_json: str,
    ) -> None:
        holding = None
        if holding_block_json:
            try:
                parsed = json.loads(holding_block_json)
                holding = parsed if isinstance(parsed, dict) and parsed else None
            except (TypeError, ValueError):
                holding = None
        with self._lock:
            if order_id != self._fb_order:
                self._fb_order = order_id
                self._fb_done, self._fb_done_keys, self._fb_holding = [], set(), None
            prev = self._fb_holding
            # 완료 수가 늘었는데 직전에 잡고 있던 블록이 아직 기록 안 됐으면 '끝남'으로 넣는다.
            if prev is not None and int(completed_blocks) > len(self._fb_done):
                key = _block_key(prev)
                if key not in self._fb_done_keys and len(self._fb_done) < MAX_STEPS:
                    self._fb_done_keys.add(key)
                    self._fb_done.append(prev)
            if holding is not None and _block_key(holding) in self._fb_done_keys:
                holding = None
            self._fb_holding = holding
            done, cur = list(self._fb_done), self._fb_holding
        steps = [
            {'step_order': i + 1, 'status': 'COMPLETED', 'block': b} for i, b in enumerate(done)
        ]
        if cur is not None:
            steps.append({'step_order': len(done) + 1, 'status': 'IN_PROGRESS', 'block': cur})
        boxes = self.geometry.boxes_for_steps(steps)
        with self._lock:
            self._order_id = order_id
            self._source = 'fallback' if order_id else 'none'
            self._steps = boxes if order_id else []

    def clear(self) -> None:
        with self._lock:
            self._order_id, self._source, self._steps = '', 'none', []

    # ---- 화면용 -------------------------------------------------------------
    def scene(self) -> dict[str, Any]:
        with self._lock:
            return {
                'order_id': self._order_id,
                'source': self._source,
                'board_version': self.geometry.version,
                'steps': [dict(s) for s in self._steps],
            }
