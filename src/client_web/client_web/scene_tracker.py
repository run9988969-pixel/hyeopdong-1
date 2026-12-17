"""관전 화면(/watch) 블록 목록 관리 (읽기 전용).

블록 목록을 만드는 방법은 두 가지다.
  1) service : FSM 의 /cell/fsm/get_order_steps 결과 (정확 — 페이지를 중간에 열어도 전부 보임)
  2) fallback: 서비스를 못 쓸 때, FsmStatus 의 holding_block_json·completed_blocks 를 보며
               '끝난 블록'을 하나씩 기록해 쌓는다 (이 서버가 켜진 뒤의 블록만 보임).
               FSM 은 VERIFYING(누르고 확인) 단계에서 holding_block_json 을 비우므로,
               완료 수가 늘 때까지는 마지막으로 잡았던 블록을 '진행 중'으로 계속 보여 준다.
               기록은 서비스가 될 때도 늘 해 두어서(apply=False), 서비스가 끊기면 바로 이어 쓴다.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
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

    def __init__(self, geometry: SceneGeometry, store_path: str | Path | None = None) -> None:
        self.geometry = geometry
        # 대신 기록을 파일에 남겨, 서버를 다시 켜도 그 전에 본 블록을 이어서 보여 준다 (주문 1건만 보관).
        self._store = Path(store_path) if store_path else None
        self._lock = threading.Lock()
        self._order_id = ''
        self._source = 'none'
        self._steps: list[dict[str, Any]] = []
        self._order_status = ''
        # fallback 기록: 단계 번호 → 블록
        self._fb_order = ''
        self._fb_blocks: dict[int, dict[str, Any]] = {}
        self._fb_keys: set[str] = set()
        self._load()

    # ---- 대신 기록 저장 ------------------------------------------------------
    def _load(self) -> None:
        if self._store is None:
            return
        try:
            data = json.loads(self._store.read_text(encoding='utf-8'))
            blocks = {int(k): v for k, v in (data.get('blocks') or {}).items() if isinstance(v, dict)}
        except (OSError, ValueError, TypeError, AttributeError):
            return
        self._fb_order = str(data.get('order_id') or '')
        self._fb_blocks = dict(list(sorted(blocks.items()))[:MAX_STEPS])
        self._fb_keys = {_block_key(b) for b in self._fb_blocks.values()}

    def _save(self, order_id: str, blocks: dict[int, dict[str, Any]]) -> None:
        if self._store is None:
            return
        try:
            self._store.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._store.with_suffix('.tmp')
            tmp.write_text(json.dumps({'order_id': order_id, 'blocks': {str(k): v for k, v in blocks.items()}},
                                      ensure_ascii=False), encoding='utf-8')
            os.replace(tmp, self._store)
        except OSError:
            pass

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
        substep: str = '',
        step_order: int = 0,
        apply: bool = True,
    ) -> None:
        holding = None
        if holding_block_json:
            try:
                parsed = json.loads(holding_block_json)
                holding = parsed if isinstance(parsed, dict) and parsed else None
            except (TypeError, ValueError):
                holding = None
        done_n = max(0, int(completed_blocks))
        # 단계 번호: FsmStatus.current_step_order (없으면 '완료 수 + 1' 로 짐작)
        step = int(step_order) if int(step_order or 0) > 0 else done_n + 1
        changed = False
        with self._lock:
            if order_id and order_id != self._fb_order:
                self._fb_order = order_id
                self._fb_blocks, self._fb_keys = {}, set()
                changed = True
            # 블록이 실려 온 단계는 단계 번호로 기록 (같은 블록을 두 단계에 넣지 않음)
            if holding is not None and step not in self._fb_blocks and len(self._fb_blocks) < MAX_STEPS:
                key = _block_key(holding)
                if key not in self._fb_keys:
                    self._fb_keys.add(key)
                    self._fb_blocks[step] = holding
                    changed = True
            recorded = sorted(self._fb_blocks.items()) if order_id == self._fb_order else []
            snapshot = dict(self._fb_blocks)
        if changed:
            self._save(order_id, snapshot)
        if not apply:
            return
        # 단계는 순서대로 끝나므로 '단계 번호 ≤ 완료 수' 면 완료. 그 다음 단계 하나만 진행 중으로 보여 준다
        # (script 모드는 실제로 집고 옮기는 동안 FSM 이 VERIFYING 이라 블록이 안 실려 와도 계속 보여 줌).
        steps = []
        for n, b in recorded:
            if n <= done_n:
                steps.append({'step_order': n, 'status': 'COMPLETED', 'block': b})
            elif n == max(step, done_n + 1):
                steps.append({'step_order': n, 'status': 'IN_PROGRESS', 'substep': str(substep or ''), 'block': b})
        boxes = self.geometry.boxes_for_steps(steps)
        with self._lock:
            self._order_id = order_id
            self._source = 'fallback' if order_id else 'none'
            self._steps = boxes if order_id else []

    def set_order_status(self, status: str) -> None:
        with self._lock:
            self._order_status = str(status or '')[:24]

    def clear(self) -> None:
        with self._lock:
            self._order_id, self._source, self._steps = '', 'none', []

    # ---- 화면용 -------------------------------------------------------------
    def scene(self) -> dict[str, Any]:
        with self._lock:
            return {
                'order_id': self._order_id,
                'order_status': self._order_status if self._order_id else '',
                'source': self._source,
                'board_version': self.geometry.version,
                'steps': [dict(s) for s in self._steps],
            }
