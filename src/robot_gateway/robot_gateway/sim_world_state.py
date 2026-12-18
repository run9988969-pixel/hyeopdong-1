"""목업/SIL 물리력 주입 테스트용 경량 블록 월드 상태 (mock_sil_design 결정 3).

- 논리적 블록 상태(레인 재고·파지·판 배치)만 다룬다. kinematics/RViz 없음
  (block_control의 ``BlockWorld``는 KinematicSkills+RViz용 별건 — 이번 범위 아님).
- ``PhysicsMockBackend``(힘 주입)가 참조·갱신하고, ``GatewaySkills``·HMI·테스트가 공유한다.
- ``robot_gateway``에 위치: ``block_control``·``m0609_monitor``가 상위 의존으로 접근
  (의존 방향 ``block_control → robot_gateway`` 준수, 역방향 의존 없음).
- 스레드 안전: 모션 폴링과 명령 호출이 동시 접근할 수 있어 ``RLock``으로 보호한다.

조립 라이프사이클::

    ws = WorldState()
    ws.spawn_lane('2x2/red', 3)          # 레인 보충
    ws.is_lane_empty('2x2/red')          # False
    blk = ws.pick_block('2x2/red')       # 레인 감소 + 파지 (blk = 2x2/red)
    ws.held                              # 2x2/red
    ws.place_block()                     # 파지 → 판 배치
    ws.placed                            # [2x2/red]
"""
from __future__ import annotations

import threading
from dataclasses import dataclass
from typing import Dict, List, Optional


@dataclass(frozen=True)
class BlockRef:
    """블록 식별자 — 종류/색 (예: ``2x2``, ``red``). 레인 키는 ``'2x2/red'``."""

    btype: str
    color: str

    @property
    def key(self) -> str:
        return f"{self.btype}/{self.color}"

    @classmethod
    def from_key(cls, key: str) -> "BlockRef":
        btype, _, color = key.partition("/")
        return cls(btype, color)

    def __str__(self) -> str:
        return self.key


class WorldState:
    """레인 재고·파지·판 배치 블록 상태 (스레드 안전 경량 모델).

    ``PhysicsMockBackend``는 :meth:`query_lane`/:meth:`is_lane_empty`로 접촉할 블록이
    있는지 판정하고(레인 빔 → REFILL), :attr:`held`로 파지 상태를 확인한다.
    고수준 결정(REFILL/ABORT 전이)은 ``GatewaySkills``가 담당한다 — 여기선 상태만 보유.
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._lanes: Dict[str, int] = {}        # 레인 키 → 블록 개수
        self._held: Optional[BlockRef] = None   # 그리퍼 파지 블록
        self._placed: List[BlockRef] = []       # 판에 놓인 블록
        self._active_lane: Optional[str] = None  # 현재 작업 레인 (게이트웨이 스킬이 설정)

    # ---- 레인 재고 ----
    def spawn_lane(self, lane_key: str, count: int = 1) -> None:
        """레인에 블록 보충(개수 증가)."""
        with self._lock:
            self._lanes[lane_key] = self._lanes.get(lane_key, 0) + int(count)

    def set_lane_count(self, lane_key: str, count: int) -> None:
        """레인 블록 개수 직접 설정(0 이하이면 레인 제거)."""
        with self._lock:
            count = int(count)
            if count > 0:
                self._lanes[lane_key] = count
            else:
                self._lanes.pop(lane_key, None)

    def query_lane(self, lane_key: str) -> int:
        """레인 블록 개수 조회."""
        with self._lock:
            return self._lanes.get(lane_key, 0)

    def is_lane_empty(self, lane_key: str) -> bool:
        """레인 비었는지(REFILL 판정용)."""
        return self.query_lane(lane_key) <= 0

    def lane_keys(self) -> List[str]:
        """블록이 있는 레인 키 목록(복사)."""
        with self._lock:
            return [k for k, v in self._lanes.items() if v > 0]

    # ---- 파지·배치 ----
    def pick_block(self, lane_key: str) -> Optional[BlockRef]:
        """레인에서 블록 하나 집어 파지(레인 감소 + held 설정). 레인 비었으면 ``None``."""
        with self._lock:
            if self._lanes.get(lane_key, 0) <= 0:
                return None
            self._lanes[lane_key] -= 1
            if self._lanes[lane_key] == 0:
                del self._lanes[lane_key]
            self._held = BlockRef.from_key(lane_key)
            return self._held

    def place_block(self) -> Optional[BlockRef]:
        """파지 블록을 판에 배치(held → placed). 파지 없으면 ``None``."""
        with self._lock:
            if self._held is None:
                return None
            self._placed.append(self._held)
            held = self._held
            self._held = None
            return held

    @property
    def held(self) -> Optional[BlockRef]:
        """현재 파지 블록(없으면 ``None``)."""
        with self._lock:
            return self._held

    @property
    def placed(self) -> List[BlockRef]:
        """판에 놓인 블록 목록(복사)."""
        with self._lock:
            return list(self._placed)

    # ---- 작업 컨텍스트 ----
    @property
    def active_lane(self) -> Optional[str]:
        """현재 작업 레인 키. 게이트웨이 스킬이 pick 전 설정, ``PhysicsMockBackend``가 재고 조회에 사용."""
        with self._lock:
            return self._active_lane

    @active_lane.setter
    def active_lane(self, lane_key: Optional[str]) -> None:
        with self._lock:
            self._active_lane = lane_key

    # ---- 스냅샷·리셋 ----
    def snapshot(self) -> dict:
        """상태 스냅샷(HMI·테스트·로그용). 레인 키 → 개수, held/placed는 키 문자열."""
        with self._lock:
            return {
                "lanes": dict(self._lanes),
                "held": self._held.key if self._held else None,
                "placed": [b.key for b in self._placed],
                "active_lane": self._active_lane,
            }

    def reset(self) -> None:
        """상태 초기화(테스트 격리용)."""
        with self._lock:
            self._lanes.clear()
            self._held = None
            self._placed.clear()
            self._active_lane = None