"""층 안 조립 순서: 블록 사이에 끼워 넣기 최소 + 좌→우 (12/17).

로봇 팔로 이미 놓인 두 블록 사이(틈 0.3 mm)에 블록을 내려 끼우는 것은 위험하다.
그래서 층마다(아래층부터 한 층씩 끝내고 위층으로) 이 순서를 찾는다.

  조건  : 놓는 순간 손가락이 들어갈 수 있어야 함 (지금까지와 같은 손가락 띠 검사)
  비용 ① 지붕 먼저 놓은 뒤 일반 블록 — 지붕(28.5 mm)이 더 높아 옆 블록을 놓을 때 RG2 몸체가 닿을 수 있음
                                   (기존 '같은 층에서 지붕은 맨 뒤' 규칙 유지)
       ② 끼움 수   — 놓을 때 이미 놓인 블록이 양쪽(좌우 또는 앞뒤)에 바로 붙은 경우
       ③ 좌→우에서 벗어난 정도 — |좌→우 순번 − 실제 순번| 의 합

  블록 ≤ DP_MAX 인 층 : 가능한 모든 순서 중 최소 (부분집합 DP, 정확)
  그보다 큰 층        : 앞에서부터 고름 — 지금 잡을 수 있고 나머지도 끝까지 놓을 수 있는 블록 중
                        끼움이 아닌 것을 좌→우로 먼저 (탐욕)

게임(block_world_game/index.html 의 layerOrder)과 같은 규칙·같은 동점 처리라 같은 순서가 나온다.
좌→우 = 게임 칸 x 가 작은 쪽부터, 같으면 y 가 작은 쪽부터.
"""

from __future__ import annotations

from typing import Callable

from ..geometry import CLEAR, GridState, cells, grip_cands, strip
from ..models import BlockRecord

DP_MAX = 14
_BIG = 1 << 20          # 끼움 1개 비용 (좌→우 벗어남 합보다 항상 큼)
_ROOF = 1 << 40         # 지붕 뒤에 일반 블록 1개 비용 (끼움 합보다 항상 큼)
_INF = 1 << 60


def _zover(a: BlockRecord, b: BlockRecord) -> bool:
    return a.z < b.z + b.h and b.z < a.z + a.h


def sweep_key(b: BlockRecord) -> tuple[int, int, int]:
    return (b.x, b.y, b.id)


class _Layer:
    """한 층 블록들 사이 관계를 비트로 미리 계산."""

    def __init__(
        self,
        grid: GridState,
        blocks: list[BlockRecord],
        lower_pred: Callable[[BlockRecord], bool],
        cands: Callable[[BlockRecord], list[str]],
        clear: int,
    ) -> None:
        self.b = sorted(blocks, key=sweep_key)
        n = len(self.b)
        idx = {id(o): i for i, o in enumerate(self.b)}
        self.cands = [cands(o) for o in self.b]
        # 축마다: 같은 층에서 손가락 띠를 막는 블록 비트, 아래층(이미 놓임)이 막는지
        self.block_mask: list[list[int]] = []
        self.lower_blocked: list[list[bool]] = []
        # 쪽마다(L R F B): 바로 붙는 같은 층 블록 비트, 아래층 블록이 붙어 있는지
        self.side_mask: list[list[int]] = []
        self.side_lower: list[list[bool]] = []
        for b in self.b:
            bm, lb = [], []
            for ax in self.cands[idx[id(b)]]:
                m, low = 0, False
                for x, y in strip(b, ax, clear):
                    for o in grid.at(x, y):
                        if o is b or o.id == b.id or o.z + o.h <= b.z:
                            continue
                        j = idx.get(id(o))
                        if j is not None:
                            m |= 1 << j
                        elif lower_pred(o):
                            low = True
                bm.append(m)
                lb.append(low)
            self.block_mask.append(bm)
            self.lower_blocked.append(lb)
            x0, y0, x1, y1 = b.x, b.y, b.x + b.w - 1, b.y + b.d - 1
            rings = (
                [(x0 - 1, y) for y in range(y0, y1 + 1)],
                [(x1 + 1, y) for y in range(y0, y1 + 1)],
                [(x, y0 - 1) for x in range(x0, x1 + 1)],
                [(x, y1 + 1) for x in range(x0, x1 + 1)],
            )
            sm, sl = [], []
            for ring in rings:
                m, low = 0, False
                for x, y in ring:
                    for o in grid.at(x, y):
                        if o is b or not _zover(o, b):
                            continue
                        j = idx.get(id(o))
                        if j is not None:
                            m |= 1 << j
                        elif lower_pred(o):
                            low = True
                sm.append(m)
                sl.append(low)
            self.side_mask.append(sm)
            self.side_lower.append(sl)
        self.n = n
        self.roof = [o.roof for o in self.b]
        self.roof_mask = sum(1 << i for i in range(n) if self.roof[i])

    def axes(self, i: int, placed: int) -> list[str]:
        return [
            ax for k, ax in enumerate(self.cands[i])
            if not self.lower_blocked[i][k] and not (self.block_mask[i][k] & placed)
        ]

    def can(self, i: int, placed: int) -> bool:
        for k in range(len(self.cands[i])):
            if not self.lower_blocked[i][k] and not (self.block_mask[i][k] & placed):
                return True
        return False

    def between(self, i: int, placed: int) -> bool:
        s = [self.side_lower[i][k] or bool(self.side_mask[i][k] & placed) for k in range(4)]
        return (s[0] and s[1]) or (s[2] and s[3])

    def solvable(self, rem: int, placed: int) -> bool:
        """남은 블록(rem)을 어떤 순서로든 다 놓을 수 있나 (뒤에서부터 벗겨내기)."""
        while rem:
            for i in range(self.n):
                bit = 1 << i
                if rem & bit and self.can(i, placed | (rem & ~bit)):
                    rem &= ~bit
                    break
            else:
                return False
        return True

    def order_dp(self) -> list[int] | None:
        n = self.n
        full = (1 << n) - 1
        cost = [_INF] * (1 << n)
        choice = [-1] * (1 << n)
        cost[full] = 0
        for mask in range(full - 1, -1, -1):
            k = bin(mask).count('1')
            best, bi = _INF, -1
            for i in range(n):
                bit = 1 << i
                if mask & bit or cost[mask | bit] >= _INF or not self.can(i, mask):
                    continue
                c = (
                    (_ROOF if not self.roof[i] and mask & self.roof_mask else 0)
                    + (_BIG if self.between(i, mask) else 0)
                    + abs(i - k)
                    + cost[mask | bit]
                )
                if c < best:
                    best, bi = c, i
            cost[mask], choice[mask] = best, bi
        if cost[0] >= _INF:
            return None
        seq, mask = [], 0
        while mask != full:
            i = choice[mask]
            seq.append(i)
            mask |= 1 << i
        return seq

    def order_greedy(self) -> list[int] | None:
        n = self.n
        full = (1 << n) - 1
        if not self.solvable(full, 0):
            return None
        seq, placed = [], 0
        while placed != full:
            pick = -1
            # 우선순위: 일반 블록·끼움 아님 → 일반·끼움 → 지붕·끼움 아님 → 지붕·끼움
            for roof_ok, want_gap in ((False, False), (False, True), (True, False), (True, True)):
                for i in range(n):
                    bit = 1 << i
                    if placed & bit or not self.can(i, placed):
                        continue
                    if self.roof[i] != roof_ok and (roof_ok or self.roof[i]):
                        continue
                    if self.between(i, placed) and not want_gap:
                        continue
                    if not self.solvable(full & ~(placed | bit), placed | bit):
                        continue
                    pick = i
                    break
                if pick >= 0:
                    break
            if pick < 0:
                return None
            seq.append(pick)
            placed |= 1 << pick
        return seq


def order_layer(
    grid: GridState,
    blocks: list[BlockRecord],
    lower_pred: Callable[[BlockRecord], bool],
    cands: Callable[[BlockRecord], list[str]] = grip_cands,
    clear: int = CLEAR,
    dp_max: int = DP_MAX,
) -> tuple[list[BlockRecord], dict[int, list[str]]] | None:
    """한 층의 순서와 블록별 열린 잡는 방향. 어떤 순서로도 안 되면 None."""
    if not blocks:
        return [], {}
    L = _Layer(grid, blocks, lower_pred, cands, clear)
    seq = L.order_dp() if L.n <= dp_max else L.order_greedy()
    if seq is None:
        return None
    grips: dict[int, list[str]] = {}
    placed = 0
    for i in seq:
        grips[L.b[i].id] = L.axes(i, placed)
        placed |= 1 << i
    return [L.b[i] for i in seq], grips


def count_between(grid: GridState, ordered: list[BlockRecord]) -> int:
    """순서대로 놓을 때 끼움(양쪽에 바로 붙음) 수 — 검사·테스트용."""
    placed: list[BlockRecord] = []
    n = 0
    for b in ordered:
        side = [False] * 4
        x0, y0, x1, y1 = b.x, b.y, b.x + b.w - 1, b.y + b.d - 1
        for o in placed:
            if not _zover(o, b):
                continue
            oc = set(cells(o))
            side[0] |= any((x0 - 1, y) in oc for y in range(y0, y1 + 1))
            side[1] |= any((x1 + 1, y) in oc for y in range(y0, y1 + 1))
            side[2] |= any((x, y0 - 1) in oc for x in range(x0, x1 + 1))
            side[3] |= any((x, y1 + 1) in oc for x in range(x0, x1 + 1))
        n += (side[0] and side[1]) or (side[2] and side[3])
        placed.append(b)
    return n
