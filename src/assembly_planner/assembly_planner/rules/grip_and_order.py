"""Gripper clearance, slot peeling order (slope-last tie-breaker), and regrasp."""

from __future__ import annotations

from dataclasses import dataclass, field

from ..geometry import CLEAR, GridState, grip_axes, near_blocks
from ..models import BlockRecord
from .base import Rule, RuleContext
from .layer_order import order_layer


@dataclass
class SlotResult:
    ok: bool
    order: list[BlockRecord] = field(default_factory=list)
    grip: dict[int, list[str]] = field(default_factory=dict)


@dataclass
class SolveResult:
    ord: dict[int, int] = field(default_factory=dict)
    grip: dict[int, list[str]] = field(default_factory=dict)
    fail: list[int] = field(default_factory=list)


def solve_slot(
    grid: GridState,
    block_list: list[BlockRecord],
    extra: BlockRecord | None = None,
    clear: int = CLEAR,
) -> SlotResult:
    """Peel blocks in a single layer slot from last-to-place to first-to-place.

    Uses slope-last tie-breaker: key=lambda b: (1 if b.roof else 0, b.id), reverse=True
    during peeling so normal blocks are placed BEFORE slope blocks within the same
    slot s whenever solvable, avoiding 160 mm RG2 housing collision while preserving
    identical solvability.
    """
    rem: set[BlockRecord] = set(block_list)
    rev: list[BlockRecord] = []
    grip: dict[int, list[str]] = {}

    while rem:
        pick: BlockRecord | None = None
        for b in sorted(rem, key=lambda b: (1 if b.roof else 0, b.id), reverse=True):
            g = grip_axes(
                grid,
                b,
                lambda o, _b=b: o.s < _b.s or o in rem,
                extra=extra,
                clear=clear,
            )
            if g:
                pick = b
                grip[b.id] = g
                break
        if pick is None:
            leftover = sorted(rem, key=lambda b: (1 if b.roof else 0, b.id))
            return SlotResult(ok=False, order=leftover + list(reversed(rev)), grip=grip)
        rem.remove(pick)
        rev.append(pick)

    return SlotResult(ok=True, order=list(reversed(rev)), grip=grip)


def solve(
    grid: GridState,
    extra: BlockRecord | None = None,
    slots: set[int] | None = None,
    clear: int = CLEAR,
    optimize: bool = False,
) -> SolveResult:
    """Solve assembly order and available grip axes across layer slots.

    optimize=True (최종 계획용): 층마다 '블록 사이 끼워 넣기 최소 + 좌→우' 순서로 바꾼다
    (rules/layer_order.py). 가능/불가능 판정은 벗겨내기와 같다. 규칙 검사(solve_for)는 빠른 벗겨내기만 쓴다.
    """
    by_slot: dict[int, list[BlockRecord]] = {}
    for b in grid.blocks.values():
        if slots is None or b.s in slots:
            by_slot.setdefault(b.s, []).append(b)
    if extra is not None:
        by_slot.setdefault(extra.s, []).append(extra)

    ord_map: dict[int, int] = {}
    grip_map: dict[int, list[str]] = {}
    fail: list[int] = []

    for sl in sorted(by_slot.keys()):
        res = solve_slot(grid, by_slot[sl], extra=extra, clear=clear)
        if not res.ok:
            fail.append(sl)
        order, grips = res.order, res.grip
        if optimize and res.ok and extra is None:
            better = order_layer(grid, by_slot[sl], lambda o, _s=sl: o.s < _s, clear=clear)
            if better is not None:
                order, grips = better
        for idx, b in enumerate(order):
            ord_map[b.id] = idx
        for bid, axes in grips.items():
            grip_map[bid] = axes

    return SolveResult(ord=ord_map, grip=grip_map, fail=fail)


def solve_for(grid: GridState, c: BlockRecord, clear: int = CLEAR) -> SolveResult:
    """Solve only slots affected by candidate block c (its slot + higher nearby slots)."""
    affected = {c.s}
    for o in near_blocks(grid, c, clear=clear):
        if o.s > c.s:
            affected.add(o.s)
    return solve(grid, extra=c, slots=affected, clear=clear)


def select_grip_and_regrasp(
    b: BlockRecord, avail_axes: list[str]
) -> tuple[str | None, bool]:
    """Choose final grip axis and regrasp flag for a block.

    For slope: side_axis = 'x' if rot in (0, 180) else 'y';
    prefer side_axis if available (regrasp=False), else use available axis with regrasp=True.
    For 2x2 / 3x2: regrasp=False.
    """
    if not avail_axes:
        return None, False
    if b.type == 'slope':
        side_axis = 'x' if b.rot in (0, 180) else 'y'
        if side_axis in avail_axes:
            return side_axis, False
        return avail_axes[0], True
    return avail_axes[0], False


class GripRule(Rule):
    """Ensure candidate block and affected layers remain grippable in some order."""

    rule_id = 'grip'
    name = '그리퍼 손가락 공간 (양옆 2칸)'
    include_in_audit = False

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        sol: SolveResult | None = ctx.sol
        if sol is None or not sol.fail:
            return None
        if not grip_axes(ctx.grid, c, lambda o: o.s < c.s, clear=ctx.clear):
            return '그리퍼가 들어갈 공간이 없어요'
        f = sol.fail[0]
        if f == c.s:
            return '이 층을 어떤 순서로 놓아도 잡을 수 없는 블록이 생겨요'
        return f'{f + 1}층 블록을 잡을 공간을 막아요'
