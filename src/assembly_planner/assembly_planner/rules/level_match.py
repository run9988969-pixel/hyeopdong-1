"""Roof stud coverage and half-layer level mismatch rules."""

from __future__ import annotations

from ..geometry import GridState, cells, stud_cells
from ..models import BlockRecord
from .base import Rule, RuleContext


def roof_check(grid: GridState, c: BlockRecord) -> str | None:
    """When placing on top of a slope block, both of its stud cells must be covered."""
    if c.z <= 0:
        return None
    fp = set(cells(c))
    sup: set[BlockRecord] = set()
    for a, b in cells(c):
        for o in grid.at(a, b):
            if o.z + o.h == c.z:
                sup.add(o)
    for s in sup:
        if s.roof and not all(sc in fp for sc in stud_cells(s)):
            return '지붕 위에는 돌기 2칸을 모두 덮어야 해요'
    return None


class LevelMatchRule(Rule):
    """Check half-layer (9.5 mm) support level mismatch."""

    rule_id = 'level'
    name = '받침 높이 일치'

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        for x, y in cells(c):
            t = ctx.grid.top(x, y)
            if t < c.z and c.z - t < 2:
                return f'받침 높이가 {ctx.layer_mm / 2.0:.1f} mm 어긋나요'
        return None
