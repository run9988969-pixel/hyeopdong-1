"""Maximum top height validation rule."""

from __future__ import annotations

from ..models import BlockRecord
from .base import Rule, RuleContext


def _fmt_mm(val: float) -> str:
    rounded = round(val, 1)
    if rounded == int(rounded):
        return str(int(rounded))
    return f'{rounded:.1f}'


class MaxHeightRule(Rule):
    """Ensure block actual top height (z + h) * H / 2 <= max_height_mm (133.0 mm)."""

    rule_id = 'maxLayer'
    name = '최대 높이 제한'

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        top_mm = (c.z + c.h) * ctx.layer_mm / 2.0
        if top_mm > ctx.max_height_mm + 1e-9:
            return (
                f'윗면이 {_fmt_mm(top_mm)} mm라 '
                f'{ctx.max_layers}층 높이({_fmt_mm(ctx.max_height_mm)} mm)를 넘어요'
            )
        return None
