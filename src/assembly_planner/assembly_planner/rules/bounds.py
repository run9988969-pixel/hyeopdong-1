"""Board bounds validation rule."""

from __future__ import annotations

from ..models import BlockRecord
from .base import Rule, RuleContext


class BoundsRule(Rule):
    """Ensure block footprint stays within 0..N-1 board bounds."""

    rule_id = 'bounds'
    name = '판 범위 안에만 설치'

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        if (
            c.x < 0
            or c.y < 0
            or c.x + c.w > ctx.board_cols
            or c.y + c.d > ctx.board_rows
        ):
            return '판 밖으로 나가요'
        return None
