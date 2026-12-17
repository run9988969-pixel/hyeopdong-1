"""Support count and stud engagement rules (support + studs4)."""

from __future__ import annotations

from ..geometry import cells, flat_at, is_stud, supported
from ..models import BlockRecord
from .base import Rule, RuleContext


class SupportRule(Rule):
    """Require at least 2 directly supported cells."""

    rule_id = 'support'
    name = '최소 2칸 받침'

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        n = len(supported(ctx.grid, c, ctx.board_cols))
        if n < 2:
            return f'{n}칸만 받쳐져요 (최소 2칸)'
        return None


class Studs4Rule(Rule):
    """Require >=4 supported studs, or 1-side 2-stud support for 2x2/slope."""

    rule_id = 'studs4'
    name = '돌기 4개 이상 받침 (2×2·지붕은 한 변 2개)'

    def check(self, c: BlockRecord, ctx: RuleContext) -> str | None:
        if c.z > 0:
            below: set[BlockRecord] = set()
            for x, y in cells(c):
                for o in ctx.grid.at(x, y):
                    if o.id != c.id and o.z + o.h == c.z:
                        below.add(o)
            for o in below:
                so = supported(ctx.grid, o, ctx.board_cols)
                if len(so) >= 4:
                    continue
                sk = set(so)
                ok = set(cells(o))
                if any(cell in ok and cell not in sk for cell in cells(c)):
                    return (
                        '돌기 2개만 걸친 블록은 받쳐진 칸 바로 위에만 올릴 수 있어요 '
                        '(떠 있는 쪽은 안 돼요)'
                    )

        sup = supported(ctx.grid, c, ctx.board_cols)
        n = len(sup)
        if n >= 4:
            return None

        if n == 2 and (c.type == '2x2' or c.roof):
            (a, b), (d, e) = sup
            if a != d and b != e:
                return '받쳐진 2칸이 대각선이에요 (한 변 2칸이어야 해요)'
            if c.roof and not all(is_stud(c, x, y) for x, y in sup):
                return '지붕은 돌기 쪽 2칸이 받쳐져야 해요'
            return None

        sl = (
            sum(
                1
                for x, y in cells(c)
                if ctx.grid.top(x, y) == c.z and not flat_at(ctx.grid, x, y, c.z)
            )
            if c.z > 0
            else 0
        )
        msg = f'받쳐진 칸이 {n}개예요 (돌기 4개 이상, 2×2·지붕은 한 변 2개)'
        if sl:
            msg += f' · 지붕 경사면 {sl}칸은 받침이 아니에요'
        return msg
