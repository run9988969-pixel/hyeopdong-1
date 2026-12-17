"""Core AssemblyPlanner orchestrating validation rules, ordering, grip, and regrasp."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from .config_loader import load_rules
from .geometry import CLEAR, COLORS, TYPES, GridState, cells, dims, supported
from .models import AssemblyPlan, BlockRecord, PlannedBlock, Violation
from .rules import (
    Rule,
    RuleContext,
    default_rules,
    roof_check,
    select_grip_and_regrasp,
    solve,
    solve_for,
)


def _normalize_messages(res: str | list[str] | None) -> list[str]:
    if not res:
        return []
    if isinstance(res, str):
        return [res]
    return [m for m in res if m]


class AssemblyPlanner:
    """Validates block designs and computes assembly order, grip axes, regrasp, and press cells."""

    def __init__(
        self,
        rules_path: str | Path | None = None,
        rules: list[Rule] | None = None,
    ) -> None:
        self._rules_path = rules_path
        self._rules: list[Rule] = list(rules) if rules is not None else default_rules()

    def load_config(self) -> dict[str, Any]:
        """Load (or reload if mtime changed) assembly_rules.json."""
        return load_rules(self._rules_path)

    def _from_blocks(
        self, raw_blocks: list[dict[str, Any]], rules_cfg: dict[str, Any]
    ) -> list[BlockRecord]:
        layer_mm = float(rules_cfg.get('board', {}).get('layer_mm', 19.0))
        half_mm = layer_mm / 2.0
        records: list[BlockRecord] = []
        for idx, o in enumerate(raw_blocks):
            t = o.get('type', '2x2')
            if t not in TYPES:
                t = '2x2'
            spec = TYPES[t]
            rot_raw = o.get('rotation', o.get('rot', 0))
            rot = int(rot_raw) if int(rot_raw) in spec['rots'] else 0
            color = o.get('color', 'red')
            if color not in COLORS:
                color = 'red'
            bid = int(o.get('id', idx + 1))
            x = int(o['x'])
            y = int(o['y'])
            layer_val = float(o.get('layer', 1))
            s = max(0, math.ceil(layer_val) - 1)
            base_mm = o.get('base_mm')
            if base_mm is not None:
                z = max(0, round(float(base_mm) / half_mm))
            else:
                z = s * 2
            w, d = dims(t, rot)
            records.append(
                BlockRecord(
                    id=bid,
                    type=t,
                    color=color,
                    x=x,
                    y=y,
                    w=w,
                    d=d,
                    z=z,
                    h=spec['h'],
                    s=s,
                    hs=spec['hs'],
                    layer=s + 1,
                    rot=rot,
                )
            )
        return records

    def _audit(
        self,
        grid: GridState,
        ord_map: dict[int, int],
        rules_cfg: dict[str, Any],
    ) -> dict[int, list[str]]:
        ordered = sorted(
            grid.blocks.values(),
            key=lambda b: (b.s, ord_map.get(b.id, 0)),
        )
        audit_grid = GridState()
        audit_ctx = RuleContext.from_rules_cfg(audit_grid, rules_cfg)
        bad: dict[int, list[str]] = {}

        for b in ordered:
            why: list[str] = []
            base = max((audit_grid.top(x, y) for x, y in cells(b)), default=0)
            bs = max((audit_grid.top_s(x, y) for x, y in cells(b)), default=0)
            if base != b.z or bs != b.s:
                why.append('아래 블록과 높이가 맞지 않아요')

            rm = roof_check(audit_grid, b)
            if rm:
                why.append(rm)

            for rule in self._rules:
                if rule.include_in_audit:
                    why.extend(_normalize_messages(rule.check(b, audit_ctx)))

            if why:
                bad[b.id] = why
            audit_grid.add(b)

        return bad

    def _build_plan(
        self, grid: GridState, rules_cfg: dict[str, Any]
    ) -> AssemblyPlan:
        ctx = RuleContext.from_rules_cfg(grid, rules_cfg)
        sol = solve(grid, clear=ctx.clear, optimize=True)
        bad = self._audit(grid, sol.ord, rules_cfg)

        ungrippable = sorted(
            b.id for b in grid.blocks.values() if not sol.grip.get(b.id)
        )

        problems: dict[int, list[str]] = {bid: list(w) for bid, w in bad.items()}
        for uid in ungrippable:
            problems.setdefault(uid, []).append(
                '어떤 조립 순서로도 그리퍼가 들어갈 공간이 없어요'
            )

        violations = [
            Violation(id=bid, why=why) for bid, why in sorted(problems.items())
        ]

        ordered = sorted(
            grid.blocks.values(),
            key=lambda b: (b.s, sol.ord.get(b.id, 0)),
        )
        planned_blocks: list[PlannedBlock] = []
        for order_idx, b in enumerate(ordered, start=1):
            avail = sol.grip.get(b.id, [])
            grip, regrasp = select_grip_and_regrasp(b, avail)
            press = [[x, y] for x, y in supported(grid, b, ctx.board_cols)]
            base_mm = round(b.z * ctx.layer_mm / 2.0, 2)
            planned_blocks.append(
                PlannedBlock(
                    order=order_idx,
                    id=b.id,
                    type=b.type,
                    color=b.color,
                    x=b.x,
                    y=b.y,
                    layer=b.layer,
                    base_mm=base_mm,
                    rotation=b.rot,
                    grip=grip,
                    regrasp=regrasp,
                    placement_strategy='default_wiggle',
                    press=press,
                )
            )

        board_cfg = rules_cfg.get('board', {})
        board_summary = {
            'cols': ctx.board_cols,
            'rows': ctx.board_rows,
            'pitch_mm': float(board_cfg.get('pitch_mm', 15.95)),
            'layer_mm': ctx.layer_mm,
            'max_layer': ctx.max_layers,
            'max_top_mm': ctx.max_height_mm,
        }

        return AssemblyPlan(
            version=1,
            robot_ready=len(violations) == 0,
            ungrippable=ungrippable,
            violations=violations,
            board=board_summary,
            blocks=planned_blocks,
        )

    def plan(self, design_dict: dict[str, Any] | list[dict[str, Any]]) -> dict[str, Any]:
        """Validate a MapDesign dict (or block list) and return an AssemblyPlan dict."""
        rules_cfg = self.load_config()
        raw_blocks = (
            design_dict
            if isinstance(design_dict, list)
            else list(design_dict.get('blocks', []))
        )
        grid = GridState()
        for b in self._from_blocks(raw_blocks, rules_cfg):
            grid.add(b)
        return self._build_plan(grid, rules_cfg).to_dict()

    def check(self, design_dict: dict[str, Any] | list[dict[str, Any]]) -> dict[str, Any]:
        """Validate a MapDesign dict and return validation summary with plan."""
        plan_dict = self.plan(design_dict)
        return {
            'robot_ready': plan_dict['robot_ready'],
            'ungrippable': plan_dict['ungrippable'],
            'violations': plan_dict['violations'],
            'board': plan_dict['board'],
            'plan': plan_dict,
        }

    def place_steps(
        self,
        steps: list[list[Any] | tuple[Any, ...] | dict[str, Any]],
        disabled_rules: set[str] | None = None,
    ) -> dict[str, Any]:
        """Incrementally place blocks matching block_world_game/tools/check_rules.mjs.

        Each step may be `[type, x, y]`, `[type, x, y, rot]`, or a dict with keys
        `type, x, y, rot/rotation, color`. Returns per-step results and final plan.
        """
        rules_cfg = self.load_config()
        disabled = disabled_rules or set()
        grid = GridState()
        next_id = 1
        step_results: list[dict[str, Any]] = []

        for idx, raw in enumerate(steps, start=1):
            if isinstance(raw, dict):
                btype = raw['type']
                x = int(raw['x'])
                y = int(raw['y'])
                rot = int(raw.get('rot', raw.get('rotation', 0)))
                color = raw.get('color', 'red')
            else:
                btype = raw[0]
                x = int(raw[1])
                y = int(raw[2])
                rot = int(raw[3]) if len(raw) > 3 and raw[3] is not None else 0
                color = raw[4] if len(raw) > 4 and raw[4] is not None else 'red'

            spec = TYPES[btype]
            w, d = dims(btype, rot)
            base = 0
            bs = 0
            for i in range(w):
                for j in range(d):
                    base = max(base, grid.top(x + i, y + j))
                    bs = max(bs, grid.top_s(x + i, y + j))

            cand = BlockRecord(
                id=next_id,
                type=btype,
                color=color,
                x=x,
                y=y,
                w=w,
                d=d,
                z=base,
                h=spec['h'],
                s=bs,
                hs=spec['hs'],
                layer=bs + 1,
                rot=rot,
            )

            why: list[str] = []
            rm = roof_check(grid, cand)
            if rm:
                why.append(rm)

            sol = solve_for(grid, cand, clear=CLEAR)
            ctx = RuleContext.from_rules_cfg(grid, rules_cfg, sol=sol)
            for rule in self._rules:
                if rule.on and rule.rule_id not in disabled:
                    why.extend(_normalize_messages(rule.check(cand, ctx)))

            if not why:
                grid.add(cand)
                next_id += 1

            step_results.append(
                {
                    'step': idx,
                    'block': cand,
                    'why': why,
                }
            )

        plan_dict = self._build_plan(grid, rules_cfg).to_dict()
        return {'steps': step_results, 'plan': plan_dict}


def check_design(
    design_dict: dict[str, Any] | list[dict[str, Any]],
    rules_path: str | Path | None = None,
) -> dict[str, Any]:
    """Convenience wrapper: validate design_dict using AssemblyPlanner."""
    return AssemblyPlanner(rules_path=rules_path).check(design_dict)


def plan_design(
    design_dict: dict[str, Any] | list[dict[str, Any]],
    rules_path: str | Path | None = None,
) -> dict[str, Any]:
    """Convenience wrapper: produce AssemblyPlan dict using AssemblyPlanner."""
    return AssemblyPlanner(rules_path=rules_path).plan(design_dict)
