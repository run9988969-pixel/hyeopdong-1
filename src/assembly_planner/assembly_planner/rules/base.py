"""Base classes for modular assembly planner rules."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any

from ..geometry import CLEAR, GridState
from ..models import BlockRecord


@dataclass
class RuleContext:
    """Shared context passed to every rule plugin during evaluation."""

    grid: GridState
    rules_cfg: dict[str, Any]
    board_cols: int = 24
    board_rows: int = 24
    layer_mm: float = 19.0
    max_layers: int = 7
    max_height_mm: float = 133.0
    clear: int = CLEAR
    sol: Any = None  # Optional SolveResult during incremental placement

    @classmethod
    def from_rules_cfg(
        cls, grid: GridState, rules_cfg: dict[str, Any], sol: Any = None
    ) -> RuleContext:
        board = rules_cfg.get('board', {})
        rules = rules_cfg.get('rules', {})
        hl = rules.get('height_limit', {})
        cols = int(board.get('cols', 24))
        rows = int(board.get('rows', 24))
        layer_mm = float(board.get('layer_mm', 19.0))
        max_layers = int(hl.get('max_layers', board.get('max_layers', 7)))
        max_height_mm = float(
            hl.get('max_height_mm', board.get('max_height_mm', max_layers * layer_mm))
        )
        return cls(
            grid=grid,
            rules_cfg=rules_cfg,
            board_cols=cols,
            board_rows=rows,
            layer_mm=layer_mm,
            max_layers=max_layers,
            max_height_mm=max_height_mm,
            clear=CLEAR,
            sol=sol,
        )


class Rule(ABC):
    """Abstract base class for assembly validation rule plugins."""

    rule_id: str = ''
    name: str = ''
    include_in_audit: bool = True

    def __init__(self, on: bool = True) -> None:
        self.on = on

    @abstractmethod
    def check(self, c: BlockRecord, ctx: RuleContext) -> str | list[str] | None:
        """Return violation message(s) if block c violates this rule, else None."""
