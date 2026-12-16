"""Modular rule plugins for assembly_planner."""

from .base import Rule, RuleContext
from .bounds import BoundsRule
from .grip_and_order import (
    GripRule,
    SlotResult,
    SolveResult,
    select_grip_and_regrasp,
    solve,
    solve_for,
    solve_slot,
)
from .level_match import LevelMatchRule, roof_check
from .max_height import MaxHeightRule
from .support_and_studs import Studs4Rule, SupportRule


def default_rules() -> list[Rule]:
    """Return the standard ordered list of rule plugins."""
    return [
        BoundsRule(),
        MaxHeightRule(),
        LevelMatchRule(),
        SupportRule(),
        Studs4Rule(),
        GripRule(),
    ]


__all__ = [
    'Rule',
    'RuleContext',
    'BoundsRule',
    'MaxHeightRule',
    'LevelMatchRule',
    'roof_check',
    'SupportRule',
    'Studs4Rule',
    'GripRule',
    'SlotResult',
    'SolveResult',
    'solve_slot',
    'solve',
    'solve_for',
    'select_grip_and_regrasp',
    'default_rules',
]
