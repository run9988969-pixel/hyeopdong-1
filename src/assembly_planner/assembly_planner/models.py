"""Data models for assembly_planner."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(eq=False)
class BlockRecord:
    """Internal grid representation of a placed or candidate block (half-layer z)."""

    id: int
    type: str
    color: str
    x: int
    y: int
    w: int
    d: int
    z: int  # half-layer units (0 = board, 2 = layer 2, 3 = top of layer-1 slope)
    h: int  # half-layer height (2 for 2x2/3x2, 3 for slope)
    s: int  # 0-based layer slot
    hs: int  # slot span (1 for 2x2/3x2, 2 for slope)
    layer: int  # 1-based layer (s + 1)
    rot: int = 0

    @property
    def roof(self) -> bool:
        return self.type == 'slope'


@dataclass
class Violation:
    """Rule violation or ungrippable error associated with a block ID."""

    id: int
    why: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {'id': self.id, 'why': list(self.why)}


@dataclass
class PlannedBlock:
    """Output block entry in AssemblyPlan."""

    order: int
    id: int
    type: str
    color: str
    x: int
    y: int
    layer: int
    base_mm: float
    rotation: int
    grip: str | None
    regrasp: bool
    placement_strategy: str
    press: list[list[int]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            'order': self.order,
            'id': self.id,
            'type': self.type,
            'color': self.color,
            'x': self.x,
            'y': self.y,
            'layer': self.layer,
            'base_mm': self.base_mm,
            'rotation': self.rotation,
            'grip': self.grip,
            'regrasp': self.regrasp,
            'placement_strategy': self.placement_strategy,
            'press': [list(cell) for cell in self.press],
        }


@dataclass
class AssemblyPlan:
    """Complete validation and assembly execution plan."""

    version: int
    robot_ready: bool
    ungrippable: list[int]
    violations: list[Violation]
    board: dict[str, Any]
    blocks: list[PlannedBlock]

    def to_dict(self) -> dict[str, Any]:
        return {
            'version': self.version,
            'robot_ready': self.robot_ready,
            'ungrippable': list(self.ungrippable),
            'violations': [v.to_dict() for v in self.violations],
            'board': dict(self.board),
            'blocks': [b.to_dict() for b in self.blocks],
        }
