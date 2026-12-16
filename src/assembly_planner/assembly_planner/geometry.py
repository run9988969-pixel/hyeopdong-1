"""Half-layer coordinate and gripper clearance geometry helpers.

Matches block_world_game/index.html lines 176-274.
"""

from __future__ import annotations

from typing import Callable

from .models import BlockRecord

TYPES: dict[str, dict] = {
    '2x2': {'name': '2×2', 'w': 2, 'd': 2, 'h': 2, 'hs': 1, 'rots': (0,), 'roof': False},
    '3x2': {'name': '3×2', 'w': 3, 'd': 2, 'h': 2, 'hs': 1, 'rots': (0, 90), 'roof': False},
    'slope': {'name': '지붕 2×2', 'w': 2, 'd': 2, 'h': 3, 'hs': 2, 'rots': (0, 90, 180, 270), 'roof': True},
}

COLORS: tuple[str, ...] = ('red', 'blue', 'yellow')

CLEAR: int = 2


def dims(block_type: str, rot: int) -> tuple[int, int]:
    """Return (w, d) in grid cells for block_type and rotation."""
    spec = TYPES[block_type]
    if rot % 180 == 90:
        return spec['d'], spec['w']
    return spec['w'], spec['d']


class GridState:
    """Spatial index of placed BlockRecord instances keyed by (x, y) column."""

    def __init__(self) -> None:
        self.blocks: dict[int, BlockRecord] = {}
        self.col: dict[tuple[int, int], set[int]] = {}

    def add(self, b: BlockRecord) -> None:
        self.blocks[b.id] = b
        for xy in cells(b):
            bucket = self.col.get(xy)
            if bucket is None:
                bucket = set()
                self.col[xy] = bucket
            bucket.add(b.id)

    def remove(self, block_id: int) -> None:
        b = self.blocks.pop(block_id, None)
        if b is None:
            return
        for xy in cells(b):
            bucket = self.col.get(xy)
            if bucket is not None:
                bucket.discard(block_id)

    def clear(self) -> None:
        self.blocks.clear()
        self.col.clear()

    def at(self, x: int, y: int) -> list[BlockRecord]:
        ids = self.col.get((x, y))
        if not ids:
            return []
        return [self.blocks[bid] for bid in ids if bid in self.blocks]

    def top(self, x: int, y: int) -> int:
        t = 0
        for b in self.at(x, y):
            top_z = b.z + b.h
            if top_z > t:
                t = top_z
        return t

    def top_s(self, x: int, y: int) -> int:
        t = 0
        for b in self.at(x, y):
            top_slot = b.s + b.hs
            if top_slot > t:
                t = top_slot
        return t


def cells(b: BlockRecord) -> list[tuple[int, int]]:
    """All (x, y) cells occupied by block b."""
    return [(b.x + i, b.y + j) for i in range(b.w) for j in range(b.d)]


def stud_cells(b: BlockRecord) -> list[tuple[int, int]]:
    """The 2 high-side stud cells of a slope block.

    rot 0: +Y, 90: +X, 180: -Y, 270: -X.
    """
    r = b.rot
    if r == 0:
        return [(b.x, b.y + 1), (b.x + 1, b.y + 1)]
    if r == 180:
        return [(b.x, b.y), (b.x + 1, b.y)]
    if r == 90:
        return [(b.x + 1, b.y), (b.x + 1, b.y + 1)]
    return [(b.x, b.y), (b.x, b.y + 1)]


def is_stud(o: BlockRecord, x: int, y: int) -> bool:
    return (x, y) in stud_cells(o)


def on_board(x: int, y: int, n: int = 24) -> bool:
    return 0 <= x < n and 0 <= y < n


def flat_at(grid: GridState, x: int, y: int, z: int) -> bool:
    """True if a flat supporting surface exists at (x, y) at exact half-layer height z."""
    for o in grid.at(x, y):
        if o.z + o.h == z and (not o.roof or is_stud(o, x, y)):
            return True
    return False


def supported(grid: GridState, c: BlockRecord, n: int = 24) -> list[tuple[int, int]]:
    """Return list of cells of block c that are directly supported."""
    if c.z == 0:
        return [(x, y) for (x, y) in cells(c) if on_board(x, y, n)]
    return [(x, y) for (x, y) in cells(c) if flat_at(grid, x, y, c.z)]


def grip_cands(b: BlockRecord) -> list[str]:
    """Candidate grip axes ('x' or 'y') for block b."""
    if b.type == '3x2':
        return ['y' if b.w == 3 else 'x']
    return ['y', 'x']


def strip(b: BlockRecord, ax: str, clear: int = CLEAR) -> list[tuple[int, int]]:
    """Cells swept by the two gripper fingers outside block b along axis ax."""
    result: list[tuple[int, int]] = []
    for k in range(1, clear + 1):
        if ax == 'x':
            for j in range(b.d):
                result.append((b.x - k, b.y + j))
                result.append((b.x + b.w - 1 + k, b.y + j))
        else:
            for i in range(b.w):
                result.append((b.x + i, b.y - k))
                result.append((b.x + i, b.y + b.d - 1 + k))
    return result


def grip_axes(
    grid: GridState,
    b: BlockRecord,
    placed_pred: Callable[[BlockRecord], bool],
    extra: BlockRecord | None = None,
    clear: int = CLEAR,
) -> list[str]:
    """Return available grip axes for block b given already-placed predicate."""
    available: list[str] = []
    for ax in grip_cands(b):
        blocked = False
        for x, y in strip(b, ax, clear):
            col_blocks = grid.at(x, y)
            if (
                extra is not None
                and extra.x <= x < extra.x + extra.w
                and extra.y <= y < extra.y + extra.d
            ):
                col_blocks = [*col_blocks, extra]
            for o in col_blocks:
                if o is not b and o.id != b.id and o.z + o.h > b.z and placed_pred(o):
                    blocked = True
                    break
            if blocked:
                break
        if not blocked:
            available.append(ax)
    return available


def near_blocks(grid: GridState, b: BlockRecord, clear: int = CLEAR) -> set[BlockRecord]:
    """Return all blocks in grid within `clear` cells of block b's footprint."""
    found: set[BlockRecord] = set()
    for x in range(b.x - clear, b.x + b.w + clear):
        for y in range(b.y - clear, b.y + b.d + clear):
            for o in grid.at(x, y):
                found.add(o)
    return found
