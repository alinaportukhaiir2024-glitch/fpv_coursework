from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

GridCoord = Tuple[int, int]
WorldPoint = Tuple[float, float]


@dataclass
class GridMap:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: List[int]

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def world_to_grid(self, x: float, y: float) -> GridCoord:
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def grid_to_world(self, row: int, col: int) -> WorldPoint:
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def cell_value(self, row: int, col: int) -> int:
        if not self.in_bounds(row, col):
            return 100
        return self.data[row * self.width + col]


def inflate_obstacles(grid: GridMap, safety_margin: float) -> List[List[bool]]:
    """Розширює зайняті клітини карти на безпечний відступ (м)."""
    blocked = [[False for _ in range(grid.width)] for _ in range(grid.height)]
    if safety_margin < 0.0:
        raise ValueError("safety_margin не може бути від'ємним")

    radius_cells = max(0, math.ceil(safety_margin / grid.resolution))

    for r in range(grid.height):
        for c in range(grid.width):
            if grid.cell_value(r, c) >= 50:
                for dr in range(-radius_cells, radius_cells + 1):
                    for dc in range(-radius_cells, radius_cells + 1):
                        nr, nc = r + dr, c + dc
                        if not grid.in_bounds(nr, nc):
                            continue
                        dist = math.hypot(dr, dc) * grid.resolution
                        if dist <= safety_margin + 1e-9:
                            blocked[nr][nc] = True
    return blocked