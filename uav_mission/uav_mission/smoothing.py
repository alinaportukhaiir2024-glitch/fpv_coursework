"""Згладжування (скорочення) шляху до припинення змін."""
from typing import List

from .grid import Cell, GridMap


def shortcut_once(grid: GridMap, path: List[Cell]) -> List[Cell]:
    if len(path) <= 2:
        return list(path)
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not grid.line_free(path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def smooth_until_stable(grid: GridMap, path: List[Cell], max_iter: int = 50) -> List[Cell]:
    cur = list(path)
    for _ in range(max_iter):
        new = shortcut_once(grid, cur)
        if new == cur:
            break
        cur = new
    return cur
