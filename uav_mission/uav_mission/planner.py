"""Планувальники шляху на сітці. Dijkstra = зважений A* з вагою евристики 0."""
import heapq
import math
from abc import ABC, abstractmethod
from typing import Dict, List, Optional

import numpy as np

from .grid import Cell

_N4 = [(1, 0), (-1, 0), (0, 1), (0, -1)]
_N8 = _N4 + [(1, 1), (1, -1), (-1, 1), (-1, -1)]


class PathPlanner(ABC):
    """Інтерфейс: заміна алгоритму не зачіпає решту системи (NFR-8)."""

    @abstractmethod
    def plan(self, blocked: np.ndarray, start: Cell, goal: Cell) -> Optional[List[Cell]]:
        ...


def _octile(a: Cell, b: Cell) -> float:
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)


def _manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


class GridPlanner(PathPlanner):
    def __init__(self, neighborhood: int = 8, heuristic_weight: float = 0.0):
        if neighborhood not in (4, 8):
            raise ValueError('neighborhood must be 4 or 8')
        self.neighbors = _N8 if neighborhood == 8 else _N4
        self.w = float(heuristic_weight)
        self.h = _octile if neighborhood == 8 else _manhattan

    def plan(self, blocked, start, goal):
        height, width = blocked.shape

        def free(c):
            return 0 <= c[0] < width and 0 <= c[1] < height and not blocked[c[1], c[0]]

        if not free(start) or not free(goal):
            return None
        if start == goal:
            return [start]

        g: Dict[Cell, float] = {start: 0.0}
        parent: Dict[Cell, Cell] = {}
        closed = set()
        heap = [(0.0, 0, start)]
        counter = 0
        while heap:
            _, _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            if cur == goal:
                return self._restore(parent, cur)
            closed.add(cur)
            for dx, dy in self.neighbors:
                nxt = (cur[0] + dx, cur[1] + dy)
                if not free(nxt) or nxt in closed:
                    continue
                if dx != 0 and dy != 0:
                    if not free((cur[0] + dx, cur[1])) or not free((cur[0], cur[1] + dy)):
                        continue
                step = math.sqrt(2) if (dx and dy) else 1.0
                ng = g[cur] + step
                if ng < g.get(nxt, float('inf')):
                    g[nxt] = ng
                    parent[nxt] = cur
                    counter += 1
                    f = ng + (self.w * self.h(nxt, goal) if self.w > 0 else 0.0)
                    heapq.heappush(heap, (f, counter, nxt))
        return None

    @staticmethod
    def _restore(parent, cur):
        path = [cur]
        while cur in parent:
            cur = parent[cur]
            path.append(cur)
        path.reverse()
        return path


class DijkstraPlanner(GridPlanner):
    def __init__(self, neighborhood: int = 8, heuristic_weight: float = 0.0):
        super().__init__(neighborhood, 0.0)


PLANNERS = {
    'dijkstra': DijkstraPlanner,
    'astar': GridPlanner,
}


def create_planner(name: str, neighborhood: int, heuristic_weight: float) -> PathPlanner:
    try:
        return PLANNERS[name](neighborhood, heuristic_weight)
    except KeyError:
        raise ValueError(f'unknown planner "{name}", available: {list(PLANNERS)}')
