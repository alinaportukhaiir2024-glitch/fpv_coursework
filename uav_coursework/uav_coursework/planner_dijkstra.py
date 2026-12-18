from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from uav_coursework.map_processor import GridCoord, GridMap, WorldPoint, inflate_obstacles

NEIGHBORS_8: Tuple[Tuple[int, int, float], ...] = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (1, 1, math.sqrt(2.0)),
)


@dataclass
class PlanResult:
    found: bool
    grid_path: List[GridCoord]
    world_path: List[WorldPoint]
    expanded_cells: int
    ortho_steps: int
    diag_steps: int
    path_length: float


def _is_diagonal_blocked(blocked: List[List[bool]], r: int, c: int, dr: int, dc: int) -> bool:
    """Забороняє діагональний перехід між двома зайнятими клітинами або крізь кут."""
    if dr == 0 or dc == 0:
        return False
    return blocked[r + dr][c] or blocked[r][c + dc]


def plan_dijkstra(
    grid: GridMap,
    start_world: WorldPoint,
    goal_world: WorldPoint,
    safety_margin: float = 0.6,
    unknown_cell_cost: float = 3.0,
    smooth: bool = True,
) -> PlanResult:
    """Алгоритм Dijkstra (варіант D: 8-зв'язна сітка, h(n) = 0)."""
    blocked = inflate_obstacles(grid, safety_margin)
    start = grid.world_to_grid(start_world[0], start_world[1])
    goal = grid.world_to_grid(goal_world[0], goal_world[1])

    if not (grid.in_bounds(*start) and grid.in_bounds(*goal)):
        return PlanResult(False, [], [], 0, 0, 0, 0.0)

    if blocked[start[0]][start[1]] or blocked[goal[0]][goal[1]]:
        return PlanResult(False, [], [], 0, 0, 0, 0.0)

    frontier: List[Tuple[float, GridCoord]] = [(0.0, start)]
    cost_so_far: Dict[GridCoord, float] = {start: 0.0}
    came_from: Dict[GridCoord, Optional[GridCoord]] = {start: None}
    expanded = 0

    while frontier:
        current_cost, current = heapq.heappop(frontier)
        if current_cost > cost_so_far.get(current, math.inf):
            continue

        expanded += 1
        if current == goal:
            break

        r, c = current
        for dr, dc, step_cost in NEIGHBORS_8:
            nr, nc = r + dr, c + dc
            nxt = (nr, nc)
            if not grid.in_bounds(nr, nc) or blocked[nr][nc]:
                continue
            if _is_diagonal_blocked(blocked, r, c, dr, dc):
                continue

            val = grid.cell_value(nr, nc)
            extra = unknown_cell_cost if val < 0 else 0.0
            new_cost = current_cost + step_cost + extra

            if new_cost < cost_so_far.get(nxt, math.inf):
                cost_so_far[nxt] = new_cost
                came_from[nxt] = current
                heapq.heappush(frontier, (new_cost, nxt))

    if goal not in came_from:
        return PlanResult(False, [], [], expanded, 0, 0, 0.0)

    # Відновлення шляху від цілі до старту
    raw_grid: List[GridCoord] = []
    cur: Optional[GridCoord] = goal
    while cur is not None:
        raw_grid.append(cur)
        cur = came_from[cur]
    raw_grid.reverse()

    ortho_steps, diag_steps = _count_grid_steps(raw_grid)
    world_pts = [grid.grid_to_world(r, c) for r, c in raw_grid]
    if smooth:
        world_pts = simplify_collinear_and_line_of_sight(world_pts, blocked, grid)

    length = compute_polyline_length(world_pts)
    return PlanResult(
        found=True,
        grid_path=raw_grid,
        world_path=world_pts,
        expanded_cells=expanded,
        ortho_steps=ortho_steps,
        diag_steps=diag_steps,
        path_length=length,
    )


def _count_grid_steps(path: List[GridCoord]) -> Tuple[int, int]:
    ortho = 0
    diag = 0
    for i in range(1, len(path)):
        dr = abs(path[i][0] - path[i - 1][0])
        dc = abs(path[i][1] - path[i - 1][1])
        if dr + dc == 2:
            diag += 1
        elif dr + dc == 1:
            ortho += 1
    return ortho, diag


def _segment_is_clear(
    p1: WorldPoint,
    p2: WorldPoint,
    blocked: List[List[bool]],
    grid: GridMap,
) -> bool:
    """Перевіряє, чи прямий відрізок між двома точками не заходить у заблоковані клітини."""
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(2, int(math.ceil(dist / (grid.resolution * 0.5))))
    for s in range(steps + 1):
        t = s / steps
        x = p1[0] + t * (p2[0] - p1[0])
        y = p1[1] + t * (p2[1] - p1[1])
        r, c = grid.world_to_grid(x, y)
        if not grid.in_bounds(r, c) or blocked[r][c]:
            return False
    return True


def simplify_collinear_and_line_of_sight(
    points: List[WorldPoint],
    blocked: List[List[bool]],
    grid: GridMap,
) -> List[WorldPoint]:
    """Скорочує шлях: прибирає колінеарні точки та зайві проміжні вузли за прямою видимістю."""
    if len(points) <= 2:
        return list(points)

    # 1. Видалення колінеарних точок
    no_collinear: List[WorldPoint] = [points[0]]
    for i in range(1, len(points) - 1):
        ax, ay = no_collinear[-1]
        bx, by = points[i]
        cx, cy = points[i + 1]
        cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        if abs(cross) > 1e-6:
            no_collinear.append((bx, by))
    no_collinear.append(points[-1])

    # 2. Скорочення за прямою видимістю без перетину перешкод
    result: List[WorldPoint] = [no_collinear[0]]
    idx = 0
    while idx < len(no_collinear) - 1:
        farthest = idx + 1
        for candidate in range(len(no_collinear) - 1, idx + 1, -1):
            if _segment_is_clear(no_collinear[idx], no_collinear[candidate], blocked, grid):
                farthest = candidate
                break
        result.append(no_collinear[farthest])
        idx = farthest
    return result


def compute_polyline_length(points: List[WorldPoint]) -> float:
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
    return total


def count_turns(points: List[WorldPoint], angle_threshold_deg: float = 15.0) -> int:
    """Підраховує кількість поворотів між послідовними сегментами маршруту."""
    if len(points) < 3:
        return 0
    turns = 0
    for i in range(1, len(points) - 1):
        v1x = points[i][0] - points[i - 1][0]
        v1y = points[i][1] - points[i - 1][1]
        v2x = points[i + 1][0] - points[i][0]
        v2y = points[i + 1][1] - points[i][1]
        n1 = math.hypot(v1x, v1y)
        n2 = math.hypot(v2x, v2y)
        if n1 < 1e-6 or n2 < 1e-6:
            continue
        cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2)))
        deg = math.degrees(math.acos(cos_a))
        if deg > angle_threshold_deg:
            turns += 1
    return turns