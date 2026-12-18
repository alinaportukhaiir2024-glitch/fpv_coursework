import math
import numpy as np
from uav_mission.planner import DijkstraPlanner, GridPlanner


def free(h=10, w=10):
    return np.zeros((h, w), dtype=bool)


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def test_straight_diagonal_8():
    p = DijkstraPlanner(8).plan(free(), (0, 0), (9, 9))
    assert p[0] == (0, 0) and p[-1] == (9, 9)
    assert abs(length(p) - 9 * math.sqrt(2)) < 1e-6


def test_4_neighbors_manhattan():
    p = DijkstraPlanner(4).plan(free(), (0, 0), (5, 5))
    assert abs(length(p) - 10) < 1e-6


def test_no_path():
    b = free()
    b[:, 5] = True
    assert DijkstraPlanner(8).plan(b, (0, 0), (9, 9)) is None


def test_goal_or_start_blocked():
    b = free()
    b[9, 9] = True
    assert DijkstraPlanner(8).plan(b, (0, 0), (9, 9)) is None


def test_no_corner_cutting():
    b = free(3, 3)
    b[0, 1] = True
    b[1, 0] = True
    assert DijkstraPlanner(8).plan(b, (0, 0), (1, 1)) is None


def test_dijkstra_equals_astar_cost():
    b = free(15, 15)
    b[3:12, 7] = True
    pd = DijkstraPlanner(8).plan(b, (0, 0), (14, 14))
    pa = GridPlanner(8, 1.0).plan(b, (0, 0), (14, 14))
    assert abs(length(pd) - length(pa)) < 1e-6
