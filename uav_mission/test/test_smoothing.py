import numpy as np
from uav_mission.grid import GridMap
from uav_mission.planner import DijkstraPlanner
from uav_mission.smoothing import smooth_until_stable


def test_open_space_collapses_to_two_points():
    g = GridMap(np.zeros((20, 20), dtype=np.int8), 0.1, 0, 0)
    path = DijkstraPlanner(4).plan(g.blocked, (0, 0), (15, 10))
    assert smooth_until_stable(g, path) == [(0, 0), (15, 10)]


def test_smoothed_path_stays_free():
    data = np.zeros((20, 20), dtype=np.int8)
    data[5:15, 10] = 100
    g = GridMap(data, 0.1, 0, 0)
    path = DijkstraPlanner(8).plan(g.blocked, (0, 10), (19, 10))
    sm = smooth_until_stable(g, path)
    for a, b in zip(sm, sm[1:]):
        assert g.line_free(a, b)
    assert len(sm) <= len(path)
