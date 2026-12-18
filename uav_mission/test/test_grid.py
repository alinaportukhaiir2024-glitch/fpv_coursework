import numpy as np
from uav_mission.grid import GridMap


def make(h=20, w=20):
    return GridMap(np.zeros((h, w), dtype=np.int8), 0.1, -1.0, -1.0)


def test_world_cell_roundtrip():
    g = make()
    c = g.world_to_cell(0.0, 0.0)
    x, y = g.cell_to_world(c)
    assert abs(x) <= 0.05 + 1e-9 and abs(y) <= 0.05 + 1e-9


def test_inflation_blocks_neighbors():
    g = make()
    g.occupied[10, 10] = True
    g.inflate(0.3)
    assert g.is_blocked((10, 10)) and g.is_blocked((13, 10)) and g.is_blocked((10, 7))
    assert not g.is_blocked((14, 10))


def test_out_of_bounds_blocked():
    assert make().is_blocked((-1, 0))


def test_line_free_and_blocked():
    g = make()
    assert g.line_free((0, 0), (19, 19))
    g.blocked[10, 10] = True
    assert not g.line_free((0, 0), (19, 19))


def test_nearest_free():
    g = make()
    g.blocked[5:8, 5:8] = True
    c = g.nearest_free((6, 6), 1.0)
    assert c is not None and not g.is_blocked(c)
