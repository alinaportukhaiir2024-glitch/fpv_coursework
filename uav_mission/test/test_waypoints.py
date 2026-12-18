import pytest
from uav_mission.waypoints import RouteTracker, build_route, is_reached, to_absolute


def test_to_absolute_formula():
    assert to_absolute((1.0, 2.0), (5.2, -0.1), -1.0) == pytest.approx((-4.2, 2.1))
    assert to_absolute((1.0, 2.0), (5.2, -0.1), 1.0) == pytest.approx((6.2, 1.9))


def test_route_needs_four_points():
    with pytest.raises(ValueError):
        build_route((0, 0), [1, 2, 3], [1, 2, 3])


def test_reach_tolerance():
    assert is_reached((0.0, 0.0), (0.15, 0.1), 0.20)
    assert not is_reached((0.0, 0.0), (0.2, 0.1), 0.20)


def test_tracker_sequence():
    t = RouteTracker([(0, 0), (1, 1)])
    assert not t.finished and t.current == (0, 0)
    t.advance(); t.advance()
    assert t.finished
