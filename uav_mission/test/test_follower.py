import math
from uav_mission.follower import PathFollower
from uav_mission.safety import SafetyMonitor, obstacle_ahead


def make(v=0.8):
    return PathFollower(v, 0.1, 1.0, 0.5, 1.0)


def test_speed_limited():
    f = make(0.8)
    f.set_path([(0, 0), (10, 0)])
    vx, vy = f.compute((0, 0))
    assert math.hypot(vx, vy) <= 0.8 + 1e-9 and vx > 0


def test_slowdown_near_goal():
    f = make(0.8)
    f.set_path([(0, 0), (10, 0)])
    far = math.hypot(*f.compute((0, 0)))
    near = math.hypot(*f.compute((9.7, 0)))
    assert near < far


def test_no_path_returns_none():
    assert make().compute((0, 0)) is None


def test_obstacle_detection_cone():
    ranges = [5.0] * 360
    ranges[0] = 0.3
    assert obstacle_ahead(ranges, 0.0, math.radians(1), 0.0, 0.5, 0.6)
    assert not obstacle_ahead(ranges, 0.0, math.radians(1), math.pi, 0.5, 0.6)


def test_safety_timeouts():
    s = SafetyMonitor({'scan': 1.0})
    assert s.stale('scan', 0.0)
    s.feed('scan', 1.0)
    assert not s.stale('scan', 1.5)
    assert s.stale('scan', 2.5)
