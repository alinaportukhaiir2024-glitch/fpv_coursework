import math
from uav_coursework.map_processor import GridMap, inflate_obstacles
from uav_coursework.mission_core import MissionConfig, MissionState, MissionTracker
from uav_coursework.planner_dijkstra import compute_polyline_length, count_turns, plan_dijkstra


def _free_grid(width: int = 30, height: int = 30, res: float = 0.2) -> GridMap:
    return GridMap(
        width=width,
        height=height,
        resolution=res,
        origin_x=0.0,
        origin_y=0.0,
        data=[0] * (width * height),
    )


def test_dijkstra_finds_diagonal_path_and_computes_length():
    grid = _free_grid(25, 25, 0.2)
    res = plan_dijkstra(grid, (0.5, 0.5), (3.5, 3.5), safety_margin=0.6)
    assert res.found is True
    assert res.diag_steps > 0
    assert res.path_length > 0.0
    assert abs(res.path_length - compute_polyline_length(res.world_path)) < 1e-6


def test_dijkstra_avoids_obstacle_with_safety_margin():
    grid = _free_grid(30, 30, 0.2)
    # Ставимо перешкоду посередині шляху
    for r in range(8, 13):
        for c in range(10, 12):
            grid.data[r * grid.width + c] = 100

    res = plan_dijkstra(grid, (1.0, 2.0), (4.0, 2.0), safety_margin=0.6)
    assert res.found is True
    blocked = inflate_obstacles(grid, 0.6)
    for wx, wy in res.world_path:
        rr, cc = grid.world_to_grid(wx, wy)
        assert not blocked[rr][cc]


def test_speed_cap_and_waypoint_tolerance():
    wps = [(5.0, 0.0), (8.0, 1.0), (9.0, 0.0), (6.0, -1.0)]
    cfg = MissionConfig(max_speed=0.8, slowdown_radius=1.0, goal_tolerance=0.20)
    tracker = MissionTracker(waypoints=wps, config=cfg)
    tracker.state = MissionState.FOLLOW_PATH

    vx, vy = tracker.compute_velocity_command((0.0, 0.0))
    speed = math.hypot(vx, vy)
    assert abs(speed - 0.8) < 1e-6

    reached, err = tracker.waypoint_reached((4.85, 0.05))
    assert reached is True
    assert err <= 0.20
    assert count_turns([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]) == 1