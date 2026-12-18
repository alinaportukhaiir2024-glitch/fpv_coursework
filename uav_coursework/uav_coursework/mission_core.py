from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Tuple

from uav_coursework.map_processor import WorldPoint


class MissionState(str, Enum):
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    FOLLOW_PATH = "FOLLOW_PATH"
    REPLANNING = "REPLANNING"
    LANDING = "LANDING"
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"


@dataclass
class MissionConfig:
    max_speed: float = 0.8
    min_approach_speed: float = 0.20
    slowdown_radius: float = 1.0
    goal_tolerance: float = 0.20
    critical_obstacle_dist: float = 0.35
    mission_timeout_sec: float = 180.0


@dataclass
class MissionTracker:
    waypoints: List[WorldPoint]
    config: MissionConfig
    state: MissionState = MissionState.INIT
    current_wp_index: int = 0
    current_path: List[WorldPoint] = field(default_factory=list)
    path_node_index: int = 0
    replans_count: int = 0
    traveled_distance: float = 0.0
    min_lidar_dist: float = math.inf
    waypoint_errors: List[float] = field(default_factory=list)
    last_odom: Optional[WorldPoint] = None
    elapsed_sec: float = 0.0

    def active_waypoint(self) -> Optional[WorldPoint]:
        if 0 <= self.current_wp_index < len(self.waypoints):
            return self.waypoints[self.current_wp_index]
        return None

    def set_path(self, path: List[WorldPoint], is_replan: bool = False) -> None:
        self.current_path = list(path)
        self.path_node_index = 1 if len(path) > 1 else 0
        if is_replan:
            self.replans_count += 1

    def update_odometry(self, x: float, y: float, dt: float) -> None:
        self.elapsed_sec += max(0.0, dt)
        if self.last_odom is not None:
            step = math.hypot(x - self.last_odom[0], y - self.last_odom[1])
            if self.state in (MissionState.FOLLOW_PATH, MissionState.REPLANNING):
                self.traveled_distance += step
        self.last_odom = (x, y)

    def update_lidar_min(self, min_range: float) -> None:
        if math.isfinite(min_range) and min_range > 0.02:
            self.min_lidar_dist = min(self.min_lidar_dist, min_range)

    def is_timed_out(self) -> bool:
        return self.elapsed_sec > self.config.mission_timeout_sec

    def is_obstacle_critical(self, lidar_min_range: float) -> bool:
        return math.isfinite(lidar_min_range) and lidar_min_range < self.config.critical_obstacle_dist

    def waypoint_reached(self, pos: WorldPoint) -> Tuple[bool, float]:
        target = self.active_waypoint()
        if target is None:
            return False, 0.0
        err = math.hypot(target[0] - pos[0], target[1] - pos[1])
        return err <= self.config.goal_tolerance, err

    def compute_velocity_command(self, pos: WorldPoint) -> Tuple[float, float]:
        """Повертає (vx, vy) у межах max_speed із плавним гальмуванням біля цілі."""
        if self.state != MissionState.FOLLOW_PATH:
            return 0.0, 0.0

        wp = self.active_waypoint()
        if wp is None:
            return 0.0, 0.0

        # Обираємо поточну проміжну точку шляху або безпосередньо контрольний wp
        target = wp
        if self.current_path:
            while (
                self.path_node_index < len(self.current_path) - 1
                and math.hypot(
                    self.current_path[self.path_node_index][0] - pos[0],
                    self.current_path[self.path_node_index][1] - pos[1],
                )
                < self.config.goal_tolerance * 1.5
            ):
                self.path_node_index += 1
            target = self.current_path[self.path_node_index]
            if self.path_node_index == len(self.current_path) - 1:
                target = wp

        dx = target[0] - pos[0]
        dy = target[1] - pos[1]
        dist_to_target = math.hypot(dx, dy)
        if dist_to_target < 1e-5:
            return 0.0, 0.0

        dist_to_wp = math.hypot(wp[0] - pos[0], wp[1] - pos[1])
        if dist_to_wp < self.config.slowdown_radius:
            ratio = max(0.0, dist_to_wp / max(1e-5, self.config.slowdown_radius))
            speed = self.config.min_approach_speed + ratio * (
                self.config.max_speed - self.config.min_approach_speed
            )
        else:
            speed = self.config.max_speed

        speed = min(speed, self.config.max_speed)
        ux, uy = dx / dist_to_target, dy / dist_to_target
        return ux * speed, uy * speed