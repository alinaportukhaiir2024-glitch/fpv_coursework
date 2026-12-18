from __future__ import annotations

import json
import math
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from uav_coursework.map_processor import GridMap, WorldPoint
from uav_coursework.mission_core import MissionConfig, MissionState, MissionTracker
from uav_coursework.planner_dijkstra import count_turns, plan_dijkstra


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_node")

        # Параметри з config/variant16.yaml
        self.declare_parameter("variant", 16)
        self.declare_parameter("route_code", "R02")
        self.declare_parameter("waypoints_dx", [5.2, 7.8, 8.2, 5.8, 4.0])
        self.declare_parameter("waypoints_dy", [-0.1, 0.8, -0.4, -1.1, 0.2])
        self.declare_parameter("takeoff_altitude", 2.0)
        self.declare_parameter("max_speed", 0.8)
        self.declare_parameter("min_approach_speed", 0.20)
        self.declare_parameter("slowdown_radius", 1.0)
        self.declare_parameter("goal_tolerance", 0.20)
        self.declare_parameter("safety_margin", 0.6)
        self.declare_parameter("critical_obstacle_dist", 0.35)
        self.declare_parameter("unknown_cell_cost", 3.0)
        self.declare_parameter("smooth_path", True)
        self.declare_parameter("replan_period_sec", 0.5)
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("mission_timeout_sec", 180.0)
        self.declare_parameter("log_file", "/tmp/uav_variant16_log.jsonl")

        self.safety_margin = float(self.get_parameter("safety_margin").value)
        self.unknown_cell_cost = float(self.get_parameter("unknown_cell_cost").value)
        self.smooth_path = bool(self.get_parameter("smooth_path").value)
        self.replan_period = float(self.get_parameter("replan_period_sec").value)
        self.log_file = str(self.get_parameter("log_file").value)

        cfg = MissionConfig(
            max_speed=float(self.get_parameter("max_speed").value),
            min_approach_speed=float(self.get_parameter("min_approach_speed").value),
            slowdown_radius=float(self.get_parameter("slowdown_radius").value),
            goal_tolerance=float(self.get_parameter("goal_tolerance").value),
            critical_obstacle_dist=float(self.get_parameter("critical_obstacle_dist").value),
            mission_timeout_sec=float(self.get_parameter("mission_timeout_sec").value),
        )

        self.dx_list = [float(v) for v in self.get_parameter("waypoints_dx").value]
        self.dy_list = [float(v) for v in self.get_parameter("waypoints_dy").value]
        if len(self.dx_list) != len(self.dy_list) or len(self.dx_list) < 4:
            raise ValueError("Маршрут повинен містити щонайменше 4 коректні контрольні точки")

        self.start_origin: Optional[WorldPoint] = None
        self.current_pos: Optional[WorldPoint] = None
        self.current_alt: float = 0.0
        self.grid_map: Optional[GridMap] = None
        self.last_map_signature: Optional[int] = None
        self.lidar_min_range: float = math.inf
        self.last_replan_time: float = 0.0
        self.last_tick_time: float = time.monotonic()
        self.tracker: Optional[MissionTracker] = None

        # Теми та сервіси
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        self.arm_cli = self.create_client(Trigger, "/uav/arm_and_takeoff")
        self.land_cli = self.create_client(Trigger, "/uav/land")

        rate_hz = max(5.0, float(self.get_parameter("control_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate_hz, self._step)
        self._log_event("NODE_STARTED", {"variant": int(self.get_parameter("variant").value)})

    def _log_event(self, event: str, payload: dict) -> None:
        entry = {"ts": round(time.time(), 3), "event": event, **payload}
        self.get_logger().info(f"[{event}] {payload}")
        try:
            with open(self.log_file, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(entry, ensure_ascii=False) + "\n")
        except OSError as exc:
            self.get_logger().error(f"Помилка запису журналу: {exc}")

    def _on_odom(self, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        z = float(msg.pose.pose.position.z)
        self.current_pos = (x, y)
        self.current_alt = z
        if self.start_origin is None:
            self.start_origin = (x, y)
            # Формула (3)-(4): x_target = x0 - dx, y_target = y0 - dy
            abs_wps = [(x - dx, y - dy) for dx, dy in zip(self.dx_list, self.dy_list)]
            cfg = MissionConfig(
                max_speed=float(self.get_parameter("max_speed").value),
                min_approach_speed=float(self.get_parameter("min_approach_speed").value),
                slowdown_radius=float(self.get_parameter("slowdown_radius").value),
                goal_tolerance=float(self.get_parameter("goal_tolerance").value),
                critical_obstacle_dist=float(self.get_parameter("critical_obstacle_dist").value),
                mission_timeout_sec=float(self.get_parameter("mission_timeout_sec").value),
            )
            self.tracker = MissionTracker(waypoints=abs_wps, config=cfg)
            self._log_event("ORIGIN_SET", {"x0": x, "y0": y, "waypoints": abs_wps})

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.grid_map = GridMap(
            width=int(msg.info.width),
            height=int(msg.info.height),
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            data=[int(v) for v in msg.data],
        )
        sig = hash(tuple(msg.data))
        if self.last_map_signature is not None and sig != self.last_map_signature:
            self._log_event("MAP_UPDATED", {"cells": len(msg.data)})
        self.last_map_signature = sig

    def _on_scan(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        self.lidar_min_range = min(valid) if valid else math.inf
        if self.tracker is not None:
            self.tracker.update_lidar_min(self.lidar_min_range)

    def _publish_velocity(self, vx: float, vy: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = 0.0
        self.cmd_pub.publish(msg)

    def _request_land_and_finish(self, final_state: MissionState, reason: str) -> None:
        self._publish_velocity(0.0, 0.0)
        if self.tracker is not None:
            self.tracker.state = final_state
        self._log_event(final_state.value, {"reason": reason})
        if self.land_cli.service_is_ready():
            self.land_cli.call_async(Trigger.Request())
        if self.timer is not None:
            self.timer.cancel()

    def _plan_to_active_waypoint(self, is_replan: bool) -> bool:
        if self.tracker is None or self.current_pos is None or self.grid_map is None:
            return False
        goal = self.tracker.active_waypoint()
        if goal is None:
            return False

        t0 = time.perf_counter()
        res = plan_dijkstra(
            grid=self.grid_map,
            start_world=self.current_pos,
            goal_world=goal,
            safety_margin=self.safety_margin,
            unknown_cell_cost=self.unknown_cell_cost,
            smooth=self.smooth_path,
        )
        plan_ms = (time.perf_counter() - t0) * 1000.0

        if not res.found:
            return False

        self.tracker.set_path(res.world_path, is_replan=is_replan)
        self._log_event(
            "PATH_REBUILT" if is_replan else "PATH_PLANNED",
            {
                "wp_index": self.tracker.current_wp_index,
                "plan_ms": round(plan_ms, 2),
                "expanded_cells": res.expanded_cells,
                "ortho_steps": res.ortho_steps,
                "diag_steps": res.diag_steps,
                "turns": count_turns(res.world_path),
                "path_length_m": round(res.path_length, 3),
            },
        )
        return True

    def _step(self) -> None:
        now = time.monotonic()
        dt = now - self.last_tick_time
        self.last_tick_time = now

        if self.tracker is None or self.current_pos is None:
            self._publish_velocity(0.0, 0.0)
            return

        self.tracker.update_odometry(self.current_pos[0], self.current_pos[1], dt)

        if self.tracker.is_timed_out():
            self._request_land_and_finish(MissionState.ABORTED, "mission_timeout")
            return

        if self.tracker.is_obstacle_critical(self.lidar_min_range):
            self._request_land_and_finish(
                MissionState.ABORTED,
                f"critical_obstacle_dist:{self.lidar_min_range:.2f}m",
            )
            return

        state = self.tracker.state

        if state == MissionState.INIT:
            if self.grid_map is None:
                self._publish_velocity(0.0, 0.0)
                return
            self.tracker.state = MissionState.TAKEOFF
            self._log_event("TAKEOFF_INITIATED", {"target_alt": float(self.get_parameter("takeoff_altitude").value)})
            if self.arm_cli.service_is_ready():
                self.arm_cli.call_async(Trigger.Request())
            return

        if state == MissionState.TAKEOFF:
            self._publish_velocity(0.0, 0.0)
            target_alt = float(self.get_parameter("takeoff_altitude").value)
            if self.current_alt >= target_alt * 0.85:
                self.tracker.state = MissionState.FOLLOW_PATH
                if not self._plan_to_active_waypoint(is_replan=False):
                    self._request_land_and_finish(MissionState.ABORTED, "initial_plan_failed")
            return

        if state == MissionState.FOLLOW_PATH:
            reached, err = self.tracker.waypoint_reached(self.current_pos)
            if reached:
                self._publish_velocity(0.0, 0.0)
                self.tracker.waypoint_errors.append(err)
                self._log_event(
                    "WAYPOINT_REACHED",
                    {"wp_index": self.tracker.current_wp_index, "error_m": round(err, 4)},
                )
                self.tracker.current_wp_index += 1
                if self.tracker.current_wp_index >= len(self.tracker.waypoints):
                    self._request_land_and_finish(MissionState.COMPLETED, "all_waypoints_reached")
                    return
                if not self._plan_to_active_waypoint(is_replan=False):
                    self.tracker.state = MissionState.REPLANNING
                return

            # Перевірка чи поточний шлях не заблоковано оновленою картою
            if self._current_path_blocked():
                self._publish_velocity(0.0, 0.0)
                self.tracker.state = MissionState.REPLANNING
                return

            vx, vy = self.tracker.compute_velocity_command(self.current_pos)
            self._publish_velocity(vx, vy)
            return

        if state == MissionState.REPLANNING:
            self._publish_velocity(0.0, 0.0)
            if now - self.last_replan_time >= self.replan_period:
                self.last_replan_time = now
                if self._plan_to_active_waypoint(is_replan=True):
                    self.tracker.state = MissionState.FOLLOW_PATH

    def _current_path_blocked(self) -> bool:
        if self.grid_map is None or self.tracker is None or not self.tracker.current_path:
            return False
        for px, py in self.tracker.current_path[self.tracker.path_node_index :]:
            r, c = self.grid_map.world_to_grid(px, py)
            if self.grid_map.cell_value(r, c) >= 50:
                return True
        return False


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_velocity(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()