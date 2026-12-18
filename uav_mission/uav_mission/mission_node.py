"""Вузол місії: готовність -> зліт -> навігація (SLAM-карта, Dijkstra) -> посадка."""
import math
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .follower import PathFollower
from .grid import GridMap
from .logger import MissionLogger
from .planner import create_planner
from .safety import SafetyMonitor, obstacle_ahead
from .smoothing import smooth_until_stable
from .waypoints import RouteTracker, build_route, distance, is_reached

WAIT_READY, SET_GUIDED, ARM, TAKEOFF, NAVIGATE, LANDING, DONE = (
    'WAIT_READY', 'SET_GUIDED', 'ARM', 'TAKEOFF', 'NAVIGATE', 'LANDING', 'DONE')


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        P = self._param
        self.wp_x = P('waypoints_x', [5.2, 7.8, 8.2, 5.8, 4.0])
        self.wp_y = P('waypoints_y', [-0.1, 0.8, -0.4, -1.1, 0.2])
        self.offset_sign = P('offset_sign', -1.0)
        self.tol = P('reach_tolerance', 0.20)
        self.margin = P('safety_margin', 0.6)
        self.hyst = P('path_check_hysteresis', 0.15)
        self.unknown_blocked = P('unknown_is_blocked', False)
        self.use_smoothing = P('smoothing', True)
        self.goal_radius = P('goal_search_radius', 1.0)
        self.takeoff_alt = P('takeoff_altitude', 1.5)
        self.kz = P('altitude_gain', 1.0)
        self.max_vz = P('max_vz', 0.5)
        self.stop_dist = P('obstacle_stop_distance', 0.6)
        self.cone = math.radians(P('obstacle_cone_deg', 30.0))
        self.no_path_timeout = P('no_path_timeout', 10.0)
        self.ready_timeout = P('ready_timeout', 120.0)
        self.takeoff_timeout = P('takeoff_timeout', 30.0)
        self.mission_timeout = P('mission_timeout', 300.0)
        self.replan_period = P('replan_min_period', 1.0)
        self.map_frame = P('map_frame', 'map')
        self.base_frame = P('base_frame', 'base_link')
        self.guided_mode = P('guided_mode', 'GUIDED')
        self.land_mode = P('land_mode', 'LAND')
        self.tf_timeout = P('tf_timeout', 1.0)

        self.planner = create_planner(P('planner', 'dijkstra'), int(P('neighborhood', 8)),
                                      P('heuristic_weight', 0.0))
        self.follower = PathFollower(P('max_speed', 0.8), P('min_speed', 0.1),
                                     P('slowdown_radius', 1.0), P('lookahead', 0.5),
                                     P('speed_gain', 1.0))
        self.safety = SafetyMonitor({'odom': P('odom_timeout', 1.0),
                                     'scan': P('scan_timeout', 1.0),
                                     'map': P('map_timeout', 5.0),
                                     'tf': self.tf_timeout})
        self.log = MissionLogger(P('log_dir', '~/uav_logs'), P('run_id', 'base'))
        self.log.event('PARAMS', f'max_speed={self.follower.max_speed} margin={self.margin} '
                                 f'planner={type(self.planner).__name__}')

        self.state_msg: Optional[State] = None
        self.odom: Optional[Odometry] = None
        self.scan: Optional[LaserScan] = None
        self.grid: Optional[GridMap] = None
        self.map_version = 0
        self.planned_map_version = -1
        self.route: Optional[RouteTracker] = None
        self.start_xy = None
        self.pose = None
        self.path_world = []
        self.last_replan = -1e9
        self.no_path_since: Optional[float] = None
        self.fsm = WAIT_READY
        self.fsm_enter = self._now()
        self.mission_start = self._now()
        self.future = None
        self.failsafe = False
        self.last_cmd = (0.0, 0.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, P('state_topic', '/state'),
                                 self._on_state, 10)
        self.create_subscription(Odometry, P('odom_topic', '/local_position/odom'),
                                 self._on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, P('scan_topic', '/scan'),
                                 self._on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, P('map_topic', '/map'),
                                 self._on_map, map_qos)
        self.cmd_pub = self.create_publisher(TwistStamped, P('cmd_vel_topic',
                                             '/setpoint_velocity/cmd_vel'), 10)
        ns = P('mavros_ns', '')
        self.mode_cli = self.create_client(SetMode, ns + '/set_mode')
        self.arm_cli = self.create_client(CommandBool, ns + '/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, ns + '/cmd/takeoff')

        self.timer = self.create_timer(1.0 / P('control_rate', 10.0), self._tick)

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_state(self, new: str) -> None:
        self.log.event('STATE', f'{self.fsm}->{new}')
        self.fsm = new
        self.fsm_enter = self._now()
        self.future = None

    def _in_state_for(self) -> float:
        return self._now() - self.fsm_enter

    def _on_state(self, msg):
        self.state_msg = msg

    def _on_odom(self, msg):
        self.odom = msg
        self.safety.feed('odom', self._now())

    def _on_scan(self, msg):
        self.scan = msg
        self.safety.feed('scan', self._now())

    def _on_map(self, msg):
        grid = GridMap.from_msg(msg, self.unknown_blocked)
        grid.inflate(self.margin, max(self.margin - self.hyst, 0.0))
        self.grid = grid
        self.map_version += 1
        self.safety.feed('map', self._now())

    def _update_pose(self) -> bool:
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                                rclpy.time.Time(),
                                                timeout=Duration(seconds=0.0))
        except TransformException:
            return False
        tr = t.transform.translation
        self.pose = (tr.x, tr.y, yaw_from_quat(t.transform.rotation))
        self.safety.feed('tf', self._now())
        return True

    def _send_vel(self, vx: float, vy: float, vz: float = 0.0) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = vx, vy, vz
        self.cmd_pub.publish(msg)
        self.last_cmd = (vx, vy)

    def _hold_altitude_vz(self) -> float:
        if self.odom is None:
            return 0.0
        err = self.takeoff_alt - self.odom.pose.pose.position.z
        return max(-self.max_vz, min(self.max_vz, self.kz * err))

    def _call(self, client, request):
        if self.future is None:
            self.future = client.call_async(request)
            return None
        if self.future.done():
            res = self.future.result()
            self.future = None
            return res
        return None

    def _tick(self):
        now = self._now()
        have_tf = self._update_pose()

        if self.fsm == DONE:
            return

        if now - self.mission_start > self.mission_timeout and self.fsm != LANDING:
            self._enter_failsafe('mission timeout')

        if self.fsm == WAIT_READY:
            self._st_wait_ready(now, have_tf)
        elif self.fsm == SET_GUIDED:
            self._st_set_guided()
        elif self.fsm == ARM:
            self._st_arm()
        elif self.fsm == TAKEOFF:
            self._st_takeoff(now)
        elif self.fsm == NAVIGATE:
            self._st_navigate(now)
        elif self.fsm == LANDING:
            self._st_landing()

    def _st_wait_ready(self, now, have_tf):
        missing = []
        if self.state_msg is None or not self.state_msg.connected:
            missing.append('fcu')
        for n, cli in (('set_mode', self.mode_cli), ('arming', self.arm_cli),
                       ('takeoff', self.takeoff_cli)):
            if not cli.service_is_ready():
                missing.append(n)
        for n in ('odom', 'scan', 'map', 'tf'):
            if self.safety.stale(n, now):
                missing.append(n)
        if not missing:
            self.start_xy = (self.pose[0], self.pose[1])
            self.route = RouteTracker(build_route(self.start_xy, self.wp_x, self.wp_y,
                                                  self.offset_sign))
            self.log.event('ROUTE', str(self.route.points))
            self._set_state(SET_GUIDED)
        elif self._in_state_for() > self.ready_timeout:
            self.log.event('NOT_READY', ','.join(missing), 'ERROR')
            self._finish('not_ready')
        elif int(self._in_state_for()) % 5 == 0:
            self.get_logger().info(f'waiting for: {missing}', throttle_duration_sec=4.0)

    def _st_set_guided(self):
        req = SetMode.Request()
        req.custom_mode = self.guided_mode
        res = self._call(self.mode_cli, req)
        if res is not None:
            if res.mode_sent:
                self._set_state(ARM)
            elif self._in_state_for() > 10.0:
                self._enter_failsafe('cannot set GUIDED')

    def _st_arm(self):
        req = CommandBool.Request()
        req.value = True
        res = self._call(self.arm_cli, req)
        if res is not None:
            if res.success:
                self._set_state(TAKEOFF)
            elif self._in_state_for() > 120.0:
                self._enter_failsafe('cannot arm')

    def _st_takeoff(self, now):
        if self.future is None and not getattr(self, '_takeoff_sent', False):
            req = CommandTOL.Request()
            req.altitude = float(self.takeoff_alt)
            self.future = self.takeoff_cli.call_async(req)
        if self.future is not None and self.future.done():
            res = self.future.result()
            self.future = None
            self._takeoff_sent = bool(res and res.success)
            if not self._takeoff_sent:
                self.log.event('TAKEOFF_REJECTED', '', 'WARN')
        z = self.odom.pose.pose.position.z if self.odom else 0.0
        if z >= self.takeoff_alt - 0.15:
            self._takeoff_sent = False
            self.log.event('TAKEOFF_DONE', f'z={z:.2f}')
            self._set_state(NAVIGATE)
        elif self._in_state_for() > self.takeoff_timeout:
            self._enter_failsafe('takeoff timeout')

    def _st_navigate(self, now):
        stale = self.safety.first_stale(now)
        if stale is not None:
            self._send_vel(0.0, 0.0, self._hold_altitude_vz())
            if self._in_state_for() > 1.0 and getattr(self, '_stale_since', None) is None:
                self._stale_since = now
            if getattr(self, '_stale_since', None) is not None and \
                    now - self._stale_since > self.no_path_timeout:
                self._enter_failsafe(f'data lost: {stale}')
            return
        self._stale_since = None

        x, y, yaw = self.pose
        z = self.odom.pose.pose.position.z

        target = self.route.current
        sub = getattr(self, 'goal_sub', None)
        if is_reached((x, y), target, self.tol) or \
                (sub is not None and is_reached((x, y), sub, self.tol)):
            self.log.waypoint_reached(self.route.index, distance((x, y), target))
            self.route.advance()
            self.follower.clear()
            self.goal_sub = None
            self.path_world = []
            if self.route.finished:
                self._send_vel(0.0, 0.0, 0.0)
                self._set_state(LANDING)
                return
            target = self.route.current

        need_replan = (not self.follower.has_path())
        if self.grid is not None and self.map_version != self.planned_map_version \
                and self.path_world:
            self.planned_map_version = self.map_version
            self.grid.clear_disc(self.grid.world_to_cell(x, y), self.margin)
            if not self.grid.path_free([(x, y)] + self.path_world[1:]):
                self.log.event('MAP_CHANGED', 'current path blocked', 'WARN')
                self.follower.clear()          # припинення руху за застарілим маршрутом
                need_replan = True
                self.last_replan = -1e9        # перебудова одразу, без затримки

        if need_replan and now - self.last_replan >= self.replan_period:
            self.last_replan = now
            ok = self._replan((x, y), target)
            if ok:
                self.no_path_since = None
            else:
                if self.no_path_since is None:
                    self.no_path_since = now
                    self.log.event('NO_PATH', f'target={target}', 'WARN')

        if not self.follower.has_path():
            self._send_vel(0.0, 0.0, self._hold_altitude_vz())
            if self.no_path_since is not None and now - self.no_path_since > self.no_path_timeout:
                self._enter_failsafe('no path')
            self._log_telemetry(x, y, z)
            return

        vel = self.follower.compute((x, y))
        vx, vy = vel

        if self.scan is not None and (abs(vx) + abs(vy)) > 1e-6:
            rel = math.atan2(vy, vx) - yaw
            if obstacle_ahead(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                              rel, self.cone, self.stop_dist,
                              self.scan.range_min, self.scan.range_max):
                self.log.event('OBSTACLE_AHEAD', f'pos=({x:.2f},{y:.2f})', 'WARN')
                vx = vy = 0.0
                self.follower.clear()
        self._send_vel(vx, vy, self._hold_altitude_vz())
        self._log_telemetry(x, y, z)

    def _replan(self, pos_xy, target_xy) -> bool:
        if self.grid is None:
            return False
        grid = self.grid
        self.planned_map_version = self.map_version
        start = grid.world_to_cell(*pos_xy)
        grid.clear_disc(start, self.margin)
        goal = grid.nearest_free(grid.world_to_cell(*target_xy), self.goal_radius)
        if goal is None:
            return False
        self.goal_sub = None
        if goal != grid.world_to_cell(*target_xy):
            self.goal_sub = grid.cell_to_world(goal)
            self.log.event('GOAL_SHIFTED', f'target={target_xy} sub={self.goal_sub}', 'WARN')
        cells = self.planner.plan(grid.blocked, start, goal)
        if not cells:
            return False
        if self.use_smoothing:
            cells = smooth_until_stable(grid, cells)
        pts = [grid.cell_to_world(c) for c in cells]
        pts[0] = pos_xy
        pts[-1] = target_xy if goal == grid.world_to_cell(*target_xy) else pts[-1]
        self.path_world = pts
        self.follower.set_path(pts)
        self.log.replan()
        self.log.event('PLAN', f'cells={len(cells)} goal={target_xy}')
        return True

    def _st_landing(self):
        if self.future is None and not getattr(self, '_land_sent', False):
            req = SetMode.Request()
            req.custom_mode = self.land_mode
            self.future = self.mode_cli.call_async(req)
        if self.future is not None and self.future.done():
            res = self.future.result()
            self.future = None
            self._land_sent = bool(res and res.mode_sent)
        z = self.odom.pose.pose.position.z if self.odom else 0.0
        disarmed = self.state_msg is not None and not self.state_msg.armed
        if z < 0.15 or disarmed:
            self._finish('failsafe_landed' if self.failsafe else 'success')
        elif self._in_state_for() > 60.0:
            self._finish('land_timeout')

    def _enter_failsafe(self, reason: str) -> None:
        self.log.event('FAILSAFE', reason, 'ERROR')
        self.failsafe = True
        self.follower.clear()
        self._send_vel(0.0, 0.0, 0.0)
        if self.fsm in (WAIT_READY, SET_GUIDED, ARM):
            self._finish('aborted_before_flight')
            return
        self._land_sent = False
        self._set_state(LANDING)

    def _finish(self, result: str) -> None:
        self.log.event('MISSION_END', result)
        self.log.close(result)
        self.timer.cancel()
        self.fsm = DONE
        self.get_logger().info(f'mission finished: {result}')

    def _log_telemetry(self, x, y, z):
        self.log.telemetry(x, y, z, self.last_cmd[0], self.last_cmd[1], self.fsm,
                           self.route.index if self.route else -1)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.fsm != DONE:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node.fsm != DONE:
            node.log.close('interrupted')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
