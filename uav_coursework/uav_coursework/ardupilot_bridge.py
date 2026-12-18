from __future__ import annotations

import math
import threading
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from rclpy.node import Node
from std_srvs.srv import Trigger


class ArduPilotBridge(Node):
    """Міст між ArduPilot SITL (MAVLink) і ROS 2 для mission_node."""

    def __init__(self) -> None:
        super().__init__("ardupilot_bridge")

        self.declare_parameter("mavlink_url", "tcp:127.0.0.1:5760")
        self.declare_parameter("takeoff_altitude", 2.0)

        self.mavlink_url = str(self.get_parameter("mavlink_url").value)
        self.takeoff_alt = float(self.get_parameter("takeoff_altitude").value)

        self.get_logger().info(f"Підключення до ArduPilot SITL: {self.mavlink_url} ...")
        self.mav = mavutil.mavlink_connection(self.mavlink_url)
        self.mav.wait_heartbeat(timeout=60)
        self.get_logger().info(
            f"Heartbeat отримано (system={self.mav.target_system}, component={self.mav.target_component})"
        )

        # Запитуємо потік локальної позиції (LOCAL_POSITION_NED) на 20 Гц
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
            50000,  # 50 000 мкс = 20 Гц
            0, 0, 0, 0, 0,
        )

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(TwistStamped, "/cmd_vel", self._on_cmd_vel, 10)

        self.create_service(Trigger, "/uav/arm_and_takeoff", self._handle_arm_takeoff)
        self.create_service(Trigger, "/uav/land", self._handle_land)

        self._running = True
        self._mav_thread = threading.Thread(target=self._mav_loop, daemon=True)
        self._mav_thread.start()

    def _mav_loop(self) -> None:
        while self._running and rclpy.ok():
            msg = self.mav.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=0.5)
            if msg is None:
                continue

            # Перетворення NED (North, East, Down) -> ENU (East, North, Up) для ROS 2
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = "map"
            odom.child_frame_id = "base_link"
            odom.pose.pose.position.x = float(msg.y)   # East
            odom.pose.pose.position.y = float(msg.x)   # North
            odom.pose.pose.position.z = float(-msg.z)  # Up
            odom.pose.pose.orientation.w = 1.0

            odom.twist.twist.linear.x = float(msg.vy)
            odom.twist.twist.linear.y = float(msg.vx)
            odom.twist.twist.linear.z = float(-msg.vz)

            self.odom_pub.publish(odom)

    def _on_cmd_vel(self, msg: TwistStamped) -> None:
        # Перетворення ENU -> NED для MAVLink SET_POSITION_TARGET_LOCAL_NED
        vx_north = float(msg.twist.linear.y)
        vy_east = float(msg.twist.linear.x)
        vz_down = float(-msg.twist.linear.z)

        # Ігноруємо позицію, прискорення та yaw — передаємо тільки швидкості
        type_mask = 0b0000111111000111
        self.mav.mav.set_position_target_local_ned_send(
            0,
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0.0, 0.0, 0.0,
            vx_north, vy_east, vz_down,
            0.0, 0.0, 0.0,
            0.0, 0.0,
        )

    def _set_mode(self, mode_name: str) -> bool:
        mode_mapping = self.mav.mode_mapping()
        if mode_name not in mode_mapping:
            self.get_logger().error(f"Режим {mode_name} не знайдено")
            return False
        mode_id = mode_mapping[mode_name]
        self.mav.mav.set_mode_send(
            self.mav.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        time.sleep(0.5)
        return True

    def _handle_arm_takeoff(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        try:
            self.get_logger().info("Перехід у GUIDED, ARM і зліт...")
            if not self._set_mode("GUIDED"):
                res.success = False
                res.message = "Не вдалося перейти в GUIDED"
                return res

            self.mav.arducopter_arm()
            self.mav.motors_armed_wait()
            time.sleep(0.5)

            self.mav.mav.command_long_send(
                self.mav.target_system,
                self.mav.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0, 0, 0, 0, 0, 0,
                self.takeoff_alt,
            )
            res.success = True
            res.message = f"Зліт ініційовано на {self.takeoff_alt} м"
        except Exception as exc:
            res.success = False
            res.message = str(exc)
        return res

    def _handle_land(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        try:
            self.get_logger().info("Перехід у режим LAND...")
            ok = self._set_mode("LAND")
            res.success = ok
            res.message = "Команда посадки надіслана" if ok else "Помилка переходу в LAND"
        except Exception as exc:
            res.success = False
            res.message = str(exc)
        return res

    def destroy_node(self) -> None:
        self._running = False
        super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = ArduPilotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()