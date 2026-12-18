#!/usr/bin/env python3
"""/lidar an (системний час, frame_id=lidar_link)."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Restamp(Node):
    def __init__(self):
        super().__init__('scan_restamp')
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/lidar', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'lidar_link'
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(Restamp())


if __name__ == '__main__':
    main()
