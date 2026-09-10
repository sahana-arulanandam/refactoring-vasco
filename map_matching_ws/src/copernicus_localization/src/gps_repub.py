#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix

class GPSRepublisher(Node):
    def __init__(self):
        super().__init__('gps_republisher')

        self.sub = self.create_subscription(
            NavSatFix,
            '/gps',
            self.gps_callback,
            10
        )

        self.pub = self.create_publisher(
            NavSatFix,
            '/gps_data',
            10
        )

    def gps_callback(self, msg):
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GPSRepublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
