#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from vasco_msgs.msg import Route


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')

        self.declare_parameter('planner_route_topic', '/route')
        self.declare_parameter('active_route_topic', '/active_route')
        self.declare_parameter('republish_rate', 2.0)

        planner_route_topic = self.get_parameter('planner_route_topic').value
        active_route_topic = self.get_parameter('active_route_topic').value
        republish_rate = float(self.get_parameter('republish_rate').value)

        route_qos = QoSProfile(depth=1)
        route_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        route_qos.reliability = QoSReliabilityPolicy.RELIABLE

        self.active_route = None
        self.route_version = 0
        self.active_pub = self.create_publisher(Route, active_route_topic, route_qos)
        self.create_subscription(Route, planner_route_topic, self._on_route, 10)

        period = 1.0 / max(republish_rate, 0.1)
        self.create_timer(period, self._republish_active_route)
        self.get_logger().info(
            f'navigator started: {planner_route_topic} -> {active_route_topic}'
        )

    def _on_route(self, msg):
        if not msg.segment_ids:
            self.get_logger().warn('Ignoring empty planner route')
            return
        self.active_route = msg
        self.route_version += 1
        self.active_pub.publish(msg)
        self.get_logger().info(
            f'Accepted route v{self.route_version}: {len(msg.segment_ids)} segments'
        )

    def _republish_active_route(self):
        if self.active_route is not None:
            self.active_pub.publish(self.active_route)


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
