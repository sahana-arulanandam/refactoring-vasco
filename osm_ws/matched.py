#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class MatchedPosePublisher(Node):
    def __init__(self):
        super().__init__("matched_pose_publisher")

        self.publisher = self.create_publisher(
            PoseStamped,
            "/matched_pose",
            10,
        )

        # Publish at 10 Hz
        self.timer = self.create_timer(0.1, self.publish_pose)

    def publish_pose(self):
        msg = PoseStamped()

        # Exact values requested
        msg.header.stamp.sec = 1764842004
        msg.header.stamp.nanosec = 140216937
        msg.header.frame_id = "map"

        msg.pose.position.x = 114.68202369084976
        msg.pose.position.y = -56.36643673541066
        msg.pose.position.z = 0.0

        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.7252834588295759
        msg.pose.orientation.w = 0.6884503644767769

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MatchedPosePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
