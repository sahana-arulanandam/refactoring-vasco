#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Path


class GoalParser(Node):
    def __init__(self):
        super().__init__('goal_parser')

        self.path_sub = self.create_subscription(
            Path,
            '/graph_path',
            self.path_callback,
            10,
        )

        self._nav2_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

        if not self._nav2_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn(
                'Nav2 navigate_through_poses action server not available yet; '
                'keep this node running and ensure Nav2 is started.'
            )
        else:
            self.get_logger().info('Connected to Nav2 navigate_through_poses action server')

    def path_callback(self, msg: Path):
        if not msg.poses:
            self.get_logger().warn('Received empty /graph_path; skipping Nav2 route send.')
            return

        goal = NavigateThroughPoses.Goal()
        goal.poses = msg.poses

        self.get_logger().info(
            'Received OSM route path with %s poses; sending to Nav2',
            len(msg.poses),
        )

        future = self._nav2_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:  # pragma: no cover - defensive logging only
            self.get_logger().error(f'Error sending Nav2 goal: {exc}')
            return

        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal')
            return

        self.get_logger().info('Nav2 accepted the route goal list')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        try:
            result = future.result().result
            status = future.result().status
        except Exception as exc:  # pragma: no cover - defensive logging only
            self.get_logger().error(f'Error waiting for Nav2 result: {exc}')
            return

        self.get_logger().info(
            'Nav2 route completed with status=%s result=%s',
            status,
            result,
        )


def main(args=None):
    rclpy.init(args=args)
    node = GoalParser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
