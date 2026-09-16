#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from vasco_msgs.msg import Route


class GoalParser(Node):
    def __init__(self):
        super().__init__('goal_parser')

        self.route_sub = self.create_subscription(
            Route,
            '/route',
            self.route_callback,
            10,
        )

        self._nav2_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        if not self._nav2_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn(
                'Nav2 navigate_to_pose action server not available yet; '
                'keep this node running and ensure Nav2 is started.'
            )
        else:
            self.get_logger().info('Connected to Nav2 navigate_to_pose action server')

    def route_callback(self, msg: Route):
        if not msg.segment_ids:
            self.get_logger().warn('Received empty /route; skipping Nav2 goal send.')
            return

        goal_pose = PoseStamped()
        goal_pose.header = msg.header
        if not goal_pose.header.frame_id:
            goal_pose.header.frame_id = 'map'
        goal_pose.pose = msg.projected_goal

        goal = NavigateToPose.Goal()
        goal.pose = goal_pose

        self.get_logger().info(
            f'Received ordered OSM route #{msg.route_id} with '
            f'{len(msg.segment_ids)} segments; sending projected goal to Nav2'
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

        self.get_logger().info('Nav2 accepted the route-guided goal')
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
            f'Nav2 route completed with status={status} result={result}'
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
