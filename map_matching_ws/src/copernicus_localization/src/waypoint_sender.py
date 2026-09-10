# #!/usr/bin/env python3

# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
# from nav2_msgs.action import FollowWaypoints
# from rclpy.action import ActionClient
# import math
# import threading
# import sys
# import select
# import tty
# import termios


# class WaypointCollector(Node):
#     def __init__(self):
#         super().__init__('waypoint_collector')
#         self.subscription = self.create_subscription(
#             PointStamped,
#             'clicked_point',
#             self.point_callback,
#             10)
#         self.subscription

#         self.action_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
#         self.waypoints = []

#         self.get_logger().info("Listening for clicked points on '/clicked_point'... Press 's' to send waypoints to Nav2.")

#         thread = threading.Thread(target=self.key_listener, daemon=True)
#         thread.start()

#     def point_callback(self, msg: PointStamped):
#         pose = PoseStamped()
#         pose.header = msg.header
#         pose.pose.position.x = msg.point.x
#         pose.pose.position.y = msg.point.y
#         pose.pose.orientation.w = 1.0  # temporary; we’ll fix orientations before sending
#         self.waypoints.append(pose)
#         self.get_logger().info(f"Added waypoint: ({msg.point.x:.2f}, {msg.point.y:.2f}) — total {len(self.waypoints)}")

#     def key_listener(self):
#         old_settings = termios.tcgetattr(sys.stdin)
#         tty.setcbreak(sys.stdin.fileno())
#         try:
#             while rclpy.ok():
#                 if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
#                     key = sys.stdin.read(1)
#                     if key.lower() == 's':
#                         self.get_logger().info("Finalizing orientations and sending waypoints to Nav2...")
#                         self.compute_orientations()
#                         self.send_waypoints()
#                         break
#         finally:
#             termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

#     def compute_orientations(self):
#         if len(self.waypoints) < 2:
#             self.get_logger().warn("Not enough waypoints to compute orientations.")
#             return

#         for i in range(len(self.waypoints) - 1):
#             p1 = self.waypoints[i].pose.position
#             p2 = self.waypoints[i + 1].pose.position
#             dx = p2.x - p1.x
#             dy = p2.y - p1.y
#             yaw = math.atan2(dy, dx)
#             self.waypoints[i].pose.orientation = self.yaw_to_quaternion(yaw)

#         # Last waypoint: copy orientation from previous one
#         self.waypoints[-1].pose.orientation = self.waypoints[-2].pose.orientation

#     def yaw_to_quaternion(self, yaw):
#         q = Quaternion()
#         q.z = math.sin(yaw / 2.0)
#         q.w = math.cos(yaw / 2.0)
#         return q

#     def send_waypoints(self):
#         if not self.waypoints:
#             self.get_logger().warn("No waypoints collected yet.")
#             return

#         self.action_client.wait_for_server()
#         goal_msg = FollowWaypoints.Goal()
#         goal_msg.poses = self.waypoints

#         send_goal_future = self.action_client.send_goal_async(goal_msg)
#         send_goal_future.add_done_callback(self.goal_response_callback)

#     def goal_response_callback(self, future):
#         goal_handle = future.result()
#         if not goal_handle.accepted:
#             self.get_logger().warn("Waypoint goal rejected by Nav2.")
#             return

#         self.get_logger().info("Waypoint goal accepted. Following waypoints...")
#         result_future = goal_handle.get_result_async()
#         result_future.add_done_callback(self.result_callback)

#     def result_callback(self, future):
#         result = future.result().result
#         self.get_logger().info(f"Nav2 finished following waypoints. Result: {result}")


# def main(args=None):
#     rclpy.init(args=args)
#     node = WaypointCollector()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         node.get_logger().info("Shutting down.")
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()




#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
import math
import threading
import sys
import select
import tty
import termios


class WaypointCollector(Node):
    def __init__(self):
        super().__init__('waypoint_collector')
        self.subscription = self.create_subscription(
            PointStamped,
            'clicked_point',
            self.point_callback,
            10)
        self.subscription

        self.action_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self.waypoints = []
        self.active = True

        self.get_logger().info("Listening for clicked points on '/clicked_point'... Press 's' to send waypoints to Nav2.")

        thread = threading.Thread(target=self.key_listener, daemon=True)
        thread.start()

    def point_callback(self, msg: PointStamped):
        if not self.active:
            return  # Ignore points while Nav2 is executing a path
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = msg.point.x
        pose.pose.position.y = msg.point.y
        pose.pose.orientation.w = 1.0  # temporary; we'll fix later
        self.waypoints.append(pose)
        self.get_logger().info(f"Added waypoint: ({msg.point.x:.2f}, {msg.point.y:.2f}) — total {len(self.waypoints)}")

    def key_listener(self):
        old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        try:
            while rclpy.ok():
                if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                    key = sys.stdin.read(1)
                    if key.lower() == 's':
                        if not self.active:
                            self.get_logger().warn("Nav2 is already executing waypoints. Wait until it finishes.")
                            continue
                        if not self.waypoints:
                            self.get_logger().warn("No waypoints collected.")
                            continue
                        self.get_logger().info("Finalizing orientations and sending waypoints to Nav2...")
                        self.compute_orientations()
                        self.active = False
                        self.send_waypoints()
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def compute_orientations(self):
        if len(self.waypoints) < 2:
            self.get_logger().warn("Not enough waypoints to compute orientations.")
            return

        for i in range(len(self.waypoints) - 1):
            p1 = self.waypoints[i].pose.position
            p2 = self.waypoints[i + 1].pose.position
            dx = p2.x - p1.x
            dy = p2.y - p1.y
            yaw = math.atan2(dy, dx)
            self.waypoints[i].pose.orientation = self.yaw_to_quaternion(yaw)

        # Last waypoint same as previous
        self.waypoints[-1].pose.orientation = self.waypoints[-2].pose.orientation

    def yaw_to_quaternion(self, yaw):
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    def send_waypoints(self):
        self.action_client.wait_for_server()
        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = self.waypoints
        send_goal_future = self.action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Waypoint goal rejected by Nav2.")
            self.active = True
            return
        self.get_logger().info("Waypoint goal accepted. Following waypoints...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f"Nav2 finished following waypoints. Result: {result}")
        # Reset state for new collection
        self.waypoints.clear()
        self.active = True
        self.get_logger().info("Ready for new waypoints! Click points and press 's' again to send another path.")


def main(args=None):
    rclpy.init(args=args)
    node = WaypointCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
