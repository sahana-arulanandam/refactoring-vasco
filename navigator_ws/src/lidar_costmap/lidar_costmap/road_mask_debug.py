#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros


class RoadMaskDebug(Node):
    def __init__(self):
        super().__init__("road_mask_debug")

        self.grid = None

        self.create_subscription(
            OccupancyGrid,
            "/road_mask/occupancy_grid",
            self.grid_cb,
            10,
        )

        # Only subscribing so the topic exists; callback intentionally unused.
        self.create_subscription(
            CameraInfo,
            "/zedx_front/zed_node/rgb/color/rect/image/camera_info",
            lambda msg: None,
            10,
        )

        self.pub = self.create_publisher(
            MarkerArray,
            "/road_mask_debug",
            10,
        )

        self.buf = tf2_ros.Buffer()
        self.lst = tf2_ros.TransformListener(self.buf, self)

        self.create_timer(1.0, self.tick)

    def grid_cb(self, msg):
        self.grid = msg

    def tick(self):
        if self.grid is None:
            return

        info = self.grid.info

        self.get_logger().info(
            f"Origin=({info.origin.position.x:.2f},"
            f"{info.origin.position.y:.2f}) "
            f"res={info.resolution:.2f} "
            f"size={info.width}x{info.height}"
        )

        try:
            t = self.buf.lookup_transform(
                "base_link",
                "zedx_front_left_camera_frame_optical",
                rclpy.time.Time(),
            )

            tr = t.transform.translation

            self.get_logger().info(
                f"Camera->base ({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f})"
            )

        except Exception as e:
            self.get_logger().warn(str(e))

        marker_array = MarkerArray()

        pts = [
            (0.0, 0.0, 0, 1.0, 0.0, 0.0),
            (
                float(info.origin.position.x),
                float(info.origin.position.y),
                1,
                0.0,
                1.0,
                0.0,
            ),
            (
                float(info.origin.position.x + info.width * info.resolution / 2.0),
                float(info.origin.position.y + info.height * info.resolution / 2.0),
                2,
                0.0,
                0.0,
                1.0,
            ),
        ]

        for x, y, marker_id, r, g, b in pts:
            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = self.get_clock().now().to_msg()

            m.id = marker_id
            m.type = Marker.SPHERE
            m.action = Marker.ADD

            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0

            m.scale.x = 0.25
            m.scale.y = 0.25
            m.scale.z = 0.25

            m.color.a = 1.0
            m.color.r = float(r)
            m.color.g = float(g)
            m.color.b = float(b)

            marker_array.markers.append(m)

        best = None
        best_xy = None

        for idx, value in enumerate(self.grid.data):
            if value != 0:
                continue

            gx = idx % info.width
            gy = idx // info.width

            wx = info.origin.position.x + (gx + 0.5) * info.resolution
            wy = info.origin.position.y + (gy + 0.5) * info.resolution

            dist = math.hypot(wx, wy)

            if best is None or dist < best:
                best = dist
                best_xy = (wx, wy)

        if best_xy is not None:
            self.get_logger().info(
                f"Nearest road {best:.2f} m at {best_xy}"
            )

            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = self.get_clock().now().to_msg()

            m.id = 3
            m.type = Marker.SPHERE
            m.action = Marker.ADD

            m.pose.position.x = float(best_xy[0])
            m.pose.position.y = float(best_xy[1])
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0

            m.scale.x = 0.30
            m.scale.y = 0.30
            m.scale.z = 0.30

            m.color.a = 1.0
            m.color.r = 1.0
            m.color.g = 1.0
            m.color.b = 1.0

            marker_array.markers.append(m)

        self.pub.publish(marker_array)


def main():
    rclpy.init()

    node = RoadMaskDebug()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
