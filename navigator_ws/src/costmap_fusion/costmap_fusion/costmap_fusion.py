#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image

from cv_bridge import CvBridge


class CostmapFusion(Node):

    def __init__(self):

        super().__init__("costmap_fusion")

        # --------------------------------------------------
        # Parameters
        # --------------------------------------------------

        self.declare_parameter(
            "camera_topic",
            "/road_mask/costmap"
        )

        self.declare_parameter(
            "lidar_topic",
            "/lidar_costmap_inflated"
        )

        self.declare_parameter(
            "output_topic",
            "/fused_costmap"
        )

        self.declare_parameter(
            "visual_topic",
            "/fused_costmap_visual"
        )

        # Maximum allowed age of LiDAR data.
        # If LiDAR has not published within this time,
        # camera-only mode is used.
        self.declare_parameter(
            "lidar_timeout",
            0.5
        )

        camera_topic = self.get_parameter(
            "camera_topic"
        ).value

        lidar_topic = self.get_parameter(
            "lidar_topic"
        ).value

        output_topic = self.get_parameter(
            "output_topic"
        ).value

        visual_topic = self.get_parameter(
            "visual_topic"
        ).value

        self.lidar_timeout = self.get_parameter(
            "lidar_timeout"
        ).value

        # --------------------------------------------------
        # ROS objects
        # --------------------------------------------------

        self.bridge = CvBridge()

        self.camera_msg = None
        self.lidar_msg = None

        self.last_lidar_time = None

        # --------------------------------------------------
        # Statistics
        # --------------------------------------------------

        self.last_camera_max = 0
        self.last_lidar_max = 0
        self.last_fused_max = 0

        self.lidar_available = False

        # --------------------------------------------------
        # Subscribers
        # --------------------------------------------------

        self.create_subscription(
            OccupancyGrid,
            camera_topic,
            self.camera_callback,
            10
        )

        self.create_subscription(
            OccupancyGrid,
            lidar_topic,
            self.lidar_callback,
            10
        )

        # --------------------------------------------------
        # Publishers
        # --------------------------------------------------

        self.fused_pub = self.create_publisher(
            OccupancyGrid,
            output_topic,
            10
        )

        self.visual_pub = self.create_publisher(
            Image,
            visual_topic,
            10
        )

        # --------------------------------------------------
        # Timer
        # --------------------------------------------------

        self.create_timer(
            5.0,
            self.log_stats
        )

        self.get_logger().info(
            "Costmap Fusion started"
        )

        self.get_logger().info(
            f"Camera topic: {camera_topic}"
        )

        self.get_logger().info(
            f"LiDAR topic: {lidar_topic}"
        )

        self.get_logger().info(
            f"LiDAR timeout: {self.lidar_timeout:.2f} s"
        )

    # ======================================================
    # CAMERA CALLBACK
    # ======================================================

    def camera_callback(self, msg):

        self.camera_msg = msg

        self.try_fuse()

    # ======================================================
    # LIDAR CALLBACK
    # ======================================================

    def lidar_callback(self, msg):

        self.lidar_msg = msg

        self.last_lidar_time = self.get_clock().now()

        # If LiDAR was previously unavailable,
        # report that it has returned.

        if not self.lidar_available:

            self.get_logger().info(
                "LiDAR costmap available - "
                "switching to camera + LiDAR fusion"
            )

        self.lidar_available = True

        self.try_fuse()

    # ======================================================
    # CHECK LIDAR STATUS
    # ======================================================

    def is_lidar_available(self):

        if self.lidar_msg is None:
            return False

        if self.last_lidar_time is None:
            return False

        age = (
            self.get_clock().now()
            - self.last_lidar_time
        ).nanoseconds / 1e9

        if age > self.lidar_timeout:

            if self.lidar_available:

                self.get_logger().warn(
                    "LiDAR costmap is stale - "
                    "switching to camera-only mode"
                )

            self.lidar_available = False

            return False

        return True

    # ======================================================
    # VERIFY GEOMETRY
    # ======================================================

    def verify_geometry(self):

        if self.camera_msg is None:
            return False

        if self.lidar_msg is None:
            return False

        c = self.camera_msg.info
        l = self.lidar_msg.info

        same = (
            c.width == l.width
            and
            c.height == l.height
            and
            abs(c.resolution - l.resolution) < 1e-6
            and
            abs(
                c.origin.position.x
                -
                l.origin.position.x
            ) < 1e-6
            and
            abs(
                c.origin.position.y
                -
                l.origin.position.y
            ) < 1e-6
            and
            self.camera_msg.header.frame_id
            ==
            self.lidar_msg.header.frame_id
        )

        if not same:

            self.get_logger().error(
                "Camera and LiDAR costmaps "
                "have different geometry"
            )

            return False

        return True

    # ======================================================
    # FUSION
    # ======================================================

    def try_fuse(self):

        # --------------------------------------------------
        # We always require the camera.
        # --------------------------------------------------

        if self.camera_msg is None:
            return

        height = self.camera_msg.info.height
        width = self.camera_msg.info.width

        camera = np.array(
            self.camera_msg.data,
            dtype=np.int16
        ).reshape(height, width)

        self.last_camera_max = int(
            camera.max()
        )

        # --------------------------------------------------
        # Check whether LiDAR is currently available.
        # --------------------------------------------------

        lidar_available = self.is_lidar_available()

        # --------------------------------------------------
        # CAMERA ONLY
        # --------------------------------------------------

        if not lidar_available:

            fused = camera.astype(np.int8)

            self.last_lidar_max = 0
            self.last_fused_max = int(
                fused.max()
            )

            self.publish_costmap(fused)
            self.publish_visual(fused)

            return

        # --------------------------------------------------
        # CAMERA + LIDAR
        # --------------------------------------------------

        if not self.verify_geometry():

            # If LiDAR geometry doesn't match,
            # safely fall back to camera-only.

            fused = camera.astype(np.int8)

            self.last_lidar_max = 0
            self.last_fused_max = int(
                fused.max()
            )

            self.publish_costmap(fused)
            self.publish_visual(fused)

            return

        lidar = np.array(
            self.lidar_msg.data,
            dtype=np.int16
        ).reshape(height, width)

        self.last_lidar_max = int(
            lidar.max()
        )

        # Maximum cost wins.
        fused = np.maximum(
            camera,
            lidar
        ).astype(np.int8)

        self.last_fused_max = int(
            fused.max()
        )

        # --------------------------------------------------
        # Publish
        # --------------------------------------------------

        self.publish_costmap(fused)
        self.publish_visual(fused)

    # ======================================================
    # PUBLISH OCCUPANCY GRID
    # ======================================================

    def publish_costmap(self, fused):

        msg = OccupancyGrid()

        msg.header = self.camera_msg.header

        msg.info = self.camera_msg.info

        msg.data = (
            fused
            .reshape(-1)
            .astype(np.int8)
            .tolist()
        )

        self.fused_pub.publish(msg)

    # ======================================================
    # PUBLISH VISUALIZATION
    # ======================================================

    def publish_visual(self, fused):

        scaled = np.clip(
            fused.astype(np.float32) * 2.55,
            0,
            255
        ).astype(np.uint8)

        visual = cv2.applyColorMap(
            scaled,
            cv2.COLORMAP_JET
        )

        img_msg = self.bridge.cv2_to_imgmsg(
            visual,
            encoding="bgr8"
        )

        img_msg.header = self.camera_msg.header

        self.visual_pub.publish(img_msg)

    # ======================================================
    # STATISTICS
    # ======================================================

    def log_stats(self):

        lidar_status = (
            "AVAILABLE"
            if self.is_lidar_available()
            else "UNAVAILABLE"
        )

        self.get_logger().info(
            f"LiDAR: {lidar_status} | "
            f"Camera max: {self.last_camera_max} | "
            f"LiDAR max: {self.last_lidar_max} | "
            f"Fused max: {self.last_fused_max}"
        )


# ==========================================================
# MAIN
# ==========================================================

def main(args=None):

    rclpy.init(args=args)

    node = CostmapFusion()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
