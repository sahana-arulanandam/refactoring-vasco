#!/usr/bin/env python3

import math

import cv2
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import TransformException


class CostmapFusion(Node):
    def __init__(self):
        super().__init__("costmap_fusion")

        self.declare_parameter("camera_topic", "/road_mask/costmap")
        self.declare_parameter("lidar_topic", "/lidar_costmap_inflated")
        self.declare_parameter("output_topic", "/yolo_costmap")
        self.declare_parameter("visual_topic", "/yolo_costmap_visual")

        self.declare_parameter("global_frame", "map")
        self.declare_parameter("robot_base_frame", "base_link")
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("width", 200)
        self.declare_parameter("height", 200)
        self.declare_parameter("publish_frequency", 5.0)
        self.declare_parameter("transform_timeout", 0.1)
        self.declare_parameter("lidar_timeout", 0.5)

        self.camera_topic = self.get_parameter("camera_topic").value
        self.lidar_topic = self.get_parameter("lidar_topic").value
        output_topic = self.get_parameter("output_topic").value
        visual_topic = self.get_parameter("visual_topic").value

        self.global_frame = self.get_parameter("global_frame").value
        self.robot_base_frame = self.get_parameter("robot_base_frame").value
        self.resolution = float(self.get_parameter("resolution").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.publish_frequency = float(self.get_parameter("publish_frequency").value)
        self.transform_timeout = float(self.get_parameter("transform_timeout").value)
        self.lidar_timeout = float(self.get_parameter("lidar_timeout").value)

        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.camera_msg = None
        self.lidar_msg = None
        self.last_lidar_time = None
        self.lidar_available = False

        self.last_camera_max = 0
        self.last_lidar_max = 0
        self.last_fused_max = 0
        self.last_camera_cells = 0
        self.last_lidar_cells = 0

        self.create_subscription(
            OccupancyGrid,
            self.camera_topic,
            self.camera_callback,
            10,
        )
        self.create_subscription(
            OccupancyGrid,
            self.lidar_topic,
            self.lidar_callback,
            10,
        )

        self.fused_pub = self.create_publisher(OccupancyGrid, output_topic, 10)
        self.visual_pub = self.create_publisher(Image, visual_topic, 10)

        publish_period = 1.0 / max(self.publish_frequency, 0.1)
        self.create_timer(publish_period, self.try_fuse)
        self.create_timer(5.0, self.log_stats)

        self.get_logger().info(
            "Costmap Fusion started: "
            f"{self.camera_topic} + {self.lidar_topic} -> {output_topic}"
        )
        self.get_logger().info(
            "Output rolling grid: "
            f"{self.width}x{self.height} @ {self.resolution:.3f} m "
            f"in {self.global_frame}, centered on {self.robot_base_frame}"
        )

    def camera_callback(self, msg):
        self.camera_msg = msg

    def lidar_callback(self, msg):
        self.lidar_msg = msg
        self.last_lidar_time = self.get_clock().now()

        if not self.lidar_available:
            self.get_logger().info(
                "LiDAR costmap available - using camera + LiDAR fusion"
            )
        self.lidar_available = True

    def is_lidar_available(self):
        if self.lidar_msg is None or self.last_lidar_time is None:
            return False

        age = (self.get_clock().now() - self.last_lidar_time).nanoseconds / 1e9
        if age > self.lidar_timeout:
            if self.lidar_available:
                self.get_logger().warn(
                    "LiDAR costmap is stale - publishing camera-only fusion"
                )
            self.lidar_available = False
            return False

        return True

    def try_fuse(self):
        if self.camera_msg is None:
            return

        robot_transform = self.lookup_transform(
            self.global_frame,
            self.robot_base_frame,
            Time(),
            "robot pose",
        )
        if robot_transform is None:
            return

        robot_x = robot_transform.transform.translation.x
        robot_y = robot_transform.transform.translation.y
        origin_x = robot_x - 0.5 * self.width * self.resolution
        origin_y = robot_y - 0.5 * self.height * self.resolution

        fused = np.full((self.height, self.width), -1, dtype=np.int16)

        camera_layer, camera_count = self.reproject_grid(
            self.camera_msg,
            origin_x,
            origin_y,
            overlay_positive_only=False,
        )
        if camera_layer is None:
            return

        camera_known = camera_layer >= 0
        fused[camera_known] = camera_layer[camera_known]
        self.last_camera_cells = camera_count
        self.last_camera_max = int(camera_layer[camera_known].max()) if np.any(camera_known) else 0

        lidar_available = self.is_lidar_available()
        self.last_lidar_cells = 0
        self.last_lidar_max = 0

        if lidar_available:
            lidar_layer, lidar_count = self.reproject_grid(
                self.lidar_msg,
                origin_x,
                origin_y,
                overlay_positive_only=True,
            )
            if lidar_layer is not None:
                lidar_mask = lidar_layer > 0
                if np.any(lidar_mask):
                    fused[lidar_mask] = np.maximum(fused[lidar_mask], lidar_layer[lidar_mask])
                    self.last_lidar_max = int(lidar_layer[lidar_mask].max())
                self.last_lidar_cells = lidar_count

        known = fused >= 0
        self.last_fused_max = int(fused[known].max()) if np.any(known) else 0

        stamp = self.get_clock().now().to_msg()
        self.publish_costmap(fused.astype(np.int8), origin_x, origin_y, stamp)
        self.publish_visual(fused, origin_x, origin_y, stamp)

    def reproject_grid(self, msg, output_origin_x, output_origin_y, overlay_positive_only):
        width = int(msg.info.width)
        height = int(msg.info.height)
        expected_size = width * height

        if width <= 0 or height <= 0 or len(msg.data) != expected_size:
            self.get_logger().warn(
                "Skipping invalid grid from %s: width=%d height=%d data=%d",
                msg.header.frame_id,
                width,
                height,
                len(msg.data),
            )
            return None, 0

        source = np.asarray(msg.data, dtype=np.int16).reshape(height, width)
        valid = source > 0 if overlay_positive_only else source >= 0
        if not np.any(valid):
            return np.full((self.height, self.width), -1, dtype=np.int16), 0

        source_frame = self.clean_frame_id(msg.header.frame_id)
        stamp = Time.from_msg(msg.header.stamp)
        transform = self.lookup_transform(
            self.global_frame,
            source_frame,
            stamp,
            f"{source_frame} grid",
        )
        if transform is None:
            return None, 0

        rows, cols = np.nonzero(valid)
        local_xs = (cols.astype(np.float64) + 0.5) * msg.info.resolution
        local_ys = (rows.astype(np.float64) + 0.5) * msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        origin_yaw = self.quaternion_to_yaw(msg.info.origin.orientation)
        if abs(origin_yaw) > 1e-9:
            cos_yaw = math.cos(origin_yaw)
            sin_yaw = math.sin(origin_yaw)
            xs = origin_x + cos_yaw * local_xs - sin_yaw * local_ys
            ys = origin_y + sin_yaw * local_xs + cos_yaw * local_ys
        else:
            xs = origin_x + local_xs
            ys = origin_y + local_ys

        map_x, map_y = self.transform_xy(xs, ys, transform)
        out_cols = ((map_x - output_origin_x) / self.resolution).astype(np.int32)
        out_rows = ((map_y - output_origin_y) / self.resolution).astype(np.int32)

        in_bounds = (
            (out_cols >= 0)
            & (out_cols < self.width)
            & (out_rows >= 0)
            & (out_rows < self.height)
        )

        layer = np.full((self.height, self.width), -1, dtype=np.int16)
        if not np.any(in_bounds):
            return layer, 0

        layer[out_rows[in_bounds], out_cols[in_bounds]] = source[rows[in_bounds], cols[in_bounds]]
        return layer, int(np.count_nonzero(in_bounds))

    def lookup_transform(self, target_frame, source_frame, stamp, description):
        target_frame = self.clean_frame_id(target_frame)
        source_frame = self.clean_frame_id(source_frame)

        if not source_frame:
            self.get_logger().warn("Cannot transform %s: source frame is empty", description)
            return None

        try:
            return self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                stamp,
                timeout=Duration(seconds=self.transform_timeout),
            )
        except TransformException as exc:
            if stamp.nanoseconds != 0:
                try:
                    return self.tf_buffer.lookup_transform(
                        target_frame,
                        source_frame,
                        Time(),
                        timeout=Duration(seconds=self.transform_timeout),
                    )
                except TransformException:
                    pass
            self.get_logger().warn(
                "TF lookup failed for %s (%s -> %s): %s",
                description,
                source_frame,
                target_frame,
                exc,
            )
            return None

    @staticmethod
    def clean_frame_id(frame_id):
        return frame_id.lstrip("/") if frame_id else ""

    @staticmethod
    def quaternion_to_yaw(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    @staticmethod
    def transform_xy(xs, ys, transform):
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = CostmapFusion.quaternion_to_yaw(q)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        return (
            t.x + cos_yaw * xs - sin_yaw * ys,
            t.y + sin_yaw * xs + cos_yaw * ys,
        )

    def publish_costmap(self, fused, origin_x, origin_y, stamp):
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = self.global_frame
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = origin_x
        msg.info.origin.position.y = origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = fused.reshape(-1).astype(np.int8).tolist()
        self.fused_pub.publish(msg)

    def publish_visual(self, fused, origin_x, origin_y, stamp):
        visual_costs = fused.copy()
        visual_costs[visual_costs < 0] = 0
        scaled = np.clip(visual_costs.astype(np.float32) * 2.55, 0, 255).astype(np.uint8)
        visual = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)

        unknown = fused < 0
        if np.any(unknown):
            visual[unknown] = (40, 40, 40)

        img_msg = self.bridge.cv2_to_imgmsg(visual, encoding="bgr8")
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.global_frame
        self.visual_pub.publish(img_msg)

    def log_stats(self):
        lidar_status = "AVAILABLE" if self.is_lidar_available() else "UNAVAILABLE"
        self.get_logger().info(
            f"LiDAR: {lidar_status} | "
            f"Camera cells: {self.last_camera_cells} max: {self.last_camera_max} | "
            f"LiDAR cells: {self.last_lidar_cells} max: {self.last_lidar_max} | "
            f"Fused max: {self.last_fused_max}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = CostmapFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
