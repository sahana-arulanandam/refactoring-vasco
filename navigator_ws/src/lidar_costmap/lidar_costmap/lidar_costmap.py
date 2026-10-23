#!/usr/bin/env python3

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros
from tf2_ros import TransformException


class LidarCostmap(Node):
    def __init__(self):
        super().__init__("lidar_costmap")

        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter(
            "input_topic", "/ouster/points"
        )

        self.declare_parameter("resolution", 0.1)
        self.declare_parameter("width", 100)
        self.declare_parameter("height", 200)
        self.declare_parameter("origin_x", 0.0)
        self.declare_parameter("origin_y", -10.0)

        self.declare_parameter("min_z", -0.3)
        self.declare_parameter("max_z", 2.0)
        self.declare_parameter("min_x", 0.0)
        self.declare_parameter("max_x", 10.0)
        self.declare_parameter("min_y", -10.0)
        self.declare_parameter("max_y", 10.0)

        self.declare_parameter("inflation_radius_cells", 5)

        self.frame_id = self.get_parameter("frame_id").value
        input_topic = self.get_parameter("input_topic").value

        self.resolution = float(self.get_parameter("resolution").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.origin_x = float(self.get_parameter("origin_x").value)
        self.origin_y = float(self.get_parameter("origin_y").value)

        self.min_z = float(self.get_parameter("min_z").value)
        self.max_z = float(self.get_parameter("max_z").value)
        self.min_x = float(self.get_parameter("min_x").value)
        self.max_x = float(self.get_parameter("max_x").value)
        self.min_y = float(self.get_parameter("min_y").value)
        self.max_y = float(self.get_parameter("max_y").value)

        self.inflation_radius_cells = int(
            self.get_parameter("inflation_radius_cells").value
        )

        self.bridge = CvBridge()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.raw_pub = self.create_publisher(
            OccupancyGrid,
            "/lidar_costmap",
            10,
        )
        self.inflated_pub = self.create_publisher(
            OccupancyGrid,
            "/lidar_costmap_inflated",
            10,
        )
        self.visual_pub = self.create_publisher(
            Image,
            "/lidar_costmap_visual",
            10,
        )

        self.create_subscription(
            PointCloud2,
            input_topic,
            self.pointcloud_callback,
            qos_profile_sensor_data,
        )

        self.last_point_count = 0
        self.last_occupied_cells = 0
        self.last_inflated_cells = 0
        self.last_min_cost = 0
        self.last_max_cost = 0

        self.create_timer(5.0, self.log_debug_stats)

        self.get_logger().info(
            "Lidar costmap started: "
            f"{input_topic} -> /lidar_costmap, /lidar_costmap_inflated"
        )

    def pointcloud_callback(self, msg):
        points = self.read_xyz_points(msg)
        self.last_point_count = len(points)

        if len(points) == 0:
            grid = np.zeros((self.height, self.width), dtype=np.uint8)
            inflated = self.inflate_grid(grid)
            self.publish_outputs(msg.header.stamp, grid, inflated)
            return

        source_frame = (msg.header.frame_id or "velodyne").lstrip("/")
        target_frame = self.frame_id.lstrip("/")

        if source_frame == target_frame:
            points_base = points
        else:
            transform = self.lookup_transform(msg)
            if transform is None:
                return
            points_base = self.transform_points(points, transform)

        grid = self.points_to_grid(points_base)
        inflated = self.inflate_grid(grid)

        self.publish_outputs(msg.header.stamp, grid, inflated)

    @staticmethod
    def read_xyz_points(msg):
        raw_points = point_cloud2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=True,
        )

        if isinstance(raw_points, np.ndarray):
            if raw_points.dtype.names:
                return np.column_stack(
                    (
                        raw_points["x"].ravel(),
                        raw_points["y"].ravel(),
                        raw_points["z"].ravel(),
                    )
                ).astype(np.float32, copy=False)
            return np.asarray(raw_points, dtype=np.float32)[:, :3]

        points = np.array(list(raw_points), dtype=np.float32)
        if points.size == 0:
            return np.empty((0, 3), dtype=np.float32)
        return points[:, :3]

    def lookup_transform(self, msg):
        source_frame = (msg.header.frame_id or "velodyne").lstrip("/")
        target_frame = self.frame_id.lstrip("/")

        try:
            return self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                msg.header.stamp,
                timeout=Duration(seconds=0.1),
            )
        except TransformException as exc:
            self.get_logger().warn(
                f"TF lookup failed {source_frame} -> {target_frame}: {exc}"
            )
            return None

    @staticmethod
    def transform_points(points, transform):
        translation = transform.transform.translation
        rotation = transform.transform.rotation

        rot = LidarCostmap.quaternion_to_rotation_matrix(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )
        trans = np.array(
            [translation.x, translation.y, translation.z],
            dtype=np.float32,
        )

        return (points @ rot.T) + trans

    @staticmethod
    def quaternion_to_rotation_matrix(x, y, z, w):
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float32,
        )

    def points_to_grid(self, points):
        grid = np.zeros((self.height, self.width), dtype=np.uint8)

        x = points[:, 0]
        y = points[:, 1]
        z = points[:, 2]

        valid = (
            (z >= self.min_z)
            & (z <= self.max_z)
            & (x >= self.min_x)
            & (x <= self.max_x)
            & (y >= self.min_y)
            & (y <= self.max_y)
        )

        if not np.any(valid):
            return grid

        cols = ((x[valid] - self.origin_x) / self.resolution).astype(np.int32)
        rows = ((y[valid] - self.origin_y) / self.resolution).astype(np.int32)

        in_bounds = (
            (cols >= 0)
            & (cols < self.width)
            & (rows >= 0)
            & (rows < self.height)
        )

        grid[rows[in_bounds], cols[in_bounds]] = 100
        return grid

    def inflate_grid(self, grid):
        obstacle_mask = grid == 100

        if not np.any(obstacle_mask) or self.inflation_radius_cells <= 0:
            return grid.copy()

        dist = distance_transform_edt(~obstacle_mask)
        cost = 100.0 * (1.0 - dist / float(self.inflation_radius_cells))
        cost = np.clip(cost, 0.0, 100.0)
        cost[dist > self.inflation_radius_cells] = 0.0

        inflated = np.maximum(grid, cost.astype(np.uint8))
        inflated[obstacle_mask] = 100
        return inflated

    def publish_outputs(self, stamp, grid, inflated):
        self.last_occupied_cells = int(np.count_nonzero(grid == 100))
        self.last_inflated_cells = int(np.count_nonzero(inflated > 0))
        self.last_min_cost = int(inflated.min()) if inflated.size else 0
        self.last_max_cost = int(inflated.max()) if inflated.size else 0

        self.raw_pub.publish(self.make_occupancy_grid(stamp, grid))
        self.inflated_pub.publish(self.make_occupancy_grid(stamp, inflated))
        self.visual_pub.publish(self.make_visual_image(stamp, inflated))

    def make_occupancy_grid(self, stamp, grid):
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.reshape(-1).astype(np.int8).tolist()
        return msg

    def make_visual_image(self, stamp, inflated):
        scaled = np.clip(
            inflated.astype(np.float32) * 2.55,
            0,
            255,
        ).astype(np.uint8)
        visual = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)
        visual_msg = self.bridge.cv2_to_imgmsg(visual, encoding="bgr8")
        visual_msg.header.stamp = stamp
        visual_msg.header.frame_id = self.frame_id
        return visual_msg

    def log_debug_stats(self):
        self.get_logger().info(
            f"Points received: {self.last_point_count}\n"
            f"Occupied cells: {self.last_occupied_cells}\n"
            f"Inflated cells: {self.last_inflated_cells}\n"
            f"Min cost: {self.last_min_cost}\n"
            f"Max cost: {self.last_max_cost}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = LidarCostmap()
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
