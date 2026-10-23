#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

import numpy as np
import cv2

from sensor_msgs.msg import CameraInfo
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped

from yolo_msgs.msg import DetectionArray

import tf2_ros
from tf2_ros import TransformException


class YoloPolygonToOccupancyGrid(Node):

    def __init__(self):
        super().__init__('yolo_polygon_to_occupancy_grid')

        # ============================================================
        # Parameters
        # ============================================================

        self.declare_parameter('map_resolution', 0.1)
        self.declare_parameter('map_width_m', 20.0)
        self.declare_parameter('map_height_m', 10.0)

        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'zedx_front_left_camera_frame_optical')

        self.res = self.get_parameter('map_resolution').value
        self.map_w_m = self.get_parameter('map_width_m').value
        self.map_h_m = self.get_parameter('map_height_m').value

        self.base_frame = self.get_parameter('base_frame').value
        self.cam_frame = self.get_parameter('camera_frame').value

        self.map_w_cells = int(self.map_w_m / self.res)
        self.map_h_cells = int(self.map_h_m / self.res)

        # ============================================================
        # Camera intrinsics
        # ============================================================

        self.K = None

        # ============================================================
        # TF
        # ============================================================

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cam_to_base = None

        # ============================================================
        # Subscribers
        # ============================================================

        self.create_subscription(
            CameraInfo,
            '/zedx_front/zed_node/rgb/color/rect/image/camera_info',
            self.camera_info_cb,
            10
        )

        self.create_subscription(
            DetectionArray,
            '/yolo/detections',
            self.detections_cb,
            10
        )

        # ============================================================
        # Publisher
        # ============================================================

        self.grid_pub = self.create_publisher(
            OccupancyGrid,
            '/road_mask/occupancy_grid',
            10
        )

        self.get_logger().info('YoloPolygonToOccupancyGrid started')

    # ================================================================
    # Camera Info Callback
    # ================================================================

    def camera_info_cb(self, msg: CameraInfo):

        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)

            fx = self.K[0, 0]
            fy = self.K[1, 1]

            self.get_logger().info(
                f'Camera intrinsics received fx={fx:.1f} fy={fy:.1f}'
            )

    # ================================================================
    # TF lookup
    # ================================================================

    def get_cam_to_base(self, stamp):

        try:

            t: TransformStamped = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.cam_frame,
                stamp,
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

        except TransformException as e:

            self.get_logger().warn(f'TF lookup failed: {e}')
            return None

        T = np.eye(4)

        tr = t.transform.translation
        ro = t.transform.rotation

        T[:3, 3] = [tr.x, tr.y, tr.z]

        q = [ro.x, ro.y, ro.z, ro.w]

        T[:3, :3] = self.quat_to_rot(q)

        return T

    # ================================================================
    # Quaternion -> Rotation Matrix
    # ================================================================

    @staticmethod
    def quat_to_rot(q):

        x, y, z, w = q

        return np.array([
            [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
            [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
            [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)]
        ])

    # ================================================================
    # Main callback
    # ================================================================

    def detections_cb(self, msg: DetectionArray):

        # ------------------------------------------------------------
        # Need camera intrinsics
        # ------------------------------------------------------------

        if self.K is None:
            self.get_logger().warn('No camera info yet')
            return

        # ------------------------------------------------------------
        # Cache transform
        # ------------------------------------------------------------

        if self.cam_to_base is None:

            self.cam_to_base = self.get_cam_to_base(msg.header.stamp)

            if self.cam_to_base is None:
                return

        # ============================================================
        # Create Occupancy Grid
        # ============================================================

        grid = np.full(
            (self.map_h_cells, self.map_w_cells),
            -1,
            dtype=np.int8
        )

        # Robot near bottom-center
        origin_x = -1.0
        origin_y = -self.map_h_m / 2.0

        # ============================================================
        # Camera intrinsics
        # ============================================================

        fx = self.K[0, 0]
        fy = self.K[1, 1]

        cx = self.K[0, 2]
        cy = self.K[1, 2]

        # ============================================================
        # Transform
        # ============================================================

        R = self.cam_to_base[:3, :3]
        t = self.cam_to_base[:3, 3]

        # ============================================================
        # Process each YOLO polygon
        # ============================================================

        for det in msg.detections:

            points = det.mask.data

            if len(points) < 3:
                continue

            # --------------------------------------------------------
            # Image polygon vertices
            # --------------------------------------------------------

            xs = np.array([p.x for p in points], dtype=np.float32)
            ys = np.array([p.y for p in points], dtype=np.float32)

            # --------------------------------------------------------
            # Pixel -> camera rays
            # --------------------------------------------------------

            rays_cam = np.stack([
                (xs - cx) / fx,
                (ys - cy) / fy,
                np.ones(len(xs))
            ], axis=1)

            # --------------------------------------------------------
            # Rays in base frame
            # --------------------------------------------------------

            rays_base = (R @ rays_cam.T).T

            # --------------------------------------------------------
            # Intersect rays with ground plane z=0
            # --------------------------------------------------------

            denom = rays_base[:, 2]

            valid = np.abs(denom) > 1e-6

            if np.sum(valid) < 3:
                continue

            rays_base = rays_base[valid]

            lam = -t[2] / rays_base[:, 2]

            valid2 = lam > 0

            if np.sum(valid2) < 3:
                continue

            lam = lam[valid2]
            rays_base = rays_base[valid2]

            # --------------------------------------------------------
            # Ground points in base_link
            # --------------------------------------------------------

            ground_pts = t + lam[:, np.newaxis] * rays_base

            # --------------------------------------------------------
            # Convert metres -> occupancy grid indices
            # --------------------------------------------------------

            xi = ((ground_pts[:, 0] - origin_x) / self.res).astype(np.int32)

            yi = ((ground_pts[:, 1] - origin_y) / self.res).astype(np.int32)

            # --------------------------------------------------------
            # Keep only in-bounds polygon points
            # --------------------------------------------------------

            in_bounds = (
                (xi >= 0) &
                (xi < self.map_w_cells) &
                (yi >= 0) &
                (yi < self.map_h_cells)
            )

            xi = xi[in_bounds]
            yi = yi[in_bounds]

            if len(xi) < 3:
                continue

            # --------------------------------------------------------
            # Occupancy grid polygon
            # --------------------------------------------------------

            poly = np.stack([xi, yi], axis=1)

            poly = poly.reshape((-1, 1, 2))

            # --------------------------------------------------------
            # Fill polygon
            # --------------------------------------------------------

            cv2.fillPoly(grid, [poly], color=0)

        # ============================================================
        # Publish OccupancyGrid
        # ============================================================

        og = OccupancyGrid()

        og.header.stamp = msg.header.stamp
        og.header.frame_id = self.base_frame

        og.info.resolution = self.res
        og.info.width = self.map_w_cells
        og.info.height = self.map_h_cells

        og.info.origin.position.x = origin_x
        og.info.origin.position.y = origin_y
        og.info.origin.position.z = 0.0

        og.data = grid.flatten().tolist()

        self.grid_pub.publish(og)


# ====================================================================
# Main
# ====================================================================

def main(args=None):

    rclpy.init(args=args)

    node = YoloPolygonToOccupancyGrid()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
