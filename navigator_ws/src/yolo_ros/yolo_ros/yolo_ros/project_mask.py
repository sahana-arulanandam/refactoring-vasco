#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import cv2

from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge

import tf2_ros
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import TransformException
from geometry_msgs.msg import PointStamped


class MaskToOccupancyGrid(Node):
    def __init__(self):
        super().__init__('mask_to_occupancy_grid')

        # --- Parameters ---
        self.declare_parameter('map_resolution', 0.1)       # metres per cell
        self.declare_parameter('map_width_m', 20.0)         # metres
        self.declare_parameter('map_height_m', 10.0)        # metres
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'zedx_front_left_camera_frame_optical')

        self.res        = self.get_parameter('map_resolution').value
        self.map_w_m    = self.get_parameter('map_width_m').value
        self.map_h_m    = self.get_parameter('map_height_m').value
        self.base_frame = self.get_parameter('base_frame').value
        self.cam_frame  = self.get_parameter('camera_frame').value

        self.map_w_cells = int(self.map_w_m / self.res)
        self.map_h_cells = int(self.map_h_m / self.res)

        self.bridge = CvBridge()
        self.K = None                   # camera intrinsic matrix (3x3)
        self.cam_to_base = None         # 4x4 numpy transform, cached

        # --- TF ---
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Subs ---
        self.create_subscription(CameraInfo, '/zedx_front/zed_node/rgb/color/rect/image/camera_info',
                                 self.camera_info_cb, 10)
        self.create_subscription(Image, '/yolo/mask_image',
                                 self.mask_cb, 10)

        # --- Pub ---
        self.grid_pub = self.create_publisher(OccupancyGrid, '/road_mask/occupancy_grid', 10)

        self.get_logger().info('MaskToOccupancyGrid node started')

    # ------------------------------------------------------------------
    def camera_info_cb(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.get_logger().info(f'Got camera intrinsics: fx={self.K[0,0]:.1f}')

    # ------------------------------------------------------------------
    def _get_cam_to_base(self, stamp):
        """Fetch and cache static TF as 4x4 numpy matrix."""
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

        # quaternion → rotation matrix
        q = [ro.x, ro.y, ro.z, ro.w]
        T[:3, :3] = self._quat_to_rot(q)
        return T

    @staticmethod
    def _quat_to_rot(q):
        x, y, z, w = q
        return np.array([
            [1-2*(y*y+z*z),   2*(x*y-z*w),   2*(x*z+y*w)],
            [  2*(x*y+z*w), 1-2*(x*x+z*z),   2*(y*z-x*w)],
            [  2*(x*z-y*w),   2*(y*z+x*w), 1-2*(x*x+y*y)],
        ])

    # ------------------------------------------------------------------
    def mask_cb(self, msg: Image):
        if self.K is None:
            self.get_logger().warn('No camera_info yet, skipping')
            return

        # Cache TF (it's static, so after first success we keep it)
        if self.cam_to_base is None:
            self.cam_to_base = self._get_cam_to_base(msg.header.stamp)
            if self.cam_to_base is None:
                return

        mask = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')

        # --- Unproject mask pixels to ground plane ---
        # Get pixel coordinates of all road pixels (subsample for speed)
        ys, xs = np.where(mask > 0)

        if len(xs) == 0:
            return

        # Subsample — every Nth pixel (tune as needed)
        N = 8
        xs, ys = xs[::N], ys[::N]

        # Unproject: pixel → normalised camera ray
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]

        # Ray direction in camera frame (z-forward optical convention)
        rays_cam = np.stack([
            (xs - cx) / fx,
            (ys - cy) / fy,
            np.ones(len(xs))
        ], axis=1)   # (N, 3)

        # Transform ray origins + directions into base_link frame
        R = self.cam_to_base[:3, :3]
        t = self.cam_to_base[:3, 3]

        rays_base = (R @ rays_cam.T).T          # (N, 3) directions in base_link
        origin    = t                            # camera origin in base_link

        # Intersect ray with ground plane: z=0 in base_link
        # origin.z + lambda * ray.z = 0  =>  lambda = -origin.z / ray.z
        denom = rays_base[:, 2]
        valid = np.abs(denom) > 1e-6            # avoid horizontal rays
        lam   = -origin[2] / denom[valid]
        valid2 = lam > 0                        # only forward intersections
        lam   = lam[valid2]
        rays_v = rays_base[valid][valid2]

        ground_pts = origin + lam[:, np.newaxis] * rays_v   # (M, 3) in base_link

        # --- Fill OccupancyGrid ---
        grid = np.full((self.map_h_cells, self.map_w_cells), -1, dtype=np.int8)

        # Grid origin: robot is at centre-bottom of map
        origin_x = -1.0   # metres
        origin_y = -self.map_h_m / 2.0

        xi = ((ground_pts[:, 0] - origin_x) / self.res).astype(int)
        yi = ((ground_pts[:, 1] - origin_y) / self.res).astype(int)

        in_bounds = (xi >= 0) & (xi < self.map_w_cells) & \
                    (yi >= 0) & (yi < self.map_h_cells)
        grid[yi[in_bounds], xi[in_bounds]] = 0   # 0 = free (road)

        # --- Publish ---
        og = OccupancyGrid()
        og.header.stamp    = msg.header.stamp
        og.header.frame_id = self.base_frame
        og.info.resolution = self.res
        og.info.width      = self.map_w_cells
        og.info.height     = self.map_h_cells
        og.info.origin.position.x = origin_x
        og.info.origin.position.y = origin_y
        og.info.origin.position.z = 0.0
        og.data = grid.flatten().tolist()

        self.grid_pub.publish(og)


def main(args=None):
    rclpy.init(args=args)
    node = MaskToOccupancyGrid()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
