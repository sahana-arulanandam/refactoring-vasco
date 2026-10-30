#!/usr/bin/env python3

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from vasco_msgs.msg import RoadState, RoadStateArray, Route

try:
    from .roadgraph import RoadGraph
except ImportError:
    from roadgraph import RoadGraph


class PathBuilder(Node):
    def __init__(self):
        super().__init__('path_builder')

        self.declare_parameter('osm_file', '/root/osm_ws/src/osm_visualizer/maps/artgarage.osm')
        self.declare_parameter('reference_latitude', 13.0526649)
        self.declare_parameter('reference_longitude', 77.5402716)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('active_route_topic', '/active_route')
        self.declare_parameter('road_states_topic', '/road_states')
        self.declare_parameter('matched_pose_topic', '/matched_pose')
        self.declare_parameter('path_topic', '/centerline_path')
        self.declare_parameter('minimum_observed_confidence', 0.05)
        self.declare_parameter('behind_buffer_m', 1.0)
        self.declare_parameter('duplicate_point_epsilon_m', 0.05)

        self.map_frame = self.get_parameter('map_frame').value
        self.minimum_observed_confidence = float(
            self.get_parameter('minimum_observed_confidence').value
        )
        self.behind_buffer_m = float(self.get_parameter('behind_buffer_m').value)
        self.duplicate_eps = float(self.get_parameter('duplicate_point_epsilon_m').value)

        self.route: Optional[Route] = None
        self.road_states: Dict[int, RoadState] = {}
        self.matched_pose: Optional[PoseStamped] = None
        self.route_start_index = 0
        self.last_route_signature = None

        self.road_graph = None
        osm_file = self.get_parameter('osm_file').value
        try:
            self.road_graph = RoadGraph(
                osm_file,
                float(self.get_parameter('reference_latitude').value),
                float(self.get_parameter('reference_longitude').value),
            )
        except Exception as exc:
            self.get_logger().warn(f'OSM fallback geometry unavailable: {exc}')

        active_qos = QoSProfile(depth=1)
        active_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        active_qos.reliability = QoSReliabilityPolicy.RELIABLE

        self.path_pub = self.create_publisher(Path, self.get_parameter('path_topic').value, 10)
        self.create_subscription(Route, self.get_parameter('active_route_topic').value, self._on_route, active_qos)
        self.create_subscription(RoadStateArray, self.get_parameter('road_states_topic').value, self._on_road_states, 10)
        self.create_subscription(PoseStamped, self.get_parameter('matched_pose_topic').value, self._on_matched_pose, 10)

        self.get_logger().info('path_builder started; publishing /centerline_path')

    def _on_route(self, msg: Route):
        signature = (
            tuple(int(sid) for sid in msg.segment_ids),
            round(msg.projected_start.position.x, 3),
            round(msg.projected_start.position.y, 3),
            round(msg.projected_goal.position.x, 3),
            round(msg.projected_goal.position.y, 3),
        )
        if signature == self.last_route_signature:
            return
        self.last_route_signature = signature
        self.route = msg
        self.route_start_index = 0
        self._update_progress()
        self._publish_path()

    def _on_road_states(self, msg: RoadStateArray):
        self.road_states = {int(road.segment_id): road for road in msg.roads}
        self._update_progress()
        self._publish_path()

    def _on_matched_pose(self, msg: PoseStamped):
        self.matched_pose = msg
        self._update_progress()
        self._publish_path()

    @staticmethod
    def _pose_xy(pose: Pose) -> np.ndarray:
        return np.array([pose.position.x, pose.position.y], dtype=np.float64)

    def _nearest_route_index(self) -> Optional[int]:
        if self.route is None or self.matched_pose is None:
            return None
        route_ids = list(self.route.segment_ids)
        if not route_ids:
            return None
        xy = self._pose_xy(self.matched_pose.pose)
        best = None
        for idx, sid in enumerate(route_ids):
            distance = self._distance_to_segment(int(sid), xy)
            if distance is None:
                continue
            if best is None or distance < best[0]:
                best = (distance, idx)
        return None if best is None else best[1]

    def _distance_to_segment(self, segment_id: int, xy: np.ndarray) -> Optional[float]:
        road_state = self.road_states.get(segment_id)
        points = self._road_state_points(road_state) if road_state is not None else []
        if len(points) >= 2:
            return min(self._point_segment_distance(xy, a, b) for a, b in zip(points[:-1], points[1:]))
        if self.road_graph is None:
            return None
        try:
            p0, p1 = self.road_graph.segment_points(segment_id)
        except Exception:
            return None
        return self._point_segment_distance(xy, np.asarray(p0), np.asarray(p1))

    @staticmethod
    def _point_segment_distance(point: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
        ab = b - a
        denom = float(np.dot(ab, ab))
        if denom < 1e-9:
            return float(np.linalg.norm(point - a))
        t = float(np.clip(np.dot(point - a, ab) / denom, 0.0, 1.0))
        return float(np.linalg.norm(point - (a + t * ab)))

    def _update_progress(self):
        nearest = self._nearest_route_index()
        if nearest is not None:
            self.route_start_index = max(self.route_start_index, nearest)

    def _road_state_points(self, road_state: Optional[RoadState]) -> List[np.ndarray]:
        if road_state is None:
            return []
        if road_state.confidence < self.minimum_observed_confidence:
            return []
        return [self._pose_xy(pose) for pose in road_state.centreline]

    def _fallback_points(self, segment_id: int) -> List[np.ndarray]:
        if self.road_graph is None:
            return []
        try:
            p0, p1 = self.road_graph.segment_points(segment_id)
        except Exception as exc:
            self.get_logger().warn(f'No fallback geometry for segment {segment_id}: {exc}')
            return []
        return [np.asarray(p0, dtype=np.float64), np.asarray(p1, dtype=np.float64)]

    def _segment_points(self, segment_id: int) -> Tuple[List[np.ndarray], Optional[RoadState]]:
        road_state = self.road_states.get(segment_id)
        observed = self._road_state_points(road_state)
        if len(observed) >= 2:
            return observed, road_state
        return self._fallback_points(segment_id), road_state

    def _orient_points(self, points: List[np.ndarray], previous: Optional[np.ndarray]) -> List[np.ndarray]:
        if len(points) < 2 or previous is None:
            return points
        if np.linalg.norm(points[-1] - previous) < np.linalg.norm(points[0] - previous):
            return list(reversed(points))
        return points

    def _trim_current_segment(self, segment_id: int, points: List[np.ndarray], road_state: Optional[RoadState]) -> List[np.ndarray]:
        if self.route is None or self.route.segment_ids[self.route_start_index] != segment_id:
            return points
        if self.matched_pose is None or len(points) < 2:
            return points

        if road_state is not None and road_state.is_current_segment and len(road_state.s_knots) == len(points):
            threshold = float(road_state.matched_s) - self.behind_buffer_m
            kept = [p for p, s in zip(points, road_state.s_knots) if float(s) >= threshold]
            return kept if len(kept) >= 2 else points[-2:]

        matched_xy = self._pose_xy(self.matched_pose.pose)
        best_idx = 0
        best_dist = float('inf')
        for idx, point in enumerate(points):
            dist = float(np.linalg.norm(point - matched_xy))
            if dist < best_dist:
                best_idx = idx
                best_dist = dist
        return points[max(0, best_idx - 1):]

    def _append_point(self, out: List[np.ndarray], point: np.ndarray):
        if out and np.linalg.norm(out[-1] - point) < self.duplicate_eps:
            return
        out.append(point)

    def _build_points(self) -> List[np.ndarray]:
        if self.route is None or not self.route.segment_ids:
            return []

        route_ids = list(self.route.segment_ids)
        points_out: List[np.ndarray] = []
        previous = None

        start_xy = self._pose_xy(self.route.projected_start)
        goal_xy = self._pose_xy(self.route.projected_goal)
        if self.route_start_index == 0:
            self._append_point(points_out, start_xy)
            previous = start_xy

        for idx in range(self.route_start_index, len(route_ids)):
            sid = int(route_ids[idx])
            points, road_state = self._segment_points(sid)
            if len(points) < 2:
                continue
            points = self._orient_points(points, previous)
            points = self._trim_current_segment(sid, points, road_state)
            for point in points:
                self._append_point(points_out, point)
            if points_out:
                previous = points_out[-1]

        self._append_point(points_out, goal_xy)
        return points_out

    @staticmethod
    def _yaw_to_pose(xy: np.ndarray, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.pose.position.x = float(xy[0])
        pose.pose.position.y = float(xy[1])
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        return pose

    def _publish_path(self):
        points = self._build_points()
        if not points:
            return

        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()

        for idx, point in enumerate(points):
            if idx < len(points) - 1:
                delta = points[idx + 1] - point
            elif idx > 0:
                delta = point - points[idx - 1]
            else:
                delta = np.array([1.0, 0.0])
            yaw = math.atan2(float(delta[1]), float(delta[0]))
            pose = self._yaw_to_pose(point, yaw)
            pose.header = path.header
            path.poses.append(pose)

        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = PathBuilder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
