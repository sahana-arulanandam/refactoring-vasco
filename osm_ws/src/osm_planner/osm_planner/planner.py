#!/usr/bin/env python3

import heapq
import math

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, Pose, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from vasco_msgs.msg import Route, RouteSegment, RouteSegments

from osm_graph.graph_io import edge_to_dict, load_road_graph_from_legacy


class OSMPlanner(Node):

    def __init__(self):
        super().__init__("osm_planner")

        self.declare_parameter("graph_file", "")
        graph_file = self.get_parameter("graph_file").value

        self.road_graph = load_road_graph_from_legacy(graph_file)

        self.path_pub = self.create_publisher(Path, "/graph_path", 10)
        self.route_pub = self.create_publisher(Route, "/route", 10)
        self.route_segments_pub = self.create_publisher(
            RouteSegments,
            "/route_segments",
            10,
        )
        self.path_marker_pub = self.create_publisher(Marker, "/graph_path_marker", 10)
        self.projected_start_pub = self.create_publisher(Marker, "/projected_start", 10)
        self.projected_goal_pub = self.create_publisher(Marker, "/projected_goal", 10)

        self.matched_sub = self.create_subscription(
            PoseStamped,
            "/matched_pose",
            self.matched_pose_callback,
            10,
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            "/goal_pose",
            self.goal_callback,
            10,
        )

        # Latest matched robot pose.
        self.current_pose = None

        # ------------------------------------------------------------------
        # Raw endpoints.
        #
        # These are the actual endpoints of /graph_path:
        #
        #   raw matched pose -> OSM route -> raw clicked goal
        #
        # They are NOT used as OSM routing anchors.
        # ------------------------------------------------------------------
        self.raw_start = None
        self.raw_goal = None

        # ------------------------------------------------------------------
        # Projected OSM routing anchors.
        #
        # These remain the endpoints stored in /route.projected_start and
        # /route.projected_goal.
        # ------------------------------------------------------------------
        self.projected_start = None
        self.projected_start_edge = None
        self.start_edge_data = None

        self.projected_goal = None
        self.projected_goal_edge = None
        self.goal_edge_data = None

        # Monotonically increasing route counter.
        self.route_id = 0

        edge_count = sum(
            len(self.road_graph.neighbors(i)) for i in range(self.road_graph.n)
        )

        self.get_logger().info("Loaded RoadGraph:")
        self.get_logger().info(f"Segments: {self.road_graph.n}")
        self.get_logger().info(f"Adjacency links: {edge_count}")
        self.get_logger().info("OSM RoadGraph planner initialized")

    # ----------------------------------------------------------------------
    # Project an arbitrary XY point onto the nearest OSM road segment.
    # ----------------------------------------------------------------------

    def project_to_edge(self, x, y):
        position = np.array([x, y], dtype=np.float64)

        candidate_count = min(20, self.road_graph.n)
        candidate_ids = self.road_graph.query(
            position,
            candidate_count,
        )

        if len(candidate_ids) == 0:
            raise RuntimeError("No road segments available for projection")

        best_segment_id = None
        best_projection = None
        best_distance = float("inf")

        for segment_id in candidate_ids:
            segment_id = int(segment_id)

            projection = self.road_graph.proj_point(
                position,
                segment_id,
            )

            distance = float(np.linalg.norm(position - projection))

            if distance < best_distance:
                best_segment_id = segment_id
                best_projection = projection
                best_distance = distance

        edge = edge_to_dict(
            self.road_graph,
            best_segment_id,
        )

        return (
            float(best_projection[0]),
            float(best_projection[1]),
            edge,
            best_distance,
        )

    # ----------------------------------------------------------------------
    # RoadGraph geometry helpers.
    # ----------------------------------------------------------------------

    def segment_midpoint(self, segment_id):
        mid = self.road_graph.mid[int(segment_id)]

        return (
            float(mid[0]),
            float(mid[1]),
        )

    def get_segment_endpoints(self, segment_id):
        segment_id = int(segment_id)

        p1, p2 = self.road_graph.segment_points(segment_id)

        return (
            (float(p1[0]), float(p1[1])),
            (float(p2[0]), float(p2[1])),
        )

    # ----------------------------------------------------------------------
    # Determine traversal direction for each segment in the A* route.
    #
    # This uses actual segment endpoints.
    #
    # It does NOT use segment midpoints to construct the path.
    # ----------------------------------------------------------------------

    def compute_segment_directions(
        self,
        path_segments,
        px_start,
        py_start,
        px_goal,
        py_goal,
    ):
        n = len(path_segments)

        if n == 0:
            return []

        directions = [1] * n

        def dist(a, b):
            return math.hypot(
                a[0] - b[0],
                a[1] - b[1],
            )

        # --------------------------------------------------------------
        # Special case: start and goal lie on the same segment.
        #
        # Determine direction from the projected start toward the
        # projected goal rather than blindly choosing p1 -> p2.
        # --------------------------------------------------------------
        if n == 1:
            start_pt, end_pt = self.get_segment_endpoints(path_segments[0])

            segment_dx = end_pt[0] - start_pt[0]
            segment_dy = end_pt[1] - start_pt[1]

            segment_len_sq = segment_dx * segment_dx + segment_dy * segment_dy

            if segment_len_sq < 1e-12:
                directions[0] = 1
                return directions

            start_t = (
                (px_start - start_pt[0]) * segment_dx
                + (py_start - start_pt[1]) * segment_dy
            ) / segment_len_sq

            goal_t = (
                (px_goal - start_pt[0]) * segment_dx
                + (py_goal - start_pt[1]) * segment_dy
            ) / segment_len_sq

            directions[0] = 1 if goal_t >= start_t else -1

            return directions

        # --------------------------------------------------------------
        # First segment.
        #
        # Choose the endpoint closest to the projected start.
        # --------------------------------------------------------------

        first_s, first_e = self.get_segment_endpoints(path_segments[0])

        d_start_to_s = dist(
            (px_start, py_start),
            first_s,
        )

        d_start_to_e = dist(
            (px_start, py_start),
            first_e,
        )

        if d_start_to_s <= d_start_to_e:
            directions[0] = 1
            connection_point = first_e
        else:
            directions[0] = -1
            connection_point = first_s

        # --------------------------------------------------------------
        # Remaining segments.
        #
        # Each segment is entered from the endpoint connected to the
        # previous segment.
        # --------------------------------------------------------------

        for i in range(1, n):
            s_pt, e_pt = self.get_segment_endpoints(path_segments[i])

            d_s = dist(
                s_pt,
                connection_point,
            )

            d_e = dist(
                e_pt,
                connection_point,
            )

            if d_s <= d_e:
                directions[i] = 1
                connection_point = e_pt
            else:
                directions[i] = -1
                connection_point = s_pt

        return directions

    # ----------------------------------------------------------------------
    # Segment-to-segment A* cost.
    #
    # Midpoints are used ONLY for the graph-search cost.
    #
    # They are NOT used to construct /graph_path.
    # ----------------------------------------------------------------------

    def segment_cost(self, a, b):
        ax, ay = self.segment_midpoint(a)
        bx, by = self.segment_midpoint(b)

        return math.hypot(
            bx - ax,
            by - ay,
        )

    # ----------------------------------------------------------------------
    # A* over OSM segments.
    # ----------------------------------------------------------------------

    def astar_segments(
        self,
        start_segment,
        goal_segment,
    ):
        if start_segment == goal_segment:
            return [start_segment], 0, 0.0

        open_set = []

        heapq.heappush(
            open_set,
            (0.0, start_segment),
        )

        came_from = {}

        g_score = {
            start_segment: 0.0,
        }

        expansions = 0

        while open_set:

            _, current = heapq.heappop(open_set)

            expansions += 1

            if current == goal_segment:

                path = [current]

                while current in came_from:
                    current = came_from[current]
                    path.append(current)

                path.reverse()

                return (
                    path,
                    expansions,
                    g_score[goal_segment],
                )

            for neighbor in self.road_graph.neighbors(current):

                tentative = g_score[current] + self.segment_cost(
                    current,
                    neighbor,
                )

                if tentative < g_score.get(
                    neighbor,
                    float("inf"),
                ):

                    came_from[neighbor] = current

                    g_score[neighbor] = tentative

                    heuristic = self.segment_cost(
                        neighbor,
                        goal_segment,
                    )

                    heapq.heappush(
                        open_set,
                        (
                            tentative + heuristic,
                            neighbor,
                        ),
                    )

        return None, expansions, 0.0

    # ----------------------------------------------------------------------
    # Visualization markers.
    # ----------------------------------------------------------------------

    def publish_projected_marker(
        self,
        x,
        y,
        publisher,
        color_r,
        color_g,
        color_b,
    ):
        marker = Marker()

        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.0

        marker.pose.orientation.w = 1.0

        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        marker.color.r = color_r
        marker.color.g = color_g
        marker.color.b = color_b
        marker.color.a = 1.0

        publisher.publish(marker)

    def publish_path_marker(self, path_msg):
        marker = Marker()

        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 2.0

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        for pose in path_msg.poses:

            point = Point()

            point.x = pose.pose.position.x
            point.y = pose.pose.position.y
            point.z = 0.0

            marker.points.append(point)

        self.path_marker_pub.publish(marker)

    # ----------------------------------------------------------------------
    # /matched_pose callback.
    # ----------------------------------------------------------------------

    def matched_pose_callback(self, msg):
        self.current_pose = msg

        x = msg.pose.position.x
        y = msg.pose.position.y

        self.get_logger().debug(f"Matched pose: ({x:.2f}, {y:.2f})")

    # ----------------------------------------------------------------------
    # /goal_pose callback.
    #
    # Raw matched pose and raw clicked goal are saved.
    #
    # The OSM projections are then calculated only for route anchoring.
    # ----------------------------------------------------------------------

    def goal_callback(self, msg):

        if self.current_pose is None:
            self.get_logger().warn("No matched pose received yet")
            return

        # --------------------------------------------------------------
        # RAW START = actual matched robot position.
        # --------------------------------------------------------------

        sx = self.current_pose.pose.position.x
        sy = self.current_pose.pose.position.y

        self.raw_start = (
            float(sx),
            float(sy),
        )

        # --------------------------------------------------------------
        # Project robot position onto OSM.
        # This is the routing anchor only.
        # --------------------------------------------------------------

        try:
            (
                spx,
                spy,
                start_edge,
                start_dist,
            ) = self.project_to_edge(
                sx,
                sy,
            )

        except Exception as exc:

            self.get_logger().error(f"Failed to project start: {exc}")

            return

        self.projected_start = (
            spx,
            spy,
        )

        self.projected_start_edge = start_edge

        self.start_edge_data = {
            "raw_x": sx,
            "raw_y": sy,
            "projected_x": spx,
            "projected_y": spy,
            "edge_id": start_edge["id"],
            "road_name": start_edge.get(
                "road_name",
                "unknown",
            ),
            "road_type": start_edge.get(
                "road_type",
                "unknown",
            ),
            "projection_distance": start_dist,
        }

        # --------------------------------------------------------------
        # RAW GOAL = actual clicked RViz goal.
        # --------------------------------------------------------------

        x = msg.pose.position.x
        y = msg.pose.position.y

        self.raw_goal = (
            float(x),
            float(y),
        )

        # --------------------------------------------------------------
        # Project clicked goal onto OSM.
        # Again, this is only the routing anchor.
        # --------------------------------------------------------------

        try:
            (
                px,
                py,
                edge,
                dist,
            ) = self.project_to_edge(
                x,
                y,
            )

        except Exception as exc:

            self.get_logger().error(f"Failed to project goal: {exc}")

            return

        self.projected_goal = (
            px,
            py,
        )

        self.projected_goal_edge = edge

        self.goal_edge_data = {
            "raw_x": x,
            "raw_y": y,
            "projected_x": px,
            "projected_y": py,
            "edge_id": edge["id"],
            "road_name": edge.get(
                "road_name",
                "unknown",
            ),
            "road_type": edge.get(
                "road_type",
                "unknown",
            ),
            "projection_distance": dist,
        }

        # --------------------------------------------------------------
        # Visualize projected routing anchors.
        # --------------------------------------------------------------

        self.publish_projected_marker(
            spx,
            spy,
            self.projected_start_pub,
            0.0,
            1.0,
            0.0,
        )

        self.publish_projected_marker(
            px,
            py,
            self.projected_goal_pub,
            1.0,
            0.0,
            0.0,
        )

        self.plan_path()

    # ----------------------------------------------------------------------
    # Append a pose to /graph_path.
    # ----------------------------------------------------------------------

    def append_pose(
        self,
        path_msg,
        x,
        y,
    ):
        pose = PoseStamped()

        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)

        pose.pose.orientation.w = 1.0

        path_msg.poses.append(pose)

    def publish_route_segments(self, path_segments, segment_directions, route_id):
        route_segments_msg = RouteSegments()
        route_segments_msg.route_id = int(route_id)

        for segment_id, direction in zip(
            path_segments,
            segment_directions,
        ):
            p1, p2 = self.get_segment_endpoints(segment_id)

            segment_msg = RouteSegment()

            segment_msg.segment_id = int(segment_id)
            segment_msg.direction = int(direction)

            if direction == 1:
                points = [p1, p2]
            else:
                points = [p2, p1]

            for x, y in points:
                point = Point()
                point.x = float(x)
                point.y = float(y)
                point.z = 0.0
                segment_msg.points.append(point)

            route_segments_msg.segments.append(segment_msg)

        self.route_segments_pub.publish(route_segments_msg)

    # ----------------------------------------------------------------------
    # Construct and publish the route.
    # ----------------------------------------------------------------------

    def plan_path(self):

        if (
            self.projected_start is None
            or self.projected_goal is None
            or self.raw_start is None
            or self.raw_goal is None
        ):
            self.get_logger().warn("Start and goal not both set")
            return

        start_edge = self.projected_start_edge
        goal_edge = self.projected_goal_edge

        start_segment = int(start_edge["id"])

        goal_segment = int(goal_edge["id"])

        px_start, py_start = self.projected_start
        px_goal, py_goal = self.projected_goal

        sx, sy = self.raw_start
        gx, gy = self.raw_goal

        # --------------------------------------------------------------
        # Find OSM segment route.
        # --------------------------------------------------------------

        (
            path_segments,
            expansions,
            graph_length,
        ) = self.astar_segments(
            start_segment,
            goal_segment,
        )

        if path_segments is None:

            self.get_logger().warn("No OSM path found")

            return

        # --------------------------------------------------------------
        # Approximate route length for logging.
        #
        # Keep existing behavior here. This is informational only.
        # --------------------------------------------------------------

        total_length = graph_length

        total_length += math.hypot(
            px_start - self.road_graph.mid[start_segment][0],
            py_start - self.road_graph.mid[start_segment][1],
        )

        total_length += math.hypot(
            px_goal - self.road_graph.mid[goal_segment][0],
            py_goal - self.road_graph.mid[goal_segment][1],
        )

        self.get_logger().info("==================================")

        self.get_logger().info(
            "Matched Start: ({:.2f}, {:.2f})".format(
                sx,
                sy,
            )
        )

        self.get_logger().info(
            "Goal: ({:.2f}, {:.2f})".format(
                gx,
                gy,
            )
        )

        self.get_logger().info(
            "Projected Start: ({:.2f}, {:.2f})".format(
                px_start,
                py_start,
            )
        )

        self.get_logger().info(
            "Projected Goal: ({:.2f}, {:.2f})".format(
                px_goal,
                py_goal,
            )
        )

        self.get_logger().info(f"START Segment: {start_segment}")

        self.get_logger().info(f"GOAL Segment: {goal_segment}")

        self.get_logger().info(f"A* Expansions: {expansions}")

        self.get_logger().info(f"Path Length: {total_length:.2f} m")

        self.get_logger().info(f"Segment Count: {len(path_segments)}")

        self.get_logger().info("==================================")

        # --------------------------------------------------------------
        # Determine actual traversal direction of each OSM segment.
        # --------------------------------------------------------------

        try:

            segment_directions = self.compute_segment_directions(
                path_segments,
                px_start,
                py_start,
                px_goal,
                py_goal,
            )

        except AttributeError as exc:

            self.get_logger().error(f"Direction computation failed: {exc}")

            segment_directions = [1 for _ in path_segments]

        # --------------------------------------------------------------
        # Construct /graph_path.
        #
        # IMPORTANT:
        #
        #   raw matched pose
        #        ↓
        #   projected OSM start
        #        ↓
        #   actual OSM segment geometry
        #        ↓
        #   projected OSM goal
        #        ↓
        #   raw clicked goal
        #
        # No segment midpoints are used to construct this path.
        # --------------------------------------------------------------

        path_msg = Path()

        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()

        # --------------------------------------------------------------
        # 1. Actual matched robot position.
        # --------------------------------------------------------------

        self.append_pose(
            path_msg,
            sx,
            sy,
        )

        # --------------------------------------------------------------
        # 2. Projected start routing anchor.
        # --------------------------------------------------------------

        previous = path_msg.poses[-1].pose.position

        if (
            math.hypot(
                previous.x - px_start,
                previous.y - py_start,
            )
            > 1e-6
        ):

            self.append_pose(
                path_msg,
                px_start,
                py_start,
            )

        # --------------------------------------------------------------
        # 3. Actual OSM segment geometry.
        #
        # Each segment contributes p1 -> p2 or p2 -> p1 depending
        # on segment_directions.
        # --------------------------------------------------------------

        for segment_id, direction in zip(
            path_segments,
            segment_directions,
        ):

            p1, p2 = self.get_segment_endpoints(segment_id)

            if direction == 1:

                start_pt = p1
                end_pt = p2

            else:

                start_pt = p2
                end_pt = p1

            # ----------------------------------------------------------
            # Add segment beginning if it is not already the current
            # point.
            # ----------------------------------------------------------

            previous = path_msg.poses[-1].pose.position

            if (
                math.hypot(
                    previous.x - start_pt[0],
                    previous.y - start_pt[1],
                )
                > 1e-6
            ):

                self.append_pose(
                    path_msg,
                    start_pt[0],
                    start_pt[1],
                )

            # ----------------------------------------------------------
            # Add segment end.
            # ----------------------------------------------------------

            previous = path_msg.poses[-1].pose.position

            if (
                math.hypot(
                    previous.x - end_pt[0],
                    previous.y - end_pt[1],
                )
                > 1e-6
            ):

                self.append_pose(
                    path_msg,
                    end_pt[0],
                    end_pt[1],
                )

        # --------------------------------------------------------------
        # 4. Projected goal routing anchor.
        # --------------------------------------------------------------

        previous = path_msg.poses[-1].pose.position

        if (
            math.hypot(
                previous.x - px_goal,
                previous.y - py_goal,
            )
            > 1e-6
        ):

            self.append_pose(
                path_msg,
                px_goal,
                py_goal,
            )

        # --------------------------------------------------------------
        # 5. Actual clicked RViz goal.
        # --------------------------------------------------------------

        previous = path_msg.poses[-1].pose.position

        if (
            math.hypot(
                previous.x - gx,
                previous.y - gy,
            )
            > 1e-6
        ):

            self.append_pose(
                path_msg,
                gx,
                gy,
            )

        # --------------------------------------------------------------
        # Publish /graph_path.
        # --------------------------------------------------------------

        self.path_pub.publish(path_msg)

        self.publish_path_marker(path_msg)

        # --------------------------------------------------------------
        # Publish /route.
        #
        # IMPORTANT:
        #
        # The /route interface remains unchanged.
        #
        # projected_start / projected_goal are still the OSM routing
        # anchors, NOT the raw robot/goal positions.
        # --------------------------------------------------------------

        self.route_id += 1

        route_msg = Route()

        route_msg.header.frame_id = "map"
        route_msg.header.stamp = path_msg.header.stamp

        route_msg.projected_start = Pose()

        route_msg.projected_start.position.x = px_start

        route_msg.projected_start.position.y = py_start

        route_msg.projected_start.orientation.w = 1.0

        route_msg.projected_goal = Pose()

        route_msg.projected_goal.position.x = px_goal

        route_msg.projected_goal.position.y = py_goal

        route_msg.projected_goal.orientation.w = 1.0

        route_msg.segment_ids = [int(segment_id) for segment_id in path_segments]

        route_msg.segment_directions = [
            int(direction) for direction in segment_directions
        ]

        route_msg.route_id = self.route_id

        self.route_pub.publish(route_msg)
        self.publish_route_segments(
            path_segments,
            segment_directions,
            self.route_id,
        )

        self.get_logger().info(f"Published path with " f"{len(path_msg.poses)} poses")

        self.get_logger().info(
            f"Published route #{self.route_id} "
            f"with {len(route_msg.segment_ids)} segments"
        )


def main():
    rclpy.init()

    node = OSMPlanner()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
