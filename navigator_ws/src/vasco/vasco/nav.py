#!/usr/bin/env python3

import math
import threading
import numpy as np
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Pose
from vasco_msgs.msg import Route, RoadStateArray


# Allow running either inside vasco package or as standalone script
try:
    from .roadgraph import RoadGraph
except ImportError:
    from roadgraph import RoadGraph


# ----------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------

OSM_FILE = "/root/osm_ws/src/osm_graph/maps/artgarage.osm"

REFERENCE_LATITUDE = 13.0526649
REFERENCE_LONGITUDE = 77.5402716


# ----------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------

def yaw_from_points(p1, p2):
    return math.atan2(
        p2[1] - p1[1],
        p2[0] - p1[0]
    )


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z),
        1.0 - 2.0 * (q.z * q.z)
    )


def distance(a, b):
    return math.sqrt(
        (a[0] - b[0]) ** 2 +
        (a[1] - b[1]) ** 2
    )


def pose_to_xy(pose):
    return np.array([
        pose.position.x,
        pose.position.y
    ])


def remove_duplicate_points(points, threshold=0.05):
    if len(points) == 0:
        return points

    output = [points[0]]

    for p in points[1:]:
        if distance(output[-1], p) > threshold:
            output.append(p)

    return output


# ----------------------------------------------------------------------
# Visualization class
# ----------------------------------------------------------------------

class VascoPathVisualizer(Node):

    def __init__(self):

        super().__init__("vasco_path_visualizer")

        self.get_logger().info(
            "Starting Vasco path visualizer"
        )

        # --------------------------------------------------------------
        # Load RoadGraph
        # --------------------------------------------------------------

        self.road_graph = RoadGraph(
            OSM_FILE,
            REFERENCE_LATITUDE,
            REFERENCE_LONGITUDE
        )

        self.get_logger().info(
            f"Loaded RoadGraph with {self.road_graph.n} segments"
        )


        # --------------------------------------------------------------
        # State
        # --------------------------------------------------------------

        self.latest_route = None
        self.latest_pose = None
        self.latest_roads = {}

        self.lock = threading.Lock()


        # --------------------------------------------------------------
        # ROS subscriptions
        # --------------------------------------------------------------

        self.route_sub = self.create_subscription(
            Route,
            "/route",
            self.route_callback,
            10
        )

        self.pose_sub = self.create_subscription(
            PoseStamped,
            "/matched_pose",
            self.pose_callback,
            10
        )

        self.roads_sub = self.create_subscription(
            RoadStateArray,
            "/road_states",
            self.roads_callback,
            10
        )


        # --------------------------------------------------------------
        # Matplotlib
        # --------------------------------------------------------------

        plt.ion()

        self.fig, self.ax = plt.subplots(
            figsize=(10, 10)
        )

        self.timer = self.create_timer(
            1.0,
            self.update_plot
        )


    # --------------------------------------------------------------
    # Callbacks
    # --------------------------------------------------------------

    def route_callback(self, msg):

        with self.lock:
            self.latest_route = msg

        self.get_logger().info(
            f"Received route {msg.route_id}, "
            f"{len(msg.segment_ids)} segments"
        )


    def pose_callback(self, msg):

        with self.lock:
            self.latest_pose = msg


    def roads_callback(self, msg):

        roads = {}

        for road in msg.roads:
            roads[road.segment_id] = road

        with self.lock:
            self.latest_roads = roads


    # --------------------------------------------------------------
    # Geometry generation
    # --------------------------------------------------------------

    def get_segment_geometry(self, segment_id):

        """
        Priority:
            1. road_states centreline
            2. RoadGraph fallback
        """

        if segment_id in self.latest_roads:

            road = self.latest_roads[segment_id]

            if (
                len(road.centreline) > 1
            ):

                pts = []

                for pose in road.centreline:
                    pts.append([
                        pose.position.x,
                        pose.position.y
                    ])

                return pts, "road_states"


        # fallback

        p1, p2 = self.road_graph.segment_points(
            segment_id
        )

        return [
            [
                float(p1[0]),
                float(p1[1])
            ],
            [
                float(p2[0]),
                float(p2[1])
            ]
        ], "road_graph"



    def apply_direction(self, points, direction):

        if direction == -1:
            return list(reversed(points))

        return points



    def build_path(self):

        if (
            self.latest_route is None
            or self.latest_pose is None
        ):
            return None


        route = self.latest_route


        path = []

        diagnostics = []


        for sid, direction in zip(
            route.segment_ids,
            route.segment_directions
        ):

            pts, source = self.get_segment_geometry(
                sid
            )

            pts = self.apply_direction(
                pts,
                direction
            )


            diagnostics.append(
                (
                    sid,
                    direction,
                    source,
                    len(pts)
                )
            )


            for p in pts:

                path.append(p)


        path = remove_duplicate_points(
            path
        )


        return path, diagnostics



    # --------------------------------------------------------------
    # Plot
    # --------------------------------------------------------------

    def update_plot(self):

        with self.lock:

            result = self.build_path()

            if result is None:
                return

            path, diagnostics = result

            route = self.latest_route
            pose = self.latest_pose


        self.ax.clear()


        # ----------------------------------------------------------
        # Draw generated path
        # ----------------------------------------------------------

        if len(path) > 1:

            xs = [
                p[0]
                for p in path
            ]

            ys = [
                p[1]
                for p in path
            ]

            self.ax.plot(
                xs,
                ys,
                linewidth=3,
                label="generated path"
            )


            # arrows
            for i in range(
                0,
                len(path)-1,
                max(1, len(path)//20)
            ):

                p1 = path[i]
                p2 = path[i+1]

                self.ax.arrow(
                    p1[0],
                    p1[1],
                    (p2[0]-p1[0])*0.5,
                    (p2[1]-p1[1])*0.5,
                    head_width=1.0,
                    length_includes_head=True
                )


        # ----------------------------------------------------------
        # Current matched pose
        # ----------------------------------------------------------

        current = pose_to_xy(
            pose.pose
        )

        self.ax.scatter(
            current[0],
            current[1],
            s=120,
            marker="*",
            label="matched pose"
        )


        # ----------------------------------------------------------
        # Goal
        # ----------------------------------------------------------

        goal = route.projected_goal.position

        self.ax.scatter(
            goal.x,
            goal.y,
            s=120,
            marker="X",
            label="goal"
        )


        self.ax.axis(
            "equal"
        )

        self.ax.grid(
            True
        )

        self.ax.legend()


        self.ax.set_title(
            f"Vasco Path Preview | route {route.route_id}"
        )


        self.fig.canvas.draw()
        self.fig.canvas.flush_events()


        # diagnostics
        print("\nRoute diagnostics")

        for d in diagnostics:
            print(
                f"segment {d[0]:4d} "
                f"dir {d[1]:2d} "
                f"{d[2]:12s} "
                f"{d[3]} pts"
            )

        print(
            f"Generated path points: {len(path)}"
        )


# ----------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------

def main():

    rclpy.init()

    node = VascoPathVisualizer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
