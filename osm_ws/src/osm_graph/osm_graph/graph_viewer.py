#!/usr/bin/env python3

import json

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


class GraphViewer(Node):

    def __init__(self):

        super().__init__("graph_viewer")

        self.declare_parameter(
            "graph_file",
            "/root/graph.json"
        )

        graph_file = self.get_parameter(
            "graph_file"
        ).value

        with open(graph_file, "r") as f:
            self.graph = json.load(f)

        self.node_pub = self.create_publisher(
            Marker,
            "/graph_nodes",
            10
        )

        self.edge_pub = self.create_publisher(
            Marker,
            "/graph_edges",
            10
        )

        self.node_marker = self.build_nodes()
        self.edge_marker = self.build_edges()

        self.timer = self.create_timer(
            1.0,
            self.publish_graph
        )

        self.get_logger().info(
            f"Loaded graph: "
            f"{len(self.graph['nodes'])} nodes, "
            f"{len(self.graph['edges'])} edges"
        )

    def build_nodes(self):

        marker = Marker()

        marker.header.frame_id = "map"

        marker.ns = "graph_nodes"

        marker.id = 0

        marker.type = Marker.POINTS

        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 2.0
        marker.scale.y = 2.0

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        for node_id, node in self.graph["nodes"].items():

            marker.points.append(
                Point(
                    x=float(node["x"]),
                    y=float(node["y"]),
                    z=1.0
                )
            )

        return marker

    def build_edges(self):

        marker = Marker()

        marker.header.frame_id = "map"

        marker.ns = "graph_edges"

        marker.id = 0

        marker.type = Marker.LINE_LIST

        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.5

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        nodes = self.graph["nodes"]

        for edge in self.graph["edges"]:

            a = str(edge["from"])
            b = str(edge["to"])

            if a not in nodes:
                continue

            if b not in nodes:
                continue

            marker.points.append(
                Point(
                    x=float(nodes[a]["x"]),
                    y=float(nodes[a]["y"]),
                    z=0.5
                )
            )

            marker.points.append(
                Point(
                    x=float(nodes[b]["x"]),
                    y=float(nodes[b]["y"]),
                    z=0.5
                )
            )

        return marker

    def publish_graph(self):

        stamp = self.get_clock().now().to_msg()

        self.node_marker.header.stamp = stamp
        self.edge_marker.header.stamp = stamp

        self.node_pub.publish(
            self.node_marker
        )

        self.edge_pub.publish(
            self.edge_marker
        )


def main():

    rclpy.init()

    node = GraphViewer()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
