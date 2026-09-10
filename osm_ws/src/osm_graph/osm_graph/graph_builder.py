#!/usr/bin/env python3

import json
import os

import rclpy
from rclpy.node import Node

from osm_graph.graph_io import (
    average_edge_length,
    average_heading,
    road_type_counts,
    write_legacy_graph,
)


class GraphBuilder(Node):

    def __init__(self):
        super().__init__("graph_builder")

        self.declare_parameter("osm_file", "")
        self.declare_parameter("origin_lat", 0.0)
        self.declare_parameter("origin_lon", 0.0)
        self.declare_parameter("graph_output", "/root/graph.json")
        self.declare_parameter("rebuild_graph", True)

        osm_file = self.get_parameter("osm_file").value
        origin_lat = self.get_parameter("origin_lat").value
        origin_lon = self.get_parameter("origin_lon").value
        graph_output = self.get_parameter("graph_output").value
        rebuild_graph = self.get_parameter("rebuild_graph").value

        if os.path.exists(graph_output) and not rebuild_graph:
            self.get_logger().info(f"Loading existing graph: {graph_output}")
            with open(graph_output) as f:
                graph = json.load(f)
            self.get_logger().info(f"Loaded {len(graph['nodes'])} nodes")
            self.get_logger().info(f"Loaded {len(graph['edges'])} edges")
            return

        self.build_graph(osm_file, origin_lat, origin_lon, graph_output)

    def build_graph(self, osm_file, lat0, lon0, graph_output):
        self.get_logger().info(f"Parsing {osm_file} with shared RoadGraph logic")

        road_graph, graph = write_legacy_graph(
            graph_output,
            osm_file,
            lat0,
            lon0,
        )

        self.get_logger().info(f"Graph saved to {graph_output}")
        self.get_logger().info(f"Average edge length: {average_edge_length(road_graph):.2f}")
        self.get_logger().info(f"Average heading: {average_heading(road_graph):.5f}")
        self.get_logger().info(f"Total nodes: {len(graph['nodes'])}")
        self.get_logger().info(f"Total edges: {len(graph['edges'])}")
        self.get_logger().info(f"RoadGraph segments: {road_graph.n}")
        self.get_logger().info("RoadGraph logic: vasco")
        self.get_logger().info("Road type breakdown:")

        counts = road_type_counts(road_graph)
        for road_type in sorted(counts.keys()):
            self.get_logger().info(f"  {road_type}: {counts[road_type]}")


def main():
    rclpy.init()
    node = GraphBuilder()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
