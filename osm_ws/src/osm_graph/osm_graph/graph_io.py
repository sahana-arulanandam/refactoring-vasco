#!/usr/bin/env python3

import json
import math
from collections import Counter
from typing import Dict, Tuple

import numpy as np

from osm_graph.roadgraph import RoadGraph


def edge_to_dict(road_graph: RoadGraph, segment_id: int) -> dict:
    p1, p2 = road_graph.segment_points(segment_id)
    return {
        "id": segment_id,
        "from": f"s{segment_id}_a",
        "to": f"s{segment_id}_b",
        "distance": road_graph.segment_length(segment_id),
        "heading": road_graph.heading(segment_id),
        "road_type": road_graph.road_type(segment_id),
        "road_name": road_graph.road_name(segment_id),
        "geometry": [
            [float(p1[0]), float(p1[1])],
            [float(p2[0]), float(p2[1])],
        ],
        "oneway": False,
    }


def road_graph_to_legacy_json(
    road_graph: RoadGraph,
    osm_file: str,
    origin_lat: float,
    origin_lon: float,
) -> dict:
    nodes: Dict[str, dict] = {}
    edges = []

    for segment_id in range(road_graph.n):
        edge = edge_to_dict(road_graph, segment_id)
        nodes[edge["from"]] = {
            "x": edge["geometry"][0][0],
            "y": edge["geometry"][0][1],
        }
        nodes[edge["to"]] = {
            "x": edge["geometry"][1][0],
            "y": edge["geometry"][1][1],
        }
        edges.append(edge)

    return {
        "metadata": {
            "origin_lat": origin_lat,
            "origin_lon": origin_lon,
            "osm_file": osm_file,
            "roadgraph_logic": "vasco",
            "max_segment_length_m": 25.0,
            "adjacency_radius_m": 1.5,
        },
        "nodes": nodes,
        "edges": edges,
    }


def write_legacy_graph(
    graph_output: str,
    osm_file: str,
    origin_lat: float,
    origin_lon: float,
) -> Tuple[RoadGraph, dict]:
    road_graph = RoadGraph(osm_file, origin_lat, origin_lon)
    data = road_graph_to_legacy_json(
        road_graph,
        osm_file,
        origin_lat,
        origin_lon,
    )
    with open(graph_output, "w") as f:
        json.dump(data, f, indent=2)
    return road_graph, data


def load_legacy_graph(graph_file: str) -> dict:
    with open(graph_file, "r") as f:
        return json.load(f)


def load_road_graph_from_legacy(graph_file: str) -> RoadGraph:
    data = load_legacy_graph(graph_file)
    metadata = data.get("metadata", {})
    osm_file = metadata.get("osm_file")
    origin_lat = metadata.get("origin_lat")
    origin_lon = metadata.get("origin_lon")

    if not osm_file or origin_lat is None or origin_lon is None:
        raise ValueError(
            f"{graph_file} does not contain RoadGraph source metadata; "
            "rebuild it with graph_builder."
        )

    return RoadGraph(osm_file, float(origin_lat), float(origin_lon))


def nearest_segment_projection(
    road_graph: RoadGraph,
    x: float,
    y: float,
    candidate_count: int = 20,
) -> Tuple[float, float, dict, float]:
    position = np.array([x, y], dtype=np.float64)
    candidate_ids = road_graph.query(position, candidate_count)

    if len(candidate_ids) == 0:
        raise RuntimeError("No road segments available for projection")

    best_segment_id = None
    best_projection = None
    best_distance = float("inf")

    for segment_id in candidate_ids:
        segment_id = int(segment_id)
        projection = road_graph.proj_point(position, segment_id)
        distance = float(np.linalg.norm(position - projection))
        if distance < best_distance:
            best_segment_id = segment_id
            best_projection = projection
            best_distance = distance

    edge = edge_to_dict(road_graph, best_segment_id)
    return (
        float(best_projection[0]),
        float(best_projection[1]),
        edge,
        best_distance,
    )


def road_type_counts(road_graph: RoadGraph) -> Counter:
    return Counter(road_graph.road_types)


def average_edge_length(road_graph: RoadGraph) -> float:
    if road_graph.n == 0:
        return 0.0
    return sum(road_graph.segment_length(i) for i in range(road_graph.n)) / road_graph.n


def average_heading(road_graph: RoadGraph) -> float:
    if road_graph.n == 0:
        return 0.0
    return math.fsum(road_graph.heading(i) for i in range(road_graph.n)) / road_graph.n
