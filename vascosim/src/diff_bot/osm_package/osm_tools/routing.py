import networkx as nx
import numpy as np
from shapely.geometry import LineString, Point
import osmnx as ox
import math


class OSMRouter:

    def __init__(self, graph):
        self.graph = graph

    def insert_point_into_edge(self, u, v, key, proj_latlon):

        graph = self.graph
        graph_copy = graph
        edge_data = graph.get_edge_data(u, v)[key]

        if "geometry" in edge_data:
            line = edge_data["geometry"]
        else:
            line = LineString([
                (graph.nodes[u]["x"], graph.nodes[u]["y"]),
                (graph.nodes[v]["x"], graph.nodes[v]["y"])
            ])

        px, py = proj_latlon[1], proj_latlon[0]
        p = Point(px, py)

        dist = line.project(p)
        coords = list(line.coords)
        accum = 0
        for i in range(len(coords) - 1):
            seg = LineString([coords[i], coords[i+1]])
            seg_len = seg.length
            if accum + seg_len >= dist:
                split_point = line.interpolate(dist)
                first_coords = coords[:i+1] + [(split_point.x, split_point.y)]
                second_coords = [(split_point.x, split_point.y)] + coords[i+1:]
                line1 = LineString(first_coords)
                line2 = LineString(second_coords)
                break
            accum += seg_len
        else:
            line1, line2 = line, line

        graph.remove_edge(u, v, key)

        # u_rev, v_rev, key_rev = ox.distance.nearest_edges(graph, px, py)

        rev_edges = graph.get_edge_data(v, u)

        if rev_edges:
            key_rev = list(rev_edges.keys())[0]
            u_rev, v_rev = v, u
        else:
            u_rev = v_rev = key_rev = None

        # if rev_edges:
        #     # Try to match the same key first, fallback to first available
        #     if key in rev_edges:
        #         key_rev = key
        #     else:
        #         key_rev = list(rev_edges.keys())[0]
        #     u_rev, v_rev = v, u
        # else:
        #     u_rev = v_rev = key_rev = None

        new_node = max(graph.nodes) + 1
        graph.add_node(new_node, x=px, y=py)

        attrs = {k: v for k, v in edge_data.items()
                 if k not in ["geometry", "length"]}
        
        length1 = self.approximate_length_meters(line1)
        length2 = self.approximate_length_meters(line2)

        graph.add_edge(u, new_node, geometry=line1, length=length1, **attrs)
        graph.add_edge(new_node, v, geometry=line2, length=length2, **attrs)


        edge_data = graph.get_edge_data(u_rev, v_rev)[key_rev]

        if "geometry" in edge_data:
            line = edge_data["geometry"]
        else:
            line = LineString([
                (graph.nodes[u_rev]["x"], graph.nodes[u_rev]["y"]),
                (graph.nodes[v_rev]["x"], graph.nodes[v_rev]["y"])
            ])


        dist = line.project(p)
        coords = list(line.coords)
        accum = 0
        for i in range(len(coords) - 1):
            seg = LineString([coords[i], coords[i+1]])
            seg_len = seg.length
            if accum + seg_len >= dist:
                split_point = line.interpolate(dist)
                first_coords = coords[:i+1] + [(split_point.x, split_point.y)]
                second_coords = [(split_point.x, split_point.y)] + coords[i+1:]
                line1 = LineString(first_coords)
                line2 = LineString(second_coords)
                break
            accum += seg_len
        else:
            line1, line2 = line, line

        graph.remove_edge(u_rev, v_rev, key_rev)

        attrs = {k: v for k, v in edge_data.items()
                 if k not in ["geometry", "length"]}
        
        length1 = self.approximate_length_meters(line1)
        length2 = self.approximate_length_meters(line2)

        graph.add_edge(u_rev, new_node, geometry=line1, length=length1, **attrs)
        graph.add_edge(new_node, v_rev, geometry=line2, length=length2, **attrs)

        graph = graph_copy

        return new_node

    def compute_path(self, start_node, destination_node):

        route = nx.shortest_path(
            self.graph,
            start_node,
            destination_node,
            weight='length',
            method='dijkstra'
        )

        route_length_meters = nx.shortest_path_length(
            self.graph,
            start_node,
            destination_node,
            weight='length',
            method='dijkstra'
        )
        route_length_meters = float(f"{route_length_meters:.2f}")


        route_edges = list(zip(route[:-1], route[1:]))
        path_coords = []

        for u, v in route_edges:
            data = min(
                self.graph.get_edge_data(u, v).values(),
                key=lambda x: x.get("length", np.inf)
            )

            if "geometry" in data:
                x, y = data["geometry"].xy
                coords = list(zip(x, y))
            else:
                coords = [
                    (self.graph.nodes[u]["x"], self.graph.nodes[u]["y"]),
                    (self.graph.nodes[v]["x"], self.graph.nodes[v]["y"])
                ]

            if path_coords and path_coords[-1] == coords[0]:
                coords = coords[1:]

            path_coords.extend(coords)

        ll_path = [(lat, lon) for lon, lat in path_coords]

        return ll_path, route_length_meters
    
    def approximate_length_meters(self, line):
        coords = list(line.coords)
        total = 0
        for (x1, y1), (x2, y2) in zip(coords, coords[1:]):
            # x = lon, y = lat
            dlat = (y2 - y1) * 111132
            dlon = (x2 - x1) * 111320 * math.cos(math.radians((y1 + y2) / 2))
            total += math.sqrt(dlat*dlat + dlon*dlon)
        return total