from shapely.geometry import LineString, Point
import osmnx as ox


class GeometryUtils:

    def get_projection_on_edge(self, edge_coords, point):
        line = LineString([(lon, lat) for lat, lon in edge_coords])
        p = Point(point[1], point[0])
        dist = line.project(p)
        proj_point = line.interpolate(dist)
        return (proj_point.y, proj_point.x)

    def get_nearest_edge_geometry(self, graph, point):
        lat, lon = point
        u, v, key = ox.distance.nearest_edges(graph, lon, lat)
        edge_data = graph.get_edge_data(u, v)[key]

        if "geometry" in edge_data:
            x, y = edge_data["geometry"].xy
            coords = list(zip(y, x))
        else:
            coords = [
                (graph.nodes[u]["y"], graph.nodes[u]["x"]),
                (graph.nodes[v]["y"], graph.nodes[v]["x"])
            ]

        return coords, (u, v, key)