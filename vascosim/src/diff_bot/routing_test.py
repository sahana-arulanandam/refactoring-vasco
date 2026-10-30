#!/usr/bin/env python3

from osm_tools.graph import GraphLoader
from osm_tools.geometry import GeometryUtils
from osm_tools.routing import OSMRouter
from osm_tools.visualization import RouteVisualizer


# Test Locations
# start_geocode = (13.027821299318333, 77.5634090150903)
# destination_geocode = (13.028306907305888, 77.56062770547595)

# Reverse Test Locations
start_geocode = (13.028306907305888, 77.56062770547595)
destination_geocode = (13.027821299318333, 77.5634090150903)


# Load graph
graph_loader = GraphLoader()
graph = graph_loader.load_from_xml("baylands_osm/artgarage.osm")

# Initialize helpers
geometry = GeometryUtils()
router = OSMRouter(graph)
visualizer = RouteVisualizer()


# ---- Start Node ----
start_nearest_edge_coords, (u, v, key) = geometry.get_nearest_edge_geometry(graph, start_geocode)
start_proj_latlon = geometry.get_projection_on_edge(start_nearest_edge_coords, start_geocode)
start_node = router.insert_point_into_edge(u, v, key, start_proj_latlon)


# ---- Destination Node ----
destination_nearest_edge_coords, (u, v, key) = geometry.get_nearest_edge_geometry(graph, destination_geocode)
destination_proj_latlon = geometry.get_projection_on_edge(destination_nearest_edge_coords, destination_geocode)
destination_node = router.insert_point_into_edge(u, v, key, destination_proj_latlon)


# ---- Compute Path ----
latlon_path = router.compute_path(start_node, destination_node)


# ---- Save HTML ----
visualizer.save_plot_html(
    latlon_path,
    start_geocode,
    destination_geocode,
    filename="route_map_test5.html"
)