#!/usr/bin/env python3
import math
import networkx as nx
import osmnx as ox
import folium
import numpy as np
from shapely.geometry import LineString, Point


# Test Locations
start_geocode = (13.02676874, 77.54027168) #ORIGIN
# destination_geocode = (13.027928, 77.561960) #Near point right
# destination_geocode = (13.027293, 77.562249) #Near Diagonal before junction
# destination_geocode = (13.026928, 77.561955) #Circle right
# destination_geocode = (13.027040, 77.561834) #Circle  left
# destination_geocode = (13.027456, 77.561349) #Diagonal end left
# destination_geocode = (13.027332, 77.561482) #Diagonal end right
destination_geocode = (13.027855006659426, 77.56184304705235) #Near point left
# destination_geocode = (13.026881375070387, 77.5628275374457)
# destination_geocode = (13.026938483598508, 77.56284271821934)

# start_geocode = (13.027242973672204, 77.56271769138597)
# start_geocode = (13.027192379297494, 77.56268291691941)

# # Test Locations
# destination_geocode = (13.02676874, 77.54027168)
# # start_geocode = (13.027928, 77.561960) #Near point right
# # start_geocode = (13.027293, 77.562249) #Near Diagonal before junction
# # start_geocode = (13.026928, 77.561955) #Circle right
# # start_geocode = (13.027040, 77.561834) #Circle  left
# # start_geocode = (13.027456, 77.561349) #Diagonal end left
# # start_geocode = (13.027332, 77.561482) #Diagonal end right
# start_geocode = (13.027731, 77.561885) #Near point left

graph = ox.graph_from_xml("/home/akarsh/sim_ws/src/diff_bot/baylands_osm/artgarage.osm")


def insert_point_into_edge(graph, u, v, key, proj_latlon):

    # --- Original edge data ---
    edge_data = graph.get_edge_data(u, v)[key]

    # Get or create geometry
    if "geometry" in edge_data:
        line = edge_data["geometry"]
    else:
        line = LineString([
            (graph.nodes[u]["x"], graph.nodes[u]["y"]),
            (graph.nodes[v]["x"], graph.nodes[v]["y"])
        ])

    # Projected point as Shapely Point
    px, py = proj_latlon[1], proj_latlon[0]
    p = Point(px, py)

    print("u: ",u, " , v: ",v, " , key: ",key)

    # --- Manual split of original edge ---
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
            line1, line2 = LineString(first_coords), LineString(second_coords)
            break
        accum += seg_len
    else:
        line1, line2 = line, line

    # Remove original edge
    graph.remove_edge(u, v, key)


    rev_edges = graph.get_edge_data(v, u)

    if rev_edges:
        # Try to match the same key first, fallback to first available
        if key in rev_edges:
            key_rev = key
        else:
            key_rev = list(rev_edges.keys())[0]
        u_rev, v_rev = v, u
    else:
        u_rev = v_rev = key_rev = None

    # Create a new unique node
    new_node = max(graph.nodes) + 1
    graph.add_node(new_node, x=px, y=py)

    # Copy attributes excluding geometry/length
    attrs = {k: v for k, v in edge_data.items() if k not in ["geometry", "length"]}

    # Add split edges for original direction
    graph.add_edge(u, new_node, geometry=line1, length=line1.length, **attrs)
    graph.add_edge(new_node, v, geometry=line2, length=line2.length, **attrs)

    print("u: ",u, " , new_node: ",new_node, " , key: ",key)


    # --- Original edge data ---
    edge_data = graph.get_edge_data(u_rev, v_rev)[key_rev]

    # Get or create geometry
    if "geometry" in edge_data:
        line = edge_data["geometry"]
    else:
        line = LineString([
            (graph.nodes[u_rev]["x"], graph.nodes[u_rev]["y"]),
            (graph.nodes[v_rev]["x"], graph.nodes[v_rev]["y"])
        ])

    # Projected point as Shapely Point
    px, py = proj_latlon[1], proj_latlon[0]
    p = Point(px, py)

    print("u_rev: ",u_rev, " , v_rev: ",v_rev, " , key_rev: ",key_rev)

    # --- Manual split of original edge ---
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
            line1, line2 = LineString(first_coords), LineString(second_coords)
            break
        accum += seg_len
    else:
        line1, line2 = line, line

    # Remove original edge
    graph.remove_edge(u_rev, v_rev, key_rev)


    # Copy attributes excluding geometry/length
    attrs = {k: v for k, v in edge_data.items() if k not in ["geometry", "length"]}

    # Add split edges for original direction
    graph.add_edge(u_rev, new_node, geometry=line1, length=line1.length, **attrs)
    graph.add_edge(new_node, v_rev, geometry=line2, length=line2.length, **attrs)

    print("u_rev: ",u_rev, " , new_node: ",new_node, " , key_rev: ",key_rev)


    return new_node


def get_projection_on_edge(edge_coords, point):
    # edge_coords: list of (lat, lon)
    # point: (lat, lon)

    # Shapely wants coordinates as (lon, lat)
    line = LineString([(lon, lat) for lat, lon in edge_coords])

    # Build Shapely point (lon, lat)
    p = Point(point[1], point[0])

    # Distance along the line where projection lands
    dist = line.project(p)

    # The perpendicular projection on the line
    proj_point = line.interpolate(dist)

    # Return (lat, lon)
    return (proj_point.y, proj_point.x)



def get_nearest_edge_geometry(graph, point):
    # point = (lat, lon)
    lat, lon = point
    print("POINT: lat: ",lat, " , lon: ",lon)


    # nearest_edges expects (x, y) = (lon, lat)
    u, v, key = ox.distance.nearest_edges(graph, lon, lat)

    print("EDGE: u: ",u, " , v: ",v, " , key: ",key)

    edge_data = graph.get_edge_data(u, v)[key]

    if "geometry" in edge_data:
        x, y = edge_data["geometry"].xy
        coords = list(zip(y, x))   # convert to (lat, lon)
    else:
        # fallback to straight line edge
        coords = [
            (graph.nodes[u]["y"], graph.nodes[u]["x"]),
            (graph.nodes[v]["y"], graph.nodes[v]["x"])
        ]

    # Return both the coordinates and the edge identifiers
    
    return coords, (u, v, key)




def compute_path(start_loc_node, destination_loc_node):

    # Find nearest OSM nodes
    # origin_node = ox.distance.nearest_nodes(graph, start_loc[1], start_loc[0])
    # destination_node = ox.distance.nearest_nodes(graph, destination_loc[1], destination_loc[0])

    # Compute shortest path
    route = nx.shortest_path(
        graph, start_loc_node, destination_loc_node,
        weight='length', method='dijkstra'
    )

    route_length_meters = nx.shortest_path_length(graph, start_loc_node, destination_loc_node, weight ='length', method = 'dijkstra')
    print("Route Distance: ",route_length_meters, " meters")

    # Extract coordinates for route visualization
    route_edges = list(zip(route[:-1], route[1:]))
    path_coords = []

    for u, v in route_edges:
        data = min(
            graph.get_edge_data(u, v).values(),
            key=lambda x: x.get("length", np.inf)
        )

        if "geometry" in data:
            x, y = data["geometry"].xy
            coords = list(zip(x, y))
        else:
            coords = [
                (graph.nodes[u]["x"], graph.nodes[u]["y"]),
                (graph.nodes[v]["x"], graph.nodes[v]["y"])
            ]

        if path_coords and path_coords[-1] == coords[0]:
            coords = coords[1:]
        path_coords.extend(coords)

    ll_path = [(lat, lon) for lon, lat in path_coords]


    return route, ll_path


def save_plot_html(ll_path, filename="route_map_test5.html"):
    # Plot and save map
    m = folium.Map(location=start_geocode, zoom_start=17)
    folium.PolyLine(ll_path, color='blue', weight=4).add_to(m)
    folium.Marker(start_geocode, popup="Start", icon=folium.Icon(color='green')).add_to(m)
    folium.Marker(destination_geocode, popup="End", icon=folium.Icon(color='red')).add_to(m)
    m.save(filename)
    print("Saved route as: ", filename)



start_nearest_edge_coords, (u, v, key) = get_nearest_edge_geometry(graph, start_geocode)
start_proj_latlon = get_projection_on_edge(start_nearest_edge_coords, start_geocode)
start_node = insert_point_into_edge(graph, u, v, key, start_proj_latlon)


destination_nearest_edge_coords, (u, v, key) = get_nearest_edge_geometry(graph, destination_geocode)
destination_proj_latlon = get_projection_on_edge(destination_nearest_edge_coords, destination_geocode)
destination_node = insert_point_into_edge(graph, u, v, key, destination_proj_latlon)

route, latlon_path = compute_path(start_node, destination_node)

ox.plot_graph_route(graph, route)

save_plot_html(latlon_path)
