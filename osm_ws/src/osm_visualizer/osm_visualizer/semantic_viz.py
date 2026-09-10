#!/usr/bin/env python3
"""
semantic_viz.py

Layers:
/osm_roads           Marker
/osm_buildings       Marker
/osm_landuse         Marker
/osm_intersections   Marker
/osm_graph_candidates Marker

/osm_labels          MarkerArray
/osm_amenities       MarkerArray
/osm_entrances       MarkerArray
"""

import math
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

EARTH_RADIUS = 6378137.0


def ll_to_xy(lat, lon, lat0, lon0):
    dlat = math.radians(lat - lat0)
    dlon = math.radians(lon - lon0)
    x = dlon * EARTH_RADIUS * math.cos(math.radians(lat0))
    y = dlat * EARTH_RADIUS
    return x, y


class SemanticViz(Node):

    def __init__(self):
        super().__init__("semantic_viz")

        self.declare_parameter("osm_file", "")
        self.declare_parameter("origin_lat", 0.0)
        self.declare_parameter("origin_lon", 0.0)

        osm_file = self.get_parameter("osm_file").value
        lat0 = self.get_parameter("origin_lat").value
        lon0 = self.get_parameter("origin_lon").value

        self.pubs = {
            "roads": self.create_publisher(Marker, "/osm_roads", 10),
            "buildings": self.create_publisher(Marker, "/osm_buildings", 10),
            "landuse": self.create_publisher(Marker, "/osm_landuse", 10),
            "intersections": self.create_publisher(Marker, "/osm_intersections", 10),
            "graph": self.create_publisher(Marker, "/osm_graph_candidates", 10),
            "labels": self.create_publisher(MarkerArray, "/osm_labels", 10),
            "amenities": self.create_publisher(MarkerArray, "/osm_amenities", 10),
            "entrances": self.create_publisher(MarkerArray, "/osm_entrances", 10),
        }
        
        self.pub = self.create_publisher(
            MarkerArray,
            "/osm_amenity_labels",
            10
        )
        
        self.markers = self.load_labels(
            osm_file,
            lat0,
            lon0
        )
        
        self.timer = self.create_timer(
            1.0,
            self.publish_labels
        )

        self.data = self.load_map(osm_file, lat0, lon0)
        self.timer = self.create_timer(1.0, self.publish_all)
        
    def publish_labels(self):

        stamp = self.get_clock().now().to_msg()

        for marker in self.markers.markers:
            marker.header.stamp = stamp

        self.pub.publish(self.markers)

    def load_labels(
        self,
        osm_file,
        lat0,
        lon0
    ):

        root = ET.parse(osm_file).getroot()

        markers = MarkerArray()

        label_id = 0

        for node in root.findall("node"):

            tags = {
                t.get("k"): t.get("v")
                for t in node.findall("tag")
            }

            if "amenity" not in tags:
                continue

            if "name" not in tags:
                continue

            x, y = ll_to_xy(
                float(node.get("lat")),
                float(node.get("lon")),
                lat0,
                lon0
            )

            marker = Marker()

            marker.header.frame_id = "map"

            marker.ns = "amenity_labels"

            marker.id = label_id

            marker.type = Marker.TEXT_VIEW_FACING

            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 8.0

            marker.pose.orientation.w = 1.0

            marker.scale.z = 5.0

            marker.color.r = 1.0
            marker.color.g = 0.8
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.text = tags["name"]

            markers.markers.append(marker)

            label_id += 1

        self.get_logger().info(
            f"Loaded {label_id} amenity labels"
        )

        return markers    

    def make_line_marker(self, ns, r, g, b, width):
        m = Marker()
        m.header.frame_id = "map"
        m.ns = ns
        m.id = 0
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = 1.0
        return m

    def publish_all(self):
        stamp = self.get_clock().now().to_msg()

        for k, v in self.data.items():
            if isinstance(v, Marker):
                v.header.stamp = stamp
            else:
                for m in v.markers:
                    m.header.stamp = stamp

        self.pubs["roads"].publish(self.data["roads"])
        self.pubs["buildings"].publish(self.data["buildings"])
        self.pubs["landuse"].publish(self.data["landuse"])
        self.pubs["intersections"].publish(self.data["intersections"])
        self.pubs["graph"].publish(self.data["graph"])
        self.pubs["labels"].publish(self.data["labels"])
        self.pubs["amenities"].publish(self.data["amenities"])
        self.pubs["entrances"].publish(self.data["entrances"])

    def load_map(self, osm_file, lat0, lon0):
        root = ET.parse(osm_file).getroot()

        nodes = {}
        for n in root.findall("node"):
            nid = int(n.get("id"))
            nodes[nid] = ll_to_xy(
                float(n.get("lat")),
                float(n.get("lon")),
                lat0,
                lon0,
            )

        roads = self.make_line_marker("roads", 1.0, 1.0, 0.0, 0.5)
        buildings = self.make_line_marker("buildings", 0.0, 0.5, 1.0, 0.2)
        landuse = self.make_line_marker("landuse", 0.0, 1.0, 0.0, 0.3)

        intersections = Marker()
        intersections.header.frame_id = "map"
        intersections.ns = "intersections"
        intersections.id = 0
        intersections.type = Marker.POINTS
        intersections.scale.x = 2.0
        intersections.scale.y = 2.0
        intersections.color.r = 1.0
        intersections.color.a = 1.0

        graph = Marker()
        graph.header.frame_id = "map"
        graph.ns = "graph_candidates"
        graph.id = 0
        graph.type = Marker.POINTS
        graph.scale.x = 3.0
        graph.scale.y = 3.0
        graph.color.b = 1.0
        graph.color.a = 1.0

        labels = MarkerArray()
        amenities = MarkerArray()
        entrances = MarkerArray()

        degree = {}

        traversable = {
            "footway","path","pedestrian","service","track",
            "residential","tertiary","secondary","steps"
        }

        label_id = 0
        amenity_id = 0
        entrance_id = 0

        for way in root.findall("way"):
            tags = {t.get("k"): t.get("v") for t in way.findall("tag")}
            refs = [int(nd.get("ref")) for nd in way.findall("nd")]

            if tags.get("highway") in traversable:
                for i in range(len(refs)-1):
                    a,b = refs[i], refs[i+1]
                    if a in nodes and b in nodes:
                        x1,y1 = nodes[a]
                        x2,y2 = nodes[b]
                        roads.points += [Point(x=x1,y=y1,z=0.0), Point(x=x2,y=y2,z=0.0)]
                        degree[a] = degree.get(a,0)+1
                        degree[b] = degree.get(b,0)+1

            if "building" in tags or "landuse" in tags:
                target = buildings if "building" in tags else landuse
                for i in range(len(refs)):
                    a = refs[i]
                    b = refs[(i+1) % len(refs)]
                    if a in nodes and b in nodes:
                        x1,y1 = nodes[a]
                        x2,y2 = nodes[b]
                        target.points += [Point(x=x1,y=y1,z=0.0), Point(x=x2,y=y2,z=0.0)]

            if "name" in tags:
                pts = [nodes[r] for r in refs if r in nodes]
                if pts:
                    mx = sum(p[0] for p in pts)/len(pts)
                    my = sum(p[1] for p in pts)/len(pts)
                    m = Marker()
                    m.header.frame_id = "map"
                    m.ns = "labels"
                    m.id = label_id
                    label_id += 1
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.x = mx
                    m.pose.position.y = my
                    m.pose.position.z = 4.0
                    m.pose.orientation.w = 1.0
                    m.scale.z = 8.0
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                    m.text = tags["name"]
                    labels.markers.append(m)

        for node in root.findall("node"):
            tags = {t.get("k"): t.get("v") for t in node.findall("tag")}
            nid = int(node.get("id"))
            if nid not in nodes:
                continue
            x,y = nodes[nid]

            if "amenity" in tags:
                m = Marker()
                m.header.frame_id = "map"
                m.ns = "amenity"
                m.id = amenity_id
                amenity_id += 1
                m.type = Marker.SPHERE
                m.pose.position.x = x
                m.pose.position.y = y
                m.scale.x = m.scale.y = m.scale.z = 3.0
                m.color.r = 1.0
                m.color.g = 0.5
                m.color.a = 1.0
                amenities.markers.append(m)

            if "entrance" in tags:
                m = Marker()
                m.header.frame_id = "map"
                m.ns = "entrance"
                m.id = entrance_id
                entrance_id += 1
                m.type = Marker.SPHERE
                m.pose.position.x = x
                m.pose.position.y = y
                m.scale.x = m.scale.y = m.scale.z = 4.0
                m.color.g = 1.0
                m.color.a = 1.0
                entrances.markers.append(m)

        for nid, d in degree.items():
            if nid not in nodes:
                continue
            x,y = nodes[nid]

            if d >= 3:
                intersections.points.append(Point(x=x,y=y,z=0.5))
                graph.points.append(Point(x=x,y=y,z=1.0))

            elif d == 1:
                graph.points.append(Point(x=x,y=y,z=1.0))
                

        return {
            "roads": roads,
            "buildings": buildings,
            "landuse": landuse,
            "intersections": intersections,
            "graph": graph,
            "labels": labels,
            "amenities": amenities,
            "entrances": entrances,
        }


def main():
    rclpy.init()
    node = SemanticViz()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
