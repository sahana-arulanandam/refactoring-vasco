#!/usr/bin/env python3
"""
osm_context.py

Vasco - Node 2

Represents the expected local road network around the robot using OSM data.

This node does NOT perform localization. It trusts the map matcher's
`/matched_segment_id` completely and expands outward from it through
`RoadGraph.neighbors()` to determine which roads should be visible around the
robot right now. No KDTree search is ever used to find the current road here
-- that problem is already solved upstream by the map matching node.

Pipeline (every timer tick):

    matched_segment_id
        -> breadth-first graph traversal (RoadGraph.neighbors / segment_length)
        -> LocalNetwork (segments + intersections)
        -> RViz markers (built from the LocalNetwork, never during traversal)

Publishes
---------
/osm_current_segment    Marker       - green, current matched segment only
/osm_expected_network    MarkerArray  - blue, every segment reached by BFS
/osm_intersections       MarkerArray  - orange spheres, one per junction segment
/osm_context_text        Marker       - small white status text

Subscribes
----------
/matched_pose                 geometry_msgs/PoseStamped  (display / TF only)
/matched_segment_id            std_msgs/Int32              (BFS start point)
/matched_segment_confidence    std_msgs/Float32             (display only)
/matched_segment_changed       std_msgs/Bool                (display only)
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np
import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
from std_msgs.msg import Int32MultiArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Point, PointStamped, PoseStamped
from std_msgs.msg import Bool, Float32, Int32
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
    TransformListener,
)

# Importing tf2_geometry_msgs registers PointStamped (and friends) with
# tf2_ros so that do_transform_point works correctly. This replaces all
# hand-rolled yaw/rotation math with the same transform machinery RViz
# itself relies on -- no manual coordinate math anywhere below.
import tf2_geometry_msgs  # noqa: F401
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker, MarkerArray

# Structured (non-visualization) output for downstream nodes -- currently
# consumed by road_association.py. Published straight from RoadGraph/BFS
# results in the 'map' frame, with NO tf transform and NO visualization-radius
# clipping applied, since consumers may need geometry farther out than
# maximum_visualization_distance and will do their own frame conversion.
from vasco_msgs.msg import LocalNetwork as LocalNetworkMsg
from vasco_msgs.msg import RoadSegment as RoadSegmentMsg

try:
    from .roadgraph import RoadGraph
except (
    ImportError
):  # allow running as a standalone script, not just as a package module
    from roadgraph import RoadGraph


# ── intermediate data structure ───────────────────────────────────────────────
# Populated during BFS traversal. Converted to markers only after traversal is
# complete. This is intentionally visualization-agnostic so that a future
# association.py node can consume it directly.


@dataclass
class LocalNetwork:
    current_segment: int
    segments: List[int] = field(default_factory=list)  # every segment id reached by BFS
    intersections: List[int] = field(
        default_factory=list
    )  # segment ids with >=3 neighbours


class OsmContextNode(Node):

    def __init__(self):
        super().__init__("osm_context_node")

        self.declare_parameter("osm_file", "")
        self.declare_parameter("reference_latitude", 13.0267685)
        self.declare_parameter("reference_longitude", 77.5627031)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("local_network_distance", 80.0)
        self.declare_parameter("output_frame", "base_link")
        self.declare_parameter("segment_width", 0.35)
        self.declare_parameter("intersection_radius", 0.6)
        self.declare_parameter("text_size", 0.5)
        self.declare_parameter("marker_lifetime", 0.3)
        self.declare_parameter("maximum_visualization_distance", 15.0)

        osm_file = self.get_parameter("osm_file").value
        ref_lat = float(self.get_parameter("reference_latitude").value)
        ref_lon = float(self.get_parameter("reference_longitude").value)
        self._publish_rate = float(self.get_parameter("publish_rate").value)
        self._local_network_distance = float(
            self.get_parameter("local_network_distance").value
        )
        self._output_frame = str(self.get_parameter("output_frame").value)
        # Independent of BFS: only segments (or clipped portions of segments)
        # within this radius of the robot, in output_frame, are published.
        # This keeps the overlay sized to the local costmap footprint even
        # though BFS may have discovered roads much farther away.
        self._max_viz_distance = float(
            self.get_parameter("maximum_visualization_distance").value
        )
        self._segment_width = float(self.get_parameter("segment_width").value)
        self._intersection_radius = float(
            self.get_parameter("intersection_radius").value
        )
        self._text_size = float(self.get_parameter("text_size").value)
        self._marker_lifetime_s = float(self.get_parameter("marker_lifetime").value)

        if not osm_file:
            raise RuntimeError("Parameter 'osm_file' is required and was not set.")

        # ── Load RoadGraph exactly once ──────────────────────────────────────
        self._graph = RoadGraph(osm_file, ref_lat, ref_lon)
        self.get_logger().info(
            f"RoadGraph loaded: {self._graph.n} segments from {osm_file}"
        )

        # --- NEW: static junction topology, published once (latched) ---
        # QoS transient_local means a late subscriber (e.g. road_association_v1
        # starting up after this node) still receives the single message this
        # node already sent, instead of missing it.
        topology_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._pub_segment_topology = self.create_publisher(
            Int32MultiArray, "/osm_segment_topology", topology_qos
        )
        self._publish_junction_topology()

        # ── Latest subscribed state (display-only unless noted) ─────────────
        self._matched_pose: Optional[PoseStamped] = None
        self._matched_segment_id: Optional[int] = None  # BFS start point
        self._confidence: float = 0.0
        self._changed: bool = False

        self.create_subscription(PoseStamped, "/matched_pose", self._on_pose, 10)
        self.create_subscription(Int32, "/matched_segment_id", self._on_segment_id, 10)
        self.create_subscription(
            Float32, "/matched_segment_confidence", self._on_confidence, 10
        )
        self.create_subscription(Bool, "/matched_segment_changed", self._on_changed, 10)

        # ── TF2 (map -> output_frame, applied only to markers) ───────────────
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ── Publishers ────────────────────────────────────────────────────────
        self._pub_current_segment = self.create_publisher(
            Marker, "/osm_current_segment", 1
        )
        self._pub_expected_network = self.create_publisher(
            MarkerArray, "/osm_expected_network", 1
        )
        self._pub_intersections = self.create_publisher(
            MarkerArray, "/osm_intersections", 1
        )
        self._pub_text = self.create_publisher(Marker, "/osm_context_text", 1)
        # Structured data output, consumed by road_association.py (and any
        # future planning node). Not a visualization topic.
        self._pub_local_network = self.create_publisher(
            LocalNetworkMsg, "/osm_local_network", 1
        )

        # ── Stable marker-id bookkeeping (avoid flicker, delete stale ids) ───
        self._prev_network_ids: set = set()
        self._prev_intersection_ids: set = set()

        # ── Timer ─────────────────────────────────────────────────────────────
        period = 1.0 / max(self._publish_rate, 0.1)
        self._timer = self.create_timer(period, self._on_timer)

    # ── subscription callbacks ───────────────────────────────────────────────

    def _on_pose(self, msg: PoseStamped):
        self._matched_pose = msg

    def _on_segment_id(self, msg: Int32):
        self._matched_segment_id = int(msg.data)

    def _on_confidence(self, msg: Float32):
        self._confidence = float(msg.data)

    def _on_changed(self, msg: Bool):
        self._changed = bool(msg.data)

    # ── BFS traversal -> LocalNetwork ────────────────────────────────────────

    def _build_local_network(self, start_segment_id: int) -> LocalNetwork:
        """
        Breadth-first expansion from the current matched segment.

        Stopping condition is accumulated road distance (segment_length()),
        never Euclidean radius. No KDTree search is used here -- the starting
        segment is already known from the map matcher.
        """
        graph = self._graph
        max_dist = self._local_network_distance

        visited = {start_segment_id}
        segments: List[int] = []
        intersections: List[int] = []
        queue = deque([(start_segment_id, 0.0)])

        while queue:
            seg_id, dist_so_far = queue.popleft()
            segments.append(seg_id)

            neighbor_ids = graph.neighbors(seg_id)
            if len(neighbor_ids) >= 3:
                intersections.append(seg_id)

            new_dist = dist_so_far + graph.segment_length(seg_id)
            if new_dist > max_dist:
                continue  # accumulated distance exceeded -- stop expanding this branch

            for nid in neighbor_ids:
                if nid not in visited:
                    visited.add(nid)
                    queue.append((nid, new_dist))

        return LocalNetwork(
            current_segment=start_segment_id,
            segments=segments,
            intersections=intersections,
        )

    # ── coordinate transform helpers (map -> output_frame, markers only) ────
    # These rely entirely on tf2's own transform machinery (do_transform_point)
    # instead of any hand-rolled rotation/translation math. RoadGraph itself
    # never leaves the 'map' frame -- only points destined for markers are
    # transformed, immediately before publishing.

    def _transform_xy(self, xy: np.ndarray, transform) -> np.ndarray:
        ps = PointStamped()
        ps.header = transform.header
        ps.point.x = float(xy[0])
        ps.point.y = float(xy[1])
        ps.point.z = 0.0
        transformed = do_transform_point(ps, transform)
        return np.array([transformed.point.x, transformed.point.y])

    @staticmethod
    def _to_point(xy: np.ndarray) -> Point:
        p = Point()
        p.x = float(xy[0])
        p.y = float(xy[1])
        p.z = 0.0
        return p

    # ── visualization-radius clipping (independent of BFS) ───────────────────
    # BFS may discover roads far beyond the local costmap. These helpers work
    # entirely in already-transformed (output_frame) coordinates, where the
    # robot sits at the origin, so "distance from the robot" is just the
    # vector norm.

    @staticmethod
    def _clip_to_radius(
        p_in: np.ndarray, p_out: np.ndarray, radius: float
    ) -> np.ndarray:
        """
        Return the point where the segment from p_in (inside the radius) to
        p_out (outside the radius) crosses the boundary circle of the given
        radius, centred at the origin. Used to clip a segment at the
        visualization boundary instead of dropping it entirely.
        """
        d = p_out - p_in
        dd = float(np.dot(d, d))
        if dd < 1e-12:
            return p_in.copy()
        e = float(np.dot(p_in, d))
        f = float(np.dot(p_in, p_in) - radius * radius)
        disc = max(e * e - dd * f, 0.0)
        t = (-e + np.sqrt(disc)) / dd
        t = float(np.clip(t, 0.0, 1.0))
        return p_in + t * d

    def _clip_segment_to_viz_radius(self, tp1: np.ndarray, tp2: np.ndarray):
        """
        Given two already-transformed (output_frame) segment endpoints,
        return the (possibly clipped) endpoints to publish, or None if the
        entire segment lies outside maximum_visualization_distance.
        """
        radius = self._max_viz_distance
        d1 = float(np.linalg.norm(tp1))
        d2 = float(np.linalg.norm(tp2))
        inside1 = d1 <= radius
        inside2 = d2 <= radius

        if not inside1 and not inside2:
            return None
        if inside1 and inside2:
            return tp1, tp2
        if inside1:  # tp2 is outside -- clip it to the boundary
            return tp1, self._clip_to_radius(tp1, tp2, radius)
        return self._clip_to_radius(tp2, tp1, radius), tp2  # tp1 outside

    def _junction_point(self, seg_id: int) -> np.ndarray:
        """
        Best-effort junction location for an intersection segment: whichever
        endpoint (p1 or p2) of seg_id sits closest to one of its neighbours'
        endpoints is treated as the junction point.
        """
        p1, p2 = self._graph.segment_points(seg_id)
        neighbor_ids = self._graph.neighbors(seg_id)
        if not neighbor_ids:
            return p1

        candidates = []
        for nid in neighbor_ids:
            np1, np2 = self._graph.segment_points(nid)
            candidates.append(np1)
            candidates.append(np2)
        candidates = np.array(candidates)

        d1 = float(np.min(np.linalg.norm(candidates - p1, axis=1)))
        d2 = float(np.min(np.linalg.norm(candidates - p2, axis=1)))
        return p1 if d1 <= d2 else p2

    def _build_junction_topology(self):
        """
        Precompute, ONCE, which segment-endpoint physically touches which
        neighbour's endpoint. This is exactly the proximity check that used
        to be repeated every tick inside road_association's `_stitch_endpoint`
        -- moved here because it is purely a property of RoadGraph's static
        topology, never of the robot's current pose or the current costmap.

        Returns a flat list of (segment_a, end_a, segment_b, end_b) tuples,
        where end_a/end_b are 0 (=segment_points()[0]) or 1 (=segment_points()[1]).
        Each physical link between two adjacent segments appears exactly once
        (segment ids canonically ordered a < b) -- the CONSUMER is responsible
        for indexing this by both (a,end_a) and (b,end_b), since a junction is
        inherently bidirectional.
        """
        graph = self._graph
        links = []
        for sid in range(graph.n):
            p0, p1 = graph.segment_points(sid)
            for nb in graph.neighbors(sid):
                if nb <= sid:
                    continue  # canonical ordering: only emit each link once
                np0, np1 = graph.segment_points(nb)
                # Of the 4 possible endpoint pairings, the physical junction
                # is whichever pair is closest together.
                candidates = [
                    (0, 0, float(np.linalg.norm(p0 - np0))),
                    (0, 1, float(np.linalg.norm(p0 - np1))),
                    (1, 0, float(np.linalg.norm(p1 - np0))),
                    (1, 1, float(np.linalg.norm(p1 - np1))),
                ]
                end_a, end_b, _ = min(candidates, key=lambda c: c[2])
                links.append((sid, end_a, nb, end_b))
        return links

    def _publish_junction_topology(self):
        """Publish the static junction table ONCE, latched (transient_local),
        so road_association_v1 receives it even if it subscribes after this
        node has already published it.
        """
        links = self._build_junction_topology()
        msg = Int32MultiArray()
        msg.data = [v for link in links for v in link]
        self._pub_segment_topology.publish(msg)
        self.get_logger().info(
            f"Published static junction topology: {len(links)} links "
            f"({len(msg.data)} ints) on /osm_segment_topology"
        )

    # ── timer callback ───────────────────────────────────────────────────────

    def _on_timer(self):
        if self._matched_segment_id is None:
            return  # nothing published yet by the map matcher

        try:
            transform = self._tf_buffer.lookup_transform(
                self._output_frame, "map", RclpyTime()
            )
        except (LookupException, ConnectivityException, ExtrapolationException) as ex:
            self.get_logger().warn(
                f"TF lookup failed (map -> {self._output_frame}): {ex}",
                throttle_duration_sec=5.0,
            )
            return

        network = self._build_local_network(self._matched_segment_id)

        # Structured data first (cheap, no TF/clipping needed -- pure RoadGraph
        # lookups in the 'map' frame), then the existing visualization, which
        # is completely unchanged below.
        self._publish_local_network(network)

        self._publish_current_segment(network, transform)
        self._publish_expected_network(network, transform)
        self._publish_intersections(network, transform)
        self._publish_text(network)
        self._log_status(network)

    # ── structured data output (not visualization) ──────────────────────────
    # Published straight from RoadGraph in the 'map' frame -- no TF transform,
    # no maximum_visualization_distance clipping. road_association.py (and
    # any future consumer) does its own frame conversion and its own decision
    # about how much of the local network it actually needs.

    def _publish_local_network(self, network: LocalNetwork):
        msg = LocalNetworkMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.current_segment = int(network.current_segment)
        msg.visible_intersections = [int(i) for i in network.intersections]

        segments_msg: List[RoadSegmentMsg] = []
        for seg_id in network.segments:
            p1, p2 = self._graph.segment_points(seg_id)
            mid = 0.5 * (p1 + p2)

            rs = RoadSegmentMsg()
            rs.segment_id = int(seg_id)
            rs.start_point = self._to_point(p1)
            rs.end_point = self._to_point(p2)
            rs.midpoint = self._to_point(mid)
            rs.heading = float(self._graph.heading(seg_id))
            rs.length = float(self._graph.segment_length(seg_id))
            segments_msg.append(rs)

        msg.visible_segments = segments_msg
        self._pub_local_network.publish(msg)

    # ── visualization: built only after traversal is complete ───────────────

    def _publish_current_segment(self, network: LocalNetwork, transform):
        p1, p2 = self._graph.segment_points(network.current_segment)
        tp1 = self._transform_xy(p1, transform)
        tp2 = self._transform_xy(p2, transform)

        clipped = self._clip_segment_to_viz_radius(tp1, tp2)
        if clipped is None:
            # Shouldn't normally happen -- the matched segment should always
            # be near the robot -- but guard against it rather than publish
            # a bogus marker.
            self.get_logger().warn(
                "Current matched segment is outside maximum_visualization_distance",
                throttle_duration_sec=5.0,
            )
            return
        tp1, tp2 = clipped

        m = Marker()
        m.header.frame_id = self._output_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "current_segment"
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = self._segment_width
        m.color.r = 0.15
        m.color.g = 0.85
        m.color.b = 0.20
        m.color.a = 1.0
        m.lifetime = rclpy.duration.Duration(seconds=self._marker_lifetime_s).to_msg()
        m.points = [self._to_point(tp1), self._to_point(tp2)]
        self._pub_current_segment.publish(m)

    def _publish_expected_network(self, network: LocalNetwork, transform):
        markers: List[Marker] = []
        current_ids = set()

        for seg_id in network.segments:
            p1, p2 = self._graph.segment_points(seg_id)
            tp1 = self._transform_xy(p1, transform)
            tp2 = self._transform_xy(p2, transform)

            # Only publish the portion of this segment that lies within the
            # visualization radius. BFS may have discovered much farther
            # roads (up to local_network_distance) -- those are simply not
            # drawn, rather than being removed from the LocalNetwork itself.
            clipped = self._clip_segment_to_viz_radius(tp1, tp2)
            if clipped is None:
                continue
            tp1, tp2 = clipped

            m = Marker()
            m.header.frame_id = self._output_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "expected_network"
            m.id = int(seg_id)  # stable id -- same segment always reuses this id
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = self._segment_width
            m.color.r = 0.15
            m.color.g = 0.45
            m.color.b = 0.95
            m.color.a = 0.85
            m.lifetime = rclpy.duration.Duration(
                seconds=self._marker_lifetime_s
            ).to_msg()
            m.points = [self._to_point(tp1), self._to_point(tp2)]
            markers.append(m)
            current_ids.add(int(seg_id))

        # delete markers for segments no longer in view
        for stale_id in self._prev_network_ids - current_ids:
            dm = Marker()
            dm.header.frame_id = self._output_frame
            dm.header.stamp = self.get_clock().now().to_msg()
            dm.ns = "expected_network"
            dm.id = stale_id
            dm.action = Marker.DELETE
            markers.append(dm)

        self._prev_network_ids = current_ids
        self._pub_expected_network.publish(MarkerArray(markers=markers))

    def _publish_intersections(self, network: LocalNetwork, transform):
        markers: List[Marker] = []
        current_ids = set()

        for seg_id in network.intersections:
            junction_xy = self._junction_point(seg_id)
            t_xy = self._transform_xy(junction_xy, transform)

            if float(np.linalg.norm(t_xy)) > self._max_viz_distance:
                continue  # intersection lies outside the local visualization radius

            m = Marker()
            m.header.frame_id = self._output_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "intersections"
            m.id = int(seg_id)  # stable id -- keyed to the hub segment
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(t_xy[0])
            m.pose.position.y = float(t_xy[1])
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0
            d = self._intersection_radius * 2.0
            m.scale.x = d
            m.scale.y = d
            m.scale.z = d
            m.color.r = 0.95
            m.color.g = 0.55
            m.color.b = 0.10
            m.color.a = 0.90
            m.lifetime = rclpy.duration.Duration(
                seconds=self._marker_lifetime_s
            ).to_msg()
            markers.append(m)
            current_ids.add(int(seg_id))

        for stale_id in self._prev_intersection_ids - current_ids:
            dm = Marker()
            dm.header.frame_id = self._output_frame
            dm.header.stamp = self.get_clock().now().to_msg()
            dm.ns = "intersections"
            dm.id = stale_id
            dm.action = Marker.DELETE
            markers.append(dm)

        self._prev_intersection_ids = current_ids
        self._pub_intersections.publish(MarkerArray(markers=markers))

    def _publish_text(self, network: LocalNetwork):
        m = Marker()
        m.header.frame_id = self._output_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "context_text"
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        # Robot is always at the origin of output_frame (base_link), so no
        # transform is needed here -- just float the text above it.
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = 2.0
        m.pose.orientation.w = 1.0
        m.scale.z = self._text_size
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0
        m.lifetime = rclpy.duration.Duration(seconds=self._marker_lifetime_s).to_msg()
        m.text = (
            f"Matched Segment: {network.current_segment}\n"
            f"Confidence: {self._confidence:.2f}\n"
            f"Visible Segments: {len(network.segments)}\n"
            f"Visible Intersections: {len(network.intersections)}"
        )
        self._pub_text.publish(m)

    # ── concise status log ────────────────────────────────────────────────────

    def _log_status(self, network: LocalNetwork):
        self.get_logger().info(
            f"Current Segment: {network.current_segment} | "
            f"Confidence: {self._confidence:.2f} | "
            f"Visible Segments: {len(network.segments)} | "
            f"Visible Intersections: {len(network.intersections)}",
            throttle_duration_sec=3.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = OsmContextNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
