#!/usr/bin/env python3
"""
road_centreline.py

Vasco pipeline -- split from road_association_v1.py.

================================================================================
WHAT THIS IS
================================================================================
This node owns ONLY the centreline-association job that road_association_v1.py
used to do: turning /fused_costmap observations into a persistent, predicted
per-OSM-segment road shape.

  STAGE 2 -- corridor search, measurement generation, observation conversion
  STAGE 3 -- persistent road state, prediction, measurement update, topology
             propagation, publishing

The lookahead / upcoming-branch prediction job that used to live in this same
file (raw per-frame skeleton-branch extraction, published on
/associated_branches and /associated_branch_labels) has been moved out to
road_lookahead.py, which now does real OSM-topology-based prediction of the
road ahead using this node's own published centreline as its anchor, instead
of the old diagnostic-only residual-skeleton branches.

Everything else -- the corridor-seed -> threshold -> connected-component ->
skeletonize -> diameter-path front end, the SegmentState / RoadStateGraph
estimator, and the output topic names for the centreline itself -- is
unchanged, so anything already subscribed to the centreline topics keeps
working with no changes as the robot moves.

================================================================================
Interface
================================================================================
Subscribes:
  /matched_pose                  geometry_msgs/PoseStamped     (frame: map)
  /matched_segment_id            std_msgs/Int32
  /matched_segment_confidence    std_msgs/Float32
  /osm_local_network              vasco_msgs/LocalNetwork        (frame: map)
  /fused_costmap                  nav_msgs/OccupancyGrid         (frame: base_link)
  /osm_segment_topology            std_msgs/Int32MultiArray       (latched, from osm_context.py)
Publishes (unchanged topic names from road_association_v1.py):
  /associated_centerlines      MarkerArray   persistent-state centreline per tracked OSM segment
  /current_associated_road     Marker        persistent-state centreline of the current segment
  /road_association_text       Marker        debug summary text
  /road_association_debug      MarkerArray   search corridor bands, road_mask_full, relevant_mask

(/associated_branches and /associated_branch_labels are no longer published
here -- see road_lookahead.py for the new /predicted_road_ahead /
/predicted_road_labels topics.)
"""
import math
from typing import Dict, List, Tuple

import numpy as np
import cv2
from scipy.ndimage import label as cc_label
from skimage.morphology import medial_axis

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import (
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
)
from std_msgs.msg import Int32, Float32, Int32MultiArray
from geometry_msgs.msg import Pose, PoseStamped, PointStamped, Point
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped transform support)

from vasco_msgs.msg import LocalNetwork, RoadState, RoadStateArray

# --- adjust this import to match your workspace layout ---
try:
    from .roadgraph import RoadGraph
except ImportError:
    from roadgraph import RoadGraph

MATCHED = "MATCHED"
PARTIAL = "PARTIAL"
NOT_OBSERVED = "NOT_OBSERVED"


# ==============================================================================
# small geometry helpers
# ==============================================================================
def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# ==============================================================================
# STAGE 3 core: the persistent state itself
# ==============================================================================
class SegmentState:
    """
    Persistent, per-OSM-segment road state, expressed as a small FIXED grid
    of knot points along that segment's own OSM axis.

    Geometry convention:
        s : distance along the OSM segment's own axis (p0 -> p1), fixed
            knot positions, computed ONCE from the segment's static length.
        d : signed lateral offset from that axis, PERSISTENT across ticks
            -- this is the actual estimated road shape.
    Everything is stored in MAP frame (world-fixed): base_link moves every
    tick purely from ego motion, so fusing/holding state there would make a
    stationary road look like it moves. Conversion to base_link happens only
    at publish time.

    WHY A SCALAR "conf" INSTEAD OF A REAL COVARIANCE:
    `conf[i]` is used exactly the way an inverse variance (a "precision")
    would be used in a real Kalman filter: bigger conf = more certain,
    combining two independent estimates means ADDING their conf values
    (precisions add under independence), and the fused value is a
    conf-weighted average -- this is precisely the 1-D Kalman update
    equation, just without carrying an explicit variance number around.
    """

    __slots__ = (
        "segment_id",
        "axis_p0_map",
        "axis_p1_map",
        "axis_len",
        "direction",
        "perp",
        "s_knots",
        "d",
        "conf",
        "ticks_since_observation",
        "status",
    )

    def __init__(self, segment_id, p0_map, p1_map, knot_spacing):
        self.segment_id = segment_id
        self.axis_p0_map = np.asarray(p0_map, dtype=np.float64)
        self.axis_p1_map = np.asarray(p1_map, dtype=np.float64)
        axis_vec = self.axis_p1_map - self.axis_p0_map
        self.axis_len = float(np.linalg.norm(axis_vec))
        if self.axis_len < 1e-6:
            self.direction = np.array([1.0, 0.0])
        else:
            self.direction = axis_vec / self.axis_len
        self.perp = np.array([-self.direction[1], self.direction[0]])

        n_knots = max(2, int(round(self.axis_len / max(knot_spacing, 0.1))) + 1)
        self.s_knots = np.linspace(0.0, self.axis_len, n_knots)

        # Persistent state: starts at d=0 (i.e. exactly the OSM line) with
        # zero confidence -- "we believe the OSM shape only because we have
        # nothing else yet."
        self.d = np.zeros(n_knots, dtype=np.float64)
        self.conf = np.zeros(n_knots, dtype=np.float64)

        self.ticks_since_observation = 0
        self.status = NOT_OBSERVED

    # --------------------------------------------------------------------
    def predict(self, confidence_decay_per_tick, osm_pull_rate, max_confidence):
        """
        STAGE 3 PREDICT STEP. Runs every tick, for every tracked segment,
        regardless of whether a measurement arrives this tick: confidence
        decays (uncertainty grows), and a small confidence-weighted pull
        toward the OSM line is applied.
        """
        self.ticks_since_observation += 1
        self.conf *= (1.0 - confidence_decay_per_tick)
        self.conf = np.clip(self.conf, 0.0, max_confidence)

        norm_conf = np.clip(self.conf / max(max_confidence, 1e-6), 0.0, 1.0)
        pull = osm_pull_rate * (1.0 - norm_conf)
        self.d *= (1.0 - pull)

    # --------------------------------------------------------------------
    def fuse(self, d_meas, w_meas, max_confidence):
        """
        STAGE 3 MEASUREMENT UPDATE. `d_meas` / `w_meas` are arrays aligned
        to THIS segment's own `s_knots` grid; `w_meas[i] == 0` means "no
        measurement landed on knot i this tick" and that knot is left
        untouched. For every knot with w_meas[i] > 0, this performs a
        PRECISION-WEIGHTED FUSION -- the 1-D Kalman/Bayesian update for
        combining two independent Gaussian estimates when conf/w_meas are
        read as inverse variances.
        """
        mask = w_meas > 0.0
        if not np.any(mask):
            return
        old_conf = self.conf[mask]
        new_conf = old_conf + w_meas[mask]
        self.d[mask] = (old_conf * self.d[mask] + w_meas[mask] * d_meas[mask]) / new_conf
        self.conf[mask] = np.clip(new_conf, 0.0, max_confidence)
        self.ticks_since_observation = 0

    # --------------------------------------------------------------------
    def mean_confidence(self, max_confidence):
        """Normalized [0,1] confidence used for publish gating / colour."""
        if len(self.conf) == 0:
            return 0.0
        return float(np.mean(self.conf)) / max(max_confidence, 1e-6)

    def endpoint_state(self, end_index):
        """Return (d_value, conf_value) at this segment's start (0) or end (1)
        knot -- used by topology propagation to blend shared junctions."""
        idx = 0 if end_index == 0 else -1
        return float(self.d[idx]), float(self.conf[idx])

    def set_endpoint_state(self, end_index, d_value, conf_value):
        idx = 0 if end_index == 0 else -1
        self.d[idx] = d_value
        self.conf[idx] = conf_value

    def get_map_points(self):
        """Reconstruct this segment's current best-estimate centreline, in
        MAP frame, from its persistent (s, d) knot state."""
        return [
            self.axis_p0_map + self.direction * s + self.perp * d
            for s, d in zip(self.s_knots, self.d)
        ]


class RoadStateGraph:
    """
    Owns every currently-relevant SegmentState and the static junction
    topology table, and orchestrates the three Stage-3 steps that run every
    tick: predict-all, then (after Stage 2 has fused this tick's
    measurements into whichever segments were actually observed) propagate
    across topology, then forget anything that's been unobserved too long.
    """

    def __init__(self):
        self.states: Dict[int, SegmentState] = {}
        # topology[(segment_id, end_index)] = list of (neighbour_id, neighbour_end_index)
        self.topology: Dict[Tuple[int, int], List[Tuple[int, int]]] = {}

    # --------------------------------------------------------------------
    def set_topology_from_flat_links(self, flat_ints):
        """Parse the flattened [sidA, endA, sidB, endB, ...] list published
        once by osm_context.py into a bidirectional lookup dict."""
        self.topology.clear()
        for i in range(0, len(flat_ints) - 3, 4):
            sid_a, end_a, sid_b, end_b = flat_ints[i], flat_ints[i + 1], flat_ints[i + 2], flat_ints[i + 3]
            self.topology.setdefault((sid_a, end_a), []).append((sid_b, end_b))
            self.topology.setdefault((sid_b, end_b), []).append((sid_a, end_a))

    # --------------------------------------------------------------------
    def ensure_state(self, sid, road_graph, knot_spacing):
        """Create a SegmentState for `sid` if one doesn't already exist.
        NEVER recreated for a segment that already has one -- this is what
        makes the state persistent across timer callbacks."""
        if sid in self.states:
            return self.states[sid]
        try:
            p0_map, p1_map = road_graph.segment_points(sid)
        except Exception:
            return None
        state = SegmentState(sid, p0_map, p1_map, knot_spacing)
        self.states[sid] = state
        return state

    # --------------------------------------------------------------------
    def predict_all(self, confidence_decay_per_tick, osm_pull_rate, max_confidence):
        for state in self.states.values():
            state.predict(confidence_decay_per_tick, osm_pull_rate, max_confidence)

    # --------------------------------------------------------------------
    def propagate_topology(self, iterations, propagation_weight, max_confidence):
        """
        STAGE 3 TOPOLOGY-AWARE PROPAGATION. After every segment has
        predicted and fused this tick's measurement (if any), sweep over
        every known junction link and blend the two sides' endpoint
        estimates. This is what lets an OBSERVED segment's corrected
        geometry influence an UNOBSERVED neighbour.
        """
        for _ in range(max(0, int(iterations))):
            for (sid, end), neighbours in self.topology.items():
                state = self.states.get(sid)
                if state is None:
                    continue
                d_self, conf_self = state.endpoint_state(end)
                for nb_sid, nb_end in neighbours:
                    nb_state = self.states.get(nb_sid)
                    if nb_state is None:
                        continue
                    d_nb, conf_nb = nb_state.endpoint_state(nb_end)
                    total_conf = conf_self + conf_nb
                    if total_conf < 1e-9:
                        continue  # neither side has any evidence yet -- nothing to propagate
                    blended_d = (conf_self * d_self + conf_nb * d_nb) / total_conf
                    blended_conf = min(total_conf, max_confidence)
                    new_d_self = d_self + propagation_weight * (blended_d - d_self)
                    new_d_nb = d_nb + propagation_weight * (blended_d - d_nb)
                    new_conf_self = conf_self + propagation_weight * (blended_conf - conf_self)
                    new_conf_nb = conf_nb + propagation_weight * (blended_conf - conf_nb)
                    state.set_endpoint_state(end, new_d_self, new_conf_self)
                    nb_state.set_endpoint_state(nb_end, new_d_nb, new_conf_nb)
                    d_self, conf_self = new_d_self, new_conf_self

    # --------------------------------------------------------------------
    def forget_stale(self, road_forget_ticks, forget_confidence_threshold, max_confidence):
        """Drop any segment state that has gone unobserved for a long time
        AND has decayed below a minimal confidence."""
        stale = [
            sid
            for sid, state in self.states.items()
            if state.ticks_since_observation > road_forget_ticks
            and state.mean_confidence(max_confidence) < forget_confidence_threshold
        ]
        for sid in stale:
            del self.states[sid]


# ==============================================================================
# The node itself
# ==============================================================================
class RoadCentrelineNode(Node):
    def __init__(self):
        super().__init__("road_centreline")
        self._declare_params()
        self.cfg = self._read_params()
        if not self.cfg["osm_file"]:
            self.get_logger().error(
                "Parameter 'osm_file' is empty. road_centreline needs the "
                "SAME osm_file / reference_latitude / reference_longitude that "
                "osm_context uses, or segment IDs will not line up."
            )
        self.road_graph = RoadGraph(
            self.cfg["osm_file"], self.cfg["reference_latitude"], self.cfg["reference_longitude"]
        )
        self.map_frame = self.cfg["map_frame"]
        self.base_frame = self.cfg["base_frame"]

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # latest cached subscription state
        self.latest_pose = None
        self.latest_segment_id = None
        self.latest_confidence = None
        self.latest_network = None
        self.latest_costmap = None

        # --- STAGE 3 persistent state manager ---
        self.state_graph = RoadStateGraph()

        # subscriptions
        self.create_subscription(PoseStamped, "/matched_pose", self._on_pose, 10)
        self.create_subscription(Int32, "/matched_segment_id", self._on_segment, 10)
        self.create_subscription(Float32, "/matched_segment_confidence", self._on_confidence, 10)
        self.create_subscription(LocalNetwork, "/osm_local_network", self._on_network, 10)
        self.create_subscription(OccupancyGrid, "/fused_costmap", self._on_costmap, 10)

        # NOTE: /velodyne_points is intentionally NOT subscribed -- the fused
        # costmap remains the sole observation source (unchanged from
        # road_association_v1.py).

        topology_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            Int32MultiArray, "/osm_segment_topology", self._on_topology, topology_qos
        )

        # publishers -- topic names UNCHANGED from road_association_v1.py so
        # downstream consumers keep working with no changes.
        self.pub_centerlines = self.create_publisher(MarkerArray, "/associated_centerlines", 10)
        self.pub_current_road = self.create_publisher(Marker, "/current_associated_road", 10)
        self.pub_text = self.create_publisher(Marker, "/road_association_text", 10)
        self.pub_debug = self.create_publisher(MarkerArray, "/road_association_debug", 10)
        self.pub_road_states = self.create_publisher(RoadStateArray, "/road_states", 10)

        period = 1.0 / max(self.cfg["publish_rate"], 0.1)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info("road_centreline (persistent-state centreline association) started.")

    # ------------------------------------------------------------------
    # parameters
    # ------------------------------------------------------------------
    def _declare_params(self):
        defaults = {
            # --- RoadGraph construction (must match osm_context exactly) ---
            "osm_file": "/root/osm_ws/src/osm_visualizer/maps/artgarage.osm",
            "reference_latitude": 13.0526649,
            "reference_longitude": 77.5402716,
            # --- frames / timing ---
            "map_frame": "map",
            "base_frame": "base_link",
            "publish_rate": 5.0,
            # --- projection ---
            "maximum_projection_distance": 25.0,
            "local_expand_depth": 2,
            # --- corridor seeding (SEEDING ONLY, never clips extracted geometry) ---
            "search_corridor_width": 12.0,
            "search_corridor_margin": 1.0,
            # --- road mask thresholding ---
            "road_is_low_cost": True,
            "road_mask_threshold": 50,
            "closing_kernel_size": 0.8,
            "minimum_component_area": 0.5,
            "association_distance": 2.5,
            # --- persistent state (Stage 3) ---
            "knot_spacing": 2.0,
            "max_confidence": 8.0,
            "confidence_decay_per_tick": 0.03,
            "osm_pull_rate": 0.02,
            "measurement_gain": 1.0,
            "topology_propagation_iterations": 2,
            "topology_propagation_weight": 0.5,
            "road_forget_ticks": 40,
            "forget_confidence_threshold": 0.05,
            "strong_confidence_threshold": 0.6,
            "partial_confidence_threshold": 0.25,
            "minimum_publish_confidence": 0.05,
            # --- visualization ---
            "text_size": 0.3,
            "line_width": 0.08,
            "marker_lifetime": 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_params(self):
        names = [
            "osm_file", "reference_latitude", "reference_longitude",
            "map_frame", "base_frame", "publish_rate",
            "maximum_projection_distance", "local_expand_depth",
            "search_corridor_width", "search_corridor_margin",
            "road_is_low_cost", "road_mask_threshold", "closing_kernel_size",
            "minimum_component_area", "association_distance",
            "knot_spacing", "max_confidence", "confidence_decay_per_tick",
            "osm_pull_rate", "measurement_gain",
            "topology_propagation_iterations", "topology_propagation_weight",
            "road_forget_ticks", "forget_confidence_threshold",
            "strong_confidence_threshold", "partial_confidence_threshold",
            "minimum_publish_confidence",
            "text_size", "line_width", "marker_lifetime",
        ]
        return {n: self.get_parameter(n).value for n in names}

    # ------------------------------------------------------------------
    # subscription callbacks
    # ------------------------------------------------------------------
    def _on_pose(self, msg):
        self.latest_pose = msg

    def _on_segment(self, msg):
        self.latest_segment_id = msg.data

    def _on_confidence(self, msg):
        self.latest_confidence = msg.data

    def _on_network(self, msg):
        self.latest_network = msg

    def _on_costmap(self, msg):
        self.latest_costmap = msg

    def _on_topology(self, msg):
        """One-shot (latched) receipt of the static junction table built by
        osm_context.py. Safe to call more than once (e.g. if osm_context
        restarts) -- it just replaces the table."""
        self.state_graph.set_topology_from_flat_links(list(msg.data))
        self.get_logger().info(
            f"Received junction topology: {len(msg.data) // 4} links."
        )

    # ------------------------------------------------------------------
    # frame / grid helpers
    # ------------------------------------------------------------------
    def _transform_point(self, xy, tf):
        ps = PointStamped()
        ps.header.frame_id = self.map_frame
        ps.point.x, ps.point.y, ps.point.z = float(xy[0]), float(xy[1]), 0.0
        out = tf2_geometry_msgs.do_transform_point(ps, tf)
        return np.array([out.point.x, out.point.y])

    def _transform_points(self, points, source_frame, tf):
        out = []
        for p in points:
            ps = PointStamped()
            ps.header.frame_id = source_frame
            ps.point.x, ps.point.y, ps.point.z = float(p[0]), float(p[1]), 0.0
            r = tf2_geometry_msgs.do_transform_point(ps, tf)
            out.append(np.array([r.point.x, r.point.y]))
        return out

    @staticmethod
    def _world_to_grid(costmap, x, y):
        ox, oy = costmap.info.origin.position.x, costmap.info.origin.position.y
        yaw = quaternion_to_yaw(costmap.info.origin.orientation)
        dx, dy = x - ox, y - oy
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy
        return int(ly / costmap.info.resolution), int(lx / costmap.info.resolution)

    @staticmethod
    def _grid_to_world(costmap, row, col):
        ox, oy = costmap.info.origin.position.x, costmap.info.origin.position.y
        yaw = quaternion_to_yaw(costmap.info.origin.orientation)
        lx, ly = (col + 0.5) * costmap.info.resolution, (row + 0.5) * costmap.info.resolution
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * lx - s * ly, oy + s * lx + c * ly

    # ------------------------------------------------------------------
    # STAGE 2: corridor search / measurement generation / observation conversion
    # ------------------------------------------------------------------
    def _threshold_crop(self, occ, known):
        occ_f = occ.astype(np.float32)
        if self.cfg["road_is_low_cost"]:
            return (known & (occ_f <= self.cfg["road_mask_threshold"])).astype(np.uint8)
        return (known & (occ_f >= self.cfg["road_mask_threshold"])).astype(np.uint8)

    def _clean_mask(self, mask, resolution):
        kernel_size = max(1, int(round(self.cfg["closing_kernel_size"] / resolution)))
        if kernel_size % 2 == 0:
            kernel_size += 1
        if kernel_size > 1:
            kernel = np.ones((kernel_size, kernel_size), dtype=np.uint8)
            return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask

    def _select_best_component(self, road_mask, corridor_mask, costmap, p0_base, p1_base):
        """Keep whichever connected component the corridor touches, in FULL
        extent, scored by distance+heading agreement with the projected OSM
        segment. The returned score doubles as this tick's MEASUREMENT
        CONFIDENCE multiplier in Stage 3."""
        labeled, _ = cc_label(road_mask, structure=np.ones((3, 3)))
        touched = [int(l) for l in np.unique(labeled[corridor_mask.astype(bool)]) if l != 0]
        if not touched:
            return None, 0.0
        seg_heading = math.atan2(p1_base[1] - p0_base[1], p1_base[0] - p0_base[0])
        best = None
        for label in touched:
            component = labeled == label
            area_m2 = float(component.sum()) * costmap.info.resolution ** 2
            if area_m2 < self.cfg["minimum_component_area"]:
                continue
            rows, cols = np.nonzero(component)
            world_pts = np.array(
                [self._grid_to_world(costmap, int(r), int(c)) for r, c in zip(rows, cols)],
                dtype=np.float64,
            )
            centroid = world_pts.mean(axis=0)
            heading = 0.0
            if len(world_pts) >= 2:
                cov = np.cov((world_pts - centroid).T)
                if cov.shape == (2, 2):
                    eigvals, eigvecs = np.linalg.eigh(cov)
                    principal = eigvecs[:, np.argmax(eigvals)]
                    heading = math.atan2(principal[1], principal[0])
            distance = self._point_segment_distance(centroid, p0_base, p1_base)
            distance_score = max(0.0, 1.0 - distance / max(self.cfg["association_distance"], 1e-6))
            dh = abs(wrap_angle(heading - seg_heading))
            dh = min(dh, math.pi - dh)
            heading_score = max(0.0, 1.0 - dh / (math.pi / 2.0))
            score = 0.5 * distance_score + 0.5 * heading_score
            if best is None or score > best[0]:
                best = (score, component)
        if best is None:
            return None, 0.0
        return best[1], best[0]

    def _point_segment_distance(self, point, p0, p1):
        seg = p1 - p0
        seg_len2 = float(np.dot(seg, seg))
        if seg_len2 < 1e-6:
            return float(np.linalg.norm(point - p0))
        t = float(np.clip(np.dot(point - p0, seg) / seg_len2, 0.0, 1.0))
        return float(np.linalg.norm(point - (p0 + t * seg)))

    def _grid_chain_to_world(self, chain, costmap):
        return [
            np.array(self._grid_to_world(costmap, int(r), int(c)))
            for r, c in chain
        ]

    def _skeleton_diameter_path(self, skeleton):
        """Double-BFS shortest-path diameter, giving the main through-path
        without loops/backtracking."""
        pixels = set(zip(*np.nonzero(skeleton)))
        if not pixels:
            return []

        def neighbors(pixel):
            r, c = pixel
            return [
                (r + dr, c + dc)
                for dr in (-1, 0, 1)
                for dc in (-1, 0, 1)
                if not (dr == 0 and dc == 0) and (r + dr, c + dc) in pixels
            ]

        def farthest(start):
            queue = [start]
            parent = {start: None}
            while queue:
                current = queue.pop(0)
                for nxt in neighbors(current):
                    if nxt not in parent:
                        parent[nxt] = current
                        queue.append(nxt)
            far = max(parent.keys(), key=lambda p: math.hypot(p[0] - start[0], p[1] - start[1]))
            return far, parent

        first = next(iter(pixels))
        far, _ = farthest(first)
        second, parent = farthest(far)
        path = []
        current = second
        while current is not None:
            path.append(current)
            current = parent[current]
        return list(reversed(path))

    def _project_to_frenet(self, points_map, axis_p0_map, axis_p1_map):
        """
        STAGE 2 -> STAGE 3 boundary: re-express a list of MAP-frame points
        as (s, d) pairs relative to a segment's own OSM axis.
        """
        pts = np.asarray(points_map, dtype=np.float64)
        direction = axis_p1_map - axis_p0_map
        axis_len = float(np.linalg.norm(direction))
        if axis_len < 1e-6 or len(pts) == 0:
            return np.array([]), np.array([])
        direction = direction / axis_len
        perp = np.array([-direction[1], direction[0]])
        rel = pts - axis_p0_map
        s = rel @ direction
        d = rel @ perp
        return s, d

    def _bin_measurements(self, s, d, s_knots):
        """
        Bin raw (s, d) samples onto a segment's FIXED persistent knot grid.
        Multiple raw samples landing in the same bin are averaged together.
        Returns (d_meas, w_meas), both aligned to s_knots: w_meas[i] = 0
        means no sample landed in that knot's bin this tick.
        """
        n = len(s_knots)
        d_meas = np.zeros(n)
        w_meas = np.zeros(n)
        if len(s) == 0:
            return d_meas, w_meas
        spacing = (s_knots[-1] - s_knots[0]) / max(len(s_knots) - 1, 1)
        if spacing < 1e-9:
            idx = np.zeros(len(s), dtype=int)
        else:
            idx = np.clip(np.round((s - s_knots[0]) / spacing).astype(int), 0, n - 1)
        counts = np.bincount(idx, minlength=n).astype(np.float64)
        sums = np.bincount(idx, weights=d, minlength=n)
        nonzero = counts > 0
        d_meas[nonzero] = sums[nonzero] / counts[nonzero]
        w_meas[nonzero] = counts[nonzero]
        return d_meas, w_meas

    def _build_corridor_mask(self, costmap, p0_base, p1_base):
        mask = np.zeros(
            (costmap.info.height, costmap.info.width),
            dtype=np.uint8,
        )
        r0, c0 = self._world_to_grid(costmap, p0_base[0], p0_base[1])
        r1, c1 = self._world_to_grid(costmap, p1_base[0], p1_base[1])
        thickness = max(
            1,
            int(round(
                self.cfg["search_corridor_width"] /
                costmap.info.resolution
            )),
        )
        cv2.line(mask, (c0, r0), (c1, r1), 1, thickness=thickness)
        return mask

    def _expand_neighbor_segments(self, root_sid, depth):
        """BFS out through RoadGraph.neighbors() up to `depth` hops."""
        frontier = {root_sid}
        visited = {root_sid}
        for _ in range(max(0, depth)):
            nxt = set()
            for sid in frontier:
                try:
                    neighbor_ids = self.road_graph.neighbors(sid)
                except Exception:
                    continue
                for nb in neighbor_ids or []:
                    nb_id = getattr(nb, "segment_id", nb)
                    if nb_id not in visited:
                        nxt.add(nb_id)
                        visited.add(nb_id)
            frontier = nxt
            if not frontier:
                break
        return visited

    # ------------------------------------------------------------------
    # main pipeline
    # ------------------------------------------------------------------
    def _on_timer(self):
        if self.latest_network is None or self.latest_costmap is None or self.latest_pose is None:
            return
        try:
            tf_map_to_base = self.tf_buffer.lookup_transform(self.base_frame, self.map_frame, Time())
            tf_base_to_map = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return

        costmap = self.latest_costmap
        occ_raw = np.array(costmap.data, dtype=np.int16).reshape(costmap.info.height, costmap.info.width)
        known = occ_raw >= 0
        road_mask_full = np.zeros_like(occ_raw, dtype=bool)
        relevant_mask = np.zeros_like(occ_raw, dtype=bool)

        segment_ids = [s.segment_id for s in self.latest_network.visible_segments]
        if not segment_ids:
            self._publish_road_states()
            self._publish_empty()
            self._publish_debug_masks(costmap, {}, road_mask_full, relevant_mask)
            return

        # Which segments should have a persistent state this tick: the
        # visible network, plus a neighbour expansion from the current HMM
        # segment.
        desired_sids = set(segment_ids)
        if self.latest_segment_id is not None and self.cfg["local_expand_depth"] > 0:
            desired_sids |= self._expand_neighbor_segments(
                self.latest_segment_id, int(self.cfg["local_expand_depth"])
            )
        for sid in desired_sids:
            self.state_graph.ensure_state(sid, self.road_graph, self.cfg["knot_spacing"])

        # --- STAGE 3, step 1: PREDICT every tracked segment, unconditionally ---
        self.state_graph.predict_all(
            self.cfg["confidence_decay_per_tick"], self.cfg["osm_pull_rate"], self.cfg["max_confidence"]
        )

        robot_xy = np.array([self.latest_pose.pose.position.x, self.latest_pose.pose.position.y])
        projected = {}

        road_mask = self._threshold_crop(occ_raw, known)
        road_mask = self._clean_mask(road_mask, costmap.info.resolution)
        road_mask_full = road_mask.astype(bool)

        for sid in segment_ids:
            try:
                p0_map, p1_map = self.road_graph.segment_points(sid)
            except Exception as e:
                self.get_logger().warn(f"segment_points({sid}) failed: {e}")
                continue
            mid = 0.5 * (np.asarray(p0_map) + np.asarray(p1_map))
            if np.linalg.norm(mid - robot_xy) > self.cfg["maximum_projection_distance"]:
                continue
            p0_base = self._transform_point(p0_map, tf_map_to_base)
            p1_base = self._transform_point(p1_map, tf_map_to_base)
            projected[sid] = (p0_base, p1_base)

            if not road_mask.any():
                continue

            corridor_mask = self._build_corridor_mask(costmap, p0_base, p1_base)

            component_mask, component_score = self._select_best_component(
                road_mask, corridor_mask, costmap, p0_base, p1_base,
            )
            if component_mask is None or not component_mask.any():
                continue
            relevant_mask |= component_mask.astype(bool)

            skeleton = medial_axis(component_mask)
            if not skeleton.any():
                continue
            main_path = self._skeleton_diameter_path(skeleton)
            if len(main_path) < 2:
                continue

            # --- STAGE 2: pixels -> world -> map -> Frenet (s,d) -> binned measurement ---
            main_points_base = self._grid_chain_to_world(main_path, costmap)
            main_points_map = self._transform_points(main_points_base, self.base_frame, tf_base_to_map)
            state = self.state_graph.states.get(sid)
            if state is None:
                continue
            s_raw, d_raw = self._project_to_frenet(main_points_map, state.axis_p0_map, state.axis_p1_map)
            d_meas, w_meas = self._bin_measurements(s_raw, d_raw, state.s_knots)
            w_meas = w_meas * component_score * self.cfg["measurement_gain"]

            # --- STAGE 3, step 2: MEASUREMENT UPDATE for this segment ---
            state.fuse(d_meas, w_meas, self.cfg["max_confidence"])

        # --- STAGE 3, step 3: TOPOLOGY-AWARE PROPAGATION across junctions ---
        self.state_graph.propagate_topology(
            self.cfg["topology_propagation_iterations"],
            self.cfg["topology_propagation_weight"],
            self.cfg["max_confidence"],
        )

        # --- STAGE 3, step 4 (housekeeping): forget long-unobserved, low-confidence segments ---
        self.state_graph.forget_stale(
            self.cfg["road_forget_ticks"], self.cfg["forget_confidence_threshold"], self.cfg["max_confidence"]
        )

        self._publish_road_states()
        self._publish_debug_masks(costmap, projected, road_mask_full, relevant_mask)
        if not projected:
            self._publish_empty(projected)
            return
        self._publish_state_markers(tf_map_to_base, segment_ids)

    # ------------------------------------------------------------------
    # structured road-state publishing
    # ------------------------------------------------------------------
    def _pose_from_xy(self, xy):
        pose = Pose()
        pose.position.x = float(xy[0])
        pose.position.y = float(xy[1])
        pose.position.z = 0.0
        pose.orientation.w = 1.0
        return pose

    def _status_value_from_confidence(self, conf):
        status = self._status_from_confidence(conf)
        if status == MATCHED:
            return RoadState.STATUS_MATCHED
        if status == PARTIAL:
            return RoadState.STATUS_PARTIAL
        return RoadState.STATUS_NOT_OBSERVED

    def _topology_neighbours(self, segment_id, end_index):
        return [int(nb_sid) for nb_sid, _ in self.state_graph.topology.get((int(segment_id), end_index), [])]

    def _matched_progress_on_state(self, state):
        if self.latest_pose is None or self.latest_segment_id != state.segment_id:
            return 0.0, float(state.axis_len)

        xy = np.array([
            self.latest_pose.pose.position.x,
            self.latest_pose.pose.position.y,
        ], dtype=np.float64)
        rel = xy - state.axis_p0_map
        matched_s = float(np.clip(np.dot(rel, state.direction), 0.0, state.axis_len))
        return matched_s, float(max(0.0, state.axis_len - matched_s))

    def _publish_road_states(self):
        arr = RoadStateArray()
        arr.header.frame_id = self.map_frame
        arr.header.stamp = self.get_clock().now().to_msg()

        max_conf = self.cfg["max_confidence"]
        for sid in sorted(self.state_graph.states):
            state = self.state_graph.states[sid]
            conf = state.mean_confidence(max_conf)
            matched_s, distance_to_end = self._matched_progress_on_state(state)

            msg = RoadState()
            msg.header = arr.header
            msg.segment_id = int(sid)
            msg.status = self._status_value_from_confidence(conf)
            msg.confidence = float(conf)
            msg.centreline = [self._pose_from_xy(p) for p in state.get_map_points()]
            msg.s_knots = [float(s) for s in state.s_knots]
            msg.lateral_offsets = [float(d) for d in state.d]
            msg.is_current_segment = bool(self.latest_segment_id == sid)
            if self.latest_pose is not None:
                msg.matched_pose = self.latest_pose.pose
            else:
                msg.matched_pose.orientation.w = 1.0
            msg.matched_s = float(matched_s)
            msg.distance_to_segment_end = float(distance_to_end)
            msg.predecessor_segments = self._topology_neighbours(sid, 0)
            msg.successor_segments = self._topology_neighbours(sid, 1)
            arr.roads.append(msg)

        self.pub_road_states.publish(arr)

    # ------------------------------------------------------------------
    # marker publishing
    # ------------------------------------------------------------------
    def _lifetime(self):
        return Duration(seconds=self.cfg["marker_lifetime"]).to_msg()

    def _base_marker(self, ns, mid, mtype, action=Marker.ADD):
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, action
        m.lifetime = self._lifetime()
        return m

    def _line_marker(self, ns, mid, points, color, width, alpha=1.0):
        m = self._base_marker(ns, mid, Marker.LINE_STRIP)
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], alpha
        for p in points:
            m.points.append(self._to_point(p))
        return m

    def _text_marker(self, ns, mid, position, text, size, color=(1.0, 1.0, 1.0)):
        m = self._base_marker(ns, mid, Marker.TEXT_VIEW_FACING)
        m.pose.position = self._to_point(position)
        m.pose.position.z += 0.3
        m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], 1.0
        m.text = text
        return m

    @staticmethod
    def _to_point(xy):
        p = Point()
        p.x, p.y, p.z = float(xy[0]), float(xy[1]), 0.0
        return p

    @staticmethod
    def _status_color(status):
        if status == MATCHED:
            return (0.0, 1.0, 0.0)
        elif status == PARTIAL:
            return (1.0, 1.0, 0.0)
        return (1.0, 0.0, 0.0)

    def _status_from_confidence(self, conf):
        if conf >= self.cfg["strong_confidence_threshold"]:
            return MATCHED
        elif conf >= self.cfg["partial_confidence_threshold"]:
            return PARTIAL
        return NOT_OBSERVED

    def _publish_state_markers(self, tf_map_to_base, segment_ids):
        line_w, text_sz = self.cfg["line_width"], self.cfg["text_size"]
        min_conf = self.cfg["minimum_publish_confidence"]
        max_conf = self.cfg["max_confidence"]
        arr = MarkerArray()
        mid = 0
        matched = partial = 0
        for sid, state in self.state_graph.states.items():
            conf = state.mean_confidence(max_conf)
            if conf < min_conf:
                continue
            status = self._status_from_confidence(conf)
            pts_map = state.get_map_points()
            pts_base = self._transform_points(pts_map, self.map_frame, tf_map_to_base)
            color = self._status_color(status)
            coast_frac = min(1.0, state.ticks_since_observation / max(self.cfg["road_forget_ticks"], 1))
            alpha = max(0.35, 1.0 - 0.6 * coast_frac)
            arr.markers.append(self._line_marker("associated_centerlines", mid, pts_base, color, line_w, alpha=alpha))
            mid += 1
            label = f"Segment {sid}\nConfidence {conf:.2f}\n{status}"
            if state.ticks_since_observation > 0:
                label += f"\n(coasting {state.ticks_since_observation}t)"
            arr.markers.append(self._text_marker("associated_centerlines", mid, pts_base[len(pts_base) // 2], label, text_sz, color))
            mid += 1
            if status == MATCHED:
                matched += 1
            elif status == PARTIAL:
                partial += 1
        self.pub_centerlines.publish(arr)

        current_state = self.state_graph.states.get(self.latest_segment_id)
        if current_state is not None and current_state.mean_confidence(max_conf) >= min_conf:
            pts_base = self._transform_points(current_state.get_map_points(), self.map_frame, tf_map_to_base)
            current_marker = self._line_marker("current_associated_road", 0, pts_base, (1.0, 1.0, 0.0), line_w * 1.5)
        else:
            current_marker = self._base_marker("current_associated_road", 0, Marker.LINE_STRIP, action=Marker.DELETE)
        self.pub_current_road.publish(current_marker)

        summary = (
            f"segments: {len(segment_ids)}  matched: {matched}  partial: {partial}\n"
            f"current seg {self.latest_segment_id}\n"
            f"active persistent states: {len(self.state_graph.states)}"
        )
        self.pub_text.publish(self._text_marker("road_association_text", 0, (0.0, 1.5), summary, text_sz))

    def _publish_debug_masks(self, costmap, projected, road_mask_full=None, relevant_mask=None):
        debug_arr = MarkerArray()
        mid = 0
        for sid in projected:
            p0, p1 = projected[sid]
            debug_arr.markers.append(
                self._line_marker("search_corridor", mid, [p0, p1], (0.2, 0.6, 1.0), self.cfg["search_corridor_width"], alpha=0.12)
            )
            mid += 1
        step = 2
        point_size = costmap.info.resolution * step * 0.9
        if road_mask_full is not None and road_mask_full.any():
            ys, xs = np.where(road_mask_full[::step, ::step])
            m = self._base_marker("road_mask_full", 0, Marker.POINTS)
            m.scale.x = m.scale.y = point_size
            m.color.r, m.color.g, m.color.b, m.color.a = 0.55, 0.55, 0.55, 0.35
            for ry, rx in zip(ys.tolist(), xs.tolist()):
                m.points.append(self._to_point(self._grid_to_world(costmap, ry * step, rx * step)))
            debug_arr.markers.append(m)
        if relevant_mask is not None and relevant_mask.any():
            ys, xs = np.where(relevant_mask[::step, ::step])
            m = self._base_marker("relevant_mask", 0, Marker.POINTS)
            m.scale.x = m.scale.y = point_size
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 0.5
            for ry, rx in zip(ys.tolist(), xs.tolist()):
                m.points.append(self._to_point(self._grid_to_world(costmap, ry * step, rx * step)))
            debug_arr.markers.append(m)
        self.pub_debug.publish(debug_arr)

    def _publish_empty(self, projected=None):
        self.pub_centerlines.publish(MarkerArray())
        self.pub_current_road.publish(self._base_marker("current_associated_road", 0, Marker.LINE_STRIP, action=Marker.DELETE))
        note = "no expected roads in range" if not projected else "no road recovered from costmap"
        self.pub_text.publish(self._text_marker("road_association_text", 0, (0.0, 1.5), note, self.cfg["text_size"]))


def main(args=None):
    rclpy.init(args=args)
    node = RoadCentrelineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
