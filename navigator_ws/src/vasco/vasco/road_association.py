#!/usr/bin/env python3
"""
road_association_v1.py  (V2)

Vasco pipeline - Node 3, VERSION 2.

================================================================================
WHAT CHANGED FROM V1 (read this first)
================================================================================
V1 demonstrated persistent per-segment state, prediction, measurement
fusion, and topology-aware propagation at segment ENDPOINTS. It had one
gap: `propagate_topology` only ever touches a segment's two endpoint
knots, so a segment's own INTERIOR knots -- the ones beyond the observed
part of the costmap but still inside the same segment -- had nothing
coupling them to the rest of that segment's shape. They just decayed
toward the OSM line via `predict()`'s pull term as soon as they stopped
being observed, producing an unnatural bend where "endpoint pulled toward
a real neighbour" met "interior already decayed toward OSM."

V2 adds exactly one new mechanism to close that gap: `SegmentState.
diffuse_interior()` (orchestrated by `RoadStateGraph.diffuse_all_
interiors()`), which couples ADJACENT KNOTS WITHIN THE SAME SEGMENT using
the identical precision-weighted blend rule already used for cross-segment
junctions. This lets a confidently observed stretch's shape (and, because
the blend chains from knot to knot, its local heading) extend gradually
into that segment's own unobserved tail, instead of relaxing back toward
OSM. See `SegmentState.diffuse_interior`'s docstring for the full
explanation, and the "NEXT STEPS" section below for what is still V3+.

Nothing else changed: SegmentState, RoadStateGraph, the topology table,
Stage 2 extraction, and publishing are all exactly as in V1.

================================================================================
WHAT THIS IS
================================================================================
This is a proof-of-concept replacement for road_association.py. It exists to
demonstrate ONE architectural change: the published road should come from a
PERSISTENT, PREDICTED state, not from a fresh per-frame extraction that gets
smoothed after the fact.

It deliberately does NOT implement a full factor graph (no GTSAM/iSAM2, no
g2o). That is planned for a later version (see "NEXT STEPS" at the bottom of
this docstring). Its job is to prove the *shape* of the new architecture --
persistent per-segment state, an explicit predict step, a measurement update,
intra-segment and cross-segment propagation -- using the simplest estimator
that can demonstrate all of that, so it can be run, watched in RViz, and
iterated on quickly.

================================================================================
WHAT STAYS THE SAME AS THE EXISTING road_association.py
================================================================================
  * Same primary observation source: /fused_costmap. /velodyne_points is
    NOT subscribed in V1 -- the fused costmap already merges camera + LiDAR
    upstream, and there is no clear V1-scoped use for the raw point cloud
    that the costmap doesn't already provide. Revisit in a later version if
    a specific gap shows up (e.g. LiDAR-only curb confirmation).
  * Same corridor-seed -> threshold -> connected-component (full extent) ->
    skeletonize -> diameter-path extraction front end. This part of the
    pipeline was never the problem and is reused close to verbatim.
  * Same RoadGraph (unchanged, no Lanelet2).
  * Same neighbour-expansion-by-BFS-depth idea for which segments get a
    persistent state (local_expand_depth).

================================================================================
WHAT IS NEW (the actual architectural change)
================================================================================
STAGE 2 -- corridor search, measurement generation, observation conversion:
  Per segment, per tick: corridor -> mask -> component -> skeleton -> main
  diameter path (all unchanged from the existing node). The chain of pixel
  coordinates is then converted into (s, d) pairs in that segment's own
  Frenet frame (s = distance along the OSM axis, d = signed lateral offset),
  exactly as `_fit_road_curve` did in the old node. UNLIKE the old node, V1
  does NOT fit a spline here and does NOT publish this frame's curve. It
  only bins these (s, d) samples onto the segment's PERSISTENT knot grid
  and hands the binned result to Stage 3 as a measurement. This is a
  deliberate simplification: the temporal smoothing job moves entirely into
  the persistent state (Stage 3), so this stage's only job is "turn pixels
  into (position along road, sideways offset) measurements."

STAGE 3 -- persistent road state, prediction, measurement update, topology
propagation, publishing:
  Each OSM segment gets a `SegmentState`: a small, FIXED grid of knot points
  along its own OSM axis (never changes -- it's derived once from the
  segment's static length), each knot carrying a persistent lateral offset
  `d` and a persistent scalar `conf` (a precision-like confidence value,
  not a formal variance -- see SegmentState docstring for exactly how this
  maps onto a real Kalman filter later).

  Every tick, EVERY relevant segment's state goes through:
    1. `predict()`   -- runs unconditionally, every segment, every tick,
                         whether or not it was observed. Confidence decays
                         (uncertainty grows) with time since last
                         measurement, and a small, confidence-weighted pull
                         toward the OSM line is applied (the "OSM is a
                         weak prior" idea -- it only matters when nothing
                         else does, because low confidence widens its
                         effect and high confidence shrinks it to ~0).
    2. `fuse()`      -- if this segment had a costmap observation this
                         tick, the new (s, d) measurement is blended into
                         the persistent state via precision-weighted
                         averaging (see SegmentState.fuse docstring: this
                         is algebraically a 1-D Kalman update if you read
                         `conf` as an inverse variance).
    3. topology propagation -- AFTER every segment has predicted+fused this
                         tick, one (or a few) sweep(s) over the precomputed
                         junction table blend each shared endpoint between
                         topologically adjacent segments, weighted by their
                         current confidence. This is what lets an observed
                         segment's corrected geometry influence an
                         UNOBSERVED neighbour's endpoint -- the mechanism
                         that makes the published road extend smoothly
                         beyond the current costmap instead of stopping
                         dead where observations stop.
    4. publish       -- EVERY segment currently tracked (observed or not
                         this tick) gets published from its current state,
                         which is what gives the red road approximately the
                         same spatial extent as the blue OSM road.

MODULARITY / WHY THIS IS EASY TO UPGRADE LATER:
  `SegmentState.predict()` and `SegmentState.fuse()` are the ONLY two
  places that encode "how the estimator works." Every other function in
  this file (corridor search, masking, skeletonization, Frenet projection,
  binning, topology lookup, publishing) is estimator-agnostic -- it just
  calls `predict()` / `fuse()` and reads back `.d` / `.conf`. Replacing this
  V1 estimator with a real per-knot Kalman filter (explicit covariance
  matrix instead of a scalar confidence) or with a GTSAM factor graph later
  means rewriting SegmentState (and possibly RoadStateGraph.propagate_
  topology, which plays the role a junction FACTOR will play later) --
  nothing in Stage 2, the topology table, or the publishing code needs to
  change.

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
Publishes:
  /associated_centerlines      MarkerArray   persistent-state centreline per tracked OSM segment
  /current_associated_road     Marker        persistent-state centreline of the current segment
  /associated_branches         MarkerArray   raw observed branches, diagnostic only, NOT persisted
  /associated_branch_labels    MarkerArray   "Branch N" labels for the above
  /road_association_text       Marker        debug summary text
  /road_association_debug      MarkerArray   search corridor bands, road_mask_full, relevant_mask

================================================================================
NEXT STEPS (V3 and beyond -- see the accompanying explanation for detail)
================================================================================
  * Real per-knot covariance instead of a scalar confidence proxy (removes
    the mild double-counting caveat noted in `diffuse_interior`).
  * Persistent branch/junction objects (branches are still diagnostic-only).
  * Replace the fixed-iteration Gauss-Seidel sweeps (both intra-segment and
    cross-segment) with a proper joint solve.
  * LiDAR-specific measurements (curb/ground) as a second, independently
    weighted measurement source alongside the costmap.
  * Eventually: replace SegmentState with a GTSAM factor graph (iSAM2).
"""

import math
from collections import deque
from typing import Dict, List, Tuple, Optional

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
from geometry_msgs.msg import PoseStamped, PointStamped, Point
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped transform support)

from vasco_msgs.msg import LocalNetwork

# --- adjust this import to match your workspace layout (unchanged from v0) ---
try:
    from .roadgraph import RoadGraph
except ImportError:
    from roadgraph import RoadGraph

MATCHED = "MATCHED"
PARTIAL = "PARTIAL"
NOT_OBSERVED = "NOT_OBSERVED"


# ==============================================================================
# small geometry helpers (unchanged from road_association.py)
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
    of knot points along that segment's own OSM axis. This is the entire
    "estimator" for V1 -- deliberately simple, deliberately isolated from
    everything else in this file, so it can be swapped out later without
    touching Stage 2 (measurement generation) or publishing.

    Geometry convention (identical to the OSM-relative Frenet frame the old
    node already used inside `_fit_road_curve`):
        s : distance along the OSM segment's own axis (p0 -> p1), fixed
            knot positions, computed ONCE from the segment's static length.
        d : signed lateral offset from that axis, PERSISTENT across ticks
            -- this is the actual estimated road shape.
    Everything is stored in MAP frame (world-fixed), for the same reason
    the old RoadTracker did: base_link moves every tick purely from ego
    motion, so fusing/holding state there would make a stationary road
    look like it moves. Conversion to base_link happens only at publish
    time.

    WHY A SCALAR "conf" INSTEAD OF A REAL COVARIANCE:
    `conf[i]` is used exactly the way an inverse variance (a "precision")
    would be used in a real Kalman filter: bigger conf = more certain,
    combining two independent estimates means ADDING their conf values
    (precisions add under independence), and the fused value is a
    conf-weighted average -- this is precisely the 1-D Kalman update
    equation, just without carrying an explicit variance number around.
    That means when this gets replaced by a real per-knot covariance
    later, `fuse()`'s math does not change in spirit, only its bookkeeping
    (a scalar becomes a matrix). This is the whole point of keeping the
    estimator isolated in this one class.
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

        # Fixed knot grid along this segment's own axis, computed ONCE at
        # construction time from the segment's static OSM length. This
        # never changes for the lifetime of this SegmentState -- it is what
        # gives every future tick's measurement a stable, consistent
        # correspondence ("knot 3 this frame IS knot 3 next frame"), which
        # the old node's raw resampled-point-list representation lacked.
        n_knots = max(2, int(round(self.axis_len / max(knot_spacing, 0.1))) + 1)
        self.s_knots = np.linspace(0.0, self.axis_len, n_knots)

        # Persistent state: starts at d=0 (i.e. exactly the OSM line) with
        # zero confidence -- "we believe the OSM shape only because we have
        # nothing else yet," which is exactly the weak-prior behaviour we
        # want at cold start.
        self.d = np.zeros(n_knots, dtype=np.float64)
        self.conf = np.zeros(n_knots, dtype=np.float64)

        self.ticks_since_observation = 0
        self.status = NOT_OBSERVED

    # --------------------------------------------------------------------
    def predict(self, confidence_decay_per_tick, osm_pull_rate, max_confidence):
        """
        STAGE 3 PREDICT STEP. Runs every tick, for every tracked segment,
        REGARDLESS of whether a measurement arrives this tick. This is what
        "prediction" actually means here:
          1. Confidence decays multiplicatively -- this stands in for
             growing uncertainty (a real KF would grow a variance here via
             P = P + Q; here we shrink the precision-like `conf` instead,
             which has the same qualitative effect: the longer a segment
             goes unobserved, the less it resists being pulled around by
             the next thing that touches it, whether that's a fresh
             measurement or topology propagation from a neighbour).
          2. A small pull toward the OSM line (d -> 0) is applied, SCALED
             BY (1 - normalized confidence) -- i.e. a confident, well
             observed knot is barely nudged, while a knot with little or
             no evidence drifts gently back toward the map's own shape.
             This is the "OSM is a weak structural prior" requirement,
             expressed as the lowest-precision term in an otherwise
             evidence-driven estimate, instead of the old node's hard
             endpoint snap.
        """
        self.ticks_since_observation += 1
        self.conf *= 1.0 - confidence_decay_per_tick
        self.conf = np.clip(self.conf, 0.0, max_confidence)

        norm_conf = np.clip(self.conf / max(max_confidence, 1e-6), 0.0, 1.0)
        pull = osm_pull_rate * (1.0 - norm_conf)
        self.d *= 1.0 - pull

    # --------------------------------------------------------------------
    def fuse(self, d_meas, w_meas, max_confidence):
        """
        STAGE 3 MEASUREMENT UPDATE. `d_meas` / `w_meas` are arrays aligned
        to THIS segment's own `s_knots` grid (same length, same order);
        `w_meas[i] == 0` means "no measurement landed on knot i this tick"
        and that knot is left untouched.

        For every knot with w_meas[i] > 0, this performs a PRECISION-
        WEIGHTED FUSION:
            new_conf = conf[i] + w_meas[i]
            new_d    = (conf[i] * d[i] + w_meas[i] * d_meas[i]) / new_conf
        which is EXACTLY the 1-D Kalman/Bayesian update for combining two
        independent Gaussian estimates when conf/w_meas are read as inverse
        variances. This is the whole reason `conf` was chosen to behave
        like a precision rather than an arbitrary [0,1] "trust" scalar --
        it means this function is not an ad hoc heuristic blend, it is a
        simplified but mathematically real Bayesian update, and a future
        swap to a full covariance-based KF changes only the TYPE of
        `conf`/`w_meas` (scalar -> matrix), not this update rule's shape.
        """
        mask = w_meas > 0.0
        if not np.any(mask):
            return
        old_conf = self.conf[mask]
        new_conf = old_conf + w_meas[mask]
        self.d[mask] = (
            old_conf * self.d[mask] + w_meas[mask] * d_meas[mask]
        ) / new_conf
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

    def boundary_indices(self, end_index, width):
        """
        Return the indices of the first/last 'width' knots,
        ordered from the junction inward.
        """
        width = min(width, len(self.d))

        if end_index == 0:
            return list(range(width))
        else:
            return list(range(len(self.d) - 1, len(self.d) - width - 1, -1))

    def get_map_points(self):
        """Reconstruct this segment's current best-estimate centreline, in
        MAP frame, from its persistent (s, d) knot state."""
        return [
            self.axis_p0_map + self.direction * s + self.perp * d
            for s, d in zip(self.s_knots, self.d)
        ]

    # --------------------------------------------------------------------
    # V2 -- intra-segment shape continuation
    # --------------------------------------------------------------------
    def diffuse_interior(self, iterations, weight, max_confidence):
        """
        V2 ADDITION. `propagate_topology` (in RoadStateGraph) only ever
        touches a segment's two ENDPOINT knots. Every knot in between was,
        in V1, coupled to nothing except the OSM-pull term in `predict()` --
        so as soon as a stretch of this segment stopped being observed, its
        knots decayed toward the OSM line independently of whatever shape
        the REST of this same segment was actually showing. That mismatch
        between "endpoint nudged toward a real neighbour" and "interior
        knots already decayed toward OSM" is exactly the unnatural bend.

        This method closes that gap by treating this segment's own knot
        chain the same way `propagate_topology` treats a junction: adjacent
        knots (i, i+1) are blended toward each other using the SAME
        precision-weighted rule used everywhere else in this file. Run
        forward-then-backward, this lets a confidently observed stretch's
        shape (and, because the blend chains knot-to-knot, its local slope
        -- i.e. its heading) bleed gradually into the unobserved knots next
        to it, so the road continues smoothly past the edge of what the
        costmap actually showed, instead of snapping back toward OSM the
        instant observations stop.

        Because a confident knot's blended value stays very close to its
        own value (the precision weighting favours it heavily) while its
        confidence only ever increases (blended_conf = sum, capped), this
        cannot degrade an already-confident, well-observed knot -- it can
        only extend that confidence outward toward its neighbours, weaker
        with each additional knot away from real evidence, so far-enough
        knots still fall back to OSM eventually (the "OSM is the lowest-
        precision fallback" behaviour is preserved, just no longer a hard
        cliff at the edge of the observed region).

        CAVEAT (documented, not hidden): because confidence here is a
        scalar proxy rather than a real covariance, a knot's "borrowed"
        confidence can, over many ticks, cycle back and forth between two
        neighbours and appear slightly more certain than the evidence
        actually justifies (mild double-counting). This is bounded by the
        `max_confidence` cap and is an accepted, explicitly-flagged
        approximation for V2 -- the real fix is the covariance-based
        estimator / factor graph planned for V3+.
        """
        n = len(self.d)
        if n < 2:
            return
        for _ in range(max(0, int(iterations))):
            # forward pass: information travels toward increasing s
            for i in range(n - 1):
                self._blend_pair(i, i + 1, weight, max_confidence)
            # backward pass: same rule, the other direction, so a single
            # call to diffuse_interior() lets information travel both ways
            # along the chain instead of only "downhill" in one direction.
            for i in range(n - 1, 0, -1):
                self._blend_pair(i, i - 1, weight, max_confidence)

    def _blend_pair(self, i, j, weight, max_confidence):
        """One precision-weighted blend between two knots of THIS segment's
        own chain -- algebraically identical to the cross-segment blend in
        `RoadStateGraph.propagate_topology`, just applied to (i, j) = two
        adjacent knots instead of two segments' endpoints."""
        total_conf = self.conf[i] + self.conf[j]
        if total_conf < 1e-9:
            return  # neither knot has any evidence yet -- nothing to share
        blended_d = (self.conf[i] * self.d[i] + self.conf[j] * self.d[j]) / total_conf
        blended_conf = min(total_conf, max_confidence)
        self.d[i] += weight * (blended_d - self.d[i])
        self.d[j] += weight * (blended_d - self.d[j])
        self.conf[i] += weight * (blended_conf - self.conf[i])
        self.conf[j] += weight * (blended_conf - self.conf[j])


class RoadStateGraph:
    """
    Owns every currently-relevant SegmentState and the static junction
    topology table, and orchestrates the three Stage-3 steps that run every
    tick: predict-all, then (after Stage 2 has fused this tick's
    measurements into whichever segments were actually observed) propagate
    across topology, then forget anything that's been unobserved too long.

    The topology propagation step here is a deliberately simple stand-in
    for what a real junction FACTOR will do in a later, graph-optimization
    based version: it performs a small, fixed number of Gauss-Seidel style
    sweeps over the (segment, end) <-> (neighbour, neighbour_end) links,
    blending each pair's endpoint state via the SAME precision-weighted
    rule `SegmentState.fuse` uses for measurements. This is an
    APPROXIMATION of a joint solve (a real factor graph would solve all
    links simultaneously and exactly); a few sweeps per tick is enough to
    visibly demonstrate neighbour-to-neighbour influence in V1 without
    requiring a solver dependency yet.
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
            sid_a, end_a, sid_b, end_b = (
                flat_ints[i],
                flat_ints[i + 1],
                flat_ints[i + 2],
                flat_ints[i + 3],
            )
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
    def diffuse_all_interiors(self, iterations, weight, max_confidence):
        """
        V2 ADDITION. Runs AFTER this tick's Stage-2 measurement fuse() calls
        and BEFORE cross-segment `propagate_topology`, for every tracked
        segment. See `SegmentState.diffuse_interior` for what this actually
        does and why it's the fix for the "bends back to OSM past the
        observed region" symptom. Running this before topology propagation
        (rather than after) means the endpoint value handed to a neighbour
        already reflects this segment's own extrapolated shape, not just
        whatever the last raw measurement happened to be.
        """
        for state in self.states.values():
            state.diffuse_interior(iterations, weight, max_confidence)

    # --------------------------------------------------------------------
    def propagate_topology(self, iterations, propagation_weight, max_confidence):
        """
        STAGE 3 TOPOLOGY-AWARE PROPAGATION. After every segment has
        predicted and fused this tick's measurement (if any), sweep over
        every known junction link and blend the two sides' endpoint
        estimates. This is the mechanism that lets an OBSERVED segment's
        corrected geometry influence an UNOBSERVED neighbour -- the
        published road extends smoothly past the edge of the current
        costmap because that neighbour's endpoint got pulled toward
        something real, not because it was left untouched or snapped to
        OSM.

        `propagation_weight` in [0, 1] scales how much of a full precision-
        weighted blend is applied per sweep (1.0 = the same fusion rule
        `SegmentState.fuse` uses for real measurements; smaller values
        propagate more gradually per tick, which can look smoother across
        several ticks at the cost of slower convergence -- tune per your
        preference, see the tuning guide).
        """
        window = 5

        weights = [1.0, 0.7, 0.4, 0.2]

        for _ in range(max(0, int(iterations))):

            for (sid, end), neighbours in self.topology.items():

                state = self.states.get(sid)
                if state is None:
                    continue

                self_idx = state.boundary_indices(end, window)

                for nb_sid, nb_end in neighbours:

                    nb_state = self.states.get(nb_sid)
                    if nb_state is None:
                        continue

                    nb_idx = nb_state.boundary_indices(nb_end, window)

                    n = min(len(self_idx), len(nb_idx))

                    for k in range(n):

                        i = self_idx[k]
                        j = nb_idx[k]

                        conf_a = state.conf[i]
                        conf_b = nb_state.conf[j]

                        total = conf_a + conf_b

                        if total < 1e-9:
                            continue

                        blended_d = (
                            conf_a * state.d[i] + conf_b * nb_state.d[j]
                        ) / total

                        blended_conf = min(total, max_confidence)

                        w = propagation_weight * weights[min(k, len(weights) - 1)]

                        state.d[i] += w * (blended_d - state.d[i])
                        nb_state.d[j] += w * (blended_d - nb_state.d[j])

                        state.conf[i] += w * (blended_conf - state.conf[i])
                        nb_state.conf[j] += w * (
                            blended_conf - nb_state.conf[j]
                        )  # FIX ME

    # --------------------------------------------------------------------
    def forget_stale(
        self, road_forget_ticks, forget_confidence_threshold, max_confidence
    ):
        """Drop any segment state that has gone unobserved for a long time
        AND has decayed below a minimal confidence -- mirrors the old
        node's road_forget_frames, just phrased against the new state."""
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
class RoadAssociationV1Node(Node):
    def __init__(self):
        super().__init__("road_association_v1")
        self._declare_params()
        self.cfg = self._read_params()
        if not self.cfg["osm_file"]:
            self.get_logger().error(
                "Parameter 'osm_file' is empty. road_association_v1 needs the "
                "SAME osm_file / reference_latitude / reference_longitude that "
                "osm_context uses, or segment IDs will not line up."
            )
        self.road_graph = RoadGraph(
            self.cfg["osm_file"],
            self.cfg["reference_latitude"],
            self.cfg["reference_longitude"],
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

        # --- STAGE 3 persistent state manager (the actual new architecture) ---
        self.state_graph = RoadStateGraph()

        # subscriptions
        self.create_subscription(PoseStamped, "/matched_pose", self._on_pose, 10)
        self.create_subscription(Int32, "/matched_segment_id", self._on_segment, 10)
        self.create_subscription(
            Float32, "/matched_segment_confidence", self._on_confidence, 10
        )
        self.create_subscription(
            LocalNetwork, "/osm_local_network", self._on_network, 10
        )
        self.create_subscription(OccupancyGrid, "/fused_costmap", self._on_costmap, 10)

        # NOTE: /velodyne_points is intentionally NOT subscribed in V1 -- see
        # the module docstring. /fused_costmap remains the sole observation
        # source.

        topology_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            Int32MultiArray, "/osm_segment_topology", self._on_topology, topology_qos
        )

        # publishers
        self.pub_centerlines = self.create_publisher(
            MarkerArray, "/associated_centerlines", 10
        )
        self.pub_current_road = self.create_publisher(
            Marker, "/current_associated_road", 10
        )
        self.pub_branches = self.create_publisher(
            MarkerArray, "/associated_branches", 10
        )
        self.pub_branch_labels = self.create_publisher(
            MarkerArray, "/associated_branch_labels", 10
        )
        self.pub_text = self.create_publisher(Marker, "/road_association_text", 10)
        self.pub_debug = self.create_publisher(
            MarkerArray, "/road_association_debug", 10
        )

        period = 1.0 / max(self.cfg["publish_rate"], 0.1)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info(
            "road_association_v1 (persistent-state prototype) started."
        )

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
            # --- persistent state (Stage 3 -- the new part) ---
            "knot_spacing": 2.0,
            "max_confidence": 8.0,
            "confidence_decay_per_tick": 0.03,
            "osm_pull_rate": 0.02,
            "measurement_gain": 1.0,
            # --- V2: intra-segment shape continuation (NEW) ---
            # Couples a segment's own knots to each other along its length,
            # so a confidently observed stretch's shape/heading extends
            # into that SAME segment's unobserved knots instead of them
            # falling back to OSM independently. See SegmentState.
            # diffuse_interior for the full explanation.
            "intra_segment_diffusion_iterations": 3,
            "intra_segment_diffusion_weight": 0.5,
            "topology_propagation_iterations": 2,
            "topology_propagation_weight": 0.5,
            "road_forget_ticks": 40,
            "forget_confidence_threshold": 0.05,
            "strong_confidence_threshold": 0.6,
            "partial_confidence_threshold": 0.25,
            "minimum_publish_confidence": 0.05,
            # --- diagnostic-only raw branch visualization (not persisted) ---
            "branch_radius": 3.0,
            "minimum_branch_length": 0.6,
            "minimum_branch_confidence": 0.12,
            # --- visualization ---
            "text_size": 0.3,
            "line_width": 0.08,
            "marker_lifetime": 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_params(self):
        names = [
            "osm_file",
            "reference_latitude",
            "reference_longitude",
            "map_frame",
            "base_frame",
            "publish_rate",
            "maximum_projection_distance",
            "local_expand_depth",
            "search_corridor_width",
            "search_corridor_margin",
            "road_is_low_cost",
            "road_mask_threshold",
            "closing_kernel_size",
            "minimum_component_area",
            "association_distance",
            "knot_spacing",
            "max_confidence",
            "confidence_decay_per_tick",
            "osm_pull_rate",
            "measurement_gain",
            "intra_segment_diffusion_iterations",
            "intra_segment_diffusion_weight",
            "topology_propagation_iterations",
            "topology_propagation_weight",
            "road_forget_ticks",
            "forget_confidence_threshold",
            "strong_confidence_threshold",
            "partial_confidence_threshold",
            "minimum_publish_confidence",
            "branch_radius",
            "minimum_branch_length",
            "minimum_branch_confidence",
            "text_size",
            "line_width",
            "marker_lifetime",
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
    # frame / grid helpers (unchanged from road_association.py)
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
        lx, ly = (col + 0.5) * costmap.info.resolution, (
            row + 0.5
        ) * costmap.info.resolution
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

    def _select_best_component(
        self, road_mask, corridor_mask, costmap, p0_base, p1_base
    ):
        """Unchanged in spirit from road_association.py: keep whichever
        connected component the corridor touches, in FULL extent, scored by
        distance+heading agreement with the projected OSM segment. The
        returned score doubles as this tick's MEASUREMENT CONFIDENCE
        multiplier in Stage 3 -- a clean, well-aligned recovery contributes
        a bigger w_meas than a marginal one."""
        labeled, _ = cc_label(road_mask, structure=np.ones((3, 3)))
        touched = [
            int(l) for l in np.unique(labeled[corridor_mask.astype(bool)]) if l != 0
        ]
        if not touched:
            return None, 0.0
        seg_heading = math.atan2(p1_base[1] - p0_base[1], p1_base[0] - p0_base[0])
        best = None
        for label in touched:
            component = labeled == label
            area_m2 = float(component.sum()) * costmap.info.resolution**2
            if area_m2 < self.cfg["minimum_component_area"]:
                continue
            rows, cols = np.nonzero(component)
            world_pts = np.array(
                [
                    self._grid_to_world(costmap, int(r), int(c))
                    for r, c in zip(rows, cols)
                ],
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
            distance_score = max(
                0.0, 1.0 - distance / max(self.cfg["association_distance"], 1e-6)
            )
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
            np.array(self._grid_to_world(costmap, int(r), int(c))) for r, c in chain
        ]

    def _skeleton_diameter_path(self, skeleton):
        """Unchanged from road_association.py: double-BFS shortest-path
        diameter, giving the main through-path without loops/backtracking."""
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
            far = max(
                parent.keys(),
                key=lambda p: math.hypot(p[0] - start[0], p[1] - start[1]),
            )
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
        as (s, d) pairs relative to a segment's own OSM axis. This is the
        exact same Frenet re-parameterization `_fit_road_curve` used to
        use -- V1 stops here instead of also fitting a spline, because the
        persistent SegmentState is what does the temporal smoothing now.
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
        Multiple raw samples landing in the same bin (e.g. from a skeleton
        loop / self-intersection artifact) are averaged together -- this is
        the same structural anti-loop mechanism `_fit_road_curve` used
        (a function of s cannot be multi-valued), just without the spline
        fit on top. Returns (d_meas, w_meas), both aligned to s_knots:
        w_meas[i] = 0 means no sample landed in that knot's bin this tick.
        """
        n = len(s_knots)
        d_meas = np.zeros(n)
        w_meas = np.zeros(n)
        if len(s) == 0:
            return d_meas, w_meas
        # nearest-knot assignment (knots are evenly spaced, so this is a
        # simple clip+round rather than a full searchsorted).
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

    # ------------------------------------------------------------------
    # main pipeline
    # ------------------------------------------------------------------
    def _on_timer(self):
        if (
            self.latest_network is None
            or self.latest_costmap is None
            or self.latest_pose is None
        ):
            return
        try:
            tf_map_to_base = self.tf_buffer.lookup_transform(
                self.base_frame, self.map_frame, Time()
            )
            tf_base_to_map = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return

        costmap = self.latest_costmap
        occ_raw = np.array(costmap.data, dtype=np.int16).reshape(
            costmap.info.height, costmap.info.width
        )
        known = occ_raw >= 0
        road_mask_full = np.zeros_like(occ_raw, dtype=bool)
        relevant_mask = np.zeros_like(occ_raw, dtype=bool)

        segment_ids = [s.segment_id for s in self.latest_network.visible_segments]
        if not segment_ids:
            self._publish_empty()
            self._publish_debug_masks(costmap, {}, road_mask_full, relevant_mask)
            return

        # Which segments should have a persistent state this tick: the
        # visible network, plus a neighbour expansion from the current HMM
        # segment (same idea as the old node's local_expand_depth).
        desired_sids = set(segment_ids)
        if self.latest_segment_id is not None and self.cfg["local_expand_depth"] > 0:
            desired_sids |= self._expand_neighbor_segments(
                self.latest_segment_id, int(self.cfg["local_expand_depth"])
            )
        for sid in desired_sids:
            self.state_graph.ensure_state(
                sid, self.road_graph, self.cfg["knot_spacing"]
            )

        # --- STAGE 3, step 1: PREDICT every tracked segment, unconditionally ---
        self.state_graph.predict_all(
            self.cfg["confidence_decay_per_tick"],
            self.cfg["osm_pull_rate"],
            self.cfg["max_confidence"],
        )

        robot_xy = np.array(
            [self.latest_pose.pose.position.x, self.latest_pose.pose.position.y]
        )
        projected = {}
        observed_branches = []  # diagnostic-only, never persisted

        road_mask = self._threshold_crop(occ_raw, known)
        road_mask = self._clean_mask(
            road_mask,
            costmap.info.resolution,
        )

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

            corridor_mask = self._build_corridor_mask(
                costmap,
                p0_base,
                p1_base,
            )

            component_mask, component_score = self._select_best_component(
                road_mask,
                corridor_mask,
                costmap,
                p0_base,
                p1_base,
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
            main_points_map = self._transform_points(
                main_points_base, self.base_frame, tf_base_to_map
            )
            state = self.state_graph.states.get(sid)
            if state is None:
                continue
            s_raw, d_raw = self._project_to_frenet(
                main_points_map, state.axis_p0_map, state.axis_p1_map
            )
            d_meas, w_meas = self._bin_measurements(s_raw, d_raw, state.s_knots)
            w_meas = w_meas * component_score * self.cfg["measurement_gain"]

            # --- STAGE 3, step 2: MEASUREMENT UPDATE for this segment ---
            state.fuse(d_meas, w_meas, self.cfg["max_confidence"])

            # --- diagnostic-only raw branch visualization (NOT persisted, NOT fed into any state) ---
            observed_branches.extend(
                self._extract_diagnostic_branches(
                    skeleton, main_path, costmap, p0_base, p1_base
                )
            )

        # --- V2, STAGE 3 step 2.5: INTRA-SEGMENT SHAPE CONTINUATION ---
        # Runs after every segment's own fuse() this tick, before
        # cross-segment topology propagation, so a neighbour receives this
        # segment's already-extrapolated endpoint rather than a raw,
        # un-smoothed last measurement.
        self.state_graph.diffuse_all_interiors(
            self.cfg["intra_segment_diffusion_iterations"],
            self.cfg["intra_segment_diffusion_weight"],
            self.cfg["max_confidence"],
        )

        # --- STAGE 3, step 3: TOPOLOGY-AWARE PROPAGATION across junctions ---
        self.state_graph.propagate_topology(
            self.cfg["topology_propagation_iterations"],
            self.cfg["topology_propagation_weight"],
            self.cfg["max_confidence"],
        )

        # --- STAGE 3, step 4 (housekeeping): forget long-unobserved, low-confidence segments ---
        self.state_graph.forget_stale(
            self.cfg["road_forget_ticks"],
            self.cfg["forget_confidence_threshold"],
            self.cfg["max_confidence"],
        )

        self._publish_debug_masks(costmap, projected, road_mask_full, relevant_mask)
        if not projected:
            self._publish_empty(projected)
            return
        self._publish_state_markers(tf_map_to_base, segment_ids, observed_branches)

    def _build_corridor_mask(self, costmap, p0_base, p1_base):
        mask = np.zeros(
            (costmap.info.height, costmap.info.width),
            dtype=np.uint8,
        )

        r0, c0 = self._world_to_grid(costmap, p0_base[0], p0_base[1])
        r1, c1 = self._world_to_grid(costmap, p1_base[0], p1_base[1])

        thickness = max(
            1,
            int(round(self.cfg["search_corridor_width"] / costmap.info.resolution)),
        )

        cv2.line(
            mask,
            (c0, r0),
            (c1, r1),
            1,
            thickness=thickness,
        )

        return mask

    def _expand_neighbor_segments(self, root_sid, depth):
        """Unchanged from road_association.py: BFS out through
        RoadGraph.neighbors() up to `depth` hops."""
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

    def _extract_diagnostic_branches(
        self, skeleton, main_path, costmap, p0_base, p1_base
    ):
        """
        Raw, per-frame, UNPERSISTED branch visualization -- kept only so V1
        has RViz-visible parity with the old node's /associated_branches
        debug view. These are NOT fed into any SegmentState and have no
        identity across frames; persistent branch tracking is explicitly a
        V2+ item (see the roadmap).
        """
        main_set = set(main_path)
        residual = skeleton.copy()
        for r, c in main_set:
            residual[r, c] = False
        if not residual.any():
            return []
        labeled, num = cc_label(residual, structure=np.ones((3, 3)))
        branches = []
        for label in range(1, num + 1):
            comp = labeled == label
            path = self._skeleton_diameter_path(comp)
            if len(path) < 2:
                continue
            pts = self._grid_chain_to_world(path, costmap)
            min_dist = min(
                float(np.min([np.linalg.norm(pt - p0_base) for pt in pts])),
                float(np.min([np.linalg.norm(pt - p1_base) for pt in pts])),
            )
            if min_dist > self.cfg["branch_radius"]:
                continue
            length = (
                float(np.sum(np.linalg.norm(np.diff(np.array(pts), axis=0), axis=1)))
                if len(pts) > 1
                else 0.0
            )
            if length < self.cfg["minimum_branch_length"]:
                continue
            branches.append(pts)
        return branches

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

    def _publish_state_markers(self, tf_map_to_base, segment_ids, observed_branches):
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
            coast_frac = min(
                1.0,
                state.ticks_since_observation / max(self.cfg["road_forget_ticks"], 1),
            )
            alpha = max(0.35, 1.0 - 0.6 * coast_frac)
            arr.markers.append(
                self._line_marker(
                    "associated_centerlines", mid, pts_base, color, line_w, alpha=alpha
                )
            )
            mid += 1
            label = f"Segment {sid}\nConfidence {conf:.2f}\n{status}"
            if state.ticks_since_observation > 0:
                label += f"\n(coasting {state.ticks_since_observation}t)"
            arr.markers.append(
                self._text_marker(
                    "associated_centerlines",
                    mid,
                    pts_base[len(pts_base) // 2],
                    label,
                    text_sz,
                    color,
                )
            )
            mid += 1
            if status == MATCHED:
                matched += 1
            elif status == PARTIAL:
                partial += 1
        self.pub_centerlines.publish(arr)

        current_state = self.state_graph.states.get(self.latest_segment_id)
        if (
            current_state is not None
            and current_state.mean_confidence(max_conf) >= min_conf
        ):
            pts_base = self._transform_points(
                current_state.get_map_points(), self.map_frame, tf_map_to_base
            )
            current_marker = self._line_marker(
                "current_associated_road", 0, pts_base, (1.0, 1.0, 0.0), line_w * 1.5
            )
        else:
            current_marker = self._base_marker(
                "current_associated_road", 0, Marker.LINE_STRIP, action=Marker.DELETE
            )
        self.pub_current_road.publish(current_marker)

        branch_arr, label_arr = MarkerArray(), MarkerArray()
        for i, pts in enumerate(observed_branches):
            branch_arr.markers.append(
                self._line_marker(
                    "associated_branches", i, pts, (0.6, 0.6, 0.6), line_w
                )
            )
            mid_pt = pts[len(pts) // 2]
            label_arr.markers.append(
                self._text_marker(
                    "associated_branch_labels", i, mid_pt, f"Branch {i}", text_sz
                )
            )
        self.pub_branches.publish(branch_arr)
        self.pub_branch_labels.publish(label_arr)

        summary = (
            f"segments: {len(segment_ids)}  matched: {matched}  partial: {partial}\n"
            f"current seg {self.latest_segment_id}\n"
            f"active persistent states: {len(self.state_graph.states)}"
        )
        self.pub_text.publish(
            self._text_marker("road_association_text", 0, (0.0, 1.5), summary, text_sz)
        )

    def _publish_debug_masks(
        self, costmap, projected, road_mask_full=None, relevant_mask=None
    ):
        debug_arr = MarkerArray()
        mid = 0
        for sid in projected:
            p0, p1 = projected[sid]
            debug_arr.markers.append(
                self._line_marker(
                    "search_corridor",
                    mid,
                    [p0, p1],
                    (0.2, 0.6, 1.0),
                    self.cfg["search_corridor_width"],
                    alpha=0.12,
                )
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
                m.points.append(
                    self._to_point(self._grid_to_world(costmap, ry * step, rx * step))
                )
            debug_arr.markers.append(m)
        if relevant_mask is not None and relevant_mask.any():
            ys, xs = np.where(relevant_mask[::step, ::step])
            m = self._base_marker("relevant_mask", 0, Marker.POINTS)
            m.scale.x = m.scale.y = point_size
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 0.5
            for ry, rx in zip(ys.tolist(), xs.tolist()):
                m.points.append(
                    self._to_point(self._grid_to_world(costmap, ry * step, rx * step))
                )
            debug_arr.markers.append(m)
        self.pub_debug.publish(debug_arr)

    def _publish_empty(self, projected=None):
        self.pub_centerlines.publish(MarkerArray())
        self.pub_branches.publish(MarkerArray())
        self.pub_branch_labels.publish(MarkerArray())
        self.pub_current_road.publish(
            self._base_marker(
                "current_associated_road", 0, Marker.LINE_STRIP, action=Marker.DELETE
            )
        )
        note = (
            "no expected roads in range"
            if not projected
            else "no road recovered from costmap"
        )
        self.pub_text.publish(
            self._text_marker(
                "road_association_text", 0, (0.0, 1.5), note, self.cfg["text_size"]
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = RoadAssociationV1Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
