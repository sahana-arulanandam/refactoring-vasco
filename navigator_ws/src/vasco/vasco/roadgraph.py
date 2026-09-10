#!/usr/bin/env python3
"""
roadgraph.py

Reusable road-network geometry module for Vasco.

This module is a pure-Python / numpy geometry library. It contains no ROS
code (no publishers, subscribers, timers, markers, parameters, or Node
class). It exposes a single class, ``RoadGraph``, that loads an OpenStreetMap
(.osm) XML file and converts it into a graph of straight-line road segments,
following exactly the same loading, segmentation, and adjacency-construction
logic used by the map matching package's ``map_matching_node.py``.

Downstream consumers (e.g. ``osm_context.py``) will receive a matched pose
and matched segment id from the map matcher, and use this module to look up:
    - the current road
    - neighbouring roads
    - nearby intersections
    - the expected local road network
"""

import xml.etree.ElementTree as ET
from collections import defaultdict
from typing import Dict, FrozenSet, List, Tuple

import numpy as np

try:
    from scipy.spatial import KDTree
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "RoadGraph requires scipy (scipy.spatial.KDTree) to be installed."
    ) from exc


# ── coordinate helpers ────────────────────────────────────────────────────────
# Reused verbatim from map_matching_node.py so that RoadGraph's XY frame is
# identical to the map matcher's XY frame.

DEG2M_LAT = 111_320.0


def _m_per_deg_lon(ref_lat: float) -> float:
    return DEG2M_LAT * np.cos(np.radians(ref_lat))


def latlon_to_xy(lat, lon, rlat, rlon) -> np.ndarray:
    return np.array([(lon - rlon) * _m_per_deg_lon(rlat),
                      (lat - rlat) * DEG2M_LAT], dtype=np.float64)


def xy_to_latlon(x, y, rlat, rlon) -> Tuple[float, float]:
    return (rlat + y / DEG2M_LAT,
            rlon + x / _m_per_deg_lon(rlat))


# ── OSM loading constants ─────────────────────────────────────────────────────
# Identical to map_matching_node.py so that segment ordering / segmentation /
# adjacency are reproduced exactly.

ROAD_TAGS = {
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "unclassified", "residential", "service",
    "motorway_link", "trunk_link", "primary_link",
    "secondary_link", "tertiary_link",
    "living_street", "road",
}
MAX_SEG_LEN = 25.0    # metres — ensures KDTree midpoint is always close
ADJ_RADIUS_M = 1.5    # metres — two endpoints within this share a junction


def _split(p1: np.ndarray, p2: np.ndarray) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Divide a long way segment into shorter pieces of at most MAX_SEG_LEN.

    Identical to the segmentation algorithm inside map_matching_node.py so
    that generated segment ordering remains the same.
    """
    L = float(np.linalg.norm(p2 - p1))
    if L < 0.1:
        return []
    n = max(1, int(np.ceil(L / MAX_SEG_LEN)))
    pts = [p1 + (p2 - p1) * (i / n) for i in range(n + 1)]
    return [(pts[i], pts[i + 1]) for i in range(n)]


class RoadGraph:
    """
    Reusable road-network geometry graph.

    All segments are stored as numpy arrays for efficiency:
        p1, p2      : segment endpoints            (N, 2)
        mid         : segment midpoints             (N, 2)
        hdg         : segment headings (radians)    (N,)
        seg         : direction vectors (p2 - p1)    (N, 2)
        dot         : seg . seg (for projection)     (N,)
        kd          : KDTree over segment midpoints, for nearest-segment queries
        adj         : Dict[int, FrozenSet[int]] adjacency graph keyed by
                      segment index, built once at load time via endpoint
                      proximity (ADJ_RADIUS_M).

    The OSM file is parsed exactly once, during construction.
    """

    def __init__(self, osm_path: str, reference_latitude: float, reference_longitude: float):
        ref_lat = reference_latitude
        ref_lon = reference_longitude

        root = ET.parse(osm_path).getroot()

        raw: Dict[str, Tuple[float, float]] = {}
        for elem in root.iter('node'):
            nid, lat, lon = elem.get('id'), elem.get('lat'), elem.get('lon')
            if nid and lat and lon:
                raw[nid] = (float(lat), float(lon))

        p1l: List[np.ndarray] = []
        p2l: List[np.ndarray] = []
        for way in root.iter('way'):
            hw = next((t.get('v') for t in way.iter('tag')
                       if t.get('k') == 'highway'), None)
            if hw not in ROAD_TAGS:
                continue
            refs = [nd.get('ref') for nd in way.iter('nd') if nd.get('ref')]
            for i in range(len(refs) - 1):
                n1, n2 = raw.get(refs[i]), raw.get(refs[i + 1])
                if n1 and n2:
                    p1 = latlon_to_xy(n1[0], n1[1], ref_lat, ref_lon)
                    p2 = latlon_to_xy(n2[0], n2[1], ref_lat, ref_lon)
                    for sp1, sp2 in _split(p1, p2):
                        p1l.append(sp1)
                        p2l.append(sp2)

        self.p1 = np.array(p1l, dtype=np.float64)   # (N,2)
        self.p2 = np.array(p2l, dtype=np.float64)   # (N,2)
        self.mid = (self.p1 + self.p2) / 2.0
        seg = self.p2 - self.p1
        self.hdg = np.arctan2(seg[:, 1], seg[:, 0])  # (N,)
        self.dot = np.einsum('ij,ij->i', seg, seg)   # (N,) for projection
        self.seg = seg                                # (N,2)
        self.n = len(self.p1)
        self.kd = KDTree(self.mid) if self.n > 0 else None

        self._rlat = ref_lat
        self._rlon = ref_lon

        # ── Pre-compute adjacency graph ──────────────────────────────────────
        # Build KDTree on all 2N endpoints. For each endpoint of each segment,
        # find every other segment whose endpoint lies within ADJ_RADIUS_M.
        self.adj: Dict[int, FrozenSet[int]] = {}
        if self.n > 0:
            endpoints = np.vstack([self.p1, self.p2])  # (2N,2)
            ep_kd = KDTree(endpoints)
            tmp: Dict[int, set] = defaultdict(set)
            for i in range(self.n):
                for ep in (self.p1[i], self.p2[i]):
                    for raw_idx in ep_kd.query_ball_point(ep, r=ADJ_RADIUS_M):
                        j = raw_idx % self.n   # p1 indices 0..N-1, p2 indices N..2N-1
                        if j != i:
                            tmp[i].add(j)
            self.adj = {k: frozenset(v) for k, v in tmp.items()}

    # ── KDTree query ─────────────────────────────────────────────────────────

    def query(self, position_xy: np.ndarray, k: int) -> np.ndarray:
        """Return the indices of the nearest k road segments to position_xy."""
        if self.kd is None:
            return np.array([], dtype=int)
        k = min(k, self.n)
        _, idx = self.kd.query(position_xy, k=k)
        return np.atleast_1d(idx)

    # ── Single-segment projection ─────────────────────────────────────────────

    def proj_point(self, position_xy: np.ndarray, segment_id: int) -> np.ndarray:
        """Project an arbitrary point onto the specified road segment."""
        p1 = self.p1[segment_id]
        d = float(self.dot[segment_id])
        if d < 1e-10:
            return p1.copy()
        t = float(np.clip(np.dot(position_xy - p1, self.seg[segment_id]) / d, 0.0, 1.0))
        return p1 + t * self.seg[segment_id]

    # ── Adjacency lookup ─────────────────────────────────────────────────────

    def neighbors(self, segment_id: int) -> FrozenSet[int]:
        """Return the set of neighbouring segment IDs (no probabilities)."""
        return self.adj.get(segment_id, frozenset())

    # ── Segment accessors ────────────────────────────────────────────────────

    def segment_points(self, segment_id: int) -> Tuple[np.ndarray, np.ndarray]:
        """Return (start point, end point) for the given segment."""
        return self.p1[segment_id], self.p2[segment_id]

    def segment_length(self, segment_id: int) -> float:
        """Return the length of the given segment, in metres."""
        return float(np.linalg.norm(self.seg[segment_id]))

    def heading(self, segment_id: int) -> float:
        """Return the heading (radians) of the given segment."""
        return float(self.hdg[segment_id])

    # ── Coordinate conversion passthroughs ───────────────────────────────────
    # Convenience wrappers reusing the same lat/lon <-> xy convention as the
    # map matcher, anchored at this graph's reference point.

    def latlon_to_xy(self, lat: float, lon: float) -> np.ndarray:
        return latlon_to_xy(lat, lon, self._rlat, self._rlon)

    def xy_to_latlon(self, x: float, y: float) -> Tuple[float, float]:
        return xy_to_latlon(x, y, self._rlat, self._rlon)
