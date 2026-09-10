#!/usr/bin/env python3
"""
Reusable road-network geometry module shared by osm_ws nodes.

This mirrors the road segmentation, XY projection, midpoint KDTree, and
endpoint-adjacency logic used by navigator_ws/src/vasco/vasco/roadgraph.py.
The extra metadata arrays are only for osm_ws visualization/debug logging.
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


DEG2M_LAT = 111_320.0


def _m_per_deg_lon(ref_lat: float) -> float:
    return DEG2M_LAT * np.cos(np.radians(ref_lat))


def latlon_to_xy(lat, lon, rlat, rlon) -> np.ndarray:
    return np.array(
        [(lon - rlon) * _m_per_deg_lon(rlat), (lat - rlat) * DEG2M_LAT],
        dtype=np.float64,
    )


def xy_to_latlon(x, y, rlat, rlon) -> Tuple[float, float]:
    return (
        rlat + y / DEG2M_LAT,
        rlon + x / _m_per_deg_lon(rlat),
    )


ROAD_TAGS = {
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "unclassified", "residential", "service",
    "motorway_link", "trunk_link", "primary_link",
    "secondary_link", "tertiary_link",
    "living_street", "road",
}
MAX_SEG_LEN = 25.0
ADJ_RADIUS_M = 1.5


def _split(p1: np.ndarray, p2: np.ndarray) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Divide a long way segment into shorter pieces of at most MAX_SEG_LEN."""
    length = float(np.linalg.norm(p2 - p1))
    if length < 0.1:
        return []
    count = max(1, int(np.ceil(length / MAX_SEG_LEN)))
    pts = [p1 + (p2 - p1) * (i / count) for i in range(count + 1)]
    return [(pts[i], pts[i + 1]) for i in range(count)]


class RoadGraph:
    """Reusable road-network geometry graph."""

    def __init__(self, osm_path: str, reference_latitude: float, reference_longitude: float):
        ref_lat = reference_latitude
        ref_lon = reference_longitude

        self.osm_path = osm_path

        root = ET.parse(osm_path).getroot()

        raw: Dict[str, Tuple[float, float]] = {}
        for elem in root.iter("node"):
            nid, lat, lon = elem.get("id"), elem.get("lat"), elem.get("lon")
            if nid and lat and lon:
                raw[nid] = (float(lat), float(lon))

        p1l: List[np.ndarray] = []
        p2l: List[np.ndarray] = []
        road_types: List[str] = []
        road_names: List[str] = []
        source_way_ids: List[str] = []

        for way in root.iter("way"):
            tags = {tag.get("k"): tag.get("v") for tag in way.iter("tag")}
            highway = tags.get("highway")
            if highway not in ROAD_TAGS:
                continue

            refs = [nd.get("ref") for nd in way.iter("nd") if nd.get("ref")]
            for i in range(len(refs) - 1):
                n1, n2 = raw.get(refs[i]), raw.get(refs[i + 1])
                if n1 and n2:
                    p1 = latlon_to_xy(n1[0], n1[1], ref_lat, ref_lon)
                    p2 = latlon_to_xy(n2[0], n2[1], ref_lat, ref_lon)
                    for sp1, sp2 in _split(p1, p2):
                        p1l.append(sp1)
                        p2l.append(sp2)
                        road_types.append(highway)
                        road_names.append(tags.get("name", ""))
                        source_way_ids.append(way.get("id", ""))

        self.p1 = np.array(p1l, dtype=np.float64)
        self.p2 = np.array(p2l, dtype=np.float64)
        self.mid = (self.p1 + self.p2) / 2.0
        seg = self.p2 - self.p1
        self.hdg = np.arctan2(seg[:, 1], seg[:, 0]) if len(seg) else np.array([])
        self.dot = np.einsum("ij,ij->i", seg, seg) if len(seg) else np.array([])
        self.seg = seg
        self.n = len(self.p1)
        self.kd = KDTree(self.mid) if self.n > 0 else None

        self.road_types = road_types
        self.road_names = road_names
        self.source_way_ids = source_way_ids

        self._rlat = ref_lat
        self._rlon = ref_lon

        self.adj: Dict[int, FrozenSet[int]] = {}
        if self.n > 0:
            endpoints = np.vstack([self.p1, self.p2])
            ep_kd = KDTree(endpoints)
            tmp: Dict[int, set] = defaultdict(set)
            for i in range(self.n):
                for ep in (self.p1[i], self.p2[i]):
                    for raw_idx in ep_kd.query_ball_point(ep, r=ADJ_RADIUS_M):
                        j = raw_idx % self.n
                        if j != i:
                            tmp[i].add(j)
            self.adj = {k: frozenset(v) for k, v in tmp.items()}

    def query(self, position_xy: np.ndarray, k: int) -> np.ndarray:
        """Return the indices of the nearest k road segments to position_xy."""
        if self.kd is None:
            return np.array([], dtype=int)
        k = min(k, self.n)
        _, idx = self.kd.query(position_xy, k=k)
        return np.atleast_1d(idx)

    def proj_point(self, position_xy: np.ndarray, segment_id: int) -> np.ndarray:
        """Project an arbitrary point onto the specified road segment."""
        p1 = self.p1[segment_id]
        d = float(self.dot[segment_id])
        if d < 1e-10:
            return p1.copy()
        t = float(np.clip(np.dot(position_xy - p1, self.seg[segment_id]) / d, 0.0, 1.0))
        return p1 + t * self.seg[segment_id]

    def neighbors(self, segment_id: int) -> FrozenSet[int]:
        """Return the set of neighbouring segment IDs."""
        return self.adj.get(segment_id, frozenset())

    def segment_points(self, segment_id: int) -> Tuple[np.ndarray, np.ndarray]:
        """Return (start point, end point) for the given segment."""
        return self.p1[segment_id], self.p2[segment_id]

    def segment_length(self, segment_id: int) -> float:
        """Return the length of the given segment, in metres."""
        return float(np.linalg.norm(self.seg[segment_id]))

    def heading(self, segment_id: int) -> float:
        """Get the segment orientation in radians."""
        return float(self.hdg[segment_id])

    def road_type(self, segment_id: int) -> str:
        return self.road_types[segment_id] if segment_id < len(self.road_types) else ""

    def road_name(self, segment_id: int) -> str:
        return self.road_names[segment_id] if segment_id < len(self.road_names) else ""

    def latlon_to_xy(self, lat: float, lon: float) -> np.ndarray:
        return latlon_to_xy(lat, lon, self._rlat, self._rlon)

    def xy_to_latlon(self, x: float, y: float) -> Tuple[float, float]:
        return xy_to_latlon(x, y, self._rlat, self._rlon)
