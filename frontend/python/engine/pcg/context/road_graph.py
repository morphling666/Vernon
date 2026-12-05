"""Road network graph with walkability flags from raw tags."""

from __future__ import annotations

import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from engine.pcg.context.projection import ProjectedFeature
from engine.pcg.domain import Chart
from engine.pcg.geometry import BufferedSegments, SegmentSet
from engine.pcg.tags import TagQuery

_SAMPLE_STEP_M = 5.0

_NOT_WALKABLE = TagQuery.of({"highway": ["motorway", "trunk", "*_link"]})
_NOT_ROAD = TagQuery.of(
    {"highway": ["proposed", "construction", "abandoned", "razed", "platform"]}
)
_NOT_DRIVABLE = TagQuery.of(
    {
        "highway": [
            "footway",
            "path",
            "pedestrian",
            "steps",
            "cycleway",
            "bridleway",
            "corridor",
            "elevator",
        ]
    }
)


# Typical carriageway widths in meters when `width`/`lanes` are untagged.
_DEFAULT_WIDTH_M = {
    "motorway": 28.0,
    "trunk": 18.0,
    "primary": 14.0,
    "secondary": 10.0,
    "tertiary": 8.0,
    "unclassified": 6.0,
    "residential": 6.0,
    "living_street": 4.0,
    "service": 4.0,
    "track": 3.0,
    "pedestrian": 4.0,
    "path": 2.0,
    "cycleway": 2.0,
    "footway": 1.5,
    "steps": 1.5,
}
_LANE_WIDTH_M = 3.2
_FALLBACK_WIDTH_M = 4.0
_NUMBER = re.compile(r"\d+(?:\.\d+)?")


def road_half_width(tags: Mapping[str, str]) -> float:
    """Half the carriageway width from `width`, else `lanes`, else class."""
    for key, scale in (("width", 1.0), ("lanes", _LANE_WIDTH_M)):
        match = _NUMBER.search(tags.get(key, ""))
        if match is not None and float(match.group(0)) > 0.0:
            return 0.5 * float(match.group(0)) * scale
    highway = tags.get("highway", "")
    width = _DEFAULT_WIDTH_M.get(
        highway.removesuffix("_link"), _FALLBACK_WIDTH_M
    )
    return 0.5 * width


def road_flags(
    tags: Mapping[str, str], trust_access_tags: bool = True
) -> tuple[bool, bool]:
    """(walkable, drivable) for one road's raw tags.

    Without trusted access tags (no WALKABILITY capability) every road that is
    not a motorway-class carriageway is walkable.
    """
    if _NOT_ROAD.matches(tags):
        return False, False
    drivable = (
        not _NOT_DRIVABLE.matches(tags) and tags.get("motor_vehicle") != "no"
    )
    walkable = not _NOT_WALKABLE.matches(tags)
    if trust_access_tags and walkable:
        if tags.get("foot") == "no" or tags.get("access") in ("no", "private"):
            walkable = tags.get("foot") in ("yes", "designated", "permissive")
    return walkable, drivable


@dataclass(frozen=True, eq=False)
class RoadGraph:
    """Undirected graph whose nodes are distinct canonical road vertices.

    Every vertex is a node, so ways sharing any vertex (endpoint or interior)
    are connected without an explicit split step. Parallel edges between the
    same node pair keep the shortest length and OR their flags.
    """

    node_q: np.ndarray
    node_en: np.ndarray
    edges: np.ndarray
    length: np.ndarray
    walkable: np.ndarray
    drivable: np.ndarray
    # Carriageway half-width per edge; the widest merged way wins.
    half_width: np.ndarray

    def __post_init__(self) -> None:
        walk_nodes = np.unique(self.edges[self.walkable].ravel())
        object.__setattr__(self, "_walk_nodes", walk_nodes)
        object.__setattr__(
            self,
            "_walk_tree",
            cKDTree(self.node_en[walk_nodes]) if walk_nodes.size else None,
        )
        object.__setattr__(self, "_walk_csr", self._csr(self.walkable))

    @classmethod
    def build(
        cls,
        projected: Sequence[ProjectedFeature],
        chart: Chart,
        trust_access_tags: bool = True,
    ) -> RoadGraph:
        q_parts, flags, widths = [], [], []
        for item in projected:
            feature = item.feature
            if feature.kind != "road" or feature.q.shape[0] < 2:
                continue
            walkable, drivable = road_flags(feature.tags, trust_access_tags)
            if walkable or drivable:
                half = road_half_width(feature.tags)
                for part in feature.rings():
                    if part.shape[0] >= 2:
                        q_parts.append(part)
                        flags.append((walkable, drivable))
                        widths.append(half)
        if not q_parts:
            return cls(
                node_q=np.zeros((0, 3), np.int64),
                node_en=np.zeros((0, 2)),
                edges=np.zeros((0, 2), np.int64),
                length=np.zeros(0),
                walkable=np.zeros(0, np.bool_),
                drivable=np.zeros(0, np.bool_),
                half_width=np.zeros(0),
            )
        counts = np.array([p.shape[0] for p in q_parts])
        all_q = np.concatenate(q_parts)
        node_q, inverse = np.unique(all_q, axis=0, return_inverse=True)
        inverse = inverse.ravel()
        starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
        is_edge_start = np.ones(all_q.shape[0], np.bool_)
        is_edge_start[starts + counts - 1] = False
        first = np.flatnonzero(is_edge_start)
        u, v = inverse[first], inverse[first + 1]
        way = np.repeat(np.arange(len(q_parts)), counts - 1)
        flag_arr = np.array(flags, dtype=np.bool_)
        node_en = chart.to_local(node_q)
        keep = u != v
        u, v, way = u[keep], v[keep], way[keep]
        lo, hi = np.minimum(u, v), np.maximum(u, v)
        length = np.linalg.norm(node_en[hi] - node_en[lo], axis=1)
        walk, drive = flag_arr[way, 0], flag_arr[way, 1]
        width = np.asarray(widths)[way]
        order = np.lexsort((length, hi, lo))
        lo, hi, length = lo[order], hi[order], length[order]
        walk, drive, width = walk[order], drive[order], width[order]
        new_pair = np.ones(lo.shape[0], np.bool_)
        new_pair[1:] = (lo[1:] != lo[:-1]) | (hi[1:] != hi[:-1])
        group = np.cumsum(new_pair) - 1
        n_groups = int(group[-1]) + 1
        walk_any = np.zeros(n_groups, np.bool_)
        drive_any = np.zeros(n_groups, np.bool_)
        width_max = np.zeros(n_groups)
        np.logical_or.at(walk_any, group, walk)
        np.logical_or.at(drive_any, group, drive)
        np.maximum.at(width_max, group, width)
        return cls(
            node_q=node_q,
            node_en=node_en,
            edges=np.column_stack([lo[new_pair], hi[new_pair]]),
            length=length[new_pair],
            walkable=walk_any,
            drivable=drive_any,
            half_width=width_max,
        )

    @property
    def n_nodes(self) -> int:
        return self.node_q.shape[0]

    def _csr(self, mask: np.ndarray) -> csr_matrix:
        e, w = self.edges[mask], self.length[mask]
        n = self.n_nodes
        return coo_matrix(
            (
                np.concatenate([w, w]),
                (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]]),
            ),
            shape=(n, n),
        ).tocsr()

    def walkable_components(self) -> np.ndarray:
        """Walkable-subgraph component per node (-1: no walkable edge)."""
        labels = np.full(self.n_nodes, -1, dtype=np.int64)
        if self._walk_nodes.size == 0:
            return labels
        _, comp = connected_components(self._walk_csr, directed=False)
        labels[self._walk_nodes] = comp[self._walk_nodes]
        return labels

    def nearest_walkable_node(
        self, en: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """(node index, distance) of the closest node on a walkable edge."""
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        if self._walk_tree is None:
            return np.full(en.shape[0], -1, np.int64), np.full(
                en.shape[0], np.inf
            )
        dist, idx = self._walk_tree.query(en)
        return self._walk_nodes[idx], dist

    @cached_property
    def walk_segments(self) -> SegmentSet:
        """Walkable edges; `tag` holds the edge index."""
        edges = np.flatnonzero(self.walkable)
        e = self.edges[edges]
        return SegmentSet(self.node_en[e[:, 0]], self.node_en[e[:, 1]], edges)

    @cached_property
    def carriageways(self) -> BufferedSegments:
        """Every road edge buffered by its carriageway half-width."""
        e = self.edges
        return BufferedSegments(
            self.node_en[e[:, 0]], self.node_en[e[:, 1]], self.half_width
        )

    @cached_property
    def component_weight(self) -> np.ndarray:
        """Per node: walkable length of its component / the largest one.

        Penalizes spots on small walkable islands (a plaza cut off by
        motorways) relative to the connected street network.
        """
        weight = np.zeros(self.n_nodes)
        labels = self.walkable_components()
        walk = np.flatnonzero(self.walkable)
        if walk.size == 0:
            return weight
        comp = labels[self.edges[walk, 0]]
        total = np.bincount(comp, weights=self.length[walk])
        on_walk = labels >= 0
        weight[on_walk] = total[labels[on_walk]] / total.max()
        return weight

    @cached_property
    def _walk_samples(self) -> tuple[cKDTree | None, np.ndarray]:
        walk = np.flatnonzero(self.walkable)
        if walk.size == 0:
            return None, np.zeros(0)
        a = self.node_en[self.edges[walk, 0]]
        b = self.node_en[self.edges[walk, 1]]
        counts = np.maximum(
            1, np.ceil(self.length[walk] / _SAMPLE_STEP_M).astype(np.int64)
        )
        seg = np.repeat(np.arange(walk.size), counts)
        offset = np.arange(seg.size) - np.repeat(
            np.cumsum(counts) - counts, counts
        )
        t = (offset + 0.5) / counts[seg]
        points = a[seg] + t[:, None] * (b[seg] - a[seg])
        return cKDTree(points), (self.length[walk] / counts)[seg]

    def walkable_length_within(
        self, en: np.ndarray, radius_m: float
    ) -> np.ndarray:
        """Walkable edge length (m) within `radius_m` of each point."""
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        tree, weights = self._walk_samples
        if tree is None or en.shape[0] == 0:
            return np.zeros(en.shape[0])
        lists = tree.query_ball_point(en, radius_m)
        counts = np.fromiter((len(x) for x in lists), np.int64, len(lists))
        flat = np.fromiter(
            (i for x in lists for i in x), np.int64, int(counts.sum())
        )
        owner = np.repeat(np.arange(en.shape[0]), counts)
        return np.bincount(owner, weights=weights[flat], minlength=en.shape[0])

    def walk_distances(
        self, sources: np.ndarray, limit_m: float = np.inf
    ) -> np.ndarray:
        """Walking distance to every node from the nearest source node."""
        sources = np.unique(np.asarray(sources, dtype=np.int64))
        if sources.size == 0 or self.n_nodes == 0:
            return np.full(self.n_nodes, np.inf)
        return dijkstra(
            self._walk_csr,
            directed=False,
            indices=sources,
            min_only=True,
            limit=limit_m,
        )

    def validate(self) -> None:
        n = self.n_nodes
        if self.node_en.shape != (n, 2):
            raise ValueError("node_en does not match node_q")
        if np.unique(self.node_q, axis=0).shape[0] != n:
            raise ValueError("duplicate road nodes")
        m = self.edges.shape[0]
        if not (
            self.length.shape
            == self.walkable.shape
            == self.drivable.shape
            == self.half_width.shape
            == (m,)
        ):
            raise ValueError("edge columns disagree")
        if m == 0:
            return
        if self.edges.min() < 0 or self.edges.max() >= n:
            raise ValueError("edge references a missing node")
        if np.any(self.edges[:, 0] >= self.edges[:, 1]):
            raise ValueError(
                "edges must be stored as (lo, hi) without self loops"
            )
        if np.unique(self.edges, axis=0).shape[0] != m:
            raise ValueError("parallel edges were not merged")
        if np.any(self.length < 0.0) or not np.all(np.isfinite(self.length)):
            raise ValueError("bad edge length")
        if not np.all(self.walkable | self.drivable):
            raise ValueError("edge is neither walkable nor drivable")
