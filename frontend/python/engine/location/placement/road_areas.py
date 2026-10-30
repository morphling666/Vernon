"""The ground a road network covers, as areas: the carriageway, sidewalks,
islands and bridge decks, the markings on them and the edges between them.

The carriageway is one polygon, the union of every way's outline closed by
the kerb fillet radius (buffered out by it and back in), so each concave
corner rounds and no two roads' pieces overlap or leave a gap. Sidewalks,
islands and crossings are cut from it, and the terrain paints pavement from
the same areas (surface_fields.py). engine.planar's RoadPlan
(road_areas.h) builds them, a partition's leaves on threads of its own.
"""

from __future__ import annotations

import weakref
from dataclasses import dataclass, field

import numpy as np

from engine.planar import Area, RoadPlan

from .road_network import RoadNetwork, WayField
from .road_profiles import RoadStyle

_PLANS: weakref.WeakKeyDictionary[RoadNetwork, RoadPlan] = (
    weakref.WeakKeyDictionary()
)


class LineKind:
    """road_mesh.h's RoadLine. A line runs with the surface it bounds on its
    left; `RAISED` marks one whose left surface is a sidewalk or island."""

    KERB = 0
    EDGE = 1
    DECK_EDGE = 2
    ABUTMENT = 3
    PIER = 4
    DASHED = 5
    DOUBLE = 6
    RAISED = 0x10


@dataclass
class RoadLine:
    kind: int
    points: np.ndarray
    # How far along its way a marking starts, so dashes run on across pieces.
    along: float = 0.0


@dataclass
class RoadAreas:
    """A region's road surfaces on the ground, in its local meters, and the
    decks passing over them as a layer of their own, which may overlap them
    seen from above and take their heights from their own ways alone."""

    network: RoadNetwork
    # The carriageway per surface style; together they tile `carriageway`.
    styles: dict[RoadStyle, Area]
    carriageway: Area
    sidewalks: Area
    paved_islands: Area
    green_islands: Area
    decks: Area
    crossings: Area
    lines: list[RoadLine] = field(default_factory=list)
    # The network's ways this layer draws.
    ways: list[int] = field(default_factory=list)
    # The elevated decks' layer, none without any.
    elevated: RoadAreas | None = None
    # The carriageway, sidewalks and paved islands together, as built.
    surface: Area | None = None

    @property
    def layers(self) -> list[RoadAreas]:
        return [self] if self.elevated is None else [self, self.elevated]

    @property
    def pavement(self) -> Area:
        """What the terrain paints as pavement under the meshes."""
        if self.surface is not None:
            return self.surface
        return Area.union_all(
            [self.carriageway, self.sidewalks, self.paved_islands]
        )

    @property
    def raised(self) -> Area:
        return Area.union_all([self.sidewalks, self.paved_islands])

    def heights(
        self, points: np.ndarray, base: np.ndarray, on_deck: np.ndarray
    ) -> np.ndarray:
        """Heights above the sphere at `points`, whose ground's base relief is
        `base`: the base plus the layer's lift there; on a deck, its spans'
        centre-line height there, so a deck is level across."""
        return layer_heights([(self, points, base, on_deck)])[0]

    def bind_heights(self, base_of) -> None:
        """Binds the layer's lift and deck heights for `heights`, and the
        elevated layer's."""
        bind_heights([self], base_of)


def bind_heights(areas: list[RoadAreas], base_of) -> None:
    """`RoadAreas.bind_heights` for every one of `areas`, the ground under
    all their spans read at once: `base_of` costs a fixed overhead per call
    (field_kernels.py)."""
    layers = [layer for a in areas for layer in a.layers]
    spans = {
        i
        for layer in layers
        for i in layer.ways
        if layer.network.ways[i].span or layer.network.ways[i].elevated
    }
    order = sorted(spans)
    ground: dict[int, np.ndarray] = {}
    if order:
        network = layers[0].network
        points = [network.ways[i].points for i in order]
        sizes = np.cumsum([p.shape[0] for p in points])[:-1]
        found = np.asarray(base_of(np.vstack(points)), dtype=np.float64)
        ground = dict(zip(order, np.split(found, sizes), strict=True))
    for layer in layers:
        ways = [layer.network.ways[i] for i in layer.ways]
        layer.lift = WayField(ways, [w.lift for w in ways])
        mine = [i for i in layer.ways if i in spans]
        layer._deck = WayField(
            [layer.network.ways[i] for i in mine],
            [ground[i] + layer.network.ways[i].lift for i in mine],
        )


def layer_heights(
    queries: list[tuple[RoadAreas, np.ndarray, np.ndarray, np.ndarray]],
) -> list[np.ndarray]:
    """`RoadAreas.heights` per (layer, points, base, on_deck), every
    layer's fields read in one pass of the kernels."""
    reads = [(layer.lift, points) for layer, points, _, _ in queries] + [
        (layer._deck, points[on_deck]) for layer, points, _, on_deck in queries
    ]
    found = WayField.read(reads)
    out = []
    for i, (_, _, base, on_deck) in enumerate(queries):
        z = np.asarray(base, dtype=np.float64) + found[i]
        if np.any(on_deck):
            z[on_deck] = found[len(queries) + i]
        out.append(z)
    return out


def build_road_areas(
    network: RoadNetwork, window: np.ndarray | None = None
) -> RoadAreas:
    """The network's road areas: the ground's, and the elevated decks' as a
    layer of their own, which meets the ground's at its abutments. With a
    `window` ring, only those inside it are as the whole network's, built
    from the ways near it."""
    if window is None:
        return _areas(network, _plan(network).areas())
    return build_road_areas_within(network, [window])[0]


def build_road_areas_within(
    network: RoadNetwork, windows: list[np.ndarray]
) -> list[RoadAreas]:
    """`build_road_areas` for each window ring, all built in one call."""
    rings = [np.ascontiguousarray(w, dtype=np.float64) for w in windows]
    return [
        _areas(network, found) for found in _plan(network).areas_within(rings)
    ]


def _plan(network: RoadNetwork) -> RoadPlan:
    """The network's ways, junctions and medians for road_areas.h, made once
    per network: every leaf's areas read the whole network's junctions."""
    plan = _PLANS.get(network)
    if plan is None:
        ways = [
            (
                np.ascontiguousarray(way.points, dtype=np.float64),
                way.profile.half_width,
                way.profile.reach,
                way.profile.sidewalk_left,
                way.profile.sidewalk_right,
                int(way.profile.style),
                int(way.profile.marking),
                way.span,
                way.elevated,
            )
            for way in network.ways
        ]
        junctions = [
            (
                float(junction.point[0]),
                float(junction.point[1]),
                [
                    (
                        arm.way,
                        arm.index,
                        arm.step,
                        float(arm.direction[0]),
                        float(arm.direction[1]),
                        arm.reach,
                    )
                    for arm in junction.arms
                ],
            )
            for junction in network.junctions
        ]
        medians = [
            (*sorted(pair), found) for pair, found in network.strips.items()
        ]
        plan = RoadPlan(ways, junctions, medians)
        _PLANS[network] = plan
    return plan


def _areas(network: RoadNetwork, found) -> RoadAreas:
    ground, elevated = found
    areas = _layer(network, ground)
    if elevated is not None:
        areas.elevated = _layer(network, elevated)
    return areas


def _layer(network: RoadNetwork, layer) -> RoadAreas:
    return RoadAreas(
        network,
        {RoadStyle(style): area for style, area in layer.styles},
        layer.carriageway,
        layer.sidewalks,
        layer.paved_islands,
        layer.green_islands,
        layer.decks,
        layer.crossings,
        lines=[RoadLine(k, p, a) for k, p, a in layer.lines],
        ways=list(layer.ways),
        surface=layer.surface,
    )
