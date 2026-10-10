"""Per-partition context: all L1 layers built from one projected feature set."""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np

from engine.pcg.context.access import (
    DEFAULT_ACCESS_POLICY,
    AccessMask,
    AccessPolicy,
)
from engine.pcg.context.fields import FieldConfig, ScalarFields
from engine.pcg.context.poi_index import PoiIndex
from engine.pcg.context.projection import ProjectedFeature, project_features
from engine.pcg.context.road_graph import RoadGraph
from engine.pcg.domain import Chart
from engine.pcg.feature import Capability, Feature
from engine.pcg.geometry import (
    RingSet,
    SegmentSet,
    points_in_ring,
    ring_segments,
)
from engine.pcg.graph import canonical_json
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.keys import stable_hash_hex
from engine.pcg.tags import TagQuery
from engine.pcg.world import World

PUBLIC_SPACE = TagQuery.of(
    {
        "leisure": ["park", "garden", "common"],
        "place": "square",
        "highway": "pedestrian",
        "area:highway": "pedestrian",
        "landuse": ["recreation_ground", "village_green"],
    }
)


@dataclass(frozen=True)
class ContextConfig:
    """`margin_m` bounds footprint/road-access lookups across the border;
    `field_margin_m` must cover the smoothing kernel (about 3 sigma)."""

    margin_m: float = 60.0
    field_margin_m: float = 300.0
    fields: FieldConfig = field(default_factory=FieldConfig)
    access_policy: AccessPolicy = DEFAULT_ACCESS_POLICY

    def hash(self) -> str:
        return stable_hash_hex(
            canonical_json(
                {
                    "margin_m": self.margin_m,
                    "field_margin_m": self.field_margin_m,
                    "fields": self.fields.to_json(),
                    "access": self.access_policy.hash(),
                }
            )
        )


@dataclass(frozen=True, eq=False)
class PartitionContext:
    partition: CellKey
    chart: Chart
    cells: tuple[CellKey, ...]
    inputs_hash: str
    capabilities: frozenset[Capability]
    features: tuple[Feature, ...]
    projected: tuple[ProjectedFeature, ...]
    border: np.ndarray
    pois: PoiIndex
    roads: RoadGraph
    access: AccessMask
    fields: ScalarFields

    def in_partition(self, en: np.ndarray) -> np.ndarray:
        """Chart-space test for display; ownership must use canonical cells."""
        return points_in_ring(en, self.border)

    @cached_property
    def building_rings(self) -> list[np.ndarray]:
        return [
            ring
            for p in self.projected
            if p.feature.kind == "building" and p.is_area
            for ring in p.parts
            if ring.shape[0] >= 3
        ]

    @cached_property
    def building_ring_set(self) -> RingSet:
        return RingSet(self.building_rings)

    @cached_property
    def public_ring_set(self) -> RingSet:
        return RingSet(self.public_rings)

    @cached_property
    def building_edges(self) -> SegmentSet:
        pieces = [ring_segments(r) for r in self.building_rings]
        if not pieces:
            return SegmentSet(np.zeros((0, 2)), np.zeros((0, 2)))
        return SegmentSet(
            np.concatenate([a for a, _ in pieces]),
            np.concatenate([b for _, b in pieces]),
        )

    @cached_property
    def public_rings(self) -> list[np.ndarray]:
        """Open public areas where an anchor may stand away from a street."""
        return [
            ring
            for p in self.projected
            if p.is_area
            and p.feature.kind != "building"
            and PUBLIC_SPACE.matches(p.feature.tags)
            for ring in p.parts
            if ring.shape[0] >= 3
        ]


def context_cells(
    world: World, partition: CellKey, config: ContextConfig
) -> list[CellKey]:
    """The partition plus enough neighbor rings to cover both margins."""
    reach = max(config.margin_m, config.field_margin_m)
    size = world.domain.cell_size_m(partition)
    rings = max(1, math.ceil(reach / size))
    return [partition, *world.domain.neighbors(partition, rings)]


def build_context(
    world: World, partition: CellKey, config: ContextConfig | None = None
) -> PartitionContext:
    config = config or ContextConfig()
    if partition.lod != world.partition_lod:
        raise ValueError(
            f"partition lod {partition.lod} != world partition_lod "
            f"{world.partition_lod}"
        )
    cells = context_cells(world, partition, config)
    chart = world.domain.chart(partition)
    features = world.source.features(cells)
    projected = project_features(features, chart)
    capabilities = world.source.capabilities
    border = chart.cell_polygon(partition)
    reach = np.array([config.field_margin_m, config.field_margin_m])
    lo, hi = border.min(axis=0) - reach, border.max(axis=0) + reach
    home_charts: dict[CellKey, Chart] = {partition: chart}

    def home_chart(q: np.ndarray) -> Chart:
        cell = cells_of(q[None, :], world.partition_lod)[0]
        if cell not in home_charts:
            home_charts[cell] = world.domain.chart(cell)
        return home_charts[cell]

    return PartitionContext(
        partition=partition,
        chart=chart,
        cells=tuple(cells),
        inputs_hash=world.source.inputs_hash(cells),
        capabilities=capabilities,
        features=tuple(features),
        projected=tuple(projected),
        border=border,
        pois=PoiIndex.build(
            projected,
            chart,
            home_chart,
            home_key=(world.domain.domain_id, world.partition_lod),
        ),
        roads=RoadGraph.build(
            projected,
            chart,
            trust_access_tags=Capability.WALKABILITY in capabilities,
        ),
        access=AccessMask.build(projected, config.access_policy),
        fields=ScalarFields.build(projected, lo, hi, config.fields),
    )


class ContextCache:
    """In-process LRU keyed by everything a context depends on.

    The key includes `inputs_hash`, so asking the source for it is the price
    of a lookup; sources are expected to make that cheap (digests, not data).
    """

    def __init__(self, capacity: int = 32) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._entries: OrderedDict[tuple, PartitionContext] = OrderedDict()

    def __len__(self) -> int:
        return len(self._entries)

    def get(
        self,
        world: World,
        partition: CellKey,
        config: ContextConfig | None = None,
    ) -> PartitionContext:
        config = config or ContextConfig()
        cells = context_cells(world, partition, config)
        key = (
            world.world_id,
            world.domain.domain_id,
            partition,
            world.source.inputs_hash(cells),
            config.hash(),
        )
        hit = self._entries.get(key)
        if hit is not None:
            self._entries.move_to_end(key)
            return hit
        context = build_context(world, partition, config)
        self._entries[key] = context
        while len(self._entries) > self._capacity:
            self._entries.popitem(last=False)
        return context
