"""L3 dressing as eager pcg modules (engine.pcg.module).

`Scatter` dresses a region in one piece; `Dressing` dresses a planet
partition and bakes its leaf tiles, each leaf building its own road areas.
Both share the stages below, so swapping one (`dressing.placement =
MyPlacement(cfg)`) changes every bake that uses it.
"""

from __future__ import annotations

from collections.abc import Sequence
from functools import partial

import numpy as np

from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature
from engine.location.placement.config import PlacementConfig
from engine.location.placement.layer_weights import PlanetTile, bake_leaves
from engine.location.placement.models import (
    MeshFootprint,
    PlacedMesh,
    PlacementResult,
    SemanticRegion,
    TileData,
)
from engine.location.placement.region_map import RegionMap
from engine.location.placement.road_areas import build_road_areas
from engine.location.placement.road_network import RoadNetwork
from engine.location.placement.roads import LeafRoads, road_sites
from engine.location.placement.scatter import Placement
from engine.location.placement.surface_fields import SurfaceFields, base_relief
from engine.pcg.module import Module


class Semantics(Module):
    """OSM features as the semantic regions placement and terrain read."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg

    def forward(
        self,
        features: list[GISFeature],
        frame: LocalFrame,
        generic_region: SemanticRegion,
    ) -> RegionMap:
        return RegionMap(features, frame, generic_region, self.cfg)


class Surface(Module):
    """The water and road distance fields the terrain is painted from."""

    def __init__(self, road_safety_margin: float):
        self.road_safety_margin = road_safety_margin

    def forward(self, region: RegionMap) -> SurfaceFields:
        return SurfaceFields(region, self.road_safety_margin)


class Network(Module):
    """The region's highways as a graded road network. `context` highways
    (neighbouring partitions', local meters with tags) join it, so roads
    meet across the seam."""

    def forward(
        self,
        region: RegionMap,
        base,
        water,
        context: Sequence[tuple[np.ndarray, dict]] = (),
    ) -> RoadNetwork:
        return RoadNetwork.from_region(region, context, base, water=water)


class LeafTiles(Module):
    """A planet tile's leaves: layer weights, relief and water, with each
    leaf's own road areas and road meshes when `roads` are given."""

    def forward(
        self,
        region: RegionMap,
        meshes: list[PlacedMesh],
        tile: PlanetTile,
        fields: SurfaceFields,
        roads: LeafRoads | None = None,
    ) -> list[TileData]:
        return bake_leaves(region, meshes, tile, fields, roads)


class _Dress(Module):
    """The stages `Scatter` and `Dressing` share."""

    def __init__(self, cfg: PlacementConfig | None = None):
        cfg = cfg or PlacementConfig()
        self.road_meshes = cfg.road_meshes
        self.semantics = Semantics(cfg)
        self.placement = Placement(cfg)
        self.surface = Surface(cfg.road_safety_margin)
        self.network = Network()

    def _dress(
        self,
        features: list[GISFeature],
        frame: LocalFrame,
        generic_region: SemanticRegion,
        reserved: Sequence[MeshFootprint],
        context: Sequence[tuple[np.ndarray, dict]],
    ):
        region = self.semantics(features, frame, generic_region)
        meshes, spawn_fields = self.placement(region, reserved)
        fields = self.surface(region)
        base = partial(base_relief, frame, fields)
        network = self.network(region, base, fields.water, context)
        return region, meshes, spawn_fields, fields, network, base


class Scatter(_Dress):
    """A region dressed in one piece: meshes, spawn fields, and road areas
    over the whole network, painted into the fields and meshed when
    `road_meshes`."""

    def forward(
        self,
        features: list[GISFeature],
        frame: LocalFrame,
        generic_region: SemanticRegion,
        reserved: Sequence[MeshFootprint] = (),
    ) -> PlacementResult:
        region, meshes, spawn_fields, fields, network, base = self._dress(
            features, frame, generic_region, reserved, ()
        )
        areas = build_road_areas(network)
        areas.bind_heights(base)
        fields = fields.with_roads(areas)
        if self.road_meshes:
            meshes.extend(road_sites(areas, frame, generic_region.ring, base))
        return PlacementResult(
            meshes=meshes,
            spawn_fields=spawn_fields,
            region_map=region,
            surface_fields=fields,
        )


class Dressing(_Dress):
    """A planet partition's dressing around its `structures` (pcg sites,
    already placed, whose `reserved` footprints dressing keeps clear of),
    with its leaf tiles. `context` are the neighbouring partitions'
    features, whose highways the road network sees."""

    def __init__(self, cfg: PlacementConfig | None = None):
        super().__init__(cfg)
        self.tiles = LeafTiles()

    def forward(
        self,
        features: list[GISFeature],
        frame: LocalFrame,
        tile: PlanetTile,
        *,
        structures: Sequence[PlacedMesh] = (),
        reserved: Sequence[MeshFootprint] = (),
        context: Sequence[GISFeature] = (),
    ) -> PlacementResult:
        region, meshes, spawn_fields, fields, network, _ = self._dress(
            features,
            frame,
            tile.generic_region(frame),
            reserved,
            _context_highways(features, frame, context),
        )
        roads = LeafRoads(network, frame, fields, self.road_meshes)
        meshes = [*structures, *meshes]
        return PlacementResult(
            meshes=meshes,
            tile_data=self.tiles(region, meshes, tile, fields, roads),
            spawn_fields=spawn_fields,
            region_map=region,
            surface_fields=fields,
        )


def _context_highways(
    features: list[GISFeature],
    frame: LocalFrame,
    context: Sequence[GISFeature],
) -> list[tuple[np.ndarray, dict]]:
    own = {feature.osm_id for feature in features}
    roads = [
        (frame.to_local(feature.coordinates), feature.tags)
        for feature in context
        if feature.osm_id not in own
        and feature.geometry_type == "line"
        and "highway" in feature.tags
    ]
    return [(points, tags) for points, tags in roads if points.shape[0] >= 2]


def scatter_region(
    features: list[GISFeature],
    frame: LocalFrame,
    cfg: PlacementConfig | None = None,
    *,
    generic_region: SemanticRegion,
    reserved: Sequence[MeshFootprint] = (),
) -> PlacementResult:
    """`Scatter(cfg)` over one region."""
    return Scatter(cfg)(features, frame, generic_region, reserved)
