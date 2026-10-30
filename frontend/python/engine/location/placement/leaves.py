"""A tile's leaves baked by leaf-grid modules (engine.pcg.window).

Each stage runs over all of a tile's leaves at once, so the native kernels
batch them: the ground's layer weights from the regions and meshes around
each leaf, each leaf's road areas, the distance fields, vegetation, paint and
relief. `LeafTiles` chains them into the leaves' `TileData`.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from engine.location.placement.ground_kernels import (
    painted,
    relief_heights,
    vegetated,
)
from engine.location.placement.layer_weights import (
    MeshInfluences,
    _build_layer_weight_tile,
    _upsample_layer_weights,
)
from engine.location.placement.models import PlacedMesh, TileData
from engine.location.placement.region_map import RegionMap
from engine.location.placement.roads import LeafRoads
from engine.location.placement.surface_fields import (
    LeafFields,
    SurfaceFields,
    encode_water,
    leaf_fields,
    water_depth,
)
from engine.location.placement.tiles import Tile
from engine.pcg.module import Module
from engine.pcg.window import Cell

# The ground's layer weights are blended on a grid this many powers of two
# across and upsampled; the fields paint roads and water at full resolution.
SOFT_SAMPLE_POWER = 5


@dataclass(frozen=True, eq=False)
class Leaf(Cell):
    """A leaf tile as a grid cell, `key` its (u, v). Its bounds are its
    soft sample cells' centers', which the ground is blended at."""

    space: int
    lod: int
    resolution: int
    sample_resolution: int
    ring: np.ndarray
    samples: np.ndarray
    centers: np.ndarray
    noise: tuple[np.ndarray, np.ndarray]


def tile_leaves(tile: Tile, frame) -> list[Leaf]:
    """`tile`'s leaves in `frame`, u major."""
    power = tile.resolution_power
    sample_power = min(power, SOFT_SAMPLE_POWER)
    leaves = []
    for leaf in tile.leaves():
        samples = tile.leaf_cells(leaf, frame, sample_power)
        centers = (
            samples if sample_power == power else tile.leaf_cells(leaf, frame)
        )
        leaves.append(
            Leaf(
                key=leaf,
                lo=samples.min(axis=0),
                hi=samples.max(axis=0),
                space=tile.space,
                lod=tile.lod_num - 1,
                resolution=1 << power,
                sample_resolution=1 << sample_power,
                ring=tile.leaf_ring(leaf, frame),
                samples=samples,
                centers=centers,
                noise=tile.leaf_noise(leaf, frame),
            )
        )
    return leaves


class Ground(Module):
    """Each leaf's layer weights from the regions and meshes around it,
    before clearings grow and roads and water are painted. A leaf's base
    ground is chosen from the region kinds within `context_m` of it.

    Its halo is the farthest the rules paint (`RuleSet.reach_m`) or the
    context reaches, so a larger halo bakes the same leaves."""

    grid = "leaf"

    def __init__(self, context_m: float = 24.0, halo: float = 0.0):
        self.context_m = context_m
        self.halo = halo

    def halo_of(self, leaves, regions: RegionMap, meshes) -> float:
        cfg = regions.cfg
        return max(self.halo, self.context_m, cfg.rules.reach_m(cfg))

    def forward(
        self,
        leaves: list[Leaf],
        regions: list[RegionMap],
        meshes: list[list[PlacedMesh]],
    ) -> list[np.ndarray]:
        out = []
        for leaf, region, near in zip(leaves, regions, meshes, strict=True):
            context = region.kinds_within(
                leaf.lo - self.context_m, leaf.hi + self.context_m
            )
            # Roads and water are painted from their distance fields later;
            # hard masks at the soft sample grid would leave its blocks
            # around them.
            weights = _build_layer_weight_tile(
                region, near, leaf.samples, hard_masks=False, context=context
            )
            out.append(
                _upsample_layer_weights(
                    weights, leaf.sample_resolution, leaf.resolution
                )
            )
        return out


class Roads(Module):
    """Each leaf's road areas, painted into `fields`, and its road meshes;
    `fields` and no meshes without `roads`."""

    grid = "leaf"

    def forward(
        self,
        leaves: list[Leaf],
        roads: LeafRoads | None,
        fields: SurfaceFields,
    ) -> list[tuple[SurfaceFields, list[PlacedMesh]]]:
        if roads is None:
            return [(fields, []) for _ in leaves]
        return roads.leaves([leaf.ring for leaf in leaves])


class Fields(Module):
    """Each leaf's water, road and trail distances at its cells."""

    grid = "leaf"

    def forward(
        self, leaves: list[Leaf], fields: list[SurfaceFields]
    ) -> list[LeafFields]:
        if not leaves:
            return []
        return leaf_fields(
            fields,
            [leaf.centers for leaf in leaves],
            leaves[0].resolution,
        )


class Vegetation(Module):
    """Clearings and pockets grown into each leaf's weights."""

    grid = "leaf"

    def forward(
        self, leaves: list[Leaf], weights: list[np.ndarray]
    ) -> list[np.ndarray]:
        return vegetated(
            [
                (w, *leaf.noise, leaf.space)
                for leaf, w in zip(leaves, weights, strict=True)
            ]
        )


class Paint(Module):
    """Water, roads and trails painted into each leaf's weights."""

    grid = "leaf"

    def forward(
        self,
        leaves: list[Leaf],
        weights: list[np.ndarray],
        found: list[LeafFields],
    ) -> list[np.ndarray]:
        return painted(
            [
                (w, f.water, f.road, f.trail)
                for w, f in zip(weights, found, strict=True)
            ]
        )


class Relief(Module):
    """Each leaf's relief, cut by water and roads."""

    grid = "leaf"

    def forward(
        self, leaves: list[Leaf], found: list[LeafFields]
    ) -> list[np.ndarray]:
        return relief_heights(
            [
                (*leaf.noise, leaf.space, f.water, f.road)
                for leaf, f in zip(leaves, found, strict=True)
            ]
        )


class LeafTiles(Module):
    """A tile's leaves: layer weights, relief and water, with each leaf's
    own road areas and road meshes when `roads` (roads.py) are given. The
    roads are painted from `fields`, else from the region's centre lines'
    buffers."""

    def __init__(self):
        self.ground = Ground()
        self.roads = Roads()
        self.fields = Fields()
        self.vegetation = Vegetation()
        self.paint = Paint()
        self.relief = Relief()

    def forward(
        self,
        region: RegionMap,
        meshes: list[PlacedMesh],
        tile: Tile,
        fields: SurfaceFields | None = None,
        roads: LeafRoads | None = None,
    ) -> list[TileData]:
        leaves = tile_leaves(tile, region.frame)
        if not leaves:
            return []
        if fields is None:
            fields = SurfaceFields(region, region.cfg.road_safety_margin)
        ground = self.ground(leaves, region, MeshInfluences(meshes, region.cfg))
        roads_out = self.roads(leaves, roads, fields)
        found = self.fields(leaves, [f for f, _ in roads_out])
        # Clearings and pockets after the upsample, so they are not blocks
        # of the soft sample grid, and before roads and water are painted, so
        # their edges stay exact.
        weights = self.paint(leaves, self.vegetation(leaves, ground), found)
        heights = self.relief(leaves, found)
        return [
            _tile(leaf, f, w, h, road_meshes)
            for leaf, f, w, h, (_, road_meshes) in zip(
                leaves, found, weights, heights, roads_out, strict=True
            )
        ]


def _tile(
    leaf: Leaf,
    found: LeafFields,
    weights: np.ndarray,
    relief: np.ndarray,
    road_meshes: list[PlacedMesh],
) -> TileData:
    resolution = leaf.resolution
    # Columns run u fastest; the height map is indexed (u, v).
    height = relief + found.embankment.astype(np.float32)
    x = leaf.noise[0]
    water_cells = encode_water(
        found.flow,
        water_depth(found.water),
        leaf.centers,
        resolution,
        x[1] - x[0],
    )
    return TileData(
        fid=leaf.space,
        lod=leaf.lod,
        u_idx=leaf.key[0],
        v_idx=leaf.key[1],
        weights=weights,
        height=np.asfortranarray(height.reshape(resolution, resolution).T),
        water=water_cells if water_cells.size else None,
        meshes=road_meshes,
    )
