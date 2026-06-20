from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from typing import TYPE_CHECKING

import numpy as np

from engine.location.osm_gis import GISFeature

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap


class LayerType(StrEnum):
    """Broad GIS source layers used before detailed semantic dispatch."""

    ROAD = "road"
    WATER = "water"
    BUILDING = "building"
    LANDUSE = "landuse"


class MeshType(StrEnum):
    """Semantic mesh categories used before labels are mapped to asset files."""

    TREE = "tree"
    PLANT = "plant"
    GRASS_PATCH = "grass_patch"
    FLOWER = "flower"
    ROCK = "rock"
    REED = "reed"
    LAMP = "lamp"
    SIGN = "sign"
    BENCH = "bench"
    FENCE = "fence"
    CURB = "curb"
    BUILDING = "building"
    RUIN = "ruin"
    NEST = "nest"
    CRYSTAL = "crystal"
    PORTAL = "portal"


class SemanticKind(StrEnum):
    ROAD = "road"
    WATER = "water"
    BUILDING = "building"
    PARK = "park"
    GARDEN = "garden"
    FOREST = "forest"
    ORCHARD = "orchard"
    MEADOW = "meadow"
    GRASS = "grass"
    SCRUB = "scrub"
    WETLAND = "wetland"
    RESIDENTIAL = "residential"
    COMMERCIAL = "commercial"
    INDUSTRIAL = "industrial"
    RETAIL = "retail"
    CEMETERY = "cemetery"
    FARMYARD = "farmyard"
    FARMLAND = "farmland"
    GENERIC_LANDUSE = "generic_landuse"


class AssetLabel(StrEnum):
    TREE = "tree"
    PLANT = "plant"
    BUILDING = "building"
    TREE_LARGE_ROUND_A = "tree_large_round_a"
    TREE_LARGE_PINE_B = "tree_large_pine_b"
    TREE_SMALL_SAPLING_C = "tree_small_sapling_c"
    ROCK_SMALL_A = "rock_small_a"
    ROCK_MEDIUM_B = "rock_medium_b"
    ROCK_STACK_C = "rock_stack_c"
    FLOWER_RED_SINGLE = "flower_red_single"
    FLOWER_YELLOW_SINGLE = "flower_yellow_single"
    FLOWER_BLUE_SINGLE = "flower_blue_single"
    GRASS_PATCH_A = "grass_patch_a"
    GRASS_PATCH_B = "grass_patch_b"
    WOODEN_BENCH = "wooden_bench"
    LAMP_ROUND_TOP = "lamp_round_top"
    WOODEN_DIRECTION_SIGN = "wooden_direction_sign"
    LOW_FENCE_SEGMENT = "low_fence_segment"
    HEDGE_SEGMENT = "hedge_segment"
    REEDS_CLUSTER = "reeds_cluster"
    CREATURE_NEST = "creature_nest"
    SIMPLE_COTTAGE = "simple_cottage"
    FRIENDLY_RUIN_ARCH = "friendly_ruin_arch"
    GLOW_CRYSTAL_CLUSTER = "glow_crystal_cluster"
    SMALL_PORTAL_STONE = "small_portal_stone"


ASSET_LABELS: tuple[AssetLabel, ...] = tuple(AssetLabel)


@dataclass
class PlacedMesh:
    label: str  # "tree" / "plant" — keys into the C++ mesh_kind_map
    center: np.ndarray  # (2,) ENU local meters (east, north)
    size_scale: float
    yaw: float


@dataclass
class TileData:
    fid: int
    lod: int
    u_idx: int
    v_idx: int
    weights: np.ndarray
    height: np.ndarray | None = None


@dataclass
class RegionLayerRaster:
    kinds: np.ndarray
    confidence: np.ndarray
    transition_pairs: np.ndarray


@dataclass
class SemanticRegion:
    kind: str
    feature: GISFeature
    ring: np.ndarray | None = None
    line: np.ndarray | None = None
    biome: str | None = None


@dataclass
class PlacementResult:
    meshes: list[PlacedMesh]
    tile_data: list[TileData] = field(default_factory=list)


# OSM region -> ADE20K terrain label whose layer_kind_map entry is the layer
# we want painted. (We reuse the existing label routing rather than adding a
# new C++ layer API.) "sidewalk" lands on Pavement, "grass" on Grass, etc.
_REGION_LAYER_LABEL = {
    "road": "sidewalk",
    "water": "water",
    "plantable": "grass",
}

# TerrainLayerKind ordinals (must mirror the C++ enum in landscape.h):
#   Dirt=0, Pavement=1, Grass=2, Sand=3, Water=4.
# Used by `rasterize_region_layers` to paint a coarse-chunk base layer that
# the engine upsamples into leaf chunks (Part B), replacing the Dirt-default +
# inferUnobserved guess.
LAYER_KIND_DIRT = 0
LAYER_KIND_PAVEMENT = 1
LAYER_KIND_GRASS = 2
LAYER_KIND_SAND = 3
LAYER_KIND_WATER = 4
TERRAIN_LAYER_NUM = 5
TRANSITION_NONE = ""
TRANSITION_PARK_ROAD = "park_road"
GENERIC_REGION = "__generic_region__"
_REGION_LAYER_KIND = {
    "road": LAYER_KIND_PAVEMENT,
    "water": LAYER_KIND_WATER,
    "plantable": LAYER_KIND_GRASS,
}


@dataclass(frozen=True)
class MeshFootprintSpec:
    radius: float
    box_size: tuple[float, float] | None = None


@dataclass
class MeshFootprint:
    label: str
    center: np.ndarray
    radius: float
    yaw: float
    box_size: np.ndarray | None = None


@dataclass
class LayerWeightGrid:
    region: "RegionMap"
    cell_en: np.ndarray
    weights: np.ndarray

    def blend(
        self, mask: np.ndarray, target: np.ndarray, strength: float
    ) -> None:
        if not np.any(mask):
            return
        self.weights[:, mask] = (
            self.weights[:, mask] * (1.0 - strength)
            + target[:, None] * strength
        )
