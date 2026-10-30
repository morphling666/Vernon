from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from functools import cached_property
from typing import TYPE_CHECKING, Any

import numpy as np
from scipy.spatial import cKDTree

from engine.location.osm_gis import GISFeature
from engine.location.placement.geometry import _points_near_segments

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap


class LayerType(StrEnum):
    """Broad GIS source layers used before detailed semantic dispatch."""

    ROAD = "road"
    WATER = "water"
    BUILDING = "building"
    LANDUSE = "landuse"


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


GREEN_REGION_KINDS = {
    SemanticKind.PARK,
    SemanticKind.GARDEN,
    SemanticKind.FOREST,
    SemanticKind.ORCHARD,
    SemanticKind.MEADOW,
    SemanticKind.GRASS,
    SemanticKind.SCRUB,
    SemanticKind.WETLAND,
    SemanticKind.CEMETERY,
    SemanticKind.FARMYARD,
    SemanticKind.FARMLAND,
    SemanticKind.GENERIC_LANDUSE,
}


class SpawnCategory(StrEnum):
    VEGETATION = "vegetation"
    MONSTER = "monster"
    NPC = "npc"
    ITEM = "item"


class CollisionPolicy(StrEnum):
    NONE = "none"
    SOFT = "soft"
    BLOCKING = "blocking"


@dataclass
class PlacedMesh:
    label: str  # canonical mesh asset id stored directly in C++ chunks
    center: np.ndarray  # (2,) ENU local meters (east, north)
    size_scale: float
    yaw: float
    archetype: str = ""
    payload: Any = None


@dataclass
class FieldEntry:
    label: str
    weight: float
    scale_range: tuple[float, float] | None = None
    yaw_range: tuple[float, float] | None = None
    archetype: str = ""
    payload: Any = None


@dataclass
class FieldShape:
    points: np.ndarray
    radius: float


@dataclass
class FieldConfig:
    shape: FieldShape
    seed: int
    spawn_types: list[FieldEntry]
    density: float
    max_count: int | None = None
    min_spacing: float = 0.0

    @property
    def center(self) -> np.ndarray:
        return self.shape.points[0]

    @property
    def radius(self) -> float:
        return self.shape.radius


@dataclass
class RuntimeSpawnField:
    category: str
    region_kind: str
    config: FieldConfig


@dataclass
class BakedScatterField:
    region_kind: str
    config: FieldConfig


@dataclass(frozen=True)
class AnchorClusterTheme:
    theme_id: str
    output: str
    focal_labels: tuple[str, ...]
    support_labels: tuple[str, ...]
    signature_labels: tuple[str, ...]
    field_labels: tuple[str, ...] = ()
    companion_labels: tuple[str, ...] = ()
    scenic_labels: tuple[str, ...] = ()
    anchor_radius_range: tuple[float, float] = (8.0, 32.0)
    support_radius_range: tuple[float, float] = (4.0, 11.0)


@dataclass(frozen=True)
class PlacementAsset:
    asset_id: str
    scale_range: tuple[float, float] = (0.55, 0.95)
    footprint: str = "none"


@dataclass(frozen=True)
class BoundaryBandTheme:
    region_kind: str
    mesh_labels: tuple[str, ...]
    field_labels: tuple[str, ...]
    baked_field_labels: tuple[str, ...] = ()
    radius: float = 6.0
    density: float = 0.08
    min_spacing: float = 0.75
    max_count: int = 48
    mesh_scale: float = 0.85


@dataclass(frozen=True)
class OpenGapTheme:
    region_kind: str
    kind_a: str
    kind_b: str
    mesh_labels: tuple[str, ...]
    field_labels: tuple[str, ...]
    mesh_salt: int
    field_salt: int
    radius: float = 8.0
    density: float = 0.09
    min_spacing: float = 0.7


@dataclass(frozen=True)
class PlacementThemeLibrary:
    assets: dict[str, PlacementAsset] = field(default_factory=dict)
    anchor_themes: dict[str, AnchorClusterTheme] = field(default_factory=dict)
    region_theme_pools: dict[str, tuple[str, ...]] = field(default_factory=dict)
    boundary_themes: dict[str, BoundaryBandTheme] = field(default_factory=dict)
    open_gap_themes: dict[str, OpenGapTheme] = field(default_factory=dict)


@dataclass
class TileData:
    fid: int
    lod: int
    u_idx: int
    v_idx: int
    weights: np.ndarray
    height: np.ndarray | None = None
    # (3, resolution^2) uint8 coded as landscape.h's TerrainTile::water, or
    # None where every cell is dry.
    water: np.ndarray | None = None
    # The road sites cut to the leaf, when its roads are built with it.
    meshes: list[PlacedMesh] = field(default_factory=list)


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
    buffer: float = 0.0
    bounds_min: np.ndarray = field(init=False)
    bounds_max: np.ndarray = field(init=False)
    ring_segment_starts: np.ndarray = field(init=False)
    ring_segment_ends: np.ndarray = field(init=False)
    line_segment_starts: np.ndarray = field(init=False)
    line_segment_ends: np.ndarray = field(init=False)
    line_segment_buffers: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        empty_segments = np.zeros((0, 2), dtype=np.float64)
        self.ring_segment_starts = empty_segments
        self.ring_segment_ends = empty_segments
        self.line_segment_starts = empty_segments
        self.line_segment_ends = empty_segments
        self.line_segment_buffers = np.zeros((0,), dtype=np.float64)

        if self.ring is not None and self.ring.shape[0] > 0:
            self.bounds_min = self.ring.min(axis=0)
            self.bounds_max = self.ring.max(axis=0)
            if self.ring.shape[0] >= 2:
                self.ring_segment_starts = self.ring
                self.ring_segment_ends = np.roll(self.ring, -1, axis=0)
            return

        if self.line is not None and self.line.shape[0] > 0:
            line_min = self.line.min(axis=0)
            line_max = self.line.max(axis=0)
            margin = max(float(self.buffer), 0.0)
            self.bounds_min = line_min - margin
            self.bounds_max = line_max + margin
            if self.line.shape[0] >= 2:
                self.line_segment_starts = self.line[:-1]
                self.line_segment_ends = self.line[1:]
                self.line_segment_buffers = np.full(
                    self.line.shape[0] - 1,
                    margin,
                    dtype=np.float64,
                )
            return

        self.bounds_min = np.zeros(2, dtype=np.float64)
        self.bounds_max = np.zeros(2, dtype=np.float64)


@dataclass
class PlacementResult:
    meshes: list[PlacedMesh]
    tile_data: list[TileData] = field(default_factory=list)
    spawn_fields: list[RuntimeSpawnField] = field(default_factory=list)
    region_map: "RegionMap | None" = None
    # The water and road fields the terrain is painted and shaped from, the
    # road meshes' own areas among them.
    surface_fields: Any = None
    # occupancy.py's Occupancy of every placed mesh.
    occupancy: Any = None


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


# The engine's footprint categories (`PlacementConfig.footprint_specs`).
FOOTPRINT_SPECS: dict[str, MeshFootprintSpec] = {
    "building": MeshFootprintSpec(6.0, (12.0, 12.0)),
    "tree": MeshFootprintSpec(2.4),
    "plant": MeshFootprintSpec(0.9),
    "rock": MeshFootprintSpec(1.1),
    "fence": MeshFootprintSpec(1.7, (3.0, 0.45)),
    "hedge": MeshFootprintSpec(1.8, (3.2, 0.8)),
    "prop": MeshFootprintSpec(1.0),
    "ruin": MeshFootprintSpec(2.2, (3.6, 1.2)),
    "none": MeshFootprintSpec(0.75),
}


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

    @cached_property
    def _cell_tree(self) -> cKDTree:
        return cKDTree(self.cell_en)

    def near_segments(
        self, a: np.ndarray, b: np.ndarray, band_m: float | np.ndarray
    ) -> np.ndarray:
        """Bool mask of cells within `band_m` (one, or one per segment) of
        any segment a->b."""
        return _points_near_segments(
            self.cell_en,
            a,
            b,
            np.full(a.shape[0], band_m),
            tree=self._cell_tree,
        )

    def blend(
        self, mask: np.ndarray, target: np.ndarray, strength: float
    ) -> None:
        if not np.any(mask):
            return
        self.weights[:, mask] = (
            self.weights[:, mask] * (1.0 - strength)
            + target[:, None] * strength
        )
