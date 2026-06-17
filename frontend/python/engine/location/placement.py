"""Procedural object placement from OSM regions.

This replaces the old "rebuild a mesh from the camera image" path. Instead of
trusting per-frame segmentation depth (which looked bad in the real world), we
take the OSM features around the user and:

  * classify them into PLANTABLE polygons (parks, gardens, woods, grass,
    meadow, scrub, orchard, ...) and EXCLUSION zones (building footprints,
    water bodies, and buffered road corridors),
  * scatter trees / bushes / flowers inside plantable polygons while rejecting
    anything that lands in an exclusion zone — roads get a safety margin so we
    never drop a mesh where a person would actually walk/drive,
  * emit coarse synthetic terrain "layer" points so the ground splat matches
    reality (road -> pavement, water -> water, vegetation -> grass) without
    touching the depth-derived heightmap.

Everything is expressed in the anchor's local ENU frame (meters), which is the
exact convention `PyPlanet::commit` expects (`anchor_ecef + enu_basis @ local`).

Determinism: each plantable polygon is scattered with an RNG seeded from its
OSM id, so re-entering a region (or re-baking it for another client) yields
byte-identical placement and therefore stable chunk versions.
"""

from __future__ import annotations

import math
import re
from copy import deepcopy
from dataclasses import dataclass, field, fields

import numpy as np

from engine.location.osm_gis import (
    GISFeature,
    GlobalPosition,
    estimate_road_width_meters,
)

# WGS84 equatorial radius in meters. This gives the common spherical
# lon/lat-to-local approximation (about 111.32 km per degree), not the
# mean Earth radius often quoted as about 6371 km.
_METERS_PER_DEG_LAT = math.pi * 6_378_137.0 / 180.0

# OSM region tag -> a "biome" name that drives the tree/plant mix below.
_LANDUSE_BIOME = {
    "forest": "wood",
    "meadow": "grass",
    "grass": "grass",
    "village_green": "grass",
    "recreation_ground": "park",
    "orchard": "orchard",
    "vineyard": "orchard",
    "cemetery": "park",
    "allotments": "garden",
}
_LEISURE_BIOME = {
    "park": "park",
    "garden": "garden",
    "nature_reserve": "wood",
}
_NATURAL_BIOME = {
    "wood": "wood",
    "grassland": "grass",
    "scrub": "scrub",
    "heath": "scrub",
}


@dataclass
class ElementConfig:
    """Configuration for a general placement."""

    label: str
    category: str
    # each region type have different rarity
    rarity: dict[str, float]
    # num limit
    num_limit: int


@dataclass
class ItemConfig(ElementConfig):
    """Configuration for a item placement."""


@dataclass
class VegetationConfig(ElementConfig):
    """Configuration for a vegetation placement."""

    size_range: tuple[float, float]
    spacing: float


@dataclass
class BiomeConfig(ElementConfig):
    """Configuration for a biome spawn."""

    size_range: tuple[float, float]
    # ratio of male to female, minus value means biome has no gender
    gender_ratio: float = 1.0


# Built-in vegetation table used when no CSV is loaded. It reproduces the old
# hard-coded tree/plant scatter: `rarity[biome]` is the per-biome probability
# a scatter candidate becomes this species (trees dominate woods, low plants
# dominate gardens/grass), and `size_range` is the uniform mesh scale (the
# asset carries its own proportions). Loading an elements CSV replaces it.
_DEFAULT_VEGETATION: list[VegetationConfig] = [
    VegetationConfig(
        label="tree",
        category="tree",
        rarity={
            "wood": 0.85,
            "orchard": 0.9,
            "park": 0.25,
            "garden": 0.15,
            "scrub": 0.2,
            "grass": 0.05,
        },
        num_limit=200_000,
        size_range=(3.0, 7.0),
        spacing=6.0,
    ),
    VegetationConfig(
        label="plant",
        category="plant",
        rarity={
            "wood": 0.15,
            "orchard": 0.1,
            "park": 0.75,
            "garden": 0.85,
            "scrub": 0.8,
            "grass": 0.95,
        },
        num_limit=200_000,
        size_range=(0.5, 1.2),
        spacing=2.5,
    ),
]


@dataclass
class PlacementConfig:
    """Designer + engine tuning for procedural placement.

    The config is authored in two source formats and merged by `load`:

    * **YAML** holds the global scatter tuning scalars *and* the lookup
      maps (biome classification, terrain-layer routing, ...). It is the
      programmer/designer-facing "balance file".
    * **CSV** holds the element tables — one row per placeable item /
      vegetation / biome creature — so designers can bulk-edit them in a
      spreadsheet.

    Every field defaults to the previous hard-coded value, so a bare
    `PlacementConfig()` reproduces the legacy behavior and all existing call
    sites keep working without a config file.
    """

    # --- Element tables (CSV-authored) ----------------------------------
    # `vegetation` drives the static scatter meshes (one species per row).
    # `items` and `biomes` are loaded for designer data compatibility, but
    # static mesh placement currently uses `vegetation`. Vegetation defaults to
    # a built-in tree/plant table so a bare config still scatters; loading a
    # CSV replaces these lists.
    items: list[ItemConfig] = field(default_factory=list)
    vegetation: list[VegetationConfig] = field(
        default_factory=lambda: deepcopy(_DEFAULT_VEGETATION)
    )
    biomes: list[BiomeConfig] = field(default_factory=list)

    # --- Global scatter tuning (YAML) -----------------------------------
    # Extra clearance added to half the road width before rejecting a point.
    road_safety_margin: float = 1.5
    # Fallback half-width for linear OSM water features without a width tag.
    waterway_half_width: float = 2.0
    # Synthetic terrain layer sampling step (meters). Coarser than placement.
    layer_spacing: float = 3.0
    layer_confidence: float = 0.25
    # Unlabeled cells within this distance of both a green polygon boundary
    # and a road edge become a low-confidence park-road verge instead of dirt.
    transition_radius: float = 12.0
    transition_confidence: float = 0.1
    # Hard cap to avoid pathological dumps from huge polygons.
    max_meshes: int = 5_000

    # --- Building placement ----------------------------------------------
    render_buildings: bool = True
    building_min_footprint_m2: float = 20.0
    max_buildings: int = 5_000

    # --- Lookup maps (YAML) ---------------------------------------------
    # OSM tag value -> biome name used to classify plantable polygons.
    landuse_biome: dict[str, str] = field(
        default_factory=lambda: dict(_LANDUSE_BIOME)
    )
    leisure_biome: dict[str, str] = field(
        default_factory=lambda: dict(_LEISURE_BIOME)
    )
    natural_biome: dict[str, str] = field(
        default_factory=lambda: dict(_NATURAL_BIOME)
    )
    # Region class -> engine terrain layer label / TerrainLayerKind ordinal.
    region_layer_label: dict[str, str] = field(
        default_factory=lambda: dict(_REGION_LAYER_LABEL)
    )
    region_layer_kind: dict[str, int] = field(
        default_factory=lambda: dict(_REGION_LAYER_KIND)
    )

    @classmethod
    def load(
        cls,
        globals_path: str | None = None,
        elements_path: str | None = None,
    ) -> PlacementConfig:
        """Build a config from a YAML globals file and/or a CSV element table.

        Both arguments are optional; omitted sources keep their defaults.
        Raises `ValueError` on any malformed value (strict validation).
        """
        cfg = cls()
        if globals_path is not None:
            _apply_globals_yaml(cfg, globals_path)
        if elements_path is not None:
            cfg.items, cfg.vegetation, cfg.biomes = _load_elements_csv(
                elements_path
            )
        return cfg

    @classmethod
    def from_yaml(cls, path: str) -> PlacementConfig:
        return cls.load(globals_path=path)

    @classmethod
    def from_csv(cls, path: str) -> PlacementConfig:
        return cls.load(elements_path=path)


# ---------------------------------------------------------------------------
# Config loading (CSV element tables + YAML globals). Strict: any malformed
# value raises ValueError so a typo in a designer table fails the bake loudly
# instead of silently changing the world.
# ---------------------------------------------------------------------------

_ELEMENT_TYPES = ("item", "vegetation", "biome")
# Region classes a `rarity_<region>` column may target. Mirrors the biome
# names used across the placement logic; extend here (and in the maps above)
# when a new biome is introduced.
_REGION_TYPES = (
    "wood",
    "orchard",
    "park",
    "garden",
    "scrub",
    "grass",
    "water",
    "urban",
)


def _cfg_error(msg: str) -> None:
    raise ValueError(f"placement config: {msg}")


def _as_int(label: str, name: str, raw: str) -> int:
    try:
        return int(str(raw).strip())
    except ValueError:
        _cfg_error(f"{label!r}: {name} must be an integer, got {raw!r}")


def _as_float(label: str, name: str, raw: str) -> float:
    try:
        return float(str(raw).strip())
    except ValueError:
        _cfg_error(f"{label!r}: {name} must be a number, got {raw!r}")


def _cell(label: str, row: dict[str, str], name: str) -> str:
    if name not in row or row[name].strip() == "":
        _cfg_error(f"{label!r}: missing required field {name!r}")
    return row[name]


def _parse_size_range(label: str, row: dict[str, str]) -> tuple[float, float]:
    lo = _as_float(label, "size_min", _cell(label, row, "size_min"))
    hi = _as_float(label, "size_max", _cell(label, row, "size_max"))
    if lo <= 0.0 or hi <= 0.0:
        _cfg_error(f"{label!r}: size_min/size_max must be > 0")
    if lo > hi:
        _cfg_error(f"{label!r}: size_min ({lo}) > size_max ({hi})")
    return (lo, hi)


def _parse_rarity(label: str, row: dict[str, str]) -> dict[str, float]:
    """Collect `rarity_<region>` columns into a {region: weight} dict."""
    rarity: dict[str, float] = {}
    for col, raw in row.items():
        if not col.startswith("rarity_"):
            continue
        region = col[len("rarity_") :]
        if str(raw).strip() == "":
            continue
        if region not in _REGION_TYPES:
            _cfg_error(
                f"{label!r}: unknown rarity region {region!r}; expected one "
                f"of {list(_REGION_TYPES)}"
            )
        value = _as_float(label, col, raw)
        if not 0.0 <= value <= 1.0:
            _cfg_error(f"{label!r}: {col} must be in [0, 1], got {value}")
        rarity[region] = value
    return rarity


def _load_elements_csv(
    path: str,
) -> tuple[list[ItemConfig], list[VegetationConfig], list[BiomeConfig]]:
    import pandas as pd

    frame = pd.read_csv(path, dtype=str, keep_default_na=False)
    required = {"type", "label", "category", "num_limit"}
    missing = required - set(frame.columns)
    if missing:
        _cfg_error(f"CSV is missing columns: {sorted(missing)}")

    items: list[ItemConfig] = []
    vegetation: list[VegetationConfig] = []
    biomes: list[BiomeConfig] = []
    seen: set[tuple[str, str]] = set()

    for raw in frame.to_dict(orient="records"):
        row = {k: str(v) for k, v in raw.items()}
        etype = row["type"].strip().lower()
        label = row["label"].strip()
        if etype == "" and label == "":
            continue  # tolerate blank spacer rows
        if etype not in _ELEMENT_TYPES:
            _cfg_error(
                f"row {label!r}: unknown type {etype!r}; expected one of "
                f"{list(_ELEMENT_TYPES)}"
            )
        if label == "":
            _cfg_error(f"a {etype!r} row is missing 'label'")
        if (etype, label) in seen:
            _cfg_error(f"duplicate {etype} label {label!r}")
        seen.add((etype, label))

        category = row["category"].strip()
        num_limit = _as_int(label, "num_limit", row["num_limit"])
        if num_limit < 0:
            _cfg_error(f"{label!r}: num_limit must be >= 0")
        rarity = _parse_rarity(label, row)

        if etype == "item":
            items.append(ItemConfig(label, category, rarity, num_limit))
        elif etype == "vegetation":
            size = _parse_size_range(label, row)
            spacing = _as_float(label, "spacing", _cell(label, row, "spacing"))
            if spacing <= 0.0:
                _cfg_error(f"{label!r}: spacing must be > 0")
            vegetation.append(
                VegetationConfig(
                    label, category, rarity, num_limit, size, spacing
                )
            )
        else:  # biome
            size = _parse_size_range(label, row)
            gender = row.get("gender_ratio", "").strip()
            ratio = (
                _as_float(label, "gender_ratio", gender)
                if gender != ""
                else 1.0
            )
            biomes.append(
                BiomeConfig(label, category, rarity, num_limit, size, ratio)
            )
    return items, vegetation, biomes


# YAML keys that are not overridable (they come from the CSV element table).
_ELEMENT_FIELD_NAMES = {"items", "vegetation", "biomes"}
# Scalar tuple fields stored as a [min, max] pair.
_RANGE_FIELDS = {
    "ambient_radius_range",
}
# Lookup maps whose values are strings / ints (the rest are floats).
_STR_MAP_FIELDS = {
    "landuse_biome",
    "leisure_biome",
    "natural_biome",
    "region_layer_label",
}
_INT_MAP_FIELDS = {"region_layer_kind"}


def _pair(what: str, value) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        _cfg_error(f"{what} must be a [min, max] pair")
    return (float(value[0]), float(value[1]))


def _coerce_map(key: str, value) -> dict:
    if not isinstance(value, dict):
        _cfg_error(f"{key!r} must be a mapping")
    out: dict = {}
    for k, v in value.items():
        if not isinstance(k, str):
            _cfg_error(f"{key!r} keys must be strings")
        if key in _STR_MAP_FIELDS:
            if not isinstance(v, str):
                _cfg_error(f"{key!r}[{k!r}] must be a string")
            out[k] = v
        elif key in _INT_MAP_FIELDS:
            if isinstance(v, bool) or not isinstance(v, int):
                _cfg_error(f"{key!r}[{k!r}] must be an integer")
            out[k] = v
        else:
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                _cfg_error(f"{key!r}[{k!r}] must be a number")
            out[k] = float(v)
    return out


def _coerce_global(key: str, value, current):
    if key in _RANGE_FIELDS:
        return _pair(key, value)
    if isinstance(current, bool):
        if not isinstance(value, bool):
            _cfg_error(f"{key!r} must be a boolean")
        return value
    if isinstance(current, int) and not isinstance(current, bool):
        if isinstance(value, bool) or not isinstance(value, int):
            _cfg_error(f"{key!r} must be an integer")
        return value
    if isinstance(current, float):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            _cfg_error(f"{key!r} must be a number")
        return float(value)
    if isinstance(current, str):
        if not isinstance(value, str):
            _cfg_error(f"{key!r} must be a string")
        return value
    if isinstance(current, dict):
        return _coerce_map(key, value)
    _cfg_error(f"{key!r} is not configurable from YAML")


def _apply_globals_yaml(cfg: PlacementConfig, path: str) -> None:
    import yaml

    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if data is None:
        return
    if not isinstance(data, dict):
        _cfg_error("YAML root must be a mapping of field -> value")
    valid = {f.name for f in fields(cfg)}
    for key, value in data.items():
        if key not in valid:
            _cfg_error(f"unknown global key {key!r}")
        if key in _ELEMENT_FIELD_NAMES:
            _cfg_error(f"{key!r} is a CSV element table, not a YAML global")
        setattr(cfg, key, _coerce_global(key, value, getattr(cfg, key)))


@dataclass
class PlacedMesh:
    label: str  # "tree" / "plant" — keys into the C++ mesh_kind_map
    center: np.ndarray  # (2,) ENU local meters (east, north)
    size_scale: float
    yaw: float


@dataclass
class LayerPolygons:
    # OSM region outlines for direct rasterization into the leaf-chunk layer
    # grid (PyPlanet.addLayerPolygon). Each entry is (label, priority, ring),
    # where `ring` is an (N, 2) ENU (east, north) polygon and `priority`
    # orders overlapping fills (higher wins: grass < water < road).
    polygons: list[tuple[str, int, np.ndarray]] = field(default_factory=list)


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
    layer_polygons: LayerPolygons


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
LAYER_KIND_WATER = 4
TRANSITION_NONE = ""
TRANSITION_PARK_ROAD = "park_road"
_REGION_LAYER_KIND = {
    "road": LAYER_KIND_PAVEMENT,
    "water": LAYER_KIND_WATER,
    "plantable": LAYER_KIND_GRASS,
}


class TransitionRule:
    transition_pair = TRANSITION_NONE

    def classify_layer(
        self,
        region: "RegionMap",
        cell_en: np.ndarray,
        raster: RegionLayerRaster,
    ) -> None:
        return

    def place_detail_meshes(self, region: "RegionMap") -> list[PlacedMesh]:
        return []


class ParkRoadTransitionRule(TransitionRule):
    transition_pair = TRANSITION_PARK_ROAD

    def classify_layer(
        self,
        region: "RegionMap",
        cell_en: np.ndarray,
        raster: RegionLayerRaster,
    ) -> None:
        if cell_en.shape[0] == 0 or region.road_a.shape[0] == 0:
            return
        if not region.plantable:
            return

        candidates = raster.kinds == LAYER_KIND_DIRT
        if not np.any(candidates):
            return

        green_a, green_b = _ring_boundary_segments(
            [outer for _, _, outer in region.plantable]
        )
        if green_a.shape[0] == 0:
            return

        pts = cell_en[candidates]
        green_dist = _segment_distances(pts, green_a, green_b)
        road_center_dist = _segment_distances(pts, region.road_a, region.road_b)
        road_edge_dist = np.maximum(
            road_center_dist - float(region.road_buffer.max()), 0.0
        )
        near_transition = (green_dist <= region.cfg.transition_radius) & (
            road_edge_dist <= region.cfg.transition_radius
        )
        if not np.any(near_transition):
            return

        candidate_indices = np.flatnonzero(candidates)
        transition_indices = candidate_indices[near_transition]
        raster.kinds[transition_indices] = LAYER_KIND_GRASS
        raster.confidence[transition_indices] = region.cfg.transition_confidence
        raster.transition_pairs[transition_indices] = self.transition_pair


class BoundaryRule:
    def sample_boundary(
        self, region_map: "RegionMap", region: SemanticRegion
    ) -> np.ndarray:
        return np.zeros((0, 2), dtype=np.float64)

    def place_meshes(
        self, region_map: "RegionMap", region: SemanticRegion
    ) -> list[PlacedMesh]:
        return []


class ResidentialBoundaryRule(BoundaryRule):
    pass


class WaterBoundaryRule(BoundaryRule):
    pass


class RoadBoundaryRule(BoundaryRule):
    pass


class RegionRule:
    def __init__(self, blocker: bool = False):
        self._blocker = blocker

    def blocks_meshes(self) -> bool:
        return self._blocker

    def place_meshes(
        self,
        ctx: "PlacementContext",
        feature: GISFeature,
        biome: str,
        outer: np.ndarray,
        budget: int,
    ) -> list[PlacedMesh]:
        return []

    def place_region_meshes(
        self, ctx: "PlacementContext", region: SemanticRegion
    ) -> list[PlacedMesh]:
        return []


class BlockerRegionRule(RegionRule):
    def __init__(self):
        super().__init__(blocker=True)


class BuildingRegionRule(BlockerRegionRule):
    def place_region_meshes(
        self, ctx: "PlacementContext", region: SemanticRegion
    ) -> list[PlacedMesh]:
        if not ctx.cfg.render_buildings or region.ring is None:
            return []
        area, _ = _ring_area_centroid(region.ring)
        if area < ctx.cfg.building_min_footprint_m2:
            return []
        center, length, width, yaw = _min_area_rect(region.ring)
        scale = max(1.0, math.sqrt(max(length * width, 1.0)) / 10.0)
        return [
            PlacedMesh(
                label="building",
                center=np.array([center[0], center[1]], dtype=np.float64),
                size_scale=float(scale),
                yaw=float(yaw),
            )
        ]


class ParkRegionRule(RegionRule):
    def place_meshes(
        self,
        ctx: "PlacementContext",
        feature: GISFeature,
        biome: str,
        outer: np.ndarray,
        budget: int,
    ) -> list[PlacedMesh]:
        return _place_clustered_vegetation(ctx, feature, biome, outer, budget)


class ResidentialRegionRule(ParkRegionRule):
    pass


@dataclass
class PlacementContext:
    region: "RegionMap"
    cfg: PlacementConfig
    placed_per_species: dict[str, int]


TRANSITION_RULES: dict[frozenset[str], TransitionRule] = {
    frozenset(("park", "road")): ParkRoadTransitionRule(),
    frozenset(("road", "residential")): TransitionRule(),
    frozenset(("water", "residential")): TransitionRule(),
}

BOUNDARY_RULES: dict[str, BoundaryRule] = {
    "residential": ResidentialBoundaryRule(),
    "water": WaterBoundaryRule(),
    "road": RoadBoundaryRule(),
}

REGION_RULES: dict[str, RegionRule] = {
    "road": BlockerRegionRule(),
    "water": BlockerRegionRule(),
    "building": BuildingRegionRule(),
    "park": ParkRegionRule(),
    "wood": ParkRegionRule(),
    "orchard": ParkRegionRule(),
    "garden": ParkRegionRule(),
    "grass": ParkRegionRule(),
    "scrub": ParkRegionRule(),
    "residential": ResidentialRegionRule(),
}


def _rasterize_direct_region_layers(
    region: "RegionMap", cell_en: np.ndarray
) -> np.ndarray:
    n = cell_en.shape[0]
    kinds = np.full(n, LAYER_KIND_DIRT, dtype=np.uint8)
    if n == 0:
        return kinds
    layer_kind = region.cfg.region_layer_kind
    for _, _, outer in region.plantable:
        kinds[_points_in_polygon(cell_en, outer)] = layer_kind["plantable"]
    for ring in region.water_rings:
        kinds[_points_in_polygon(cell_en, ring)] = layer_kind["water"]
    if region.water_a.shape[0] > 0:
        kinds[
            region._linear_blocked(
                cell_en,
                region.water_a,
                region.water_b,
                region.water_buffer,
                0.0,
            )
        ] = layer_kind["water"]
    if region.road_a.shape[0] > 0:
        kinds[
            region._linear_blocked(
                cell_en,
                region.road_a,
                region.road_b,
                region.road_buffer,
                0.0,
            )
        ] = layer_kind["road"]
    return kinds


def rasterize_region_layers(
    region: "RegionMap", cell_en: np.ndarray
) -> np.ndarray:
    """Classify coarse-chunk cells into TerrainLayerKind ids from OSM regions.

    `cell_en` is an (N, 2) array of cell-center positions in the anchor's ENU
    frame (meters) — typically the centers of a coarse chunk's `res x res`
    grid. Returns a uint8 (N,) array of TerrainLayerKind ordinals.

    Priority (low -> high): Dirt default, vegetation (Grass), water, road
    (Pavement). Roads win so the safe/visual road surface is never hidden
    under a park polygon. Unlabeled cells near both park and road edges become
    grass verge transitions instead of generic dirt.
    """
    return rasterize_region_layer_details(region, cell_en).kinds


def rasterize_region_layer_details(
    region: "RegionMap", cell_en: np.ndarray
) -> RegionLayerRaster:
    kinds = _rasterize_direct_region_layers(region, cell_en)
    confidence = np.zeros(cell_en.shape[0], dtype=np.float32)
    confidence[kinds != LAYER_KIND_DIRT] = 1.0
    raster = RegionLayerRaster(
        kinds=kinds,
        confidence=confidence,
        transition_pairs=np.full(
            cell_en.shape[0], TRANSITION_NONE, dtype=object
        ),
    )
    _apply_transition_rules(region, cell_en, raster)
    return raster


def _ring_boundary_segments(
    rings: list[np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    starts: list[np.ndarray] = []
    ends: list[np.ndarray] = []
    for ring in rings:
        if ring.shape[0] < 2:
            continue
        starts.append(ring)
        ends.append(np.roll(ring, -1, axis=0))
    if not starts:
        empty = np.zeros((0, 2), dtype=np.float64)
        return empty, empty
    return np.vstack(starts), np.vstack(ends)


def _apply_transition_rules(
    region: "RegionMap", cell_en: np.ndarray, raster: RegionLayerRaster
) -> None:
    for rule in TRANSITION_RULES.values():
        rule.classify_layer(region, cell_en, raster)


def _lonlat_ring_to_local(
    ring: list[tuple[float, float]], anchor: GlobalPosition
) -> np.ndarray:
    """Convert a ring of (lat, lon) to local ENU (east, north) meters.

    Equirectangular tangent-plane approximation around the anchor; accurate to
    well under a meter across a few-hundred-meter region, which is all OSM
    placement needs.
    """
    arr = np.asarray(ring, dtype=np.float64)
    if arr.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    lat = arr[:, 0]
    lon = arr[:, 1]
    cos_lat0 = math.cos(math.radians(anchor.latitude))
    east = (lon - anchor.longitude) * _METERS_PER_DEG_LAT * cos_lat0
    north = (lat - anchor.latitude) * _METERS_PER_DEG_LAT
    return np.stack([east, north], axis=1)


def _polygon_rings(feature: GISFeature) -> list[np.ndarray]:
    """Return this feature's rings as raw (lat, lon) lists (one per ring)."""
    if feature.geometry_type == "polygon":
        return [feature.coordinates]
    if feature.geometry_type == "multipolygon":
        return list(feature.coordinates)
    return []


def _points_in_polygon(points: np.ndarray, polygon: np.ndarray) -> np.ndarray:
    """Vectorized ray-casting point-in-polygon for one ring.

    points: (N, 2), polygon: (M, 2). Returns bool (N,).
    """
    if points.shape[0] == 0 or polygon.shape[0] < 3:
        return np.zeros(points.shape[0], dtype=bool)
    x = points[:, 0]
    y = points[:, 1]
    inside = np.zeros(points.shape[0], dtype=bool)
    x_j = polygon[:, 0]
    y_j = polygon[:, 1]
    x_i = np.roll(x_j, -1)
    y_i = np.roll(y_j, -1)
    for k in range(polygon.shape[0]):
        xi, yi = x_i[k], y_i[k]
        xj, yj = x_j[k], y_j[k]
        cond = ((yj > y) != (yi > y)) & (
            x < (xi - xj) * (y - yj) / (yi - yj + 1e-18) + xj
        )
        inside ^= cond
    return inside


def _bbox_of(rings: list[np.ndarray]) -> tuple[float, float, float, float]:
    pts = np.vstack([r for r in rings if r.shape[0] > 0])
    return (
        float(pts[:, 0].min()),
        float(pts[:, 1].min()),
        float(pts[:, 0].max()),
        float(pts[:, 1].max()),
    )


def _ring_area_centroid(ring: np.ndarray) -> tuple[float, np.ndarray]:
    """Signed-area shoelace -> (absolute area m^2, area-weighted centroid).

    Falls back to the vertex mean for degenerate (near-zero-area) rings so a
    sliver polygon still yields a usable point.
    """
    if ring.shape[0] < 3:
        c = ring.mean(axis=0) if ring.shape[0] else np.zeros(2)
        return 0.0, c
    x = ring[:, 0]
    y = ring[:, 1]
    x1 = np.roll(x, -1)
    y1 = np.roll(y, -1)
    cross = x * y1 - x1 * y
    area2 = cross.sum()
    if abs(area2) < 1e-9:
        return 0.0, ring.mean(axis=0)
    cx = ((x + x1) * cross).sum() / (3.0 * area2)
    cy = ((y + y1) * cross).sum() / (3.0 * area2)
    return abs(area2) * 0.5, np.array([cx, cy], dtype=np.float64)


def _convex_hull(points: np.ndarray) -> np.ndarray:
    """Andrew's monotone-chain convex hull. Returns CCW hull vertices (K,2)."""
    pts = np.unique(points, axis=0)
    if pts.shape[0] <= 2:
        return pts
    order = np.lexsort((pts[:, 1], pts[:, 0]))
    pts = pts[order]

    def _cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[np.ndarray] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[np.ndarray] = []
    for p in pts[::-1]:
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], dtype=np.float64)


def _min_area_rect(
    ring: np.ndarray,
) -> tuple[np.ndarray, float, float, float]:
    """Oriented bounding box of a footprint via rotating calipers.

    Returns (center (2,), length, width, yaw) where yaw is the rotation of
    the box's long axis from +east (radians). Used to turn an OSM building
    footprint into an extruded box mesh that follows the real orientation.
    """
    hull = _convex_hull(ring)
    if hull.shape[0] < 3:
        min_xy = ring.min(axis=0)
        max_xy = ring.max(axis=0)
        size = max_xy - min_xy
        return (min_xy + max_xy) * 0.5, float(size[0]), float(size[1]), 0.0

    best = None  # (area, center, length, width, yaw)
    edges = np.roll(hull, -1, axis=0) - hull
    for i in range(hull.shape[0]):
        ex, ey = edges[i]
        length = math.hypot(ex, ey)
        if length < 1e-9:
            continue
        ux, uy = ex / length, ey / length  # edge direction (box long axis)
        # Project all hull points onto the edge frame (u, perpendicular v).
        proj_u = hull[:, 0] * ux + hull[:, 1] * uy
        proj_v = -hull[:, 0] * uy + hull[:, 1] * ux
        min_u, max_u = proj_u.min(), proj_u.max()
        min_v, max_v = proj_v.min(), proj_v.max()
        du, dv = max_u - min_u, max_v - min_v
        area = du * dv
        if best is None or area < best[0]:
            cu = (min_u + max_u) * 0.5
            cv = (min_v + max_v) * 0.5
            center = np.array(
                [cu * ux - cv * uy, cu * uy + cv * ux], dtype=np.float64
            )
            best = (area, center, du, dv, math.atan2(uy, ux))

    _, center, du, dv, yaw = best
    return center, float(du), float(dv), float(yaw)


def _jittered_grid(
    bbox: tuple[float, float, float, float],
    spacing: float,
    rng: np.random.Generator,
) -> np.ndarray:
    min_e, min_n, max_e, max_n = bbox
    if spacing <= 0.0:
        raise ValueError("spacing must be positive")
    es = np.arange(min_e, max_e + spacing, spacing)
    ns = np.arange(min_n, max_n + spacing, spacing)
    if es.size == 0 or ns.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    grid_e, grid_n = np.meshgrid(es, ns)
    pts = np.stack([grid_e.ravel(), grid_n.ravel()], axis=1)
    jitter = (rng.random(pts.shape) - 0.5) * spacing
    return pts + jitter


def _cluster_anchors(
    outer_ring: np.ndarray,
    area: float,
    centroid: np.ndarray,
    cluster_radius: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Deterministic focal anchors for one semantic polygon."""
    anchors: list[np.ndarray] = []
    if _points_in_polygon(centroid.reshape(1, 2), outer_ring)[0]:
        anchors.append(centroid)

    anchor_count = int(np.clip(area / 18_000.0, 1.0, 3.0))
    if len(anchors) >= anchor_count:
        return np.stack(anchors)

    candidates = _jittered_grid(
        _bbox_of([outer_ring]), cluster_radius * 1.5, rng
    )
    candidates = candidates[_points_in_polygon(candidates, outer_ring)]
    if candidates.shape[0] == 0:
        return np.stack(anchors) if anchors else centroid.reshape(1, 2)

    while len(anchors) < anchor_count and candidates.shape[0] > 0:
        if anchors:
            current = np.stack(anchors)
            dist = np.linalg.norm(
                candidates[:, None, :] - current[None, :, :], axis=2
            ).min(axis=1)
            idx = int(np.argmax(dist))
        else:
            idx = int(rng.integers(0, candidates.shape[0]))
        anchors.append(candidates[idx])
        candidates = np.delete(candidates, idx, axis=0)

    return np.stack(anchors)


def _clustered_candidates(
    outer_ring: np.ndarray,
    spacing: float,
    keep_prob: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Generate themed-cluster candidates instead of polygon-wide scatter."""
    area, centroid = _ring_area_centroid(outer_ring)
    if area <= 0.0:
        return np.zeros((0, 2), dtype=np.float64)

    cluster_radius = float(
        np.clip(math.sqrt(area / math.pi) * 0.55, spacing * 3.0, 30.0)
    )
    anchors = _cluster_anchors(outer_ring, area, centroid, cluster_radius, rng)
    target_per_anchor = int(
        np.clip((cluster_radius / spacing) * 8.0 * keep_prob, 5.0, 64.0)
    )
    points: list[np.ndarray] = []
    for anchor in anchors:
        anchor_points: list[np.ndarray] = [anchor.copy()]
        ring_idx = 0
        while len(anchor_points) < target_per_anchor:
            ring_idx += 1
            radius = min(cluster_radius, spacing * (1.35 * ring_idx))
            count = max(3, int(round(2.0 * math.pi * radius / spacing)))
            if count % 2 == 0:
                count += 1
            angle_offset = float(rng.uniform(0.0, 2.0 * math.pi))
            angles = angle_offset + np.linspace(
                0.0, 2.0 * math.pi, count, endpoint=False
            )
            radial_jitter = rng.uniform(-0.2, 0.2, size=count) * spacing
            radii = np.clip(radius + radial_jitter, spacing, cluster_radius)
            ring = anchor + np.stack(
                [np.cos(angles) * radii, np.sin(angles) * radii], axis=1
            )
            inside = _points_in_polygon(ring, outer_ring)
            anchor_points.extend(ring[inside])
            if radius >= cluster_radius:
                break
        points.extend(anchor_points[:target_per_anchor])

    if not points:
        return np.zeros((0, 2), dtype=np.float64)
    return np.asarray(points, dtype=np.float64)


def _segment_distances(points: np.ndarray, a: np.ndarray, b: np.ndarray):
    """Min distance from each point (N,2) to a set of segments a->b (S,2).

    Returned shape (N,). Chunked over points to bound memory.
    """
    if points.shape[0] == 0 or a.shape[0] == 0:
        return np.full(points.shape[0], np.inf)
    ab = b - a  # (S, 2)
    ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18  # (S,)
    out = np.empty(points.shape[0], dtype=np.float64)
    chunk = max(1, 4_000_000 // max(1, a.shape[0]))
    for start in range(0, points.shape[0], chunk):
        p = points[start : start + chunk]  # (n, 2)
        ap = p[:, None, :] - a[None, :, :]  # (n, S, 2)
        t = np.einsum("nsj,sj->ns", ap, ab) / ab_len2[None, :]
        t = np.clip(t, 0.0, 1.0)
        proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
        d = np.linalg.norm(p[:, None, :] - proj, axis=2)  # (n, S)
        out[start : start + chunk] = d.min(axis=1)
    return out


def _biome_of(feature: GISFeature, cfg: PlacementConfig) -> str | None:
    tags = feature.tags
    if tags.get("landuse") in cfg.landuse_biome:
        return cfg.landuse_biome[tags["landuse"]]
    if tags.get("leisure") in cfg.leisure_biome:
        return cfg.leisure_biome[tags["leisure"]]
    if tags.get("natural") in cfg.natural_biome:
        return cfg.natural_biome[tags["natural"]]
    if feature.kind == "landuse":
        # Generic green landuse we don't have a specific biome for.
        return "park"
    return None


def _semantic_kind_of(feature: GISFeature, cfg: PlacementConfig) -> str | None:
    tags = feature.tags
    if feature.kind == "road":
        return "road"
    if feature.kind == "water":
        return "water"
    if feature.kind == "building":
        return "building"
    if tags.get("landuse") == "residential":
        return "residential"
    return _biome_of(feature, cfg)


def _waterway_half_width_meters(tags: dict, cfg: PlacementConfig) -> float:
    width = _parse_meter_tag(tags.get("width"))
    if width is not None:
        return max(0.1, width * 0.5)
    return cfg.waterway_half_width


def _parse_meter_tag(value) -> float | None:
    if value is None:
        return None
    text = str(value).strip().lower()
    match = re.search(r"\d+(?:\.\d+)?", text)
    if match is None:
        return None
    width = float(match.group(0))
    if "'" in text or "ft" in text or "feet" in text:
        return width * 0.3048
    return width


class RegionMap:
    """Local-frame view of the OSM features around an anchor."""

    def __init__(
        self,
        features: list[GISFeature],
        anchor: GlobalPosition,
        cfg: PlacementConfig | None = None,
    ):
        self._anchor = anchor
        self.cfg = cfg or PlacementConfig()
        self.semantic_regions: list[SemanticRegion] = []
        self.plantable: list[tuple[GISFeature, str, np.ndarray]] = []
        self.building_rings: list[np.ndarray] = []
        self.water_rings: list[np.ndarray] = []
        road_a: list[np.ndarray] = []
        road_b: list[np.ndarray] = []
        road_buf: list[float] = []
        water_a: list[np.ndarray] = []
        water_b: list[np.ndarray] = []
        water_buf: list[float] = []

        for feature in features:
            if feature.kind == "road":
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion("road", feature, line=local)
                    )
                self._add_road(feature, road_a, road_b, road_buf)
                continue
            if feature.kind == "water" and feature.geometry_type == "line":
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion("water", feature, line=local)
                    )
                self._add_water_line(feature, water_a, water_b, water_buf)
                continue
            rings = [
                _lonlat_ring_to_local(r, anchor)
                for r in _polygon_rings(feature)
            ]
            rings = [r for r in rings if r.shape[0] >= 3]
            if not rings:
                continue
            outer = max(rings, key=lambda r: r.shape[0])
            semantic_kind = _semantic_kind_of(feature, self.cfg)
            if semantic_kind is not None:
                self.semantic_regions.append(
                    SemanticRegion(
                        semantic_kind,
                        feature,
                        ring=outer,
                        biome=_biome_of(feature, self.cfg),
                    )
                )
            if feature.kind == "building":
                self.building_rings.extend(rings)
            elif feature.kind == "water":
                self.water_rings.extend(rings)
            biome = _biome_of(feature, self.cfg)
            if biome is not None:
                self.plantable.append((feature, biome, outer))

        self.road_a = (
            np.vstack(road_a) if road_a else np.zeros((0, 2), np.float64)
        )
        self.road_b = (
            np.vstack(road_b) if road_b else np.zeros((0, 2), np.float64)
        )
        self.road_buffer = (
            np.asarray(road_buf, np.float64)
            if road_buf
            else np.zeros((0,), np.float64)
        )
        self.water_a = (
            np.vstack(water_a) if water_a else np.zeros((0, 2), np.float64)
        )
        self.water_b = (
            np.vstack(water_b) if water_b else np.zeros((0, 2), np.float64)
        )
        self.water_buffer = (
            np.asarray(water_buf, np.float64)
            if water_buf
            else np.zeros((0,), np.float64)
        )

    def _add_road(self, feature, road_a, road_b, road_buf):
        if feature.geometry_type not in ("line", "polygon"):
            return
        local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
        if local.shape[0] < 2:
            return
        half_width = estimate_road_width_meters(feature.tags) * 0.5
        for i in range(local.shape[0] - 1):
            road_a.append(local[i])
            road_b.append(local[i + 1])
            road_buf.append(half_width)

    def _add_water_line(self, feature, water_a, water_b, water_buf):
        local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
        if local.shape[0] < 2:
            return
        half_width = _waterway_half_width_meters(feature.tags, self.cfg)
        for i in range(local.shape[0] - 1):
            water_a.append(local[i])
            water_b.append(local[i + 1])
            water_buf.append(half_width)

    def excluded(self, points: np.ndarray, margin: float) -> np.ndarray:
        """Bool mask (N,) of points blocked by a road, building, or water."""
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        blocked = np.zeros(points.shape[0], dtype=bool)
        for ring in self.building_rings:
            blocked |= _points_in_polygon(points, ring)
        for ring in self.water_rings:
            blocked |= _points_in_polygon(points, ring)
        if self.water_a.shape[0] > 0:
            dist = _segment_distances(points, self.water_a, self.water_b)
            max_buf = float(self.water_buffer.max()) + margin
            near = dist <= max_buf
            if near.any():
                blocked |= (
                    self._linear_blocked(
                        points,
                        self.water_a,
                        self.water_b,
                        self.water_buffer,
                        margin,
                    )
                    & near
                )
        if self.road_a.shape[0] > 0:
            dist = _segment_distances(points, self.road_a, self.road_b)
            # A point is on/too-near a road if it is within that road's
            # half-width + safety margin. We use the max buffer as a cheap
            # conservative gate: anything farther than max_buf+margin is safe.
            max_buf = float(self.road_buffer.max()) + margin
            near = dist <= max_buf
            if near.any():
                # Refine only the near candidates against per-segment buffers.
                blocked |= (
                    self._linear_blocked(
                        points,
                        self.road_a,
                        self.road_b,
                        self.road_buffer,
                        margin,
                    )
                    & near
                )
        return blocked

    def _linear_blocked(
        self,
        points: np.ndarray,
        seg_a: np.ndarray,
        seg_b: np.ndarray,
        seg_buffer: np.ndarray,
        margin: float,
    ) -> np.ndarray:
        if points.shape[0] == 0 or seg_a.shape[0] == 0:
            return np.zeros(points.shape[0], dtype=bool)
        ab = seg_b - seg_a
        ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18
        blocked = np.zeros(points.shape[0], dtype=bool)
        chunk = max(1, 2_000_000 // max(1, seg_a.shape[0]))
        buf = seg_buffer + margin
        for start in range(0, points.shape[0], chunk):
            p = points[start : start + chunk]
            ap = p[:, None, :] - seg_a[None, :, :]
            raw_t = np.einsum("nsj,sj->ns", ap, ab) / ab_len2[None, :]
            t = np.clip(raw_t, 0, 1)
            proj = seg_a[None, :, :] + t[:, :, None] * ab[None, :, :]
            d = np.linalg.norm(p[:, None, :] - proj, axis=2)
            blocked[start : start + chunk] = (d <= buf[None, :]).any(axis=1)
        return blocked


def _seed_from_id(osm_id: int, salt: int) -> int:
    return (int(osm_id) * 0x9E3779B1 + salt) & 0xFFFFFFFF


def _scatter_pass(
    region: RegionMap,
    feature: GISFeature,
    outer_ring: np.ndarray,
    spacing: float,
    keep_prob: float,
    cfg: PlacementConfig,
    salt: int,
) -> np.ndarray:
    """Return accepted (N,2) candidate points for one pass of one polygon."""
    rng = np.random.default_rng(_seed_from_id(feature.osm_id, salt))
    candidates = _clustered_candidates(outer_ring, spacing, keep_prob, rng)
    if candidates.shape[0] == 0:
        return candidates
    blocked = region.excluded(candidates, cfg.road_safety_margin)
    return candidates[~blocked]


def _make_meshes(
    points: np.ndarray,
    label: str,
    size_range: tuple[float, float],
    rng: np.random.Generator,
) -> list[PlacedMesh]:
    """Build scatter meshes with a uniform per-instance scale.

    A single size `s` ~ U(size_range) is drawn per point and applied to all
    three box dimensions; the mesh asset carries its own proportions (a tree
    model stays tree-shaped). This matches VegetationConfig.size_range, which
    is a single range rather than separate radius/height ranges.
    """
    meshes = []
    n = points.shape[0]
    if n == 0:
        return meshes
    sizes = rng.uniform(size_range[0], size_range[1], size=n)
    yaws = rng.uniform(0.0, 2.0 * math.pi, size=n)
    for i in range(n):
        center = np.array([points[i, 0], points[i, 1]], dtype=np.float64)
        size = float(sizes[i])
        meshes.append(
            PlacedMesh(
                label=label,
                center=center,
                size_scale=size,
                yaw=float(yaws[i]),
            )
        )
    return meshes


def _area_mesh_budgets(
    plantable: list[tuple[GISFeature, str, np.ndarray]],
    cfg: PlacementConfig,
) -> list[int]:
    """Distribute the global mesh cap across plantable regions by area."""
    eligible: list[tuple[int, float]] = []
    for idx, (_, biome, outer) in enumerate(plantable):
        if not any(veg.rarity.get(biome, 0.0) > 0.0 for veg in cfg.vegetation):
            continue
        area, _ = _ring_area_centroid(outer)
        if area > 0.0:
            eligible.append((idx, area))

    budgets = [0] * len(plantable)
    if cfg.max_meshes <= 0 or not eligible:
        return budgets

    total_area = sum(area for _, area in eligible)
    if total_area <= 0.0:
        return budgets

    # Give every eligible polygon a chance when the global budget can cover it,
    # then distribute the remaining slots by largest fractional area share.
    base = 1 if cfg.max_meshes >= len(eligible) else 0
    remaining = cfg.max_meshes - (base * len(eligible))
    shares: list[tuple[float, int, int]] = []
    for idx, area in eligible:
        exact = (area / total_area) * remaining
        whole = int(np.floor(exact))
        budgets[idx] = base + whole
        shares.append((exact - whole, idx, whole))

    used = sum(budgets)
    for _, idx, _ in sorted(shares, reverse=True):
        if used >= cfg.max_meshes:
            break
        budgets[idx] += 1
        used += 1

    return budgets


def _place_clustered_vegetation(
    ctx: PlacementContext,
    feature: GISFeature,
    biome: str,
    outer: np.ndarray,
    budget: int,
) -> list[PlacedMesh]:
    meshes: list[PlacedMesh] = []
    region_count = 0
    for idx, veg in enumerate(ctx.cfg.vegetation):
        if region_count >= budget:
            break
        keep_prob = veg.rarity.get(biome, 0.0)
        if keep_prob <= 0.0:
            continue
        remaining = veg.num_limit - ctx.placed_per_species.get(veg.label, 0)
        if remaining <= 0:
            continue
        # Per-species salt keeps each species' scatter independent yet
        # deterministic; the size RNG is seeded the same way.
        pts = _scatter_pass(
            ctx.region,
            feature,
            outer,
            veg.spacing,
            keep_prob,
            ctx.cfg,
            salt=0x100 + idx,
        )
        if pts.shape[0] == 0:
            continue
        size_rng = np.random.default_rng(
            _seed_from_id(feature.osm_id, 0xA1 + idx)
        )
        new = _make_meshes(pts, veg.label, veg.size_range, size_rng)
        cap = min(remaining, budget - region_count)
        if len(new) > cap:
            new = new[:cap]
        ctx.placed_per_species[veg.label] = ctx.placed_per_species.get(
            veg.label, 0
        ) + len(new)
        region_count += len(new)
        meshes.extend(new)
    return meshes


def scatter_region(
    features: list[GISFeature],
    anchor: GlobalPosition,
    cfg: PlacementConfig | None = None,
) -> PlacementResult:
    """Scatter meshes and build synthetic terrain layers for a region.

    For each plantable polygon we walk the `cfg.vegetation` table and, per
    species, scatter candidates with that species' per-biome `rarity` as the
    keep probability, its `spacing` for the jittered grid, and its
    `size_range` for the (uniform) mesh scale. `num_limit` caps the total
    instances of each species across the whole region. `items` and `biomes`
    are not scattered here.
    """
    cfg = cfg or PlacementConfig()
    region = RegionMap(features, anchor, cfg)
    meshes: list[PlacedMesh] = []
    placed_per_species: dict[str, int] = {}
    ctx = PlacementContext(region, cfg, placed_per_species)
    region_budgets = _area_mesh_budgets(region.plantable, cfg)

    for region_budget, (feature, biome, outer) in zip(
        region_budgets, region.plantable, strict=True
    ):
        rule = REGION_RULES.get(biome)
        if rule is None:
            continue
        meshes.extend(
            rule.place_meshes(ctx, feature, biome, outer, region_budget)
        )
        if len(meshes) >= cfg.max_meshes:
            meshes = meshes[: cfg.max_meshes]
            break

    building_count = 0
    for semantic in region.semantic_regions:
        rule = REGION_RULES.get(semantic.kind)
        if rule is None:
            continue
        if semantic.kind == "building" and building_count >= cfg.max_buildings:
            continue
        new_region_meshes = rule.place_region_meshes(ctx, semantic)
        if semantic.kind == "building":
            building_count += sum(
                1 for mesh in new_region_meshes if mesh.label == "building"
            )
        meshes.extend(new_region_meshes)
        if len(meshes) >= cfg.max_meshes:
            meshes = meshes[: cfg.max_meshes]
            break

    layer_polygons = _build_layer_polygons(region, cfg)
    return PlacementResult(meshes=meshes, layer_polygons=layer_polygons)


# Rasterization priority: roads paint over water, which paints over grass, so
# the safe/visual road surface is never hidden under a park or pond polygon.
# Mirrors the old `_build_layers` priority ordering, now applied engine-side.
_LAYER_PRIORITY = {"plantable": 1, "water": 2, "road": 3}


def _segment_rect(
    a: np.ndarray, b: np.ndarray, half_width: float
) -> np.ndarray | None:
    """Buffer a road segment a->b into a rectangle ring (4, 2) of half-width.

    Roads are polylines; the engine only rasterizes polygons, so each segment
    becomes an oriented rectangle. Adjacent segments overlap at joints, which
    is fine for a coarse layer fill (overlap just re-paints pavement).
    """
    d = b - a
    length = float(np.hypot(d[0], d[1]))
    if length < 1e-6 or half_width <= 0.0:
        return None
    dn = d / length
    normal = np.array([-dn[1], dn[0]], dtype=np.float64)
    off = normal * half_width
    return np.array([a + off, b + off, b - off, a - off], dtype=np.float64)


def _build_layer_polygons(
    region: RegionMap, cfg: PlacementConfig
) -> LayerPolygons:
    """Collect OSM region outlines as ENU polygons for engine rasterization.

    Replaces the old jittered point-cloud sampling: instead of emitting
    synthetic points at an arbitrary spacing for the engine to re-bin and
    flood-fill, we hand the raw polygons to `PyPlanet.addLayerPolygon`, which
    fills each covered lod-resolution cell directly (exact, aligned to the
    chunk grid, and carrying no fabricated height). Priority ordering is
    applied engine-side via the per-polygon priority.
    """
    layer_label = cfg.region_layer_label
    out = LayerPolygons()
    for _, _, outer in region.plantable:
        if outer.shape[0] >= 3:
            out.polygons.append(
                (layer_label["plantable"], _LAYER_PRIORITY["plantable"], outer)
            )
    for ring in region.water_rings:
        if ring.shape[0] >= 3:
            out.polygons.append(
                (layer_label["water"], _LAYER_PRIORITY["water"], ring)
            )
    for k in range(region.water_a.shape[0]):
        rect = _segment_rect(
            region.water_a[k],
            region.water_b[k],
            float(region.water_buffer[k]),
        )
        if rect is not None:
            out.polygons.append(
                (layer_label["water"], _LAYER_PRIORITY["water"], rect)
            )
    for k in range(region.road_a.shape[0]):
        rect = _segment_rect(
            region.road_a[k], region.road_b[k], float(region.road_buffer[k])
        )
        if rect is not None:
            out.polygons.append(
                (layer_label["road"], _LAYER_PRIORITY["road"], rect)
            )
    return out
