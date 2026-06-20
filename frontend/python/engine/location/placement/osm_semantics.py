from __future__ import annotations

import math
import re

import numpy as np

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement.config import PlacementConfig
from engine.location.placement.models import LayerType, SemanticKind

# WGS84 equatorial radius in meters.
_METERS_PER_DEG_LAT = math.pi * 6_378_137.0 / 180.0

_LANDUSE_SEMANTIC = {
    "allotments": SemanticKind.GARDEN,
    "brownfield": SemanticKind.GENERIC_LANDUSE,
    "cemetery": SemanticKind.CEMETERY,
    "commercial": SemanticKind.COMMERCIAL,
    "farmland": SemanticKind.FARMLAND,
    "farmyard": SemanticKind.FARMYARD,
    "forest": SemanticKind.FOREST,
    "grass": SemanticKind.GRASS,
    "greenfield": SemanticKind.GRASS,
    "industrial": SemanticKind.INDUSTRIAL,
    "meadow": SemanticKind.MEADOW,
    "military": SemanticKind.GENERIC_LANDUSE,
    "orchard": SemanticKind.ORCHARD,
    "recreation_ground": SemanticKind.PARK,
    "residential": SemanticKind.RESIDENTIAL,
    "retail": SemanticKind.RETAIL,
    "village_green": SemanticKind.GRASS,
    "vineyard": SemanticKind.ORCHARD,
}
_LEISURE_SEMANTIC = {
    "garden": SemanticKind.GARDEN,
    "golf_course": SemanticKind.GRASS,
    "nature_reserve": SemanticKind.FOREST,
    "park": SemanticKind.PARK,
    "pitch": SemanticKind.GRASS,
    "playground": SemanticKind.PARK,
}
_NATURAL_SEMANTIC = {
    "grassland": SemanticKind.GRASS,
    "heath": SemanticKind.SCRUB,
    "scrub": SemanticKind.SCRUB,
    "tree_row": SemanticKind.FOREST,
    "wetland": SemanticKind.WETLAND,
    "wood": SemanticKind.FOREST,
}


# Broad OSM tag groups by source layer. These intentionally stay richer than
# the current terrain layer output so later mesh-cluster and asset routing can
# dispatch from normalized tags without adding more top-level GIS layers.
LAYER_TYPE_TAGS: dict[LayerType, dict[str, set[str]]] = {
    LayerType.ROAD: {
        "kind": {"road"},
        "highway": {
            "bridleway",
            "cycleway",
            "footway",
            "living_street",
            "motorway",
            "path",
            "pedestrian",
            "primary",
            "residential",
            "secondary",
            "service",
            "steps",
            "tertiary",
            "track",
            "trunk",
            "unclassified",
        },
    },
    LayerType.WATER: {
        "kind": {"water"},
        "landuse": {"basin", "reservoir"},
        "natural": {"bay", "beach", "coastline", "water"},
        "water": {"canal", "lake", "pond", "reservoir", "river"},
        "waterway": {"canal", "ditch", "drain", "river", "stream"},
    },
    LayerType.BUILDING: {
        "kind": {"building"},
        "building": {
            "apartments",
            "commercial",
            "detached",
            "garage",
            "house",
            "industrial",
            "residential",
            "retail",
            "roof",
            "yes",
        },
    },
    LayerType.LANDUSE: {
        "kind": {"landuse", "leisure", "natural"},
        "landuse": {
            "allotments",
            "brownfield",
            "cemetery",
            "commercial",
            "farmland",
            "farmyard",
            "forest",
            "grass",
            "greenfield",
            "industrial",
            "meadow",
            "military",
            "orchard",
            "recreation_ground",
            "residential",
            "retail",
            "village_green",
            "vineyard",
        },
        "leisure": {
            "garden",
            "golf_course",
            "nature_reserve",
            "park",
            "pitch",
            "playground",
        },
        "natural": {
            "grassland",
            "heath",
            "scrub",
            "tree_row",
            "wetland",
            "wood",
        },
    },
}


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


def _tag_values(raw: object) -> set[str]:
    if raw is None:
        return set()
    return {
        part.strip().lower()
        for part in str(raw).split(";")
        if part.strip() != ""
    }


def _layer_type_of(feature: GISFeature) -> LayerType | None:
    kind = str(feature.kind).strip().lower()
    tags = {str(k).strip().lower(): v for k, v in feature.tags.items()}

    for layer in (
        LayerType.BUILDING,
        LayerType.ROAD,
        LayerType.WATER,
        LayerType.LANDUSE,
    ):
        groups = LAYER_TYPE_TAGS[layer]
        for key, values in groups.items():
            if key == "kind" and kind in values:
                return layer
            if key != "kind" and _tag_values(tags.get(key)) & values:
                return layer
    return None


def _biome_of(feature: GISFeature, cfg: PlacementConfig) -> str | None:
    tags = feature.tags
    if tags.get("landuse") in cfg.landuse_biome:
        return cfg.landuse_biome[tags["landuse"]]
    if tags.get("leisure") in cfg.leisure_biome:
        return cfg.leisure_biome[tags["leisure"]]
    if tags.get("natural") in cfg.natural_biome:
        return cfg.natural_biome[tags["natural"]]
    if _layer_type_of(feature) == LayerType.LANDUSE:
        # Generic green landuse we don't have a specific biome for.
        return "park"
    return None


def _semantic_kind_of(feature: GISFeature, cfg: PlacementConfig) -> str | None:
    tags = feature.tags
    layer_type = _layer_type_of(feature)
    if layer_type == LayerType.ROAD:
        return SemanticKind.ROAD
    if layer_type == LayerType.WATER:
        return SemanticKind.WATER
    if layer_type == LayerType.BUILDING:
        return SemanticKind.BUILDING
    landuse = tags.get("landuse")
    leisure = tags.get("leisure")
    natural = tags.get("natural")
    if landuse in _LANDUSE_SEMANTIC:
        return _LANDUSE_SEMANTIC[landuse]
    if leisure in _LEISURE_SEMANTIC:
        return _LEISURE_SEMANTIC[leisure]
    if natural in _NATURAL_SEMANTIC:
        return _NATURAL_SEMANTIC[natural]
    if layer_type == LayerType.LANDUSE:
        return SemanticKind.GENERIC_LANDUSE
    if layer_type in (LayerType.ROAD, LayerType.WATER, LayerType.BUILDING):
        return layer_type.value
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
