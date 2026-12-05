"""How OSM tags become layer types and semantic kinds: `OsmKinds`, a value
on `PlacementConfig` (`cfg.osm_kinds`) whose default, `OSM_KINDS`, is the
engine's reading of OSM. An app maps more tags, or maps them differently,
with `with_area`."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import TYPE_CHECKING

import numpy as np

from engine.location.osm_gis import GISFeature
from engine.location.placement.models import LayerType, SemanticKind

if TYPE_CHECKING:
    from engine.location.placement.config import PlacementConfig

_LANDUSE_KINDS = {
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
_LEISURE_KINDS = {
    "garden": SemanticKind.GARDEN,
    "golf_course": SemanticKind.GRASS,
    "nature_reserve": SemanticKind.FOREST,
    "park": SemanticKind.PARK,
    "pitch": SemanticKind.GRASS,
    "playground": SemanticKind.PARK,
}
_NATURAL_KINDS = {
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
_LAYER_TAGS: dict[LayerType, dict[str, set[str]]] = {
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


@dataclass(frozen=True)
class OsmKinds:
    """`layers`: a feature's layer type is the first, in BUILDING, ROAD,
    WATER, LANDUSE order, with its `kind` or a tag value in the layer's
    groups. `areas`: an area's semantic kind by the first of these tags
    (landuse, then leisure, then natural by default) whose value is
    mapped."""

    layers: Mapping[LayerType, Mapping[str, frozenset[str]]]
    areas: tuple[tuple[str, Mapping[str, str]], ...]

    def __post_init__(self) -> None:
        layers = {
            layer: MappingProxyType(
                {key: frozenset(v) for key, v in groups.items()}
            )
            for layer, groups in self.layers.items()
        }
        areas = tuple(
            (tag, MappingProxyType(dict(kinds))) for tag, kinds in self.areas
        )
        object.__setattr__(self, "layers", MappingProxyType(layers))
        object.__setattr__(self, "areas", areas)

    def layer_of(self, feature: GISFeature) -> LayerType | None:
        kind = str(feature.kind).strip().lower()
        tags = {str(k).strip().lower(): v for k, v in feature.tags.items()}
        for layer in _LAYER_ORDER:
            for key, values in self.layers.get(layer, {}).items():
                if key == "kind" and kind in values:
                    return layer
                if key != "kind" and _tag_values(tags.get(key)) & values:
                    return layer
        return None

    def kind_of(self, feature: GISFeature) -> str | None:
        layer_type = self.layer_of(feature)
        if layer_type == LayerType.ROAD:
            return SemanticKind.ROAD
        if layer_type == LayerType.WATER:
            return SemanticKind.WATER
        if layer_type == LayerType.BUILDING:
            return SemanticKind.BUILDING
        for tag, kinds in self.areas:
            value = feature.tags.get(tag)
            if value in kinds:
                return kinds[value]
        if layer_type == LayerType.LANDUSE:
            return SemanticKind.GENERIC_LANDUSE
        return None

    def with_area(self, tag: str, value: str, kind: str) -> OsmKinds:
        """These kinds with areas tagged `tag`=`value` read as `kind`, in
        the LANDUSE layer."""
        areas = [(t, dict(kinds)) for t, kinds in self.areas]
        for t, kinds in areas:
            if t == tag:
                kinds[value] = kind
                break
        else:
            areas.append((tag, {value: kind}))
        layers = {layer: dict(groups) for layer, groups in self.layers.items()}
        landuse = layers.setdefault(LayerType.LANDUSE, {})
        landuse[tag] = frozenset({*landuse.get(tag, ()), value})
        return replace(self, layers=layers, areas=tuple(areas))


_LAYER_ORDER = (
    LayerType.BUILDING,
    LayerType.ROAD,
    LayerType.WATER,
    LayerType.LANDUSE,
)

OSM_KINDS = OsmKinds(
    layers=_LAYER_TAGS,
    areas=(
        ("landuse", _LANDUSE_KINDS),
        ("leisure", _LEISURE_KINDS),
        ("natural", _NATURAL_KINDS),
    ),
)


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
