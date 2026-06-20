from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field, fields

from engine.location.placement.models import (
    _REGION_LAYER_KIND,
    _REGION_LAYER_LABEL,
    MeshType,
)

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
    "wetland": "scrub",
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
        label=MeshType.TREE.value,
        category=MeshType.TREE.value,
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
        label=MeshType.PLANT.value,
        category=MeshType.PLANT.value,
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
    waterway_half_width: float = 3.0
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
# Lookup maps whose values are strings / ints (the rest are floats).
_STR_MAP_FIELDS = {
    "landuse_biome",
    "leisure_biome",
    "natural_biome",
    "region_layer_label",
}
_INT_MAP_FIELDS = {"region_layer_kind"}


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
