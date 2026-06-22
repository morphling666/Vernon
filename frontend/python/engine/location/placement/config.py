from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field, fields
from pathlib import Path

from engine.location.placement.models import (
    AnchorClusterTheme,
    BoundaryBandTheme,
    OpenGapTheme,
    PlacementAsset,
    PlacementThemeLibrary,
)

_CONFIG_DIR = Path(__file__).resolve().parent.parent / "configs"
_DEFAULT_GLOBAL_PATH = _CONFIG_DIR / "placement.yaml"
_DEFAULT_ASSET_PATH = _CONFIG_DIR / "placement_assets.yaml"
_DEFAULT_THEME_PATH = _CONFIG_DIR / "placement_themes.yaml"


def _load_default_yaml() -> dict:
    import yaml

    with open(_DEFAULT_GLOBAL_PATH, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError("placement config: default placement.yaml is invalid")
    return data


def _default_map(key: str) -> dict:
    value = _load_default_yaml().get(key, {})
    if not isinstance(value, dict):
        raise ValueError(f"placement config: default {key!r} must be a map")
    return dict(value)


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
        default_factory=lambda: _default_map("landuse_biome")
    )
    leisure_biome: dict[str, str] = field(
        default_factory=lambda: _default_map("leisure_biome")
    )
    natural_biome: dict[str, str] = field(
        default_factory=lambda: _default_map("natural_biome")
    )
    # Region class -> engine terrain layer label / TerrainLayerKind ordinal.
    region_layer_label: dict[str, str] = field(
        default_factory=lambda: _default_map("region_layer_label")
    )
    region_layer_kind: dict[str, int] = field(
        default_factory=lambda: _default_map("region_layer_kind")
    )
    theme_library: PlacementThemeLibrary = field(
        default_factory=lambda: _load_theme_library()
    )

    @classmethod
    def load(
        cls,
        globals_path: str | None = None,
        elements_path: str | None = None,
        asset_path: str | None = None,
        theme_path: str | None = None,
    ) -> PlacementConfig:
        """Build a config from globals, element tables, and theme recipes.

        All arguments are optional; omitted sources keep their defaults.
        Raises `ValueError` on any malformed value (strict validation).
        """
        cfg = cls()
        if globals_path is not None:
            _apply_globals_yaml(cfg, globals_path)
        if elements_path is not None:
            cfg.items, cfg.vegetation, cfg.biomes = _load_elements_csv(
                elements_path
            )
        if asset_path is not None or theme_path is not None:
            cfg.theme_library = _load_theme_library(
                asset_path=asset_path,
                theme_path=theme_path,
                base=cfg.theme_library,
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


def _load_yaml_file(path: Path | str) -> dict:
    import yaml

    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if data is None:
        return {}
    if not isinstance(data, dict):
        _cfg_error(f"{path}: YAML root must be a mapping")
    return data


def _as_string_list(label: str, raw) -> tuple[str, ...]:
    if raw is None:
        return ()
    if not isinstance(raw, list):
        _cfg_error(f"{label} must be a list of asset ids")
    values: list[str] = []
    for item in raw:
        if not isinstance(item, str) or item == "":
            _cfg_error(f"{label} entries must be non-empty strings")
        values.append(item)
    return tuple(values)


def _as_number(label: str, raw) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        _cfg_error(f"{label} must be a number")
    return float(raw)


def _as_positive_number(label: str, raw) -> float:
    value = _as_number(label, raw)
    if value <= 0.0:
        _cfg_error(f"{label} must be > 0")
    return value


def _as_range(label: str, raw) -> tuple[float, float]:
    if (
        not isinstance(raw, list)
        or len(raw) != 2
        or any(isinstance(item, bool) for item in raw)
        or not all(isinstance(item, (int, float)) for item in raw)
    ):
        _cfg_error(f"{label} must be [min, max]")
    lo = float(raw[0])
    hi = float(raw[1])
    if lo <= 0.0 or hi <= 0.0:
        _cfg_error(f"{label} values must be > 0")
    if lo > hi:
        _cfg_error(f"{label} min ({lo}) > max ({hi})")
    return (lo, hi)


def _overlay_assets(
    assets: dict[str, PlacementAsset], path: Path | str
) -> dict[str, PlacementAsset]:
    data = _load_yaml_file(path)
    raw_assets = data.get("assets", {})
    if not isinstance(raw_assets, dict):
        _cfg_error("'assets' must be a mapping")
    out = dict(assets)
    for asset_id, raw in raw_assets.items():
        if not isinstance(asset_id, str) or asset_id == "":
            _cfg_error("asset ids must be non-empty strings")
        if raw is None:
            raw = {}
        if not isinstance(raw, dict):
            _cfg_error(f"asset {asset_id!r} must be a mapping")
        out[asset_id] = PlacementAsset(
            asset_id=asset_id,
            scale_range=_as_range(
                f"asset {asset_id!r} scale_range",
                raw.get("scale_range", [0.55, 0.95]),
            ),
            footprint=str(raw.get("footprint", "none")),
        )
    return out


def _parse_anchor_theme(
    theme_id: str,
    raw: dict,
    scenic_labels: tuple[str, ...],
    default_spawn_field_mode: str,
) -> AnchorClusterTheme:
    if not isinstance(raw, dict):
        _cfg_error(f"theme {theme_id!r} must be a mapping")
    spawn_field_mode = str(
        raw.get("spawn_field_mode", default_spawn_field_mode)
    )
    if spawn_field_mode not in {"theme", "biome"}:
        _cfg_error(
            f"theme {theme_id!r} spawn_field_mode must be 'theme' or 'biome'"
        )
    return AnchorClusterTheme(
        theme_id=theme_id,
        output=str(raw.get("output", "static")),
        focal_labels=_as_string_list(
            f"theme {theme_id!r} focal_labels", raw.get("focal_labels")
        ),
        support_labels=_as_string_list(
            f"theme {theme_id!r} support_labels", raw.get("support_labels")
        ),
        signature_labels=_as_string_list(
            f"theme {theme_id!r} signature_labels",
            raw.get("signature_labels"),
        ),
        field_labels=_as_string_list(
            f"theme {theme_id!r} field_labels", raw.get("field_labels", [])
        ),
        companion_labels=_as_string_list(
            f"theme {theme_id!r} companion_labels",
            raw.get("companion_labels", []),
        ),
        scenic_labels=_as_string_list(
            f"theme {theme_id!r} scenic_labels",
            raw.get("scenic_labels", list(scenic_labels)),
        ),
        anchor_radius_range=_as_range(
            f"theme {theme_id!r} anchor_radius_range",
            raw.get("anchor_radius_range", [8.0, 16.0]),
        ),
        support_radius_range=_as_range(
            f"theme {theme_id!r} support_radius_range",
            raw.get("support_radius_range", [4.0, 11.0]),
        ),
        spawn_field_mode=spawn_field_mode,
    )


def _parse_boundary_theme(region_kind: str, raw: dict) -> BoundaryBandTheme:
    if not isinstance(raw, dict):
        _cfg_error(f"boundary theme {region_kind!r} must be a mapping")
    max_count = raw.get("max_count", 48)
    if isinstance(max_count, bool) or not isinstance(max_count, int):
        _cfg_error(f"boundary theme {region_kind!r} max_count must be int")
    if max_count <= 0:
        _cfg_error(f"boundary theme {region_kind!r} max_count must be > 0")
    return BoundaryBandTheme(
        region_kind=region_kind,
        mesh_labels=_as_string_list(
            f"boundary theme {region_kind!r} mesh_labels",
            raw.get("mesh_labels", []),
        ),
        field_labels=_as_string_list(
            f"boundary theme {region_kind!r} field_labels",
            raw.get("field_labels", []),
        ),
        baked_field_labels=_as_string_list(
            f"boundary theme {region_kind!r} baked_field_labels",
            raw.get("baked_field_labels", []),
        ),
        radius=_as_positive_number(
            f"boundary theme {region_kind!r} radius",
            raw.get("radius", 6.0),
        ),
        density=_as_positive_number(
            f"boundary theme {region_kind!r} density",
            raw.get("density", 0.08),
        ),
        min_spacing=_as_positive_number(
            f"boundary theme {region_kind!r} min_spacing",
            raw.get("min_spacing", 0.75),
        ),
        max_count=max_count,
        mesh_scale=_as_positive_number(
            f"boundary theme {region_kind!r} mesh_scale",
            raw.get("mesh_scale", 0.85),
        ),
    )


def _as_int_value(label: str, raw) -> int:
    if isinstance(raw, bool) or not isinstance(raw, int):
        _cfg_error(f"{label} must be an integer")
    return raw


def _parse_open_gap_theme(region_kind: str, raw: dict) -> OpenGapTheme:
    if not isinstance(raw, dict):
        _cfg_error(f"open gap theme {region_kind!r} must be a mapping")
    kind_a = raw.get("kind_a")
    kind_b = raw.get("kind_b")
    if not isinstance(kind_a, str) or kind_a == "":
        _cfg_error(f"open gap theme {region_kind!r} requires kind_a")
    if not isinstance(kind_b, str) or kind_b == "":
        _cfg_error(f"open gap theme {region_kind!r} requires kind_b")
    return OpenGapTheme(
        region_kind=region_kind,
        kind_a=kind_a,
        kind_b=kind_b,
        mesh_labels=_as_string_list(
            f"open gap theme {region_kind!r} mesh_labels",
            raw.get("mesh_labels", []),
        ),
        field_labels=_as_string_list(
            f"open gap theme {region_kind!r} field_labels",
            raw.get("field_labels", []),
        ),
        mesh_salt=_as_int_value(
            f"open gap theme {region_kind!r} mesh_salt",
            raw.get("mesh_salt"),
        ),
        field_salt=_as_int_value(
            f"open gap theme {region_kind!r} field_salt",
            raw.get("field_salt"),
        ),
        radius=_as_positive_number(
            f"open gap theme {region_kind!r} radius",
            raw.get("radius", 8.0),
        ),
        density=_as_positive_number(
            f"open gap theme {region_kind!r} density",
            raw.get("density", 0.09),
        ),
        min_spacing=_as_positive_number(
            f"open gap theme {region_kind!r} min_spacing",
            raw.get("min_spacing", 0.7),
        ),
    )


def _overlay_theme_file(
    library: PlacementThemeLibrary, path: Path | str
) -> PlacementThemeLibrary:
    data = _load_yaml_file(path)
    scenic_labels = _as_string_list(
        "scenic_labels", data.get("scenic_labels", [])
    )
    default_spawn_field_mode = str(
        data.get("default_spawn_field_mode", "theme")
    )
    if default_spawn_field_mode not in {"theme", "biome"}:
        _cfg_error("default_spawn_field_mode must be 'theme' or 'biome'")
    anchor_themes = dict(library.anchor_themes)
    for theme_id, raw in data.get("themes", {}).items():
        if not isinstance(theme_id, str) or theme_id == "":
            _cfg_error("theme ids must be non-empty strings")
        anchor_themes[theme_id] = _parse_anchor_theme(
            theme_id, raw, scenic_labels, default_spawn_field_mode
        )

    region_theme_pools = dict(library.region_theme_pools)
    for kind, raw in data.get("region_theme_pools", {}).items():
        if not isinstance(kind, str) or kind == "":
            _cfg_error("region_theme_pools keys must be non-empty strings")
        region_theme_pools[kind] = _as_string_list(
            f"region_theme_pools {kind!r}", raw
        )

    boundary_themes = dict(library.boundary_themes)
    for region_kind, raw in data.get("boundary_themes", {}).items():
        if not isinstance(region_kind, str) or region_kind == "":
            _cfg_error("boundary theme ids must be non-empty strings")
        boundary_themes[region_kind] = _parse_boundary_theme(region_kind, raw)

    open_gap_themes = dict(library.open_gap_themes)
    for region_kind, raw in data.get("open_gap_themes", {}).items():
        if not isinstance(region_kind, str) or region_kind == "":
            _cfg_error("open gap theme ids must be non-empty strings")
        open_gap_themes[region_kind] = _parse_open_gap_theme(region_kind, raw)

    return PlacementThemeLibrary(
        assets=library.assets,
        anchor_themes=anchor_themes,
        region_theme_pools=region_theme_pools,
        boundary_themes=boundary_themes,
        open_gap_themes=open_gap_themes,
    )


def _validate_theme_library(library: PlacementThemeLibrary) -> None:
    asset_ids = set(library.assets)

    def check_assets(owner: str, labels: tuple[str, ...]) -> None:
        for label in labels:
            if label not in asset_ids:
                _cfg_error(f"{owner} references unknown asset {label!r}")

    for theme_id, theme in library.anchor_themes.items():
        if not theme.focal_labels:
            _cfg_error(f"theme {theme_id!r} requires at least one focal label")
        if not theme.support_labels:
            _cfg_error(f"theme {theme_id!r} requires support_labels")
        if not theme.signature_labels:
            _cfg_error(f"theme {theme_id!r} requires signature_labels")
        check_assets(f"theme {theme_id!r}", theme.focal_labels)
        check_assets(f"theme {theme_id!r}", theme.support_labels)
        check_assets(f"theme {theme_id!r}", theme.signature_labels)
        check_assets(f"theme {theme_id!r}", theme.field_labels)
        check_assets(f"theme {theme_id!r}", theme.companion_labels)
        check_assets(f"theme {theme_id!r}", theme.scenic_labels)

    for kind, pool in library.region_theme_pools.items():
        if not pool:
            _cfg_error(f"region_theme_pools {kind!r} must not be empty")
        for theme_id in pool:
            if theme_id not in library.anchor_themes:
                _cfg_error(
                    f"region_theme_pools {kind!r} references unknown "
                    f"theme {theme_id!r}"
                )

    for region_kind, theme in library.boundary_themes.items():
        if not theme.field_labels:
            _cfg_error(f"boundary theme {region_kind!r} requires field_labels")
        check_assets(f"boundary theme {region_kind!r}", theme.mesh_labels)
        check_assets(f"boundary theme {region_kind!r}", theme.field_labels)
        check_assets(
            f"boundary theme {region_kind!r}", theme.baked_field_labels
        )

    for region_kind, theme in library.open_gap_themes.items():
        if not theme.mesh_labels:
            _cfg_error(f"open gap theme {region_kind!r} requires mesh_labels")
        if not theme.field_labels:
            _cfg_error(f"open gap theme {region_kind!r} requires field_labels")
        check_assets(f"open gap theme {region_kind!r}", theme.mesh_labels)
        check_assets(f"open gap theme {region_kind!r}", theme.field_labels)


def _load_theme_library(
    asset_path: str | None = None,
    theme_path: str | None = None,
    base: PlacementThemeLibrary | None = None,
) -> PlacementThemeLibrary:
    library = base or PlacementThemeLibrary()
    asset_files = []
    theme_files = []
    if base is None:
        asset_files.append(_DEFAULT_ASSET_PATH)
        theme_files.append(_DEFAULT_THEME_PATH)
    if asset_path is not None:
        asset_files.append(Path(asset_path))
    if theme_path is not None:
        theme_files.append(Path(theme_path))

    assets = dict(library.assets)
    for path in asset_files:
        assets = _overlay_assets(assets, path)
    library = PlacementThemeLibrary(
        assets=assets,
        anchor_themes=library.anchor_themes,
        region_theme_pools=library.region_theme_pools,
        boundary_themes=library.boundary_themes,
        open_gap_themes=library.open_gap_themes,
    )
    for path in theme_files:
        library = _overlay_theme_file(library, path)
    _validate_theme_library(library)
    return library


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


# YAML keys that are not overridable through the globals file.
_ELEMENT_FIELD_NAMES = {"items", "vegetation", "biomes", "theme_library"}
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
