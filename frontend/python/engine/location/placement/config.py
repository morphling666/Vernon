from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import TYPE_CHECKING

from engine.location.placement.models import (
    FOOTPRINT_SPECS,
    AnchorClusterTheme,
    BoundaryBandTheme,
    MeshFootprintSpec,
    OpenGapTheme,
    PlacementAsset,
    PlacementThemeLibrary,
)
from engine.location.placement.osm_semantics import OSM_KINDS, OsmKinds
from engine.location.placement.registries import RuleSet, builtin_rules

if TYPE_CHECKING:
    from engine.location.placement.policies import PlacementPolicy

PolicyFactory = Callable[[], "PlacementPolicy"]
ContentPaths = str | Path | Sequence[str | Path] | None

_CONFIG_DIR = Path(__file__).resolve().parent.parent / "configs"
_DEFAULT_GLOBAL_PATH = _CONFIG_DIR / "placement.yaml"
_DEFAULT_MAX_REGION_MESHES = 2_500
_DEFAULT_MAX_FILL_MESHES = 1_500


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
class PlacementConfig:
    """Designer + engine tuning for procedural placement.

    The config is authored in YAML source files and merged by `load`:

    * **YAML** holds the global scatter tuning scalars, the lookup
      maps (terrain-layer routing, ...). It is the
      programmer/designer-facing "balance file".
    * **YAML theme files** hold baked placement assets and placement recipes.
    """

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
    # Experimental dual-grid style pass that softens material weights across
    # direct semantic cell boundaries without changing hard road/water masks.
    experimental_dual_grid_layer_weights: bool = False
    dual_grid_layer_blend_strength: float = 0.22
    # Cap for meshes generated from semantic regions and their boundaries.
    max_region_meshes: int = _DEFAULT_MAX_REGION_MESHES
    # Cap for generic open-area fill meshes outside semantic regions.
    max_fill_meshes: int = _DEFAULT_MAX_FILL_MESHES

    # --- Building placement ----------------------------------------------
    building_min_footprint_m2: float = 20.0
    max_buildings: int = 5_000
    # Cap for houses grown along residential streets OSM traces none on;
    # outside the region mesh budget, which they would otherwise use up.
    max_infill_houses: int = 600
    # Whether highways grow road sites (roads.py), outside every budget, or
    # are only painted.
    road_meshes: bool = True

    # Region class -> engine terrain layer label / TerrainLayerKind ordinal.
    region_layer_label: dict[str, str] = field(
        default_factory=lambda: _default_map("region_layer_label")
    )
    region_layer_kind: dict[str, int] = field(
        default_factory=lambda: _default_map("region_layer_kind")
    )
    # App content: the assets placement may place and the theme recipes that
    # place them. Empty unless loaded (`load(asset_path=, theme_path=)`).
    theme_library: PlacementThemeLibrary = field(
        default_factory=PlacementThemeLibrary
    )

    # Which rule places, borders and blends each semantic kind (code, not
    # YAML); registries.py's built-in OSM rules unless the app swaps some.
    rules: RuleSet = field(default_factory=builtin_rules)
    # Which OSM tags make which layer types and semantic kinds (code, not
    # YAML); osm_semantics.py's reading of OSM unless the app maps its own.
    osm_kinds: OsmKinds = field(default_factory=lambda: OSM_KINDS)
    # An asset's footprint category -> the footprint placement claims for
    # it at scale 1 (code, not YAML); unknown categories claim "none"'s.
    footprint_specs: dict[str, MeshFootprintSpec] = field(
        default_factory=lambda: dict(FOOTPRINT_SPECS)
    )

    # --- App policies (code, not YAML) ------------------------------------
    # SemanticKind value -> policy factories run after the kind's own rule
    # policies. A factory is called once per placed region.
    region_policies: dict[str, tuple[PolicyFactory, ...]] = field(
        default_factory=dict
    )
    boundary_policies: dict[str, tuple[PolicyFactory, ...]] = field(
        default_factory=dict
    )

    def add_region_policy(self, factory: PolicyFactory, *kinds: object) -> None:
        _add_policy(self.region_policies, factory, kinds)

    def add_boundary_policy(
        self, factory: PolicyFactory, *kinds: object
    ) -> None:
        _add_policy(self.boundary_policies, factory, kinds)

    def build_region_policies(self, kind: object) -> list[PlacementPolicy]:
        return _build_policies(self.region_policies, kind)

    def build_boundary_policies(self, kind: object) -> list[PlacementPolicy]:
        return _build_policies(self.boundary_policies, kind)

    @classmethod
    def load(
        cls,
        globals_path: str | None = None,
        asset_path: ContentPaths = None,
        theme_path: ContentPaths = None,
    ) -> PlacementConfig:
        """Build a config from globals, asset tables, and theme recipes.

        The engine ships no assets or themes: they are app content, and each
        asset or theme file (or list of them, later files overriding earlier
        ones) adds to an empty library. Omitted globals keep their defaults.
        Raises `ValueError` on any malformed value (strict validation).
        """
        cfg = cls()
        if globals_path is not None:
            _apply_globals_yaml(cfg, globals_path)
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


def _kind_key(kind: object) -> str:
    return str(getattr(kind, "value", kind))


def _add_policy(
    storage: dict[str, tuple[PolicyFactory, ...]],
    factory: PolicyFactory,
    kinds: tuple[object, ...],
) -> None:
    if not kinds:
        raise ValueError("at least one semantic kind is required")
    for kind in kinds:
        key = _kind_key(kind)
        storage[key] = (*storage.get(key, ()), factory)


def _build_policies(
    storage: dict[str, tuple[PolicyFactory, ...]], kind: object
) -> list[PlacementPolicy]:
    policies = [factory() for factory in storage.get(_kind_key(kind), ())]
    for policy in policies:
        if not hasattr(policy, "apply"):
            raise TypeError("policy factory must return a policy")
    return policies


# ---------------------------------------------------------------------------
# Config loading. Strict: any malformed value raises ValueError so a typo in a
# designer file fails the bake loudly instead of silently changing the world.
# ---------------------------------------------------------------------------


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
) -> AnchorClusterTheme:
    if not isinstance(raw, dict):
        _cfg_error(f"theme {theme_id!r} must be a mapping")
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
    anchor_themes = dict(library.anchor_themes)
    for theme_id, raw in data.get("themes", {}).items():
        if not isinstance(theme_id, str) or theme_id == "":
            _cfg_error("theme ids must be non-empty strings")
        anchor_themes[theme_id] = _parse_anchor_theme(
            theme_id, raw, scenic_labels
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


def _paths(raw: ContentPaths) -> list[Path]:
    if raw is None:
        return []
    if isinstance(raw, (str, Path)):
        return [Path(raw)]
    return [Path(path) for path in raw]


def _load_theme_library(
    asset_path: ContentPaths = None,
    theme_path: ContentPaths = None,
    base: PlacementThemeLibrary | None = None,
) -> PlacementThemeLibrary:
    library = base or PlacementThemeLibrary()
    theme_files = _paths(theme_path)
    assets = dict(library.assets)
    for path in _paths(asset_path):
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


# YAML keys that are not overridable through the globals file.
_NON_GLOBAL_FIELD_NAMES = {
    "theme_library",
    "rules",
    "osm_kinds",
    "footprint_specs",
    "region_policies",
    "boundary_policies",
}
# Lookup maps whose values are strings / ints (the rest are floats).
_STR_MAP_FIELDS = {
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
        if key in _NON_GLOBAL_FIELD_NAMES:
            _cfg_error(f"{key!r} is not a YAML global")
        setattr(cfg, key, _coerce_global(key, value, getattr(cfg, key)))
