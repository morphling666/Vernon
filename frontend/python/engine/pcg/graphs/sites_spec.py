"""Site kind specs, bound from app YAML (`sites:` mapping, one entry per kind).

The order of kinds in the YAML is their footprint priority: when sites of
two kinds would overlap, the earlier kind keeps its site.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any

import yaml

from engine.pcg.tags import TagQuery

SCORERS = (
    "tag_strength",
    "walk_access",
    "cell_center",
    "clearance",
    "urbanity",
)
# Carriageway half-widths above this are treated as this when offsetting an
# anchor, which bounds how far an anchor can leave its cell.
MAX_HALF_WIDTH_M = 20.0
# Building clearance at which the `clearance` scorer saturates.
CLEARANCE_FULL_M = 20.0


class SiteSpecError(ValueError):
    pass


def _strict(data: Any, allowed: set[str], where: str) -> Mapping[str, Any]:
    if not isinstance(data, Mapping):
        raise SiteSpecError(f"{where}: expected a mapping")
    unknown = sorted(set(data) - allowed)
    if unknown:
        raise SiteSpecError(f"{where}: unknown keys {unknown}")
    return data


def _positive(value: Any, where: str) -> float:
    value = float(value)
    if not value > 0.0:
        raise SiteSpecError(f"{where} must be positive")
    return value


@dataclass(frozen=True)
class DensityLevel:
    """Cells of `cell_m`; a coarser cell subdivides into this level while its
    mean field value exceeds `threshold` (ignored on the first level)."""

    cell_m: float
    min_spacing_m: float
    threshold: float = 0.0


@dataclass(frozen=True)
class DensitySpec:
    levels: tuple[DensityLevel, ...]
    field: str = "urbanity"
    min_urbanity: float = 0.0

    def __post_init__(self) -> None:
        if not self.levels:
            raise SiteSpecError("density needs at least one level")
        sizes = [lvl.cell_m for lvl in self.levels]
        if any(b >= a for a, b in zip(sizes, sizes[1:], strict=False)):
            raise SiteSpecError("density levels must go from coarse to fine")

    @property
    def max_spacing_m(self) -> float:
        return max(lvl.min_spacing_m for lvl in self.levels)


@dataclass(frozen=True)
class PoiRule:
    query: TagQuery
    strength: float = 1.0


@dataclass(frozen=True)
class SyntheticRule:
    """`samples_per_side`^2 jittered candidates per cell (then anchored)."""

    samples_per_side: int = 4

    def __post_init__(self) -> None:
        n = self.samples_per_side
        if n < 1 or n & (n - 1):
            raise SiteSpecError("samples_per_side must be a power of two")


@dataclass(frozen=True)
class FrontageSpec:
    """Anchors sit `gap_m` outside the carriageway of the nearest walkable
    edge, at most `max_snap_m` from the candidate."""

    gap_m: float = 1.5
    max_snap_m: float = 60.0


@dataclass(frozen=True)
class SiteSpec:
    kind: str
    footprint_radius_m: float
    density: DensitySpec
    poi_rules: tuple[PoiRule, ...] = ()
    synthetic: SyntheticRule | None = None
    scorers: Mapping[str, float] = field(default_factory=dict)
    synthetic_penalty: float = 0.5
    clearance_m: float = 2.0
    walk_radius_m: float = 150.0
    refill_depth: int = 16
    frontage: FrontageSpec = field(default_factory=FrontageSpec)
    # Opaque to the engine; handed to the app realizer with each site.
    footprint_label: str = ""
    realizer: str = ""
    params: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        unknown = sorted(set(self.scorers) - set(SCORERS))
        if unknown:
            raise SiteSpecError(f"{self.kind}: unknown scorers {unknown}")
        if not self.poi_rules and self.synthetic is None:
            raise SiteSpecError(f"{self.kind}: no candidate rules")
        if self.refill_depth < 1:
            raise SiteSpecError(f"{self.kind}: refill_depth must be >= 1")
        # Same-kind footprints never overlap only if spacing covers them.
        spacing = min(lvl.min_spacing_m for lvl in self.density.levels)
        if spacing < 2.0 * self.footprint_radius_m:
            raise SiteSpecError(
                f"{self.kind}: min_spacing_m must be >= 2 * footprint_radius_m"
            )
        object.__setattr__(
            self,
            "scorers",
            MappingProxyType(dict(sorted(self.scorers.items()))),
        )
        object.__setattr__(self, "params", MappingProxyType(dict(self.params)))

    @property
    def anchor_offset_m(self) -> float:
        """Upper bound on how far a candidate's anchor leaves its cell."""
        return (
            self.frontage.max_snap_m
            + MAX_HALF_WIDTH_M
            + self.footprint_radius_m
            + self.frontage.gap_m
        )

    @property
    def context_margin_m(self) -> float:
        """Context margin keeping every round-1 lookup inside loaded data:
        footprint and walk-access queries reach past the anchor."""
        r = self.footprint_radius_m
        lookup = max(
            r + self.clearance_m + CLEARANCE_FULL_M, self.walk_radius_m
        )
        return self.anchor_offset_m + lookup


@dataclass(frozen=True)
class SitesSpec:
    """All site kinds of a world, in footprint priority order."""

    sites: tuple[SiteSpec, ...]
    max_move_m: float = 100.0

    def __post_init__(self) -> None:
        kinds = [s.kind for s in self.sites]
        if not kinds:
            raise SiteSpecError("sites spec needs at least one kind")
        if len(set(kinds)) != len(kinds):
            raise SiteSpecError(f"duplicate site kinds in {kinds}")
        if not self.max_move_m >= 0.0:
            raise SiteSpecError("max_move_m must be >= 0")

    def by_kind(self, kind: str) -> SiteSpec:
        for spec in self.sites:
            if spec.kind == kind:
                return spec
        raise KeyError(kind)

    @property
    def context_margin_m(self) -> float:
        return max(s.context_margin_m for s in self.sites)


def _density(data: Any, where: str) -> DensitySpec:
    data = _strict(data, {"field", "levels", "min_urbanity"}, where)
    levels = []
    for i, raw in enumerate(data.get("levels") or ()):
        lvl = _strict(
            raw,
            {"cell_m", "min_spacing_m", "threshold"},
            f"{where}.levels[{i}]",
        )
        levels.append(
            DensityLevel(
                cell_m=_positive(lvl["cell_m"], f"{where}.levels[{i}].cell_m"),
                min_spacing_m=_positive(
                    lvl["min_spacing_m"], f"{where}.levels[{i}].min_spacing_m"
                ),
                threshold=float(lvl.get("threshold", 0.0)),
            )
        )
    return DensitySpec(
        levels=tuple(levels),
        field=str(data.get("field", "urbanity")),
        min_urbanity=float(data.get("min_urbanity", 0.0)),
    )


def parse_site_spec(kind: str, data: Any) -> SiteSpec:
    where = f"sites.{kind}"
    data = _strict(
        data,
        {
            "footprint_label",
            "footprint_radius_m",
            "realizer",
            "density",
            "candidates",
            "scorers",
            "synthetic_penalty",
            "clearance_m",
            "walk_radius_m",
            "refill_depth",
            "frontage",
            "params",
        },
        where,
    )
    missing = sorted({"footprint_radius_m", "density"} - set(data))
    if missing:
        raise SiteSpecError(f"{where}: missing {missing}")
    poi_rules: list[PoiRule] = []
    synthetic = None
    for i, raw in enumerate(data.get("candidates") or ()):
        item = _strict(
            raw, {"poi", "strength", "synthetic"}, f"{where}.candidates[{i}]"
        )
        if ("poi" in item) == ("synthetic" in item):
            raise SiteSpecError(
                f"{where}.candidates[{i}]: exactly one of poi / synthetic"
            )
        if "poi" in item:
            poi_rules.append(
                PoiRule(
                    TagQuery.of(item["poi"]), float(item.get("strength", 1.0))
                )
            )
        else:
            if synthetic is not None:
                raise SiteSpecError(f"{where}: more than one synthetic rule")
            syn = _strict(
                item["synthetic"] or {},
                {"samples_per_side"},
                f"{where}.synthetic",
            )
            synthetic = SyntheticRule(int(syn.get("samples_per_side", 4)))
    frontage = _strict(
        data.get("frontage") or {}, {"gap_m", "max_snap_m"}, f"{where}.frontage"
    )
    return SiteSpec(
        kind=kind,
        footprint_radius_m=_positive(
            data["footprint_radius_m"], f"{where}.footprint_radius_m"
        ),
        density=_density(data["density"], f"{where}.density"),
        poi_rules=tuple(poi_rules),
        synthetic=synthetic,
        scorers={
            str(k): float(v) for k, v in (data.get("scorers") or {}).items()
        },
        synthetic_penalty=float(data.get("synthetic_penalty", 0.5)),
        clearance_m=float(data.get("clearance_m", 2.0)),
        walk_radius_m=_positive(
            data.get("walk_radius_m", 150.0), f"{where}.walk_radius_m"
        ),
        refill_depth=int(data.get("refill_depth", 16)),
        frontage=FrontageSpec(
            gap_m=float(frontage.get("gap_m", 1.5)),
            max_snap_m=_positive(
                frontage.get("max_snap_m", 60.0), f"{where}.max_snap_m"
            ),
        ),
        footprint_label=str(data.get("footprint_label", "")),
        realizer=str(data.get("realizer", "")),
        params=dict(data.get("params") or {}),
    )


def parse_site_specs(data: Any) -> SitesSpec:
    data = _strict(data, {"sites", "max_move_m"}, "site spec file")
    sites = data.get("sites") or {}
    if not isinstance(sites, Mapping) or not sites:
        raise SiteSpecError("site spec file: `sites` must be a mapping")
    return SitesSpec(
        sites=tuple(parse_site_spec(str(k), v) for k, v in sites.items()),
        max_move_m=float(data.get("max_move_m", 100.0)),
    )


def load_site_specs(path: str | Path) -> SitesSpec:
    with Path(path).open(encoding="utf-8") as handle:
        return parse_site_specs(yaml.safe_load(handle))
