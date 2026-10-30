"""The OSM placement rule tables: which rule places, borders and blends each
semantic kind.

A `RuleSet` is a value on `PlacementConfig` (`cfg.rules`), so an app swaps a
rule for its own placements only, e.g.
`cfg.rules = cfg.rules.with_region(SemanticKind.PARK, MyParkRule())`. App
policies that add to a rule ride on the config too (`add_region_policy`).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from types import MappingProxyType
from typing import TYPE_CHECKING, Mapping

if TYPE_CHECKING:
    from engine.location.rules.boundry_rule import BoundaryRule
    from engine.location.rules.region_rule import RegionRule
    from engine.location.rules.transition_rule import TransitionRule


@dataclass(frozen=True)
class RuleSet:
    """Rules by `SemanticKind` value; transitions by the pair of kinds they
    blend. Rules are stateless, so sets can share them."""

    region: Mapping[str, "RegionRule"]
    boundary: Mapping[str, "BoundaryRule"]
    transition: Mapping[frozenset[str], "TransitionRule"]

    def __post_init__(self) -> None:
        for name in ("region", "boundary", "transition"):
            object.__setattr__(
                self, name, MappingProxyType(dict(getattr(self, name)))
            )

    def reach_m(self, cfg) -> float:
        """The farthest any rule paints layer weights past its regions'
        ground."""
        rules = [
            *self.region.values(),
            *self.boundary.values(),
            *self.transition.values(),
        ]
        return max((rule.reach_m(cfg) for rule in rules), default=0.0)

    def with_region(self, kind: object, rule: "RegionRule | None") -> RuleSet:
        """This set with `kind` placed by `rule`, or by no rule if None."""
        return replace(self, region=_with(self.region, _key(kind), rule))

    def with_boundary(
        self, kind: object, rule: "BoundaryRule | None"
    ) -> RuleSet:
        return replace(self, boundary=_with(self.boundary, _key(kind), rule))


def _key(kind: object) -> str:
    return str(getattr(kind, "value", kind))


def _with(table: Mapping, key, rule) -> dict:
    out = dict(table)
    if rule is None:
        out.pop(key, None)
    else:
        out[key] = rule
    return out


@lru_cache(maxsize=1)
def builtin_rules() -> RuleSet:
    """The engine's OSM rules. Built on first use: the rule modules import
    this package."""
    from engine.location.rules.boundry_rule import build_boundary_rules
    from engine.location.rules.region_rule import build_region_rules
    from engine.location.rules.transition_rule import build_transition_rules

    return RuleSet(
        region=build_region_rules(),
        boundary=build_boundary_rules(),
        transition=build_transition_rules(),
    )
