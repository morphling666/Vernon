"""Lazily built built-in rule tables.

App policies are not registered here: they ride on `PlacementConfig`
(`add_region_policy` / `add_boundary_policy`), so they apply only to the
placements that pass that config and never leak across a process.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from engine.location.rules.boundry_rule import BoundaryRule
    from engine.location.rules.region_rule import RegionRule
    from engine.location.rules.transition_rule import TransitionRule

_transition_rules: dict[frozenset[str], "TransitionRule"] | None = None
_boundary_rules: dict[str, "BoundaryRule"] | None = None
_region_rules: dict[str, "RegionRule"] | None = None


def get_transition_rules() -> dict[frozenset[str], "TransitionRule"]:
    global _transition_rules
    if _transition_rules is None:
        from engine.location.rules.transition_rule import build_transition_rules

        _transition_rules = build_transition_rules()
    return _transition_rules


def get_boundary_rules() -> dict[str, "BoundaryRule"]:
    global _boundary_rules
    if _boundary_rules is None:
        from engine.location.rules.boundry_rule import build_boundary_rules

        _boundary_rules = build_boundary_rules()
    return _boundary_rules


def get_region_rules() -> dict[str, "RegionRule"]:
    global _region_rules
    if _region_rules is None:
        from engine.location.rules.region_rule import build_region_rules

        _region_rules = build_region_rules()
    return _region_rules
