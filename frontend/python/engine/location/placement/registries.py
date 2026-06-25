from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from engine.location.placement.policies import PlacementPolicy
    from engine.location.rules.boundry_rule import BoundaryRule
    from engine.location.rules.region_rule import RegionRule
    from engine.location.rules.transition_rule import TransitionRule

PolicyFactory = Callable[[], "PlacementPolicy"]

_transition_rules: dict[frozenset[str], "TransitionRule"] | None = None
_boundary_rules: dict[str, "BoundaryRule"] | None = None
_region_rules: dict[str, "RegionRule"] | None = None
_boundary_policy_factories: dict[str, list[PolicyFactory]] = {}
_region_policy_factories: dict[str, list[PolicyFactory]] = {}


def _kind_key(kind: object) -> str:
    return str(getattr(kind, "value", kind))


def _register_policy(
    storage: dict[str, list[PolicyFactory]],
    *kinds: object,
):
    if not kinds:
        raise ValueError("at least one semantic kind is required")

    def decorator(factory: PolicyFactory) -> PolicyFactory:
        for kind in kinds:
            storage.setdefault(_kind_key(kind), []).append(factory)
        return factory

    return decorator


def _build_policies(
    storage: dict[str, list[PolicyFactory]],
    kind: object,
) -> list["PlacementPolicy"]:
    policies = [factory() for factory in storage.get(_kind_key(kind), ())]
    for policy in policies:
        if not hasattr(policy, "apply"):
            raise TypeError("registered policy factory must return a policy")
    return policies


def register_boundary_policy(*kinds: object):
    return _register_policy(_boundary_policy_factories, *kinds)


def register_region_policy(*kinds: object):
    return _register_policy(_region_policy_factories, *kinds)


def build_registered_boundary_policies(kind: object) -> list["PlacementPolicy"]:
    return _build_policies(_boundary_policy_factories, kind)


def build_registered_region_policies(kind: object) -> list["PlacementPolicy"]:
    return _build_policies(_region_policy_factories, kind)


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
