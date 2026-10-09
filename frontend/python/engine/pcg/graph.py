"""Graph registry, capability fallbacks and graph hashing.

A graph is a versioned Python function `(ctx, spec) -> output` composed from
engine operators. Its hash covers everything that can change its output
except the code itself; code changes that alter golden output must bump
`version`.
"""

from __future__ import annotations

import dataclasses
import json
import math
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Any

from engine.pcg.feature import Capability
from engine.pcg.keys import stable_hash_hex


class GraphStage(StrEnum):
    STRUCTURE = "structure"
    DRESSING = "dressing"
    SPAWN = "spawn"


class Fallback(StrEnum):
    """Degraded behaviors a graph implements when a capability is missing."""

    SYNTHETIC_ONLY = "synthetic_only"
    ALL_WALKABLE = "all_walkable"
    NO_LANDUSE = "no_landuse"
    NO_BUILDINGS = "no_buildings"


class MissingCapabilityError(RuntimeError):
    def __init__(self, graph_id: str, missing: list[str]) -> None:
        super().__init__(
            f"graph {graph_id!r} requires {missing} and declares no fallback"
        )
        self.graph_id = graph_id
        self.missing = missing


GraphFn = Callable[[Any, Any], Any]


@dataclass(frozen=True)
class GraphDef:
    """Registered graph.

    `partition` is "world" (the world's partition LOD) or a coarser cell size
    in meters. `requires` maps each used capability to the fallback applied
    when the source lacks it; `None` means the bake must fail instead.
    """

    graph_id: str
    version: int
    stage: GraphStage
    fn: GraphFn = field(compare=False)
    partition: str | float = "world"
    requires: Mapping[Capability, Fallback | None] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.version < 1:
            raise ValueError(f"graph {self.graph_id!r}: version must be >= 1")
        if isinstance(self.partition, str):
            if self.partition != "world":
                raise ValueError(
                    f"graph {self.graph_id!r}: partition must be 'world' "
                    "or meters"
                )
        elif not (math.isfinite(self.partition) and self.partition > 0):
            raise ValueError(f"graph {self.graph_id!r}: bad partition size")
        object.__setattr__(self, "stage", GraphStage(self.stage))
        object.__setattr__(
            self,
            "requires",
            MappingProxyType(
                {
                    Capability(c): None if f is None else Fallback(f)
                    for c, f in self.requires.items()
                }
            ),
        )

    def active_fallbacks(
        self, available: Iterable[Capability]
    ) -> frozenset[Fallback]:
        available = frozenset(available)
        missing = [c for c in self.requires if c not in available]
        fatal = sorted(str(c) for c in missing if self.requires[c] is None)
        if fatal:
            raise MissingCapabilityError(self.graph_id, fatal)
        return frozenset(self.requires[c] for c in missing)

    def hash(
        self, spec: Any, input_hashes: Mapping[str, str] | None = None
    ) -> str:
        """`v{version}:{hex}` over spec parameters and input file hashes.

        `input_hashes` carries hashes of graph input files such as overrides
        and aliases, keyed by role.
        """
        payload = {
            "graph_id": self.graph_id,
            "version": self.version,
            "stage": str(self.stage),
            "partition": self.partition,
            "requires": {
                str(c): None if f is None else str(f)
                for c, f in sorted(self.requires.items())
            },
            "spec": to_json_data(spec),
            "inputs": dict(sorted((input_hashes or {}).items())),
        }
        return f"v{self.version}:{stable_hash_hex(canonical_json(payload))}"


def to_json_data(value: Any) -> Any:
    """Normalize specs (dataclasses, mappings, enums, tuples) to JSON data."""
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {
            f.name: to_json_data(getattr(value, f.name))
            for f in dataclasses.fields(value)
        }
    if isinstance(value, StrEnum):
        return str(value)
    if isinstance(value, Mapping):
        return {str(k): to_json_data(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_json_data(v) for v in value]
    if isinstance(value, (frozenset, set)):
        return sorted(to_json_data(v) for v in value)
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("graph parameters must be finite")
        return value
    raise TypeError(f"not JSON graph data: {type(value).__name__}")


def canonical_json(value: Any) -> str:
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"), allow_nan=False
    )


class GraphRegistry:
    def __init__(self) -> None:
        self._graphs: dict[str, GraphDef] = {}

    def register(self, graph: GraphDef) -> None:
        if graph.graph_id in self._graphs:
            raise ValueError(f"graph {graph.graph_id!r} already registered")
        self._graphs[graph.graph_id] = graph

    def get(self, graph_id: str) -> GraphDef:
        try:
            return self._graphs[graph_id]
        except KeyError:
            raise KeyError(
                f"unknown graph {graph_id!r}; registered: {self.ids()}"
            ) from None

    def __contains__(self, graph_id: object) -> bool:
        return graph_id in self._graphs

    def ids(self) -> list[str]:
        return sorted(self._graphs)


DEFAULT_REGISTRY = GraphRegistry()


def pcg_graph(
    graph_id: str,
    version: int,
    stage: GraphStage,
    partition: str | float = "world",
    requires: Mapping[Capability, Fallback | None] | None = None,
    registry: GraphRegistry = DEFAULT_REGISTRY,
) -> Callable[[GraphFn], GraphFn]:
    def decorate(fn: GraphFn) -> GraphFn:
        registry.register(
            GraphDef(graph_id, version, stage, fn, partition, requires or {})
        )
        return fn

    return decorate
