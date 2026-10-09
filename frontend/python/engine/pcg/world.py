"""World configuration: one YAML file per world, owned by the app."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from engine.pcg.domain import Domain
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.feature import FeatureSource
from engine.pcg.graph import DEFAULT_REGISTRY, GraphRegistry
from engine.pcg.sources.basic import EmptySource

_WORLD_KEYS = frozenset(
    {
        "world_id",
        "seed",
        "real_world",
        "domain",
        "partition_lod",
        "source",
        "graphs",
        "overrides",
        "aliases",
    }
)
_REQUIRED_KEYS = frozenset(
    {"world_id", "seed", "real_world", "domain", "partition_lod", "source"}
)


class WorldConfigError(ValueError):
    pass


@dataclass(frozen=True)
class SourceContext:
    """What a source factory may use to build itself."""

    world_id: str
    domain: Domain
    root: Path


DomainFactory = Callable[[Mapping[str, Any]], Domain]
SourceFactory = Callable[[Mapping[str, Any], SourceContext], FeatureSource]


def _flat(params: Mapping[str, Any]) -> Domain:
    return FlatDomain(float(params["length_m"]), int(params["lod_num"]))


def _planet(params: Mapping[str, Any]) -> Domain:
    return PlanetDomain(float(params["radius_m"]), int(params["lod_num"]))


@dataclass
class WorldFactories:
    """Domain and source constructors by YAML `type`.

    Engine packages outside pcg (e.g. `engine.location`) register their
    sources here, which keeps pcg free of OSM/Postgres imports.
    """

    domains: dict[str, tuple[DomainFactory, frozenset[str]]] = field(
        default_factory=lambda: {
            "flat": (_flat, frozenset({"length_m", "lod_num"})),
            "planet": (_planet, frozenset({"radius_m", "lod_num"})),
        }
    )
    sources: dict[str, SourceFactory] = field(
        default_factory=lambda: {"empty": lambda _p, _c: EmptySource()}
    )

    def register_source(self, type_name: str, factory: SourceFactory) -> None:
        if type_name in self.sources:
            raise ValueError(f"source type {type_name!r} already registered")
        self.sources[type_name] = factory


DEFAULT_FACTORIES = WorldFactories()


@dataclass(frozen=True)
class World:
    world_id: str
    seed: int
    real_world: bool
    domain: Domain
    partition_lod: int
    source: FeatureSource
    graphs: tuple[str, ...] = ()
    overrides: Path | None = None
    aliases: Path | None = None

    def check_engine_domain(self, engine_domain: Domain) -> None:
        """Fail loudly when the YAML domain differs from the bound engine."""
        if engine_domain.domain_id != self.domain.domain_id:
            raise WorldConfigError(
                f"world {self.world_id}: domain {self.domain.domain_id} does "
                f"not match engine {engine_domain.domain_id}"
            )


def _expect(cond: bool, world: str, message: str) -> None:
    if not cond:
        raise WorldConfigError(f"world {world}: {message}")


def parse_world(
    data: Mapping[str, Any],
    root: Path,
    factories: WorldFactories = DEFAULT_FACTORIES,
    registry: GraphRegistry | None = DEFAULT_REGISTRY,
) -> World:
    if not isinstance(data, Mapping):
        raise WorldConfigError("world top level must be a mapping")
    name = str(data.get("world_id", "<unnamed>"))
    unknown = sorted(set(data) - _WORLD_KEYS)
    _expect(not unknown, name, f"unknown keys {unknown}")
    missing = sorted(_REQUIRED_KEYS - set(data))
    _expect(not missing, name, f"missing keys {missing}")
    _expect(isinstance(data["seed"], int), name, "seed must be an integer")
    _expect(
        isinstance(data["real_world"], bool), name, "real_world must be bool"
    )

    domain_spec = dict(data["domain"])
    domain_type = domain_spec.pop("type", None)
    _expect(
        domain_type in factories.domains, name, f"domain type {domain_type!r}"
    )
    make_domain, domain_keys = factories.domains[domain_type]
    _expect(
        set(domain_spec) == domain_keys,
        name,
        f"{domain_type} domain needs exactly {sorted(domain_keys)}",
    )
    domain = make_domain(domain_spec)

    partition_lod = data["partition_lod"]
    _expect(
        isinstance(partition_lod, int) and 0 <= partition_lod < domain.lod_num,
        name,
        f"partition_lod must be in [0, {domain.lod_num})",
    )

    source_spec = dict(data["source"])
    source_type = source_spec.pop("type", None)
    _expect(
        source_type in factories.sources, name, f"source type {source_type!r}"
    )
    source = factories.sources[source_type](
        source_spec, SourceContext(name, domain, root)
    )

    graphs = tuple(data.get("graphs") or ())
    if registry is not None:
        unknown_graphs = [g for g in graphs if g not in registry]
        _expect(
            not unknown_graphs, name, f"unregistered graphs {unknown_graphs}"
        )

    def _path(key: str) -> Path | None:
        value = data.get(key)
        return None if value is None else (root / value).resolve()

    return World(
        world_id=name,
        seed=data["seed"],
        real_world=data["real_world"],
        domain=domain,
        partition_lod=partition_lod,
        source=source,
        graphs=graphs,
        overrides=_path("overrides"),
        aliases=_path("aliases"),
    )


def load_world(
    path: str | Path,
    factories: WorldFactories = DEFAULT_FACTORIES,
    registry: GraphRegistry | None = DEFAULT_REGISTRY,
) -> World:
    path = Path(path)
    with path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    return parse_world(data, path.parent, factories, registry)
