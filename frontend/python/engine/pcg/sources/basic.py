"""Engine-provided feature sources with no external data dependency."""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field

from engine.pcg.feature import Capability, Feature
from engine.pcg.grid import CellKey
from engine.pcg.keys import stable_hash_hex


@dataclass(frozen=True)
class EmptySource:
    """No features: worlds made entirely of synthetic fallbacks."""

    source_id: str = "empty"
    capabilities: frozenset[Capability] = frozenset()

    def features(self, cells: Sequence[CellKey]) -> list[Feature]:
        return []

    def inputs_hash(self, cells: Sequence[CellKey]) -> str:
        return stable_hash_hex(self.source_id)


def _feature_digest(feature: Feature) -> tuple:
    offsets = (
        ()
        if feature.ring_offsets is None
        else tuple(int(x) for x in feature.ring_offsets)
    )
    return (
        feature.source_id,
        feature.kind,
        str(feature.geom_type),
        feature.q,
        tuple(sorted(feature.tags.items())),
        offsets,
    )


def _touches(feature: Feature, cells: Sequence[CellKey]) -> bool:
    # Bounding-box overlap per space; conservative, which is what halo loading
    # needs.
    q = feature.q
    for cell in cells:
        on_space = q[q[:, 0] == cell.space]
        if on_space.shape[0] == 0:
            continue
        i0, j0, i1, j1 = cell.grid_bounds()
        if (
            on_space[:, 1].max() >= i0
            and on_space[:, 1].min() < i1
            and on_space[:, 2].max() >= j0
            and on_space[:, 2].min() < j1
        ):
            return True
    return False


@dataclass(frozen=True)
class MemorySource:
    """Fixed in-memory feature list; for tests and generated fixtures."""

    items: tuple[Feature, ...]
    source_id: str = "memory"
    capabilities: frozenset[Capability] = field(
        default_factory=lambda: frozenset(Capability)
    )

    def __post_init__(self) -> None:
        ids = [feature.source_id for feature in self.items]
        if len(ids) != len(set(ids)):
            raise ValueError("feature source_ids must be unique")
        ordered = tuple(sorted(self.items, key=lambda f: f.source_id))
        object.__setattr__(self, "items", ordered)

    @classmethod
    def of(
        cls,
        features: Iterable[Feature],
        source_id: str = "memory",
        capabilities: Iterable[Capability] | None = None,
    ) -> MemorySource:
        caps = frozenset(Capability if capabilities is None else capabilities)
        return cls(tuple(features), source_id, caps)

    def features(self, cells: Sequence[CellKey]) -> list[Feature]:
        return [f for f in self.items if _touches(f, cells)]

    def inputs_hash(self, cells: Sequence[CellKey]) -> str:
        return stable_hash_hex(
            self.source_id,
            [_feature_digest(f) for f in self.features(cells)],
        )


@dataclass(frozen=True)
class LayeredSource:
    """Priority merge: the first source providing a `source_id` wins."""

    layers: tuple[object, ...]
    source_id: str = "layered"

    def __post_init__(self) -> None:
        if not self.layers:
            raise ValueError("LayeredSource needs at least one layer")

    @property
    def capabilities(self) -> frozenset[Capability]:
        caps: frozenset[Capability] = frozenset()
        for layer in self.layers:
            caps |= layer.capabilities
        return caps

    def features(self, cells: Sequence[CellKey]) -> list[Feature]:
        merged: dict[str, Feature] = {}
        for layer in self.layers:
            for feature in layer.features(cells):
                merged.setdefault(feature.source_id, feature)
        return [merged[key] for key in sorted(merged)]

    def inputs_hash(self, cells: Sequence[CellKey]) -> str:
        return stable_hash_hex(
            self.source_id,
            [
                (layer.source_id, layer.inputs_hash(cells))
                for layer in self.layers
            ],
        )
