"""Engine-provided feature sources with no external data dependency."""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field

import numpy as np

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


def features_touching(
    features: Sequence[Feature], cells: Sequence[CellKey]
) -> list[Feature]:
    """Features whose per-space bounding box overlaps any cell.

    Conservative (bbox, not exact geometry), which is what halo loading needs.
    """
    if not features or not cells:
        return []
    cell_rows = np.array([(c.space, *c.grid_bounds()) for c in cells])
    # One bbox row per (feature, space) part; most features have one space.
    owner, boxes = [], []
    for index, feature in enumerate(features):
        q = feature.q
        single = bool(np.all(q[:, 0] == q[0, 0]))
        for space in q[:1, 0] if single else np.unique(q[:, 0]):
            part = q if single else q[q[:, 0] == space]
            lo, hi = part.min(axis=0), part.max(axis=0)
            owner.append(index)
            boxes.append((space, lo[1], lo[2], hi[1], hi[2]))
    b = np.array(boxes, dtype=np.int64)[:, None, :]
    c = cell_rows[None, :, :]
    hit = (
        (b[..., 0] == c[..., 0])
        & (b[..., 3] >= c[..., 1])
        & (b[..., 1] < c[..., 3])
        & (b[..., 4] >= c[..., 2])
        & (b[..., 2] < c[..., 4])
    ).any(axis=1)
    keep = np.zeros(len(features), dtype=np.bool_)
    keep[np.asarray(owner)[hit]] = True
    return [f for f, k in zip(features, keep, strict=True) if k]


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
        return features_touching(self.items, cells)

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
