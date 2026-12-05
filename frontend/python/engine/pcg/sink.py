"""Bake outputs in pcg-native form and the sink protocol that stores them.

Records hold canonical positions; sinks convert to engine coordinates. This
keeps `engine.pcg` free of scene/C++ types while letting `MemorySink` hash
outputs for recompute verification (C7).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np

from engine.pcg.graph import canonical_json, to_json_data
from engine.pcg.grid import CellKey, as_canonical
from engine.pcg.keys import stable_hash_hex
from engine.pcg.manifest import BakeManifest

Payload = Mapping[str, Any] | None


def _payload_json(payload: Payload) -> str:
    return canonical_json(to_json_data(payload))


def _q_tuple(q: np.ndarray) -> tuple[int, ...]:
    return tuple(int(x) for x in as_canonical(q).ravel())


@dataclass(frozen=True)
class MeshInstance:
    """One placed mesh. `yaw_rad` is counter-clockwise from chart east."""

    label: str
    q: tuple[int, int, int]
    size_scale: float = 1.0
    yaw_rad: float = 0.0
    archetype: str = ""
    payload: Payload = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", _q_tuple(np.asarray(self.q)))

    def digest(self) -> tuple:
        return (
            self.label,
            self.q,
            float(self.size_scale),
            float(self.yaw_rad),
            self.archetype,
            _payload_json(self.payload),
        )


@dataclass(frozen=True)
class Reservation:
    """A disc later stages (L3 dressing) must keep free.

    Partitions reserve their halo sites too, so dressing stays clear of a
    neighbor's structures across the border.
    """

    label: str
    q: tuple[int, int, int]
    radius_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", _q_tuple(np.asarray(self.q)))
        if not self.radius_m > 0.0:
            raise ValueError(f"reservation radius must be > 0: {self.radius_m}")


@dataclass(frozen=True)
class SpawnEntry:
    label: str
    weight: float
    scale_min: float = 1.0
    scale_max: float = 1.0
    archetype: str = ""
    payload: Payload = None

    def digest(self) -> tuple:
        return (
            self.label,
            float(self.weight),
            float(self.scale_min),
            float(self.scale_max),
            self.archetype,
            _payload_json(self.payload),
        )


@dataclass(frozen=True)
class SpawnFieldInstance:
    category: str
    region_kind: str
    polygon_q: tuple[int, ...]
    radius_m: float
    seed: int
    density: float
    entries: tuple[SpawnEntry, ...] = ()

    def __post_init__(self) -> None:
        polygon = as_canonical(np.asarray(self.polygon_q).reshape(-1, 3))
        if polygon.shape[0] < 3:
            raise ValueError("spawn field polygon needs >= 3 vertices")
        object.__setattr__(self, "polygon_q", _q_tuple(polygon))
        object.__setattr__(self, "entries", tuple(self.entries))

    @property
    def polygon(self) -> np.ndarray:
        return np.asarray(self.polygon_q, dtype=np.int64).reshape(-1, 3)

    def digest(self) -> tuple:
        return (
            self.category,
            self.region_kind,
            self.polygon_q,
            float(self.radius_m),
            int(self.seed),
            float(self.density),
            tuple(e.digest() for e in self.entries),
        )


def outputs_hash(
    meshes: list[MeshInstance], fields: list[SpawnFieldInstance]
) -> str:
    """Order-independent hash of bake outputs."""
    mesh_rows = sorted(canonical_json(list(m.digest())) for m in meshes)
    field_rows = sorted(canonical_json(list(f.digest())) for f in fields)
    return stable_hash_hex(mesh_rows, field_rows)


class BakeSink(Protocol):
    def add_mesh(self, mesh: MeshInstance) -> None: ...

    def reserve(self, reservation: Reservation) -> None: ...

    def add_spawn_field(self, spawn_field: SpawnFieldInstance) -> None: ...

    def assign_layer_weights(
        self, tile: CellKey, weights: np.ndarray, height: np.ndarray | None
    ) -> None: ...

    def commit(
        self, partition: CellKey, manifest: BakeManifest
    ) -> list[CellKey]: ...


@dataclass
class MemorySink:
    meshes: list[MeshInstance] = field(default_factory=list)
    reservations: list[Reservation] = field(default_factory=list)
    spawn_fields: list[SpawnFieldInstance] = field(default_factory=list)
    layer_weights: dict[CellKey, tuple[np.ndarray, np.ndarray | None]] = field(
        default_factory=dict
    )
    manifests: dict[CellKey, BakeManifest] = field(default_factory=dict)

    def add_mesh(self, mesh: MeshInstance) -> None:
        self.meshes.append(mesh)

    def reserve(self, reservation: Reservation) -> None:
        self.reservations.append(reservation)

    def add_spawn_field(self, spawn_field: SpawnFieldInstance) -> None:
        self.spawn_fields.append(spawn_field)

    def assign_layer_weights(
        self, tile: CellKey, weights: np.ndarray, height: np.ndarray | None
    ) -> None:
        self.layer_weights[tile] = (np.array(weights), height)

    def commit(
        self, partition: CellKey, manifest: BakeManifest
    ) -> list[CellKey]:
        if manifest.partition != partition:
            raise ValueError(
                f"manifest partition {manifest.partition} != {partition}"
            )
        self.manifests[partition] = manifest
        return [partition]

    def outputs_hash(self) -> str:
        return outputs_hash(self.meshes, self.spawn_fields)
