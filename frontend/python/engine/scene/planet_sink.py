"""`BakeSink` over today's `Planet`: one LOD-13 OSM tile per pcg partition.

Records arrive in canonical coordinates; the sink converts them to the tile's
`Planet.local_frame`, the frame L3 placement and the native commit use. Both
that frame and the pcg chart are tangent planes at the partition center on
the same sphere, so the conversion is exact up to float precision.
"""

from __future__ import annotations

import logging
import os
from collections.abc import Callable, Sequence
from pathlib import Path

import numpy as np
from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature
from engine.location.placement import (
    Dressing,
    MeshFootprint,
    PlacedMesh,
    PlacementConfig,
)
from engine.pcg.domains.planet import PlanetDomain, canonical_to_directions
from engine.pcg.grid import CellKey
from engine.pcg.manifest import BakeManifest
from engine.pcg.sink import (
    MeshInstance,
    Payload,
    Reservation,
    SpawnFieldInstance,
)
from engine.scene.planet import Planet, TileIndex
from engine.utils.serialization import Serialization

_LOG = logging.getLogger(__name__)

PayloadEncoder = Callable[[str, Payload], bytes]


def encode_registered(archetype: str, payload: Payload) -> bytes:
    """Serialize a JSON-data payload with the dataclass registered for its
    archetype, so the client decodes it by archetype."""
    if payload is None:
        return b""
    try:
        schema = Serialization.schema(archetype)
    except KeyError:
        raise ValueError(
            f"no payload schema registered for archetype {archetype!r}"
        ) from None
    return Serialization.serialize(schema(**payload))


def tile_of(partition: CellKey) -> TileIndex:
    return TileIndex(
        partition.space, partition.lod, partition.u, partition.v, 0
    )


def partition_of(tile: TileIndex) -> CellKey:
    return CellKey(tile.fid, tile.lod, tile.u_idx, tile.v_idx)


def write_manifest(path: Path, manifest: BakeManifest) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(manifest.to_json(), encoding="utf-8")
    os.replace(tmp, path)


def read_manifest(path: Path) -> BakeManifest | None:
    """The manifest at `path`; None when the partition was never baked."""
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    return BakeManifest.from_json(text)


class PlanetSink:
    """Collects one partition's structure records; `commit` runs L3 dressing
    around them, commits the tile, then writes the manifest."""

    def __init__(
        self,
        planet: Planet,
        domain: PlanetDomain,
        features: list[GISFeature],
        *,
        config: PlacementConfig | None = None,
        encode: PayloadEncoder = encode_registered,
        manifest_path: Path | None = None,
        context: Sequence[GISFeature] = (),
        dressing: Dressing | None = None,
    ):
        """`context` are the neighbouring partitions' features, whose roads
        the road network sees so roads meet across the seams. `dressing`
        defaults to `Dressing(config)`."""
        if domain.radius_m != planet.radius:
            raise ValueError(
                f"domain radius {domain.radius_m} != planet radius "
                f"{planet.radius}"
            )
        self.planet = planet
        self.domain = domain
        self.features = features
        self.context = context
        self.config = config
        self.dressing = dressing
        self.encode = encode
        self.manifest_path = manifest_path
        self.meshes: list[MeshInstance] = []
        self.reservations: list[Reservation] = []
        self.tiles: list[TileIndex] = []

    def add_mesh(self, mesh: MeshInstance) -> None:
        self.meshes.append(mesh)

    def reserve(self, reservation: Reservation) -> None:
        self.reservations.append(reservation)

    def add_spawn_field(self, spawn_field: SpawnFieldInstance) -> None:
        raise NotImplementedError("pcg spawn-stage graphs land in M6")

    def assign_layer_weights(
        self, tile: CellKey, weights: np.ndarray, height: np.ndarray | None
    ) -> None:
        raise NotImplementedError("pcg layer graphs land in M3b")

    def frame(self, partition: CellKey) -> LocalFrame:
        return self.planet.local_frame(tile_of(partition))

    @staticmethod
    def to_local(frame: LocalFrame, q: Sequence[Sequence[int]]) -> np.ndarray:
        q = np.asarray(q, dtype=np.int64).reshape(-1, 3)
        if q.shape[0] == 0:
            return np.zeros((0, 2))
        return frame.directions_to_local(canonical_to_directions(q))

    def _yaw_offset(self, partition: CellKey, frame: LocalFrame) -> float:
        """Angle from frame east to chart east. Both planes touch the sphere
        at the partition center (up to canonical quantization), so headings
        differ by this single rotation."""
        chart_east = self.domain.chart(partition).basis[:, 0]
        east, north = frame.basis[:, 0], frame.basis[:, 1]
        return float(np.arctan2(chart_east @ north, chart_east @ east))

    def placed_meshes(self, partition: CellKey) -> list[PlacedMesh]:
        if not self.meshes:
            return []
        frame = self.frame(partition)
        centers = self.to_local(frame, [m.q for m in self.meshes])
        offset = self._yaw_offset(partition, frame)
        return [
            PlacedMesh(
                label=m.label,
                center=centers[i],
                size_scale=float(m.size_scale),
                yaw=float(m.yaw_rad) + offset,
                archetype=m.archetype,
                payload=self.encode(m.archetype, m.payload),
            )
            for i, m in enumerate(self.meshes)
        ]

    def footprints(self, partition: CellKey) -> list[MeshFootprint]:
        frame = self.frame(partition)
        centers = self.to_local(frame, [r.q for r in self.reservations])
        return [
            MeshFootprint(r.label, centers[i], float(r.radius_m), 0.0)
            for i, r in enumerate(self.reservations)
        ]

    def commit(
        self, partition: CellKey, manifest: BakeManifest
    ) -> list[CellKey]:
        if manifest.partition != partition:
            raise ValueError(
                f"manifest partition {manifest.partition} != {partition}"
            )
        # Payloads are encoded before the native commit: a bad payload must
        # fail the bake, not leave a committed tile without its manifest.
        structures = self.placed_meshes(partition)
        self.tiles = self.planet.place_osm_region(
            self.features,
            tile_of(partition),
            self.config,
            structures=structures,
            reserved=self.footprints(partition),
            context=self.context,
            dressing=self.dressing,
        )
        if self.manifest_path is not None:
            # Repeating a commit into one storage dir can crash the native
            # side, so a failed write is logged rather than forcing a rebake.
            try:
                write_manifest(self.manifest_path, manifest)
            except OSError as exc:
                _LOG.error(
                    "failed to write manifest %s: %r", self.manifest_path, exc
                )
        return [partition_of(t) for t in self.tiles]
