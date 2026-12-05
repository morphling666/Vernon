"""Partition bake driver: structure graphs -> sink -> manifest (C7).

Stage order inside one partition bake:
1. STRUCTURE: the sites graph, then each kind's realizer. Owned sites become
   meshes; owned and halo sites become reservations.
2. DRESSING (L3) and layers run inside the sink's `commit`, after every
   reservation is in, so dressing never overlaps a site.
3. The sink stores the manifest last, so a crash mid-bake leaves the
   partition unbaked rather than half-marked.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Protocol

import numpy as np

from engine.pcg.domain import Chart
from engine.pcg.graphs.site_cells import GRAPH_ID
from engine.pcg.graphs.sites import SitesResult, SitesRunner, SiteTable
from engine.pcg.graphs.sites_spec import SiteSpec, SitesSpec
from engine.pcg.grid import CellKey
from engine.pcg.manifest import BakeManifest, GraphRecord, RecomputeStatus
from engine.pcg.overrides import format_site_key
from engine.pcg.sink import BakeSink, MeshInstance, Payload, Reservation

FOOTPRINT_REALIZER = "footprint"


class BakeError(RuntimeError):
    pass


def site_archetype(kind: str) -> str:
    return f"site.{kind}"


@dataclass(frozen=True)
class Realization:
    meshes: tuple[MeshInstance, ...] = ()
    reservations: tuple[Reservation, ...] = ()


class SiteRealizer(Protocol):
    def realize(
        self, sites: SiteTable, spec: SiteSpec, chart: Chart
    ) -> Realization:
        """Records for `sites`, all of kind `spec.kind`.

        Must depend only on the rows (and `spec`): a halo site is realized by
        both partitions that see it, and their reservations must agree.
        """
        ...


PayloadFn = Callable[[SiteTable, int, SiteSpec], Payload]


def site_identity(sites: SiteTable, i: int, spec: SiteSpec) -> Payload:
    return {
        "site_key": format_site_key(sites.site_key[i]),
        "kind": spec.kind,
        "source_id": sites.source_id[i],
        "synthetic": bool(sites.synthetic[i]),
    }


@dataclass(frozen=True)
class FootprintRealizer:
    """A `site.<kind>` structure mesh per site, reserving its footprint.

    With `synthetic_only`, POI-backed sites (the shop already exists) get no
    structure and reserve nothing: their footprint overlaps the real
    building, whose own dressing must stay.
    """

    payload: PayloadFn = site_identity
    synthetic_only: bool = False

    def realize(
        self, sites: SiteTable, spec: SiteSpec, chart: Chart
    ) -> Realization:
        if not spec.footprint_label:
            return Realization()
        yaw = sites.yaw(chart)
        meshes, reservations = [], []
        for i in range(len(sites)):
            if self.synthetic_only and not sites.synthetic[i]:
                continue
            q = tuple(int(x) for x in sites.q[i])
            reservations.append(
                Reservation(
                    spec.footprint_label, q, float(sites.footprint_m[i])
                )
            )
            meshes.append(
                MeshInstance(
                    label=spec.footprint_label,
                    q=q,
                    yaw_rad=float(yaw[i]),
                    archetype=site_archetype(spec.kind),
                    payload=self.payload(sites, i, spec),
                )
            )
        return Realization(tuple(meshes), tuple(reservations))


DEFAULT_REALIZERS: Mapping[str, SiteRealizer] = {
    FOOTPRINT_REALIZER: FootprintRealizer()
}


def resolve_realizers(
    spec: SitesSpec, realizers: Mapping[str, SiteRealizer]
) -> dict[str, SiteRealizer]:
    """Realizer per kind; an empty `realizer` in the spec means footprint."""
    out, missing = {}, []
    for site in spec.sites:
        name = site.realizer or FOOTPRINT_REALIZER
        if name in realizers:
            out[site.kind] = realizers[name]
        else:
            missing.append(f"{site.kind}: {name!r}")
    if missing:
        raise BakeError(
            f"unregistered realizers {missing}; known {sorted(realizers)}"
        )
    return out


@dataclass(frozen=True, eq=False)
class PartitionBake:
    sites: SitesResult
    meshes: tuple[MeshInstance, ...]
    reservations: tuple[Reservation, ...]
    manifest: BakeManifest
    committed: tuple[CellKey, ...]


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def realize_sites(
    result: SitesResult,
    spec: SitesSpec,
    chart: Chart,
    realizers: Mapping[str, SiteRealizer],
) -> Realization:
    """Meshes of owned sites; reservations of owned and halo sites.

    Children belong to their site's owner partition even when they land
    across the border, so each child is emitted exactly once.
    """
    chosen = resolve_realizers(spec, realizers)
    sites = result.sites
    kinds = np.asarray(sites.kind, dtype=object)
    meshes: list[MeshInstance] = []
    reservations: list[Reservation] = []
    for site in spec.sites:
        mine = kinds == site.kind
        realizer = chosen[site.kind]
        owned = realizer.realize(sites.take(mine & sites.owned), site, chart)
        halo = realizer.realize(sites.take(mine & ~sites.owned), site, chart)
        meshes.extend(owned.meshes)
        reservations.extend(owned.reservations)
        reservations.extend(halo.reservations)
    return Realization(tuple(meshes), tuple(reservations))


def bake_partition(
    runner: SitesRunner,
    partition: CellKey,
    sink: BakeSink,
    realizers: Mapping[str, SiteRealizer] = DEFAULT_REALIZERS,
    *,
    engine_build: str = "",
    baked_at: str | None = None,
    validate: bool = False,
) -> PartitionBake:
    resolve_realizers(runner.spec, realizers)
    world = runner.world
    result = runner.run(partition)
    if validate:
        runner.validate(result)
    chart = world.domain.chart(partition)
    realized = realize_sites(result, runner.spec, chart, realizers)
    for mesh in realized.meshes:
        sink.add_mesh(mesh)
    for reservation in realized.reservations:
        sink.reserve(reservation)
    manifest = BakeManifest(
        world_id=world.world_id,
        world_seed=world.seed,
        domain_id=world.domain.domain_id,
        partition=partition,
        source_id=world.source.source_id,
        inputs_hash=runner.inputs_hash(result.owners),
        graphs={
            GRAPH_ID: GraphRecord(result.graph_hash, result.outputs_hash())
        },
        engine_build=engine_build,
        baked_at=baked_at if baked_at is not None else _now(),
    )
    committed = sink.commit(partition, manifest)
    return PartitionBake(
        sites=result,
        meshes=realized.meshes,
        reservations=realized.reservations,
        manifest=manifest,
        committed=tuple(committed),
    )


def verify_recompute(
    runner: SitesRunner, manifest: BakeManifest
) -> RecomputeStatus:
    """Whether recomputing the sites of `manifest.partition` reproduces the
    baked result (C7)."""
    world = runner.world
    if (manifest.world_id, manifest.domain_id) != (
        world.world_id,
        world.domain.domain_id,
    ):
        raise BakeError(
            f"manifest of {manifest.world_id}/{manifest.domain_id} checked "
            f"against {world.world_id}/{world.domain.domain_id}"
        )
    result = runner.run(manifest.partition)
    return manifest.check_recompute(
        runner.inputs_hash(result.owners),
        GRAPH_ID,
        result.graph_hash,
        result.outputs_hash(),
    )
