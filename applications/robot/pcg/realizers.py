from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from engine.pcg.bake import FootprintRealizer, Realization
from engine.pcg.domain import Chart
from engine.pcg.graphs import SiteSpec, SiteTable
from engine.pcg.keys import stable_hash64
from engine.pcg.overrides import format_site_key
from engine.pcg.sink import MeshInstance, Payload, Reservation

from .payloads import (
    PAYLOAD_VERSION,
    SERVICE_NPC_ARCHETYPE,
    load_npc_definition,
)

SERVICE_NPC = "service_npc"
NPC_ROLE = "npc"


def actor_key(site_key: int, role: str, index: int) -> str:
    return format_site_key(stable_hash64(int(site_key), role, index))


def site_payload(sites: SiteTable, i: int, spec: SiteSpec) -> Payload:
    return {
        "payload_version": PAYLOAD_VERSION,
        "site_key": format_site_key(sites.site_key[i]),
        "kind": spec.kind,
        "service": str(spec.params["service"]),
        "source_id": sites.source_id[i],
        "synthetic": int(bool(sites.synthetic[i])),
    }


@dataclass(frozen=True)
class ServiceNpcRealizer:
    """A service site: its NPC at the frontage and, for synthetic sites, the
    `footprint_label` structure.

    POI-backed sites are the real shop, so they get the NPC only. Site
    params: `service` (what the NPC offers) and `npc` (an
    `assets/npcs/<npc>.json` definition).
    """

    npc_radius_m: float = 0.75

    def realize(
        self, sites: SiteTable, spec: SiteSpec, chart: Chart
    ) -> Realization:
        structures = FootprintRealizer(
            payload=site_payload, synthetic_only=True
        ).realize(sites, spec, chart)
        if len(sites) == 0:
            return structures
        npc = load_npc_definition(str(spec.params["npc"]))
        service = str(spec.params["service"])
        # The anchor's disc ends `gap_m` short of the road edge, facing it;
        # the NPC stands in the middle of that strip.
        yaw = sites.yaw(chart)
        reach = sites.footprint_m + 0.5 * spec.frontage.gap_m
        heading = np.column_stack([np.cos(yaw), np.sin(yaw)])
        en = chart.to_local(sites.q) + heading * reach[:, None]
        npc_q = chart.quantize(en)
        meshes, reservations = [], []
        for i in range(len(sites)):
            q = tuple(int(x) for x in npc_q[i])
            meshes.append(
                MeshInstance(
                    label=npc.label,
                    q=q,
                    size_scale=npc.scale,
                    yaw_rad=float(yaw[i]),
                    archetype=SERVICE_NPC_ARCHETYPE,
                    payload={
                        "payload_version": PAYLOAD_VERSION,
                        "actor_key": actor_key(sites.site_key[i], NPC_ROLE, 0),
                        "site_key": format_site_key(sites.site_key[i]),
                        "kind": spec.kind,
                        "service": service,
                        "name": npc.name,
                        "dialogue_id": npc.dialogue_id,
                        "shop_item_count": npc.shop_item_count,
                    },
                )
            )
            reservations.append(Reservation(npc.label, q, self.npc_radius_m))
        return Realization(
            structures.meshes + tuple(meshes),
            structures.reservations + tuple(reservations),
        )
