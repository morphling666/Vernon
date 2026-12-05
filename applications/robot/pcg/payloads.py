"""Versioned payload schemas the client decodes by archetype.

No `from __future__ import annotations` here: `Serialization` dispatches on
the real field types, and string annotations would break it.
"""

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

from engine.pcg.bake import site_archetype
from engine.pcg.graphs import SitesSpec
from engine.utils.serialization import I32, U8, Serialization

# Bump on any field change; the client rejects unknown versions loudly.
PAYLOAD_VERSION = 1
SERVICE_NPC_ARCHETYPE = "site_npc"

_NPC_DIR = Path(__file__).resolve().parents[1] / "assets" / "npcs"


@dataclass(frozen=True)
class NpcDefinition:
    label: str
    archetype: str
    name: str
    dialogue_id: str
    shop_item_count: int
    scale: float
    yaw: float


@Serialization.register("npc_shopkeeper_mika")
class NpcPayload:
    name: str
    dialogue_id: str
    shop_item_count: I32


@dataclass(frozen=True)
class SitePayload:
    """A site structure (`site.<kind>`)."""

    payload_version: I32
    site_key: str
    kind: str
    service: str
    source_id: str
    synthetic: U8


@Serialization.register(SERVICE_NPC_ARCHETYPE)
@dataclass(frozen=True)
class ServiceNpcPayload:
    """The NPC serving a site. `actor_key` keys its mutable state."""

    payload_version: I32
    actor_key: str
    site_key: str
    kind: str
    service: str
    name: str
    dialogue_id: str
    shop_item_count: I32


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as file:
        data = json.load(file)
    if not isinstance(data, dict):
        raise ValueError(f"asset must contain a JSON object: {path}")
    return data


@lru_cache(maxsize=None)
def load_npc_definition(name: str) -> NpcDefinition:
    data = _load_json(_NPC_DIR / f"{name}.json")
    return NpcDefinition(
        label=str(data["label"]),
        archetype=str(data["archetype"]),
        name=str(data["name"]),
        dialogue_id=str(data["dialogue_id"]),
        shop_item_count=int(data["shop_item_count"]),
        scale=float(data.get("scale", 1.0)),
        yaw=float(data.get("yaw", 0.0)),
    )


def register_site_payloads(spec: SitesSpec) -> None:
    for site in spec.sites:
        Serialization.register(site_archetype(site.kind))(SitePayload)
