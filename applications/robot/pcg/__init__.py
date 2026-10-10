"""Robot pcg content: service sites (cubit centers, marts) and their NPCs.

Import as top-level `pcg` (the robot directory is on `sys.path`, as for
`game_runtime`); a second import path would register the payload schemas
twice.
"""

from .content import (
    EARTH_WORLD,
    REALIZERS,
    SITES,
    ContentError,
    SitesContent,
    check_content,
    load_sites,
    load_world_config,
)
from .payloads import (
    PAYLOAD_VERSION,
    SERVICE_NPC_ARCHETYPE,
    NpcDefinition,
    NpcPayload,
    ServiceNpcPayload,
    SitePayload,
    load_npc_definition,
)
from .realizers import ServiceNpcRealizer, actor_key

__all__ = [
    "EARTH_WORLD",
    "PAYLOAD_VERSION",
    "REALIZERS",
    "SERVICE_NPC_ARCHETYPE",
    "SITES",
    "ContentError",
    "NpcDefinition",
    "NpcPayload",
    "ServiceNpcPayload",
    "ServiceNpcRealizer",
    "SitePayload",
    "SitesContent",
    "actor_key",
    "check_content",
    "load_npc_definition",
    "load_sites",
    "load_world_config",
]
