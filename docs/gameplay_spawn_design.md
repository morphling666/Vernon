# Client-Owned Gameplay Spawn Design

## Context From Current Placement

The existing placement implementation in [doc/general_placement_dispatch.md](general_placement_dispatch.md) is a deterministic visual/environment pipeline. It turns GIS features into static `PlacedMesh` entries and `TileData` terrain weights. The current mesh payload in [frontend/python/engine/location/placement/models.py](../frontend/python/engine/location/placement/models.py) is intentionally small:

```67:104:frontend/python/engine/location/placement/models.py
class AssetLabel(StrEnum):
    TREE = "tree"
    PLANT = "plant"
    BUILDING = "building"
    # ...

@dataclass
class PlacedMesh:
    label: str
    center: np.ndarray
    size_scale: float
    yaw: float
```

`Planet.place_osm_region(...)` then sends those meshes to native rendering as label/position/scale/yaw only:

```162:168:frontend/python/engine/scene/planet.py
        for mesh in result.meshes:
            self._impl.addMesh(
                mesh.label,
                mesh.center,
                mesh.size_scale,
                mesh.yaw,
            )
```

So monsters, NPCs, and game-items should not be modeled as ordinary `PlacedMesh`. They need identity and mutable state: `entity_id`, archetype, level, hp, attack, speed, faction, inventory/drop table, ownership, alive/dead/despawn state, and interaction locks.

## Approach Comparison

Recommended: server-versioned metadata with client-owned local spawning.

- Server full spawn list: unnecessary for a per-client world. It adds polling/snapshot complexity without solving a shared-world problem.
- Client full spawn with hardcoded rules: efficient, but every rarity/stat/drop rebalance requires a client update.
- Server-versioned metadata plus client spawning: best fit. The server authors spawn tables, archetypes, rarity, stat ranges, drop tables, rule version, and world seed; the client deterministically generates instances and owns their local state.

## Proposed Data Model

Keep three layers separate:

1. Static scenery: current `PlacedMesh` and `TileData`. Trees, benches, rocks, lamps, buildings, and terrain remain baked visual/environment content.
2. Spawn candidates: deterministic, mostly stateless possible locations generated from tile, GIS semantics, seed, biome, difficulty band, and blockers/footprints. Examples: `forest_wolf_candidate`, `road_npc_vendor_candidate`, `park_item_herb_candidate`.
3. Local gameplay entities: client-owned live objects created from candidates and server metadata. Examples: `entity_id=local_hash`, `archetype=wolf`, `level=5`, `hp=120`, `att=18`, `speed=4.2`, `state=idle/combat/dead`, `position`, `spawn_candidate_id`.

A spawn candidate should be stable across machines:

```text
spawn_candidate_id = hash(world_seed, rule_version, tile_id, semantic_region_id, local_candidate_index, entity_category)
```

A local entity should be deterministic enough to regenerate, then overridden by local save state:

```text
entity_id = hash(world_seed, rule_version, spawn_candidate_id, archetype)
attributes = generated from server metadata + candidate context + deterministic RNG
runtime_state = loaded from local save if this entity was changed before
```

## Data Flow

```mermaid
flowchart TD
    tileContext["Tile GIS Context"] --> clientCandidates["Client Candidate Generation"]
    serverMetadata["Server Spawn Metadata"] --> clientCandidates
    localSave["Local Save State"] --> clientRuntime["Client Runtime Entities"]
    clientCandidates --> clientRuntime
    clientRuntime --> interactions["Combat, Pickup, Dialogue"]
    interactions --> localSave
    serverMetadata --> rebalance["Metadata Updates and Rebalance"]
    rebalance --> clientCandidates
```

## Server Responsibilities

The server should own metadata, not live per-client entity state:

- spawn rule version and world seed;
- spawn tables by semantic kind, biome, tile, and difficulty band;
- archetype definitions for monsters, NPCs, and items;
- rarity weights, level ranges, stat curves, drop tables, spawn caps, respawn rules, and rule constraints;
- metadata versioning and migration hints when rebalanced data changes;
- optional account-level validation for rewards, cloud save, achievements, or paid/economy-sensitive state.

The server does not need to send active spawn lists every second for this model. It should send compact metadata and only update when the version changes or when account-level state must sync.

## Client Responsibilities

The client should own:

- metadata fetch/cache and rule-version checks;
- deterministic candidate generation for nearby tiles;
- archetype selection from rarity tables;
- initial attribute generation from metadata: level, hp, attack, speed, faction, drop table reference, and item quantity/quality;
- runtime state changes: hp loss, death, pickup, dialogue progress, local despawn/respawn timers;
- local save/load of changed entity state.

The client can be the source of truth for hp, drops, level, death, and item ownership because the world is not shared. Only account-wide, paid, competitive, or cloud-synced rewards need server validation.

## Networking Recommendation

Avoid "fetch all spawn information every 1 second". Use a metadata/version model:

- On game start or profile load: request `spawn_metadata(client_rule_version)`.
- Server returns `world_seed`, `rule_version`, archetypes, spawn tables, rarity weights, stat curves, drop tables, and migration policy if the client is stale.
- Client generates and simulates local entities without polling.
- Client uploads/downloads cloud save deltas only if cloud save is enabled.
- Server validates only account-level outcomes if needed.

A 1-second loop is not needed unless there is a separate live-service feature. For ordinary per-client monsters/items/NPCs, local simulation is simpler and more responsive.

## Minimal First Version

Start with non-moving or slow-moving entities:

- items: herbs, crystals, lootable props;
- NPCs: vendors/quest markers/static characters;
- monsters: idle/static spawn points first, movement/combat later.

Implement one shared concept first: `GameplaySpawnCandidate`. Then add local entity instantiation from metadata and local save-state overrides. This avoids mixing mutable game state into the existing static `PlacedMesh` path.

## Open Design Boundary

The key boundary I recommend is:

- placement system answers: "where could something exist?"
- server metadata answers: "what can spawn, how rare is it, and what stats/drop rules does it use?"
- client gameplay system answers: "what actually exists now in this player's local world, with what state?"
- client renderer answers: "how should it look smoothly right now?"

This preserves the current placement architecture while allowing server-side rebalance without client updates and keeping per-client gameplay responsive.
