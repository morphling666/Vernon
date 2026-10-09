# Hybrid Spawn Persistence Design

## Goal

Define the final data model for baked world objects, runtime spawn fields,
client-local dynamic spawns, and mutable actor save state.

This note refines the older client-owned spawn direction in
`doc/gameplay_spawn_design.md` and `doc/spawn_field_placement_plan.md`. Runtime
spawn fields remain client-resolved by default, while persistent templates and
important mutable gameplay state are server/native owned.

## Core Decision

The world should persist three kinds of generated or gameplay data:

1. Per-chunk baked data: objects that already exist.
2. Runtime spawn field data: rules that may create gameplay actors later.
3. Promoted actor runtime state: mutable gameplay truth for important actors.

The server/native planet storage owns field IDs and persisted spawn data. The
client receives field definitions and deterministically resolves ordinary
runtime spawns locally.

Use this authority rule:

```text
Server authoritative
  when state must be saved, shared, validated, or affect economy, quests, or
  durable combat outcomes.

Client deterministic
  when the result is local, reproducible from field metadata, and cheap to
  discard or regenerate.
```

Runtime field results can be promoted into server-owned actor state when they
become important, for example when a player attacks a monster, picks up loot,
starts dialogue, harvests a resource node, or triggers quest/economy effects.

## Object Categories

### Static Baked Mesh

Pure scenery with no gameplay identity.

Examples:

- trees
- grass
- flowers
- rocks
- benches
- lamps
- building shells

Storage:

- `TerrainChunk::baked_meshes`
- `MeshMetaData` with empty payload

Meaning:

- "This visual object exists here."
- The client only needs mesh label, transform, scale, and yaw.

### Baked Actor Object

A fixed object or NPC created when the region is first baked, but which has
gameplay identity or attributes.

Examples:

- shop
- shopkeeper
- named NPC
- fixed chest
- shrine
- fixed quest object

Storage:

- `TerrainChunk::baked_meshes`
- `MeshMetaData` with payload envelope

Meaning:

- "This actor initially exists here."
- Mesh label describes visual appearance.
- Payload describes actor identity and initial gameplay data.

Suggested payload envelope:

```cpp
struct ObjectPayloadMetaData {
    std::string archetype; // real actor type, e.g. "monster_a", "npc_blacksmith"
    std::string data;      // opaque binary payload serialized by archetype
};
```

Suggested `MeshMetaData` role:

```cpp
struct MeshMetaData {
    std::string label;        // visual mesh/asset id
    f32 size_scale;
    f32 yaw;
    ObjectPayloadMetaData payload;
};
```

Do not make the payload only opaque bytes. Keep `archetype` outside the blob so
the client can route parsing safely.

### Runtime Spawn Field

A rule that may produce gameplay actors later.

Examples:

- random monsters
- rare NPCs
- temporary loot
- respawning resources
- dynamic encounters

Storage:

- `TerrainChunk::field_ids`
- `spawn_fields/<field_id>.bin`

Meaning:

- "This area can spawn something under these rules."
- The client spawn manager decides what exists now by deterministic rules.
- If a spawned instance becomes important, it is promoted into server-owned
  actor runtime state.

## Spawn Type Labels

`SpawnTypeMetaData::label` should be treated as an archetype id, not only a
mesh id.

Examples:

- `tree_large_pine_b`
- `shop_village_general`
- `npc_blacksmith_fixed`
- `monster_wolf_lv3`
- `item_health_potion_spawn`

The archetype resolver decides lifecycle:

```text
archetype id -> static mesh      -> bake MeshMetaData without payload
archetype id -> fixed actor      -> bake MeshMetaData with payload
archetype id -> runtime actor    -> keep SpawnFieldMetaData
```

This keeps user extension string-based and avoids C++ enums for gameplay
content.

## Field ID Allocation

Use numeric field IDs allocated by `Planet`, not string IDs from Python.

```cpp
using SpawnFieldId = u64;
```

Recommended metadata shape:

```cpp
struct SpawnFieldMetaData {
    u64 field_id{0};
    std::string category;
    std::string region_kind;
    std::vector<SpawnFieldPoint> points;
    f32 radius_m;
    u32 seed;
    std::vector<SpawnTypeMetaData> spawn_types;
    f32 density;
    i32 max_count;
    f32 min_spacing;
};
```

Recommended chunk reference:

```cpp
struct TerrainChunk {
    std::unordered_map<
        std::pair<u32, u32>,
        std::vector<MeshMetaData>
    > baked_meshes;

    std::unordered_set<u64> field_ids;
};
```

The Python placement layer should not assign global field IDs. It should emit
field metadata without identity. Native `Planet::addSpawnField` allocates the
ID.

## ID State Storage

Persist ID allocation state at planet storage root:

```text
planet_ids.bin
  next_field_id: u64
```

Allocation flow:

```text
field_id = next_field_id
next_field_id += 1
write planet_ids.bin
write spawn_fields/<field_id>.bin with SpawnFieldMetaData only
mark touched TerrainChunk::field_ids in memory
flush chunks
```

This is safe for the current rule: a region is generated when the user enters
it the first time, then that region is never regenerated. Because there is no
same-region rebake, no source-key dedupe is required.

If multi-process writing is introduced later, guard `planet_ids.bin` with a
file lock or move ID allocation into a database transaction.

## Spawn Field Storage

Do not keep all field data in memory.

Store each runtime field independently:

```text
spawn_fields/
  0000000000000001.bin
  0000000000000002.bin
  0000000000000003.bin
```

Each file stores exactly one `SpawnFieldMetaData`. Do not store chunk
membership in the sidecar.

Chunk membership has one source of truth:

```text
TerrainChunk::field_ids
```

Serving should be a two-step client flow:

```text
get_chunks
  returns TerrainChunk data, including field_ids

get_spawn_fields(field_ids)
  returns spawn_fields/<field_id>.bin for the requested field IDs
```

A reverse index from `field_id -> chunks` can be built later as derived cache
data if needed, but it should not be part of the field sidecar.

Planet memory should keep only lightweight data:

- `next_field_id`
- touched chunk IDs during the current commit
- optional small cache later

Avoid a permanent:

```cpp
std::unordered_map<u64, SpawnFieldMetaData> spawn_fields_;
```

Serving should load field files on demand, similar to chunk/tile data.

## Client-Local Runtime Spawn Results

Runtime spawn fields are served to the client as deterministic spawn rules, not
as server-generated mesh snapshots.

Serving a chunk should provide:

```text
TerrainChunk baked meshes
TerrainChunk field_ids
```

After reading chunk `field_ids`, the client requests the corresponding
`SpawnFieldMetaData` records through `get_spawn_fields`.

Recommended chunk shape:

```cpp
struct TerrainChunk {
    std::unordered_map<
        std::pair<u32, u32>,
        std::vector<MeshMetaData>
    > baked_meshes;

    std::unordered_set<u64> field_ids;
};
```

Semantics:

- `baked_meshes`: permanent visual objects and fixed baked actors.
- `field_ids`: runtime spawn rules touching this chunk.
- `SpawnFieldMetaData`: deterministic recipe loaded on demand from
  `spawn_fields/<field_id>.bin`.

Client spawn behavior:

```text
receive SpawnFieldMetaData for field_id = X
seed local spawn RNG from field_id + field seed
resolve spawn_types, points, radius, density, max_count, and min_spacing
spawn local runtime actors tagged with field_id
```

The client may locally move or simulate those runtime actors. Do not write
per-frame movement or disposable spawn placement into terrain chunks. If an
instance needs durable state, promote it into actor runtime state instead.

Client-local runtime spawn is appropriate for:

- random monsters before meaningful interaction
- temporary loot candidates before pickup validation
- respawning resources before harvest persistence
- rare NPC appearances before dialogue or quest state starts
- visual ambience and local encounters

Promotion to server-owned runtime state is required when the instance affects:

- player inventory or shop inventory
- quest progression
- persisted alive/dead/disabled state
- dialogue or schedule state
- shared multiplayer visibility
- authoritative combat outcomes

## Baked Actor Runtime State

Baked actor payload is only the initial state. Mutable gameplay state must live
in a separate save layer.

Use three concepts:

```text
BakedActorTemplate
  initial actor from region generation

ActorRuntimeState
  current mutable saved state

ClientActorSnapshot
  template plus runtime override, sent to client
```

Examples of mutable state:

- current position and chunk
- dialogue state
- schedule state
- hp/alive/dead/disabled
- inventory overrides
- quest flags
- shop stock changes

Suggested storage:

```text
actor_states/<actor_id>.bin
```

Do not rewrite terrain chunks for dialogue changes, NPC movement, shop stock,
or combat state. At serve time, merge baked actor template with saved runtime
state and send the resolved actor snapshot to the client.

Runtime field instances use the same save layer after promotion. Promotion
creates or updates an `ActorRuntimeState` keyed by a stable actor identity
derived from the source field and deterministic local instance key.

If an NPC moves to another chunk, update runtime state:

```text
actor_id
current_chunk
current_position
```

The actor should be served from its current chunk, not necessarily the chunk
where it was baked.

## Client Contract

The client should receive enough baked actor information to render and
interact:

- mesh/visual label
- archetype
- public actor identity if the archetype payload includes it
- public actor attributes
- dialogue id/state
- shop inventory visible to player
- visible hp/level/faction when relevant

The client should also receive enough spawn field information to regenerate
ordinary runtime content:

- field id
- category and region kind
- source points and radius
- seed
- spawn type archetypes and weights
- density, max count, and minimum spacing

The server remains authoritative for:

- ID allocation
- baked actor templates
- promoted actor runtime state
- inventory validation
- shop stock and economy updates
- authoritative combat outcomes when needed
- loot pickup validation
- quest progression

The client remains responsible for deterministic local spawn realization until
an instance is promoted.

## Final Mental Model

```text
MeshMetaData without payload
  permanent visual world object

MeshMetaData with payload
  permanent baked gameplay actor/object

SpawnFieldMetaData
  deterministic runtime spawn recipe, stored by numeric field_id

ClientLocalSpawn
  ordinary runtime actor resolved from SpawnFieldMetaData

ActorRuntimeState
  mutable save-game truth for baked or promoted actors
```

Per-chunk baked data answers:

```text
What already exists here?
```

Spawn field data answers:

```text
What may appear here at runtime?
```

Actor runtime state answers:

```text
What changed after the initial bake?
```
