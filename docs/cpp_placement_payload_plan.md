# C++ Placement Payload Plan

## Overview

Update the C++ terrain chunk payload so mesh labels and spawn field ids are
canonical strings, compacted through a per-chunk string table in the binary
format. Add native spawn-field storage and a pybind path from Python placement
results into chunk data.

## Design Choice

Use strings as the canonical identity for mesh labels, spawn field ids,
categories, and spawn type labels. In C++ memory, keep these as `std::string`
for clarity and extensibility. In chunk binary serialization, write a per-chunk
string table once and encode mesh/field records by local `u32` string ids.

This avoids a global enum or global numeric id, so user asset ids remain
extendable. The numeric ids are only a chunk-local compression detail and are
rebuilt when each chunk is serialized/deserialized.

Concretely, the chunk still stores the real strings, but stores each unique
string once. For example, if a chunk contains:

```text
mesh 1: label = "tree_large_round_a"
mesh 2: label = "tree_large_round_a"
mesh 3: label = "grass_patch_b"
field id = "vegetation:103:residential_edge:0"
field category = "vegetation"
field spawn type = "grass_patch_b"
```

the serialized chunk first writes a string table:

```text
string_table:
  0 = "tree_large_round_a"
  1 = "grass_patch_b"
  2 = "vegetation:103:residential_edge:0"
  3 = "vegetation"
```

then records refer to those local ids:

```text
mesh 1: label_id = 0, scale, yaw
mesh 2: label_id = 0, scale, yaw
mesh 3: label_id = 1, scale, yaw
field: field_id = 2, category = 3, spawn_type_label = 1, ...
```

Those `u32` ids are only meaningful inside that one chunk file. They are not
global ids, not stable across chunks, and not exposed as API identity. C++
memory should still expose normal `std::string` fields after deserialization.

## Main Data Flow

```mermaid
flowchart LR
    PythonPlacement["Python PlacementResult"] --> Meshes["PlacedMesh label strings"]
    PythonPlacement --> Fields["SpawnField field_id strings"]
    Meshes --> AddMesh["PyPlanet.addMesh"]
    Fields --> AddField["PyPlanet.addSpawnField"]
    AddMesh --> Chunk["TerrainChunk"]
    AddField --> Chunk
    Chunk --> StringTable["PerChunk string_table"]
    StringTable --> DataBin["data.bin"]
    DataBin --> Client["get_chunks client"]
```

## C++ Data Model

In `Vernon/procedual_generator/landscape.h`:

- Remove `TerrainMeshKind` from placement persistence.
- Remove the obsolete `LandscapeNode::rasterizeLayerPolygon(...)`
  implementation. The Python placement path already builds dense layer weights
  and sends them through `assignTileData(...)`, so C++ no longer needs to
  rasterize OSM polygons itself.
- Change `MeshMetaData` from enum-backed to string-backed:

```cpp
struct MeshMetaData {
    std::string label;
    f32 size_scale;
    f32 yaw;
};
```

- Add spawn field payload structs:

```cpp
struct SpawnTypeMetaData {
    std::string label;
    f32 weight;
    f32 scale_min;
    f32 scale_max;
};

struct SpawnFieldMetaData {
    std::string field_id;
    std::string category;
    std::string region_kind;
    std::vector<std::pair<u32, u32>> points; // global finest-grid cells
    f32 radius_m;
    u32 seed;
    std::vector<SpawnTypeMetaData> spawn_types;
    f32 density;
    i32 max_count;
    f32 min_spacing;
};
```

- Add `std::vector<SpawnFieldMetaData> spawn_fields;` to `TerrainChunk`.
- Keep `TerrainChunk::version` as the first serialized payload field so
  existing `/get_chunks` version checks and `readChunkVersion()` continue to
  work.

## Remove Old C++ Polygon Raster Path

Remove the direct C++ OSM polygon rasterization path and keep the dense tile
assignment path:

- Delete `LandscapeNode::rasterizeLayerPolygon(...)` from
  `Vernon/procedual_generator/landscape.h`.
- Delete the public `Planet::rasterizeLayerPolygon(...)` declaration from
  `Vernon/procedual_generator/landscape.h`.
- Delete `Planet::rasterizeLayerPolygon(...)` implementation and helper routing
  from `Vernon/procedual_generator/landscape.cpp`.
- Update comments that still say `rasterizeLayerPolygon` authors leaf layers;
  they should refer to Python-authored dense `assignTileData(...)` instead.
- Remove or rewrite C++ tests that call `planet.rasterizeLayerPolygon(...)` in
  `Vernon/procedual_generator/tests/landscape_generation_test.cpp`.

Do not remove `assignTileData(...)`; that is now the intended C++ layer-ingest
API for Python placement output.

## Binary Format

In `Vernon/procedual_generator/landscape.cpp`:

- Implement custom `TerrainChunk::serialize()` and `deserialize()` for the new
  format:
  - `version`
  - `height_map`
  - `layer_weight`
  - `string_table`
  - `meshes` encoded with local string ids
  - `spawn_fields` encoded with local string ids
- Bump the terrain chunk `BinaryHeader.version` to a new value for files written
  by `writeChunkToStorage()`.
- In `loadChunkFromStorage()` and `readChunkVersion()`, treat old chunk files as
  stale/missing instead of trying to deserialize the old enum format. This means
  old cache files are invalidated and rebuilt, not migrated.

## Python Bridge

In `Vernon/wrapper/python/src/py_landscape.h` and
`Vernon/wrapper/python/src/py_landscape.cpp`:

- Change transient `MeshData` to store `std::string label`.
- Update `PyPlanet::addMesh()` to accept any non-empty label and stop looking up
  `mesh_kind_map`.
- Add `PyPlanet::addSpawnField(...)` accepting:
  - `field_id`, `category`, `region_kind`
  - `points` as an Nx2 matrix in anchor-local ENU meters
  - `radius`, `seed`, `density`, `max_count`, `min_spacing`
  - spawn type tuples `(label, weight, scale_min, scale_max)`
- In `commitImpl()`, convert field points from local ENU to global finest-grid
  cells. Store the same field in every touched leaf chunk whose global cell
  bounds intersect the field radius. Use `field_id` to dedupe within a chunk.

In `Vernon/wrapper/python/libvcore.cpp`:

- Bind the new `addSpawnField()` method.

In `frontend/python/engine/scene/planet.py`:

- After `addMesh()`, loop over `result.spawn_fields` and call
  `_impl.addSpawnField(...)`.
- Convert Python `SpawnTypeWeight.scale_range` into `(scale_min, scale_max)`,
  falling back to `(1.0, 1.0)` or config defaults if absent.

## Runtime Mesh Resolution

In `Vernon/scene/planet_actor.cpp` and `Vernon/scene/planet_actor.h`:

- Replace `resolveMesh(TerrainMeshKind kind)` with
  `resolveMesh(const std::string& label)`.
- Replace the enum-indexed asset array with a string-keyed map for bundled
  defaults.
- For unknown labels, use the convention `{label}.glb` under the existing mesh
  asset directory. Keep existing bundled standard extents in the map so current
  behavior does not visually jump.
- Change mesh dedupe in `LandscapeNode::appendUniqueMeshes()` from enum equality
  to `label` equality.

Spawn fields will be stored and delivered in chunks, but not consumed by
`PlanetActor::spawnMeshes()` yet. Runtime spawning can be implemented later by
the game/client using the stored field metadata.

## Design Record

Add a short design note under `specs/location_placement/design.md` or the
nearest existing placement spec folder covering:

- canonical string ids, no global enum
- per-chunk string table binary encoding
- cross-chunk spawn field duplication with `field_id` dedupe
- old terrain chunk cache invalidation instead of migration

## Verification

- Update C++ tests in
  `Vernon/procedual_generator/tests/landscape_generation_test.cpp`:
  - mesh-only cells store string labels
  - repeated same-label meshes dedupe correctly
  - different user-defined labels persist without enum registration
  - chunk serialization round-trips string table labels
  - spawn fields serialize/deserialize and retain field ids/spawn type labels
  - obsolete `rasterizeLayerPolygon` tests are removed or replaced with
    `assignTileData` coverage
- Add or update a Python-side test around `frontend/python/engine/scene/planet.py`
  if practical, using a fake `_impl` to assert `addSpawnField()` is called.
- Run Python placement tests:
  - `uv run pytest frontend/python/engine/location/tests/test_placement.py -q`
- Run C++ tests from the Windows build directory:
  - `cmake --build . --config Release --target tests`
  - run the relevant generated test binary or `ctest` if configured.
