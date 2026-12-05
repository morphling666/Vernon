---
name: Placement Persistence
overview: Rebuild placement query indexes from authoritative source data instead of serializing derived indexes. On restart, rebuild `RegionMap` from OSM/cache and rebuild `MeshFootprintIndex` from compact C++ chunk mesh arrays plus gameplay tombstones.
todos:
  - id: mesh-footprint-arrays-api
    content: Add a native/Python `load_tile_mesh_footprint_arrays(tile_index)` API that returns compact arrays for active chunk meshes.
    status: pending
  - id: runtime-index-rebuild
    content: Add a tile-load helper that rebuilds `RegionMap` from GIS features and `MeshFootprintIndex` from chunk footprint arrays.
    status: pending
  - id: gameplay-tombstones
    content: Persist gameplay mutation/tombstone records for removed or changed objects using stable `fid/global_u/global_v` ids.
    status: pending
  - id: runtime-placement-conflicts
    content: Use the rebuilt footprint index during runtime add/remove placement so new objects avoid existing chunk meshes.
    status: pending
  - id: tests
    content: Add restart simulation tests proving runtime placement avoids persisted chunk meshes and ignores tombstoned removed meshes.
    status: pending
isProject: false
---

# Placement Persistence Plan

## Recommendation
Do not serialize `RegionMap` or `MeshFootprintIndex` directly.

They are derived, version-sensitive acceleration structures:
- `RegionMap` is derived from `GISFeature`, `GlobalPosition`, `PlacementConfig`, and `clip_bounds` in `frontend/python/engine/location/placement/region_map.py`.
- `MeshFootprintIndex` is derived from active mesh footprint records plus `PlacementConfig.theme_library` in `frontend/python/engine/location/placement/footprint.py`.

Persist authoritative gameplay mutations, and rebuild indexes from authoritative source data after restart.

## Target Design
- Keep `RegionMap` Python-side and rebuild it from cached OSM/GIS features for the LOD13 tile.
- Add a compact native bridge:

```python
planet.load_tile_mesh_footprint_arrays(tile_index)
```

- The API should return structure-of-arrays data for active chunk meshes, not full Python objects:
  - `fid: np.ndarray[uint32]`
  - `global_u: np.ndarray[uint32]`
  - `global_v: np.ndarray[uint32]`
  - `label` or `label_id`
  - `size_scale: np.ndarray[float32]`
  - `yaw: np.ndarray[float32]`
- Payload is not needed for footprint conflict checks and should be omitted unless gameplay logic explicitly needs it.
- Rebuild `MeshFootprintIndex` from these arrays by converting `(fid, global_u, global_v)` to the current anchor-local ENU center, then calling the existing footprint helpers.
- Persist only gameplay mutation records:
  - removed/cut mesh tombstones
  - changed runtime objects
  - active runtime-only meshes/spawn fields not yet committed into chunk storage

## Stable Instance Id
Use the finest-grid cell as the stable gameplay id:

```text
mesh_id = (fid, global_u, global_v)
```

This matches C++ terrain chunk storage:

```cpp
std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
```

For gameplay mutation, enforce one mutable gameplay object per `(fid, global_u, global_v)`. The `vector<MeshMetaData>` can remain for engine flexibility and decorative meshes, but gameplay remove/update should not require a sub-slot unless we later decide to support multiple mutable objects in one finest-grid cell.

## Restart Flow

```mermaid
flowchart TD
    osmCache["OSM Cache"] --> regionMap["Rebuild RegionMap"]
    chunkStorage["C++ Chunk Meshes"] --> footprintArrays["load_tile_mesh_footprint_arrays"]
    tombstones["Gameplay Tombstones"] --> activeFilter["Filter Removed Mesh IDs"]
    footprintArrays --> activeFilter
    activeFilter --> footprintIndex["Rebuild MeshFootprintIndex"]
    regionMap --> placementContext["PlacementContext"]
    footprintIndex --> placementContext
    placementContext --> runtimePlacement["Runtime Add/Remove Checks"]
    runtimePlacement --> tombstones
    runtimePlacement --> chunkStorage
```

## Why Not Serialize Indexes
- `RegionMap` contains NumPy arrays and derived segment/bounds data; if geometry code changes, old serialized objects can become stale.
- `MeshFootprintIndex` cell layout depends on grid size, clip bounds, footprint rules, and theme assets; persisted cells can silently become wrong after config/code changes.
- Rebuilding is cheap for one LOD13 tile: a 32x32 broadphase grid is bounded and deterministic.
- Returning compact arrays avoids thousands of Python wrapper objects while keeping C++ ownership safe.

## Implementation Notes
- Prefer array output over exposing `TerrainChunk*` to Python. A raw pointer would couple Python to C++ cache lifetime and internal map layout.
- Start with labels as Python strings for simplicity. If profiling shows string conversion is costly, add label ids or interned labels later.
- The footprint position should match render position: derive local ENU from the same `(fid, global_u, global_v)` cell center that `PlanetActor::spawnMeshes()` uses.
