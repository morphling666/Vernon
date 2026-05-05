# Terrain Pipeline Performance

This note records the optimisation work done on `PyPlanet::commit` and the
chunk storage path. It exists so the next person poking at terrain ingestion
knows what's already been fixed, what *not* to undo, and where the remaining
bottlenecks are.

## Symptom that motivated the work

`vision.py` uploads a frame, `PyPlanet::commit` ingests its 3D points and
writes one terrain chunk to disk. The first request after process start took
**~71 s** and stalled inside `LandscapeNode::fromTerrainCells` (called from
`py_landscape.cpp::PyPlanet::commit`). Subsequent requests with the same image
took **~1 s** — a 70× asymmetry that did not respond to halving the input
image resolution.

The end-to-end `commit()` time after the fixes below: **~106 ms** on the same
1080p frame, cold and warm. Roughly **670× faster** on the first call.

## Root cause #1 — O(N²) binary deserialiser

File: `Vernon/utils/serialization.h`, macro `BASIC_TYPE_DESERIALIZE` and
`Vernon/utils/serialization.cpp`, `deserialize(BinaryDeserializer&, std::string&)`.

Every basic-type read used to do:

```cpp
memcpy(&obj, s.str().data(), sizeof(Type));
s.str() = s.str().substr(sizeof(Type));   // <-- O(N) copy, every read
```

`s.str()` returns a reference to the internal `std::string binary_`. The
`substr + assign` rebuilt the buffer after every primitive read. A 2.25 MB
chunk file (256×256 height map + 256×256 confidence + 65536-entry layer
weight + meshes map) contains roughly 600 000 primitive reads, so total work
was **~600 000 × ~1 MB ≈ 650 GB of memcpy**, which on Windows clocked in at
**~65 s** for the bandwidth-bound work — exactly matching the observed 71 s.

### Fix

`BinaryDeserializer` now keeps a `std::size_t pos_` cursor and exposes a
`readBytes(dst, n)` helper that just `memcpy`'s and advances `pos_`. The
basic-type macro and the `std::string` deserialiser call `readBytes` instead
of `substr`. Reading is O(N) total; per-primitive cost is O(1).

Public surface (`reset(...)`, `str()`, `operator>>`) is unchanged, so
`BinarySerializer` callers (e.g. `serialize_test.cpp`) are unaffected.

## Root cause #2 — per-cell scratch maps in `fromTerrainCells`

File: `Vernon/procedual_generator/landscape.h`, `LandscapeNode::fromTerrainCells`.

This was *not* the bottleneck for the production frame (cells=29 in the
profiled run), but it would have been catastrophic for any high-resolution
frame, and the prior implementation also had a latent issue that polluted the
on-disk format used by Root cause #1. Worth nailing now rather than later.

The previous code did, per input grid cell:

```cpp
std::unordered_map<std::pair<u32, u32>, f32> acc_weight;
std::unordered_map<std::pair<u32, u32>, LayerWeight> layer_weight;
...
acc_weight[grid] += point.confidence;     // hash insert
layer_weight[grid] += weight;             // hash insert
...
chunk.meshes[internal_grid].insert(...);  // ALWAYS, even when meshes is empty
```

With max_lod = `lod_num - 1 + resolution_power = 24`, almost every depth pixel
falls into a unique grid cell. A 1080p frame can therefore produce millions
of cells, each triggering 3 small heap allocations into the cold Windows
process heap. Worse, the unconditional `chunk.meshes[internal_grid]` insert
populated the per-chunk mesh map with empty vectors — those then got
serialised by `flush()` into the on-disk binary, bloating the file and
amplifying Root cause #1.

### Fix

- `acc_weight` and `layer_weight` are gone. Both are computed inline as stack
  scalars (`f32 total_weight`, `LayerWeight layer_weight`) inside the same
  loop body that consumes them.
- `chunk.meshes[internal_grid]` is only touched when `cell.second` actually
  carries meshes (`update_mesh = !meshes.empty()` plus the existing
  `>2 meshes already` short-circuit).
- Two short-circuits folded together: `has_terrain` now also requires
  `total_weight > 1e-6f`, eliminating the redundant second check that
  previously appeared right before the heavy block.

A perf-note comment lives on the function so the scratch-map pattern doesn't
get reintroduced.

## Verification

Before:
```
[fromTerrainCells] total=71212 ms | cells=29 points=1068228 new=0 mem=28 stor=1 ...
[commit] TOTAL=71302.5 ms
```

After:
```
[fromTerrainCells] total=8.94 ms  | cells=38 points=1210566 new=0 mem=37 stor=1 ...
[commit] TOTAL=106.14 ms
```

The remaining ~100 ms breaks down roughly as:
- `build_cells`         ~49 ms (per-point ECEF projection + hash insert)
- `sort`                ~32 ms (per-cell sort by height)
- `fromTerrainCells`    ~10 ms (the hot loop itself)
- `flush`               ~12 ms (one chunk written to disk)
- misc / GIL / Python   ~3 ms

## Why a "first commit ever" can still hit `loadChunkFromStorage`

The terrain folder (`frontend/python/examples/robot/terrain_data/face<n>/`)
persists across process restarts. `LandscapeNode::hasChunk(index)` checks
in-memory first, then `std::filesystem::exists(...)` — a leaf chunk that was
ever flushed by *any* previous run will be found on disk and loaded via
`loadChunkFromStorage`. Counters of the form `mem=37 stor=1 new=0` therefore
mean "37 cells re-touched a chunk we already loaded this call, 1 cell was the
first to discover a chunk that lived on disk from a prior session, 0 cells
required allocating a brand-new chunk."

To force a clean run during dev, delete the `terrain_data/` folder before
starting the server.

## Future work (in rough priority order)

### 1. Downsample segmentation to depth resolution before extracting points

File: `frontend/python/examples/robot/vision.py`, `process_frame`.

Currently `vs_s, us_s = np.where(mask)` runs on the full image-resolution
segmentation, producing one point per image pixel (~2 M for 1920×1080,
~8 M for 3840×2160). The depth map is only ~640×360 ≈ 230 K unique values,
so 90+ % of those points are sampling the same depth. Downsample the
segmentation to depth resolution with `cv2.resize(..., INTER_NEAREST)` once
per frame, then `np.where` on the small mask. Expected: ~36× fewer points,
~10× faster `build_cells` + `sort`.

### 2. Use `std::nth_element` instead of `std::sort` in `commit()`

File: `Vernon/wrapper/python/src/py_landscape.cpp`, `PyPlanet::commit`.

The per-cell sort by height is only used by `fromTerrainCells` to compute the
weighted-median sample (the loop with `acc >= 0.5f * total_weight`). A full
sort is O(N log N) per cell; the weighted median needs O(N) selection. With
many points per cell this saves the ~32 ms `sort` budget.

### 3. Cap points per cell after bucketing

File: `Vernon/wrapper/python/src/py_landscape.cpp`, `PyPlanet::commit`.

After bucketing into `cells[fid][grid]`, optionally enforce
`kMaxPointsPerCell` (e.g. 4) — keep the highest-confidence samples and drop
the rest. Defends against pathological frames where many distant pixels pile
into one chunk cell.

### 4. Audit the `BinarySerializer` write path

File: `Vernon/utils/serialization.h`, `Vernon/utils/serialization.cpp`.

Writing currently uses `std::ostringstream` + an internal copy in
`StableSerializer::write`. Not a hot path today (one chunk per frame ≈ 12 ms
flush) but the same per-byte template recursion that burned us in
deserialisation could bite us if chunk size grows. Consider streaming
straight to `std::ofstream` and avoiding the intermediate string.

### 5. Track memory accounting in `fromTerrainCells`

File: `Vernon/procedual_generator/landscape.h`, `LandscapeNode::fromTerrainCells`.

`fromTerrainCells` allocates new chunks via `quad_tree_.insert(...)` but
never calls `parent_->occupyChunkMemory()`. Result: `parent_->exceedCapacity()`
is always false on this path, so `lruEvict()` is effectively a no-op for
ingestion. Either:

- Wire up `occupyChunkMemory()` after `quad_tree_.insert(index, std::move(chunk))`
  (and matching `releaseChunkMemory()` on eviction — `lruEvict` already does
  this), so eviction kicks in once enough chunks are loaded; or
- Remove the `lruEvict()` call from this path entirely if the LRU policy is
  not desired here.

The current state is a footgun: it looks like LRU is in effect, but it isn't.

### 6. Per-chunk batched writes for cache locality

File: `Vernon/procedual_generator/landscape.h`, `LandscapeNode::fromTerrainCells`.

If frame point counts grow large, the per-cell scattered writes into 256×256
Eigen matrices belonging to multiple chunks will start trashing L1/L2.
Bucket cells by `index` first and process all cells for one chunk together
to keep the working set in cache. Skip until profiles show this matters.

### 7. Replace `std::filesystem::exists` polling in `hasChunk`

File: `Vernon/procedual_generator/landscape.h`, `LandscapeNode::hasChunk`.

Currently does a real syscall every time a chunk index is not in memory.
Cache "we've checked, it doesn't exist" results, or maintain a persistent
`unordered_set<TerrainChunkId>` of on-disk chunk ids loaded once at startup.
Tiny today (a handful of new chunks per frame) but trivial to fix.
