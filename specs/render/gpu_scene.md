# Scene draws: GPU scene, cached draw commands, instancing

Status: proposed, for review. Replaces per-object binding sets in
`render/frame/scene_passes.cpp`; builds on VernonDSL
`specs/program/graphics_storage_reads.md` (implemented),
`proposals/program/indirect_draws.md` (proposed) and
`specs/runtime/architecture_v2.md` (sections 7 and 11).

## 1. Problem

The Editor's 1000 boxes (one mesh, one material) take about 6000 draws a
frame: 1000 depth, 1000 forward and 4000 shadow. A frame costs 5.2 ms of CPU
for 0.6 ms of GPU work: `frame.prepare` 1.1 ms (cull, sort, build a new
recording) and `invoke.execute` 3.0 ms (plan, validate, hazard-check, fill
groups, build packets, decode in the adapter), about 500 ns per draw. Every
step runs per draw and every frame, even when nothing in the scene moved.

The cause is structural, not a slow function:

- Each object owns a sealed binding set (`ObjectConstants`, `set=1`), so each
  draw binds up to five sets and no two objects can share a draw.
- The renderer rebuilds its recording every frame, so the Runtime re-plans
  and re-validates every draw every frame.

Tuning those per-draw layers (step 2b, bind-time bytes) moved cost around
without removing it: boxes went from 4.9 to 5.8 ms and was reverted.

## 2. Reference designs

| Engine | What it does | What we take |
|---|---|---|
| UE5 | `FMeshDrawCommand`s built when a primitive is added and cached per pass; GPUScene buffer of primitive data indexed by primitive ID; identical cached commands merged into instanced draws ("dynamic instancing"); primitive ID read through an instance-rate stream | cached draw commands, the object table, merging |
| Unity SRP Batcher / BatchRendererGroup | per-object data persistent on the GPU; a draw sets only an offset | no per-object binding |
| bgfx, Bitsquid/Our Machinery | stateless draw items sorted by a 64-bit key | sort keys |
| GPU-driven renderers (AC Unity, id Tech 7) | one multi-draw-indirect per state bucket; compute culling writes the arguments | phase 3 |

## 3. Binding frequencies

Every binding belongs to one frequency, and only the first three are groups:

| Frequency | Data | Storage | Rebound |
|---|---|---|---|
| Pass | view, lighting, shadow constants, shadow tile | transient group | once per pass |
| Material | material parameters, textures, opacity mask | persistent group per material instance | when the material changes in the draw order |
| Geometry | vertex and index buffers, surface data | persistent group per geometry | when the geometry changes in the draw order |
| Object | transform, object ID, flags | one row of the GPU scene table | never bound |
| Draw | which rows it draws | `first_instance`, `instance_count` | not a binding |

No group exists per object. A draw's bindings change only where its
pipeline, material or geometry differs from the previous draw's.

## 4. GPU scene

One storage buffer holds an `ObjectConstants` row per render proxy slot
(`origin_high`, `origin_low`, `rotation_scale`, `normal_matrix`, `object_id`,
`receive_shadows`, as today). Shaders read it through a TensorView table
(`graphics_storage_reads.md`).

- The buffer is persistent and grows by doubling; a removed slot's row stays
  stale until the slot is reused, since nothing references it.
- A scene delta writes only the dirty rows: they are packed into transient
  memory and scattered into the table by one copy per contiguous run.
- `validate()` checks that every live proxy's row is current: row capacity
  covers the largest live slot and no dirty slot remains after an upload.

### 4.1 Static mesh chunks

Static meshes share geometry chunks instead of owning buffers. A chunk has
fixed-capacity corner columns (position, normal, tangent, uv0, color0) and an
index column of the same row count, and one sealed geometry set. A mesh
occupies a corner range and an index range placed first-fit by a
`RangeAllocator`, which coalesces on release and has `validate()`; it draws
with `base_vertex` at its first corner and `first_index` offset by its index
base. Chunks never grow, so their sets stay valid: a mesh that fits nowhere
opens a new chunk of 64K rows, doubling per chunk up to 1M (or the mesh's
size), and an emptied chunk other than the last is dropped.

Why: a linked pass table starts a new entry at every set bind (VernonDSL
`architecture_v2.md` section 16.2), so one set per geometry made one entry
per draw. With chunks, draws of different meshes in one chunk share an
entry's host stream; PlanetWalker's scene passes went from about 22K table
entries to about 1.7K, and the HAL call from 2.4 ms to 0.9 ms.

## 5. Instance lists

Shaders reach their object through one indirection:

```python
row = instances[instance_index]
constants = objects[row]
```

`instances` is a per-frame table of `u32` object rows, laid out per pass in
draw order. A draw of N objects whose rows start at offset k in it draws with
`first_instance = k` and `instance_count = N`. The Runtime already
guarantees that `instance_index` includes `first_instance` on every backend
(`VernonRuntime.h`), which covers D3D12, where `SV_InstanceID` excludes it.

The indirection is what lets objects that are not adjacent in the GPU scene
share one instanced draw, and it is the list GPU culling compacts in phase 3.
Indirect draws use `draw_index` to find their offset instead, because they
draw with base instance 0 (`indirect_draws.md` section 1).

## 6. Cached draw commands

When a proxy is added or its geometry, materials or flags change, the
renderer builds its draw commands for each pass it draws in:

```text
DrawCommand { sort_key, pipeline, material, geometry, geometry_data,
              index range, object row, shadow tile }
```

They are stored per pass, in slots freed and reused with the proxy, so an
unchanged scene builds nothing. Per frame:

1. Cull: the visible commands of each pass (the CPU SIMD R-tree now, design.md
   "Chunked culling"; GPU in phase 3).
2. Sort by a 64-bit key: tile, pipeline, material, geometry for opaque passes;
   depth for translucent ones.
3. Merge each run of commands with equal tile, pipeline, sets and index range
   into one instanced draw, and append its object rows to `instances`.

Translucent draws merge only when adjacent after the depth sort, so blending
order is kept. For boxes1000, the passes collapse to one depth, one forward
and one draw per shadow cascade.

## 7. Runtime: structure once, payload every frame

A pass's recording is persistent (`architecture_v2.md` section 7). Its
structure is the sequence of pipelines, sets and draws; a draw's
`instance_count`, `first_instance` and the bytes of `instances` are payload.
The visible set changing therefore edits payload only (`ProgramRecording::setDraw`
and a table upload); the structure changes only when the sequence of state buckets
does.

Requirements on the Runtime, which bound the per-frame cost by state changes
rather than objects:

- Planning, validation, hazard checks and packet building run once per
  structure revision, not per Execute.
- An Execute with an unchanged structure patches payload words, uploads the
  instance list and dirty GPU scene rows, and encodes the stored packet batch.
- Encoding a stored batch costs at most 100 ns of CPU per draw packet on
  every backend.

Pass constants stay transient groups made once per pass. No bind-time byte
path is needed, because per-draw data lives in tables.

## 8. Phases

1. **GPU scene.** `ObjectData` becomes table reads through
   `instances[instance_index]`; object sets are removed; each draw issues one
   instance. Existing golden images must match unchanged, and object ID
   picking keeps working.
2. **Cached commands and instancing.** Sections 6 and 7, with the Runtime's
   per-structure validation. This is where the draw count and the CPU time
   drop.
3. **Multi-draw indirect and GPU culling.** One `draw_indirect` per state
   bucket (`indirect_draws.md`); a compute Node culls and writes the
   arguments and `instances`.
4. **Parallel encoding,** only if a measured scene still spends over 1 ms
   encoding: passes encode separate native command lists on workers (OpenGL
   stays single-threaded).

Phases 2 and 3 run on the Vulkan high tier (architecture.md section 8.1),
which VernonDSL `proposals/performance.md` section 5 brings up on Windows and
Linux; the compatibility tier keeps phase 2's direct instanced draws.

## 8.1 Streaming as payload

A walking `PlanetWalker` frame takes 36.8 ms against 15.2 ms standing, and
80% of it is the Runtime planning, validating and hazard-checking the whole
recording again (VernonDSL `reports/benchmarks/planet_walker_frame.md`).
Tile selection and ground cover spawn and destroy world entities as the
camera moves, so the sequence of state buckets changes every frame.
Streaming therefore adds payload, not structure:

- **Buckets are persistent.** A bucket (pipeline, material, geometry kind)
  is created when its first proxy appears and kept, empty, while its pass
  lives, so a tile leaving and returning does not change the structure.
- **Streamed geometry shares buffers.** Tile patches, site meshes and kit
  modules are sub-allocated in shared vertex and index buffers per vertex
  layout, so a new tile adds GPU scene rows and index ranges, and a draw's
  geometry binding is the shared buffer.
- **Ground cover is generated on the GPU.** A compute Node scatters a leaf
  tile's clumps from its layer weights and spawn fields into the instance
  list, with the same SplitMix64 stream per finest cell as `PlanetActor`
  uses on the CPU (design.md "Ground cover"), so the grass stays the same.
  It needs 64-bit integers in kernels (VernonDSL `proposals/performance.md`
  section 4.6). Cover is then neither entities nor proxies, and walking
  spawns none.

What still changes structure (a new material, a new pipeline) records only
its own pass again (VernonDSL `specs/runtime/architecture_v2.md`
section 11), where a pass's draws are a draw stream of records checked when
written, not a recording validated every frame.

## 8.2 Phase 3: culling as one kernel

One VernonDSL kernel, `instance_cull` (`frontend/python/engine/render/cull.py`),
culls instances into the batches of section 6 on every backend. It is cooked
for the CPU and for the GPU targets; a device with compute shaders and device
draw streams (VernonDSL `architecture_v2.md` section 16.2) runs it as a
dispatch in the frame's schedule, and any other device, OpenGL 3.3 among
them, runs the CPU cook on the host's workers. Both write the same outputs,
so the renderer has one culling path and the tiers differ only in where the
outputs live.

**Per frame on the CPU, O(visible proxies):**

1. The proxy tree culls the proxies against the view and each cascade's
   casters, as before, and fits the cascades' caster reach from the proxies'
   world bounds. An instanced proxy's reach is its whole bounds, not its
   visible instances', so the cascades' depth ranges may be a little longer
   than a per-instance fit; the kernel's results never return to the CPU.
2. Each visible proxy becomes an **item**: its first instance and count in
   the instance tables, the mask of volumes that see it, its transform
   relative to the camera in f32 and, per volume, its range of
   memberships. A proxy of one instance is an item whose instance is
   accepted without a test, since the proxy tree tested it. Items carry an
   exclusive prefix of their instance counts.
3. The volumes' planes go relative to the camera in f32, each plane's
   distance loosened by the rounding the f64 to f32 conversion and the
   transform can introduce, so a culled instance is never one the f64 test
   keeps.
4. The instance count of every batch's record is zeroed, and the kernel
   runs over the items' instances.

**The kernel**, one invocation per instance of the visible items: it finds its
item by binary search over the prefix, places the instance's local bounds by
the item's transform, and for each volume of the mask that the bounds
intersect, for each membership of that volume, takes a slot with
`atomic_add` on the batch record's instance count and writes the instance's
row at the batch's offset plus that slot. Rows within a batch are therefore
in no particular order; opaque, masked and shadow draws do not depend on it.

**Persistent tables**, rebuilt with the batches or when a proxy's instances
change: instance local bounds and instance rows by proxy, the memberships by
proxy and volume (global batch indices), and each batch's row offset and
record. The translucent pass keeps CPU culling, since its draws are sorted
back to front every frame.

**Outputs by tier:**

| Tier | Records and counts | Rows |
|---|---|---|
| GPU (compute and device streams) | device buffers the passes draw as device streams | device buffer the instance sets bind |
| CPU (no compute, OpenGL 3.3) | host memory the passes draw as host streams | host memory uploaded into the rows buffer |

On the CPU tier only each batch's visible rows, the start of its range, are
copied from the kernel's output; the rest of the range keeps an earlier
frame's rows, which no draw reads. The upload is the runs that differ from
what the buffer holds, in one write, with runs fewer than 256 rows apart
merged. The rows are not sorted to make the runs shorter, even though slot
order varies between frames: sorting the visible rows costs about 2 ms a
frame on the PlanetWalker scene, far more than the upload it saves.

A pass's structure is its batches, so it records only when they are
rebuilt; a frame changes only record payload.

**Batch keys and row placement.** A rebuild groups draws by a hashed key of
their state (shadow tile, pipeline, sets, surface data, geometry buffers,
index range, group), then sorts the groups by that key, which gives the order
of section 6 without sorting every draw. Each opaque batch owns a range of
its pass's rows. A rebuild keeps the range of every batch that survives and
still fits: it stamps the ranges it keeps, frees the unstamped ones, then
allocates the missing ones, and repacks the pass when its extent exceeds
twice the rows held plus 1024. On the GPU tier an opaque pass uploads no
rows; its rows are the cull kernel's shared rows buffer at the pass's base
offset.

**Telemetry.** On the GPU tier the drawn records and the instances the view
culls live on the device. `FrameGraph::finish()` reads back the records and
the item views once the device is idle, so draw counts and culled instances
are exact after `finish()`, and a steady frame never reads them back.

Rejected alternatives:

- **Host C++ culling on the compatibility tier.** Two culling paths
  diverge; the CPU cook of the same kernel is one source, and the CPU
  runtime spreads it over workers already.
- **Returning per-instance caster reach to the CPU.** It costs a readback
  or a frame of latency for a slightly tighter cascade depth range.
- **One invocation per (instance, volume) candidate.** Building the
  candidate list is O(instances) on the CPU, which is the cost the kernel
  removes.

## 9. Targets

Measured with `--profile` on the Editor, `--no-vsync`:

| Scene | Now | Target |
|---|---|---|
| boxes1000, static | 5.2 ms frame, 3.0 ms Execute, 1.1 ms prepare, about 6000 draws | Execute under 0.3 ms, prepare under 0.3 ms, at most 10 draws |
| boxes1000, every box moving | not measured | dirty-row upload only; Execute unchanged |
| 10000 draws with distinct materials | not measured | encode under 100 ns per draw, plus a benchmark in `VernonWorldBenchmark` |
| cave + acrobot | baseline | no regression |
| PlanetWalker standing (`--no-vsync`, 1280×720, `--frame-stats`) | 0.77 ms of CPU, GPU-bound | under 1 ms of CPU |
| PlanetWalker `--walk` | 1.40 ms of CPU (worst 300-frame window 1.72 ms), GPU-bound | under 2 ms of CPU; no plan rebuild while walking |

The comparison with UE5 is structural: like UE5, a static scene builds no
draw commands per frame and merges identical draws. Phase 2 must show this
with the numbers above before phase 3 starts.

## 10. Rejected alternatives

- **Bind-time bytes per group (step 2b).** Every bind refilled its values;
  `GroupStore::bind` took 35% of Execute and boxes slowed by 0.9 ms.
- **A dynamic offset per object.** Still one bind per draw, and Vulkan
  guarantees only 8 dynamic uniform buffers per layout.
- **Push or root constants per draw.** Still a per-draw call, and OpenGL ES
  has no equivalent; the instance list gives the same per-draw selection with
  no call.
- **`first_instance` as the object row.** Only consecutive rows could share
  a draw, so merging would depend on slot allocation order.
