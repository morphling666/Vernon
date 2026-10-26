# Scene draws: GPU scene, cached draw commands, instancing

Status: proposed, for review. Replaces per-object binding sets in
`render/frame/scene_passes.cpp`; builds on VernonDSL
`specs/program/graphics_storage_reads.md` (accepted),
`specs/program/indirect_draws.md` (proposed) and
`specs/runtime/stored_plans.md` (sections 4 and 11).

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

A pass's recording is persistent (`stored_plans.md` section 4). Its
structure is the sequence of pipelines, sets and draws; a draw's
`instance_count`, `first_instance` and the bytes of `instances` are payload.
The visible set changing therefore edits payload only (`SetCommand` and a
table upload); the structure changes only when the sequence of state buckets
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

## 9. Targets

Measured with `--profile` on the Editor, `--no-vsync`:

| Scene | Now | Target |
|---|---|---|
| boxes1000, static | 5.2 ms frame, 3.0 ms Execute, 1.1 ms prepare, about 6000 draws | Execute under 0.3 ms, prepare under 0.3 ms, at most 10 draws |
| boxes1000, every box moving | not measured | dirty-row upload only; Execute unchanged |
| 10000 draws with distinct materials | not measured | encode under 100 ns per draw, plus a benchmark in `VernonWorldBenchmark` |
| cave + acrobot | baseline | no regression |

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
