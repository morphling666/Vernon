# Render and execution architecture (long-term)

Status: phase 2 done; later phases proposed. Replaced the `RenderSystem` pass
list, `MeshPreProcessor`, the deferred skeleton and `PlanetRenderPass`, all
deleted. Resource, Runtime and binding ownership stay as in
[design.md](design.md). VernonDSL is extended where the design needs it
(section 12); its current contract is not treated as a limit.

## 1. Problem

The legacy frame was `ShadowMapPass -> CubeMapEnvironmentPass -> ForwardPass`
over CPU-built `MeshPreProcessor` batches:

- Pass participation is hard-wired to `SurfaceMeshComponent`. Terrain has its
  own shaders and draw loop, so it never casts or receives shadows and never
  goes through forward lighting; every new geometry kind would repeat this.
- `ForwardPass::resolveShader` switches on `MaterialKind`; materials upload
  legacy uniforms and decide nothing.
- `RenderSystem` set global GL state. Only the CubeMap pilot was a Program,
  invoked alone, so nothing plans barriers or render scopes across passes.
- CPU cost grows with object count: one CPU draw per batch, CPU culling.
  PCG planets put tens of thousands of instances in view.
- Compute, Module and VJP Programs have no place in the frame.

### 1.1 Goals and non-goals

Vernon is developed by one person and driven by one shipping game
(planet-scale PCG world, robot simulation, AI NPCs). The goal is a more
advanced *foundation* than incumbent engines, not feature parity with them.

Goals:

- One Program model and one scheduler for graphics, compute, simulation and
  ML inference, which incumbents cannot retrofit.
- A differentiable frame: gradients through shading, lighting and simulation.
- Single-source, cross-platform shading in the DSL with cook-time
  composition; no permutation explosion.
- CPU cost independent of instance count; planet-scale precision.
- Correctness by construction: static frame structure, transactional
  invocations, golden and gradient tests, fuzzing.

Non-goals (until the game needs them):

- Breadth: hair, VR, console certification, cinematic tooling, a general
  editor that competes with incumbents.
- Software rasterization of sub-pixel geometry, hardware ray tracing,
  production GI. The architecture leaves the plug points (resolve stage, E5,
  E10); the game decides when.

Every feature is built when the game needs it, behind the architecture in
this document, so maturity grows without the foundation changing.

## 2. Principles

1. **The frame is a Program.** Every GPU command is a Program invocation, and
   a frame is a linked `ProgramGraph`. VernonRuntime owns hazards, barriers,
   transitions, transient aliasing, queue assignment and render-scope fusion.
   Engine never issues native GPU state; the ImGui overlay is a recorded
   pass into window surfaces ([frame_graph.md](frame_graph.md) section 17).
2. **One abstraction for every Program kind.** Graphics pipelines, compute
   kernels, Modules, VJP Programs, and non-render graphs (physics, LLM
   inference, PCG bake) share one lifecycle and one Runtime scheduler.
3. **The GPU decides what to draw.** Culling, LOD and draw generation run on
   the GPU. The CPU uploads scene deltas and per-view constants; its cost does
   not grow with instance count.
4. **Structure is tiny and stable; everything else is data.** Graph topology
   depends on settings and on the set of *Programs* (geometry kinds, shading
   models), not on objects, material instances or visibility. Relink happens
   at load or settings change, never because the scene changed.
5. **Materials are Engine assets whose code is DSL params classes.** VernonDSL
   has no material concept; it provides params classes and Structs with
   methods, generic helpers and
   static specialization. The Engine defines what a material is.
6. **Differentiable by construction where it is meaningful.** Rasterization
   produces visibility only; everything differentiable (interpolation,
   material evaluation, lighting) runs in compute, so the same frame that
   renders can produce gradients.

## 3. Layers

```text
Scene (components)        gameplay/editor state, f64 transforms
  | change events
RenderScene (CPU)         proxies, lights, views; validate()
  | delta upload (scatter)
GPUScene (GPU)            instance, cluster, material, light tables; bindless
  | per frame, all on GPU
Frame Program             culling -> visibility -> shading -> post
  | linked once per settings / Program set
ProgramGraph -> ProgramExecutable -> Instance + per-frame Invocation
  |
VernonRuntime scheduler   frame graph + physics + LLM + bake graphs, QoS
  |
VernonHal                 Vulkan, D3D12, Metal, WebGPU; OpenGL and WebGL 2 for the
                          compatibility tier
```

Dependencies point down only. Program and HAL never include Engine types.

## 4. Scene representation

### 4.1 RenderScene and proxies

Components do not render; they own proxies and push explicit updates.

```text
RenderProxy
  geometry:   GeometryHandle      (cluster source, section 5)
  material:   MaterialInstanceHandle per section
  transform:  f64 translation, f32 rotation/scale, previous transform
  bounds:     world bounds, f64 center
  flags:      Visible | CastShadow | ReceiveShadow | Selectable | Selected
              | Static (shadow-cache eligible)
  layer_mask: u32
```

- One component may own many proxies; lights, probes, sky and atmosphere are
  separate tables.
- Dense arrays with generational handles; `validate()` checks handle/slot
  consistency, GPUScene mirror indices and dirty-list coverage after
  mutations in debug and test builds.

### 4.2 GPUScene

Persistent GPU tables mirrored from RenderScene by a scatter-upload compute
node fed with that frame's dirty records: instance table, cluster tables,
material-instance parameter table, light table, and bindless resource tables
for textures and buffers. Lifetime is `persistent` (section 12, E6).

Positions are stored relative to per-instance f64 origins split into high
and low f32 parts; shaders reconstruct camera-relative positions. This is
required for the 6371 km planet and costs two vector subtractions.

## 5. Geometry kinds and cluster sources

A **geometry kind** is a DSL params class holding the buffers it reads,
with a **fetch function** method that produces a vertex from (section or
cluster, vertex index). On the high tier the fetch pulls from storage
buffers, with no fixed vertex-attribute layouts. On the compatibility tier
(section 8.2) it reads vertex attributes; the kind's cook selects the fetch
by the target cook parameter, so materials and passes see one fetch
signature on both tiers. On the high tier
every geometry kind is also a **cluster source**: content split into clusters
of up to 128 triangles with bounds and normal cones. Cluster data is added in
phase 5; until then (compatibility tier, phases 1–4) each mesh section is drawn
whole through the same fetch function, so materials and passes do not change
when clusters arrive. Geometry kinds are a registry keyed by type identity,
fed by mesh resources, loaded from cooked assets or built at runtime, rather
than editing meshes ([../architecture.md](../architecture.md) sections 5
and 6).

| Geometry kind | Clusters | Fetch function |
|---|---|---|
| Static mesh | cooked offline, cluster LOD hierarchy | decode quantized position/normal/UV |
| Skinned mesh | cooked; positions rewritten each frame by a skinning compute node | read skinned position buffer (compatibility tier: skin inline in the fetch from joint attributes and a uniform palette) |
| Instanced foliage/props | static mesh clusters, many instances | static fetch + instance transform |
| Terrain | procedural: one cluster per patch per LOD on the shared grid | map grid to cube-sphere face, displace from height page array |

The geometry kind, not the material, decides where positions come from. This
is the long-term answer to "terrain cannot use the forward pipeline": terrain
is one more fetch function, and every pass that rasterizes clusters (main
visibility, shadows, picking) gets terrain for free with exactly matching
displacement.

Mesh LOD uses a cluster DAG with error-bounded simplification (Karis,
"Nanite", SIGGRAPH 2021); clusters are cooked offline with a
meshoptimizer-class builder. Terrain LOD reuses the existing quadtree
semantics, but selection runs on the GPU from the height pages.

## 6. Materials

```text
Material (Engine asset, *.material.json)
  domain:        Surface | Decal | PostProcess | UI
  blend:         Opaque | Masked | Translucent | Additive
  surface type:  type identity of a DSL @vd.params: a params Struct
                 (the parameter schema), its textures and samplers, and
                 method surface(SurfaceInputs) -> surface output Struct
  opacity_mask:  standardized (texture + channel + cutoff) for Masked
  parameters:    values for every params field, mirroring its shape

MaterialInstance (Engine asset, *.material_instance.json)
  material + parameter overrides; one row in the GPUScene material table
```

The **shading model is owned by the surface type**: it is the surface output
Struct, whose `shade()` method the context templates call. `DefaultLit`,
`Unlit`, `Terrain`, `Foliage`, `Water` and `Subsurface` are surface output
types in the shader library, not an Engine enum, so a surface type cannot
pair its output with the wrong lighting code and adding a shading model needs
no Engine change.

- **Parameters are data.** A material instance is a row in a GPU table with
  bindless texture indices. Adding instances never creates Programs, nodes or
  pipelines. Until bindless (E3), the compatibility tier binds each instance's
  params Struct and textures through the params class; with E3, typed
  handles let the params Struct hold the texture references and become the
  table row type.
- **Surface code is a DSL params class** in the Engine shader library
  (`frontend/python/engine/render/shader/`) or in content. Most materials are
  parameter sets of a few library surface types (DefaultLit, Terrain,
  Foliage, Water, Unlit). Custom surface types are allowed and cost one
  Program per context each.
- **One surface type, many contexts.** Context templates (visibility-buffer
  resolve and texture baking in compute, forward and translucent fragments,
  masked raster for opacity only) take the surface type and the geometry
  type as type-valued specializations, so a library template never imports
  content. The cooker enumerates the variants each context needs, and the
  VJP of a context serves material fitting. This is why surface code lives
  in the DSL and not in an Engine shading language.
- **Masked opacity is standardized data**, so masked materials use one
  generic masked raster Program per geometry kind instead of one per material.
  Materials with arbitrary opacity code get their own raster Program. The
  masked raster Program needs fragment discard (E12).
- **No material-driven vertex displacement.** Displacement belongs to the
  geometry kind (terrain). This keeps shadows and visibility consistent and
  raster Programs few.
- Composition is static specialization of library templates by type (E4);
  VernonDSL learns no material concept.
- Components hold MaterialInstances. Importers map unlit colors to `Unlit`,
  and Phong and PBR parameters to `DefaultLit` (Phong exponents become
  microfacet roughness); Blinn-Phong shading is dropped (design.md,
  "Surface materials built in code").

## 7. Pass participation

Capability is the conjunction of component flags, material traits and
geometry kind, evaluated on the GPU per instance during culling:

| View / pass | Instance filter | Program axis |
|---|---|---|
| Main visibility | `Visible`, blend in {Opaque, Masked} | geometry kind x {opaque, masked} |
| Shadow pages | `CastShadow`, blend in {Opaque, Masked} | geometry kind x {opaque, masked} |
| Translucent | `Visible`, blend in {Translucent, Additive} | material surface x geometry kind |
| Picking | `Selectable` | none: reads the visibility buffer |
| Outline | `Selected` | none: compute over the visibility buffer and selection bits |

The Program axis column is the whole structural footprint: node and pipeline
count scales with geometry kinds and distinct surface types, both of
which content controls, never with object, material-instance or instance
count.

## 8. Frame pipeline

### 8.1 High tier (Vulkan, D3D12, Metal, WebGPU)

```text
upload      GPUScene scatter of dirty records                  compute
skin        skinned clusters                                   compute
terrain     GPU quadtree LOD select -> terrain cluster list    compute
atmosphere  transmittance / multi-scatter / sky-view LUTs      compute
cull 1      instances + clusters vs frustum and last-frame HZB  compute -> indirect args
raster 1    visibility buffer: R32Uint (cluster, triangle) + depth recorded pass (indirect)
hzb         build HZB from the phase-1 depth                   compute
cull 2      phase-1 rejects vs new HZB (two-phase occlusion)   compute -> indirect args
raster 2    visibility buffer, continued                       recorded pass (indirect)
shadows     virtual shadow maps: mark pages from depth, cull,  compute + recorded pass
            raster uncached pages; static pages cached
lights      clustered (froxel) light lists                     compute
classify    per-tile shading-model / material bins             compute -> indirect args
resolve     per material Program: reconstruct barycentrics and compute (indirect)
            derivatives, evaluate surface + lighting -> HDR
sky         sky and aerial perspective from atmosphere LUTs    compute
translucent sorted forward draws over HDR                     recorded pass (host-sorted)
post        Module: TSR/TAA, bloom, tonemap, display resolve   module
editor      outline, gizmos, debug draw                        compute + recorded pass
```

Key choices:

- **Visibility buffer + deferred material evaluation** (Burns and Hunt, "The
  Visibility Buffer", JCGT 2013): raster cost is independent of material
  complexity, there is no G-buffer bandwidth, no material overdraw, and
  material evaluation runs in compute, which is what makes it differentiable
  (section 10) and reusable for baking. Rejected: classic deferred (G-buffer
  bandwidth, a fixed material model) and forward+ as the main path
  (overdraw times material cost, MSAA is the only advantage and TSR replaces
  it).
- **GPU-driven two-phase occlusion culling** (Haar and Aaltonen, "GPU-Driven
  Rendering Pipelines", SIGGRAPH 2015; Wihlidal, GDC 2016): CPU cost is
  constant in instance count, which PCG cities on a planet need.
- **Virtual shadow maps** (16k virtual resolution, page table plus physical
  page pool, static-page caching): one technique from the close range to the
  horizon, and caching pays off because PCG content is mostly static.
  Rejected: CSM (resolution falls apart at planet scale and it has no
  caching).
- **Physically based atmosphere** (Hillaire, "A Scalable and Production Ready
  Sky and Atmosphere Rendering Technique", EGSR 2020): planets need correct
  aerial perspective from ground to orbit.
- **Translucency is forward and sorted on the host**: one recorded pass whose
  draws switch pipelines per object (E1), giving correct cross-material
  order. Translucent proxies are a small set, so the host sort is the one
  deliberate exception to CPU cost independent of instance count; it removes
  any need for GPU pipeline switching. Weighted blended OIT is only an
  optional blend mode for particles.
- Picking reads the visibility buffer at the cursor; no extra pass.

The visibility buffer is hardware-rasterized: a 32-bit color target holding
(index into this frame's visible-cluster list, which stores instance and
cluster; triangle index within the cluster, 7 bits for 128 triangles) behind
an ordinary depth test. It needs no image atomics. 64-bit atomics
matter only for a later software rasterizer of sub-pixel triangles (Nanite
style), an optional optimization rather than a tier requirement.

**Apple GPUs (macOS and iOS) run the high tier.** Every primitive maps to
Metal: argument buffers for bindless (E3) and per-group bindings (E1),
indirect draw and dispatch (E2), and optionally object/mesh shaders (E10). One renderer on every platform beats a
mobile-specific path. On tile-based GPUs the extra cost is storing the
visibility buffer and depth to memory (about 8 bytes per pixel) instead of
keeping a forward pass on-chip. That is smaller than a G-buffer and is paid
back by zero material overdraw. Mobile differences are settings, not tiers:
render scale under TSR, shadow page budget, light-cluster resolution. The
minimum Apple GPU family is fixed by E3 argument-buffer tier 2 and is pinned
against Apple's Metal feature set tables when the Metal backend lands.

### 8.2 Compatibility tier (OpenGL 3.3, OpenGL ES 3.0, WebGL 2)

The same frame graph shape with: host-recorded draws instead of GPU
culling, a forward opaque pass instead of visibility plus resolve (the
forward Programs already exist for translucency), and CSM instead of virtual
shadow maps. The forward opaque pass also writes the same 32-bit ID target as
an extra color output, so picking and outline work identically on both tiers.

It is a shipping tier, not a development stopgap: the robot's Jetson Nano
(Ubuntu 18.04) and other embedded Linux boards, Android devices without
Vulkan, and browsers without WebGPU run it. Its floor is GLSL 330 / GLSL ES
300, so it uses **no compute and no storage buffers**:

- Geometry kinds fetch from vertex attributes (section 5).
- Light lists are replaced by a bounded light array per draw.
- Skinning runs in the vertex stage (section 5).
- Every other compute pass either has a compatibility implementation or is
  absent on this tier (section 8.3).

Two tiers only. A third, GL 4.3 tier (compute and storage, no bindless or
indirect) was rejected: it would add a frame template, cooked Program set and
golden image set for desktop GL alone, which the high tier covers through
Vulkan on the same hardware. Godot draws the same line: one OpenGL
Compatibility renderer below its Vulkan-class renderers.

### 8.3 Tier selection and tier-specific code

- **Build options and macros decide only which backends are compiled in**
  (Metal on Apple platforms, Vulkan where its SDK exists), never which
  features run. One binary meets more than one tier (desktop GL on old and
  new GPUs, a wasm build on WebGPU or WebGL 2), so the tier is a runtime
  value.
- **The tier is chosen once from device capabilities**, when the FrameGraph
  links, with an override that forces the compatibility tier on a capable
  device (tests, and a Jetson that prefers its GL driver).
- **A tier is a FrameGraph template**: the list of frame features it
  composes. Each feature declares the capabilities it needs (compute,
  vertex-stage storage, indirect draw, bindless), and `FrameGraph::compile`
  rejects a template with a feature its tier cannot run, so a mismatch fails
  at compile rather than on a device. Passes contain no capability branches.
- **Tier-specific Programs are cooked under `pipelines/<tier>/`** (and
  `programs/<tier>/` once materials differ by tier, phase 6); a Program both
  tiers run keeps its untiered id and cooks once, for the compatibility
  floor, so no identical copy is cooked twice. Shared VernonDSL library code
  (surfaces, shading models, sky math, tone mapping) is written once; only
  entry points and geometry fetch differ. The Runtime never selects
  variants.
- **Each feature chooses, per tier, the implementation that is best there**:
  one shared implementation when it is already the best on both tiers, a
  tier-specific one (compute on the high tier, fragment passes on the
  compatibility tier) when the tiers differ, or none. With two tiers a
  feature has at most two implementations, and shared VernonDSL library
  code keeps them from duplicating the math.
- **A feature may be absent on the compatibility tier** when it really needs
  compute. Absence is declared by the feature, not decided by a pass at run
  time, and the feature also declares the default its outputs take when
  absent (for example fixed exposure when auto exposure is absent), so
  consumers never branch on whether it ran.
- **Both tiers run on development machines**: the compatibility tier on a
  real GL 3.3 core context, so GLSL 330 is exercised rather than emulated
  (section 14). A frame golden the tiers render differently is kept under
  `golden/compatibility/` with the same name; the others are shared.

### 8.4 Recorded passes

A **recorded pass** (E1, `VernonDSL/specs/program/recorded_draws.md`) is the
only way geometry is drawn. It is one graphics node whose content is recorded
per invocation:

- The node fixes the pass: attachments, load/store, render area, the
  resources it writes, and pass-wide bindings such as view constants. Its
  hazard plan is static and the whole pass is one render scope.
- Each frame records pipeline binds, binding-set binds, dynamic state and
  draws, executed in recording order. The Engine sorts before recording:
  by pipeline for opaque passes, back to front for translucency.
- **Pipelines** are cooked material and geometry Programs prepared against
  the node. Loading a surface type prepares pipelines; it never relinks.
- **Binding sets** are sealed per-draw bindings: one per mesh section for
  geometry, one per material instance. One geometry set serves the depth,
  shadow and forward passes.
- Per-draw resources are read-only within the frame invocation; anything
  written in the frame is a pass-wide binding of the node.

Rejected: a node per draw or per pipeline (topology would follow content and
interleaved translucency would contradict attachment order), pipeline tables
as Program Values, and GPU pipeline switching. GPU-driven passes (phase 5)
record one indirect draw per pipeline, with argument and count buffers as
static node accesses written by culling (E2), and fetch per-object resources
through resource tables (E3).

## 9. FrameGraph and compilation

`FrameGraph` is the Engine's logical frame: views, resources (transient,
imported, persistent history), nodes (compute, recorded pass, Module, VJP,
host) and tier template. `FrameGraph::compile()` emits one `ProgramGraph`:

- One node per row of section 8.1, except `resolve`, which is one indirect
  dispatch node per loaded material Program (zero work when no tile uses it).
  Recorded-pass pipelines are prepared from the cooked geometry kinds and
  material Programs currently loaded and are not part of the graph.
- Value and Storage edges for every producer-consumer pair (indirect args,
  HZB, visibility buffer, page tables, HDR).
- Transients become graph-owned `invocation` Storage (Runtime aliasing);
  history buffers, GPUScene and the shadow page pool are `persistent`.
- The structural hash covers tier, settings, the resolve Program set and
  resource formats. Linked executables are cached by hash; relink is
  asynchronous and swaps at a frame boundary.
- Per frame: bind view constants and the dirty-record upload, record each
  pass (every draw on the compatibility tier; translucency and one indirect draw
  per pipeline on the high tier), invoke, commit. Nothing else changes per
  frame on the CPU.
- `FrameGraph::validate()` checks single producers for transients, export
  coverage, that every loaded material has a prepared pipeline for each pass
  its blend enters, and tier-capability match.

Host nodes exist only for host-side work the GPU cannot do (input to the
upload, readbacks for gameplay queries). They split the frame into segments;
the default frame has one segment.

## 10. Differentiable rendering

The high-tier split matches modular differentiable rasterization (Laine et
al., "Modular Primitives for High-Performance Differentiable Rendering",
SIGGRAPH Asia 2020): rasterization yields (instance, triangle, barycentric)
and is not differentiated; interpolation, material evaluation and lighting
are compute and are differentiated by the DSL VJP.

- A **differentiable frame** is the same FrameGraph with the resolve
  Programs cooked with VJP. The forward invocation retains node-local
  pullbacks; a pullback step applies them with an image-space cotangent (a
  loss gradient) and yields gradients for material parameters, lights,
  camera exposure and vertex attributes reached through interpolation.
  Because resolve reconstructs barycentrics analytically from vertex
  positions and the camera, interior gradients also reach vertex positions
  and camera parameters.
- Lights and camera feed every resolve node, so their gradients are sums
  across nodes. Node-local pullbacks stay available; graph-level gradient
  fan-in sums them inside the Runtime with a bounded operator set (zero,
  add, add into a view, zero a view). It is part of E11 and is independent
  of recorded passes.
- Visibility-edge gradients (silhouettes) need an analytic antialiasing
  primitive (same paper); it is a compute node added in phase 7, not a
  raster change.
- Uses: material and lighting fitting from photographs in the editor;
  sim-to-real camera calibration and vision training for
  `applications/robot`; inverse PCG parameter tuning.
- Graphics nodes stay primal; nothing on a derivative path is a raster node,
  by construction rather than by restriction.

## 11. One scheduler for render, simulation and inference

The frame is one Program instance among several on the same devices:

| Graph | Deadline | Examples |
|---|---|---|
| Frame | hard, per vsync | section 8 |
| Simulation | per tick | physics, cloth, robot sim |
| Inference | soft, latency target | on-device LLM for NPC dialogue, perception models |
| Background | none | PCG bake, texture bake, shadow-page cache fill |

The Runtime schedules all of them (E9): queue assignment (graphics, async
compute, transfer), priorities and deadlines so a frame preempts LLM decode
steps, per-graph memory budgets with eviction for background graphs, and
placement on remote devices for distributed graphs (server-side bake or
inference serving the same Programs). No game engine has this because none
has one Program model across graphics and ML; here it is the main
advantage, and the render design must not bypass it (no Engine-owned queues,
no private command encoders).

## 12. VernonDSL / VernonRuntime extensions

Each needs a VernonDSL spec entry (`VernonDSL/specs/`) and
cross-backend tests before the Engine phase that uses it starts. Ids are
stable names, not an order; the phase column is the order.

| Id | Extension | Needed for | Phase |
|---|---|---|---|
| E4 | Static specialization (`VernonDSL/specs/language/static_specialization.md`): static branches and `When` predicates for every specialization kind, params classes, typed method resolution, type-valued specializations | surface types x contexts, geometry kinds | 1 |
| E5 (vertex pulling) | Graphics-stage storage-buffer reads (`VernonDSL/specs/program/graphics_storage_reads.md`) | fetch functions | 1 |
| E1 | Recorded draws (`VernonDSL/specs/program/recorded_draws.md`): a graphics node is a pass whose pipelines, sealed binding sets and draws are recorded per invocation; native binding partitions per set | every geometry pass | 2 |
| E5 (part) | Integer render targets, MRT ID output, interpolation qualifiers (`VernonDSL/specs/program/integer_targets.md`) | picking IDs | 2 |
| E12 | Fragment discard (`VernonDSL/specs/program/fragment_discard.md`) | masked raster | 2 |
| E13 | Pipelined submission: Execute returns after submit for in-place device plans (`VernonDSL/specs/runtime/pipelined_submission.md`) | frames in flight, E8 timing readback | 2 |
| E8 | Per-node and recorded debug groups; per-scope GPU timestamps (`VernonDSL/specs/runtime/gpu_profiling.md`) | profiling | 2 |
| E5 (arrays) | Texture arrays and array-layer views | height and layer-weight pages | 3 |
| E2 | GPU-produced counts: indirect dispatch args and recorded indirect draws whose argument and count buffers are static node accesses; zero-count indirect work is a no-op | culling, classification, resolve, GPU-driven passes | 5 |
| E3 | Bindless resource tables as typed Program Values (`ResourceTable[Texture2D]`, buffers), with residency | material rows, GPUScene | 5 |
| E6 | `persistent` Storage lifetime across invocations, plus history double-buffering | GPUScene, TSR history, shadow page cache | 5 |
| E7 | Off-thread resolve, structural caching, resolve budget for ~200-node graphs | asynchronous relink | 5 |
| E5 (rest) | Buffer atomics for page marking and binning; 64-bit image atomics optional for a future software rasterizer | virtual shadow maps, classification | 6 |
| E10 | Optional mesh-shader lowering of indirect cluster draws | fewer raster passes on capable backends | after 6 |
| E11 | VJP through Module resolve nodes with an image-space cotangent; graph-level gradient fan-in with bounded operators; analytic antialias primitive | section 10 | 7 |
| E9 | Multi-graph scheduler: queues, async compute, priorities and deadlines, memory budgets, remote placement | section 11 | 8 |

E2 and E3 together replace the indirect, multi-draw and bindless features
that the current contract rejects. They are the core of the
GPU-driven tier, but nothing before phase 5 depends on them.

## 13. Migration

Each phase keeps the build green and ends with a gate; later phases do not
start on a failed gate. The first three phases run on the existing OpenGL
backend using the compatibility tier, so the terrain viewer arrives early.

1. **Scene and materials as data.** RenderScene, proxies, flags,
   `validate()`; material assets with surface types; Engine shader
   library; E4 static specialization; E5 vertex pulling. The masked raster
   Program came with E12 in phase 2. Gate: material cook tests; proxy fuzz
   target.
2. **Compatibility-tier frame.** FrameGraph compiling to one ProgramGraph:
   host-recorded passes (E1), CSM, depth prepass with the
   masked raster Program (E12, the `masked_depth` context; done, see
   [frame_graph.md](frame_graph.md) section 6), forward opaque with ID output, sorted
   translucent, atmosphere and cube-map sky as alternative sky
   nodes, post Module (bloom, tonemap, display resolve), outline, editor debug
   draw (bounds, colliders) and ImGui as recorded passes. Rebuild the default
   graphs in `applications/robot_simulator/editor.cpp` and
   `Vernon/bindings/python/src/py_scene.cpp` on the FrameGraph. Delete legacy
   GLSL, `MeshPreProcessor`, the deferred passes and `RenderSystem` GL state.
   Gate: golden images; one render scope per pass; correct cross-material
   translucency order. Done: the legacy pass goldens were ported to the
   FrameGraph before the legacy path was deleted.

   2b. **Compatibility floor at GLSL 330** (section 8.2). Phase 2 cooked
   every built-in pipeline for GLSL 4.30 and used compute for the sky LUTs
   and post (bloom, metering) and vertex-stage storage for geometry fetch
   and debug lines. The FrameGraph gains the per-tier templates and the
   capability check; debug lines and the skinned kind's bones get
   implementations without vertex-stage storage (geometry fetch already
   binds the mesh columns as attributes, architecture.md section 10 step 3),
   and each compute feature
   gets a compatibility implementation or is declared absent there, with
   its output defaults (section 8.3). Compatibility programs cook for GLSL
   330 and GLSL ES 300. Gate: every frame golden on a GL 3.3 core context, with
   golden images regenerated only on approval; the frame tests pass on the
   Jetson Nano.
   Status: the tiers, the capability check and every implementation are
   done (design.md, "Atmosphere" and "Post-processing"; frame_graph.md
   section 14). Bones read a texture and debug lines and ImGui read
   attributes; the LUTs and bloom are fragment passes on both tiers; the
   aerial perspective is a compute volume or a fragment atlas, and metering
   is absent on the compatibility tier with fixed exposure in its place.
   The frame tests run on a GL 3.3 core context as well (section 14) and
   match the existing goldens, so no compatibility golden set was needed;
   the Jetson run remains.
3. **Terrain**, the third value of the `GeometryKind` enum (the registry
   comes later, architecture.md section 10 step 7). Terrain fetch function, height and layer-weight page arrays
   (E5 arrays), `Terrain` shading model, `PlanetActor` proxies
   (`PlanetRenderPass` is already deleted); `applications/robot/terrain_viewer.py` renders baked
   PCG tiles. Gate: terrain lit and shadowed; terrain and site meshes shadow
   each other.
   Status: done (design.md, "Terrain"; scene/design.md, "Planet actor").
   Pages are per-patch 2D textures; the page arrays move to phase 5 with
   GPU terrain LOD.
4. **Vulkan and Metal backends**, first running the compatibility-tier
   frame (this also restores macOS development). Follows engine steps 4, 5
   and 7 (architecture.md section 10). Gate: phase 2 and 3 images on both.
5. **GPU-driven.** GPUScene, E2/E3/E6, cluster cooking, GPU terrain LOD
   with E5 height and layer-weight page arrays,
   two-phase occlusion culling, GPU-generated indirect draws. Gate: identical images;
   CPU frame time flat from 1k to 100k instances.
6. **High tier.** Vertex pulling from the mesh columns in place (after a
   measurement on skinned meshes), visibility buffer, classification, resolve,
   virtual shadow maps, TSR, SSAO as a compute node, as the high-tier
   template selected by capability (section 8.3). Gate: per-material
   parity against the compatibility tier; GPU time budget on reference scenes.
7. **Differentiable frame.** E11; pullback steps; antialias primitive.
   Gate: gradients match finite differences on a fixture scene; a
   material-fitting demo converges.
8. **Unified scheduler.** E9 with the frame and an LLM inference graph
   sharing a device. Gate: no missed frames under concurrent decode at the
   target frame rate.

## 14. Testing

- `validate()` on RenderScene, GPUScene mirrors and FrameGraph after
  mutations; fuzz targets (`*_fuzz_target.cpp`) for proxy churn and dirty
  uploads.
- **A device matrix**, as VernonDSL's backend matrix: the rows of
  `VERNON_TEST_DEVICES` (`cmake/VernonTestDevices.cmake`) are `opengl`, the
  newest core context, and `opengl33`, capped at the compatibility floor.
  macOS has no `opengl33` row: it creates a 4.1 core context whatever version
  is asked for, so the device cannot be capped there, and its `opengl` row
  already lacks compute and runs the compatibility tier.
  `vernon_add_gpu_tests` registers each GPU test once per row as
  `<test>@<device>`, run with `--vernon-device=<device>`, optionally narrowed
  by a per-row filter (only the frame tests run on `opengl33`). The shared
  GPU test main sets the process's device preference before any window
  creates the device; a test that needs a capability the row lacks skips
  through `VERNON_REQUIRE_DEVICE`. Vulkan and Metal become rows (phase 4).
- A missing golden image fails and writes `<name>_actual.png`; goldens are
  written only with `UPDATE_GOLDEN` set.
- GPU culling verified against a CPU reference cull on recorded scenes.
- Golden images per tier and backend with `assets/tests/models/`,
  `assets/builtin/models/` and a baked terrain tile fixture; cross-tier
  parity per material.
- Cooker: variant enumeration, reflection mismatches, missing Programs.
- Gradients against finite differences for every differentiable resolve
  Program.
- Structure stability: a scripted fly-through over streaming terrain and
  PCG spawning asserts zero relinks.

## 15. Open questions

- Whether to add an on-chip resolve variant for tile-based GPUs (Metal tile
  shaders resolving the visibility buffer inside the render pass). Only an
  optimization; measure the memory round trip on iPhone in phase 6 first.
- Global illumination: probe-based (DDGI-class) versus screen-space. Out of
  scope until phase 6; the resolve stage is where it plugs in.
- Python control of the frame: C++ FrameGraph templates with Python
  settings, until an application needs a custom pipeline.

## 16. Implementation hand-off

Repositories: Engine in this repo; VernonDSL (compiler, Runtime, Program
specs) in `C:/Users/12825/VernonDSL`, consumed through
`cmake/IncludeProgram.cmake`. Extensions from section 12 are specified and
tested in VernonDSL first; Engine code uses them only after they land.

Legacy code and its fate. Everything below except the cube-map pipeline is
deleted; the entries that name a replacement say where its role went or will
go.

| Legacy | Fate |
|---|---|
| `Vernon/render/render_system.*`, `render_pass*`, `mesh_render_pass.*`, `render_target_scope.*` | replaced by `FrameGraph` (phase 2) |
| `Vernon/render/execution_graph.*`, `executable_node.*`, `backend::ImmediateTargets` | replaced by `FrameGraph` host scheduling (phase 2) |
| `pass/mesh_preprocessor.*`, `render_group.*` | replaced by RenderScene + recorded passes (phase 2) |
| `pass/forward_shading.*`, `csm.*`, `bloom.*`, `outline_pass.*` | re-expressed as compatibility-tier nodes (phase 2) |
| `pass/coord_shading.*` (transform gizmo) | ImGuizmo draws the gizmo in the UI (phase 2) |
| `bound_renderer.*`, `collider_renderer.*` | editor recorded passes (phase 2) |
| `pass/deferred_shading.*` | no replacement |
| `pass/IBL.*`, `material/pbr_precompute.*`, `material/brdf.*`, `render/prt.*` (spherical harmonics) | environment prefiltering and SH projection return as compute nodes when image-based lighting is needed |
| `pass/ssao.*` | compute node (phase 6) |
| `pass/terrain_pass.*`, `PlanetRenderPass` | terrain geometry kind (phase 3) |
| `material/material.*`, `MaterialLibraryProvider`, `MaterialLoader` | material assets and instances (phase 1, slice 5) |
| `shader/library.py`, `blinnphong.py`, `glsl_generator.py`, `Shader`, `ShaderProvider` | VernonDSL Programs (phase 2) |
| `frontend/python/engine/render/shader/cube_map.py` | kept: the reference DSL pipeline |

Working rules:

- Phase 1 starts with the E4 spec in VernonDSL, then RenderScene and
  materials in the Engine.
- Record non-obvious decisions taken during implementation in
  `specs/render/design.md`; this document changes only if an architectural
  decision changes.
- Every gate in section 13 is an automated test, not a manual check.
