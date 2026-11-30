# Render resource design

Overall render architecture (scene proxies, materials, passes, frame graph):
[architecture.md](architecture.md). This file covers resources and Runtime.

## Target hardware architecture

Vernon rendering sits on VernonDSL's two lower layers
(VernonDSL `specs/runtime/architecture_v2.md`):

- The HAL (`VernonHal.h`) owns devices, buffers, images, views, samplers,
  surfaces, host transfers and timeline points.
- Linked schedules (`VernonSchedule.h`) own ProgramAsset reflection, binding
  plans and command recording; the HAL device records and submits them.

Every frame is a [FrameGraph](frame_graph.md) of Program passes; the name
`RenderGraph` belongs only to its declarative pass and texture graph
(frame_graph.md section 14). Material, Scene, and asset policy remain Engine
systems and must not move into VernonDSL. Engine resources hold HAL objects
directly, so Runtime programs and Engine resources share one allocation and
state tracker.

The Engine issues no pipeline state of its own (`glEnable`, blend, depth,
scissor, write masks, framebuffer scopes). That state is cooked into each
Program and applied by the HAL device on every draw, which restores nothing
afterwards; any Engine draw outside a Program would inherit whatever the
previous Program left.

Engine texture storage talks to the `VernonHalDevice` directly; there is no
Engine `Device` resource CRUD layer. CUDA is compute-only; Vulkan and
OpenGL provide compute and graphics on one device (OpenGL 3.3 runs compute
on the CPU device). There is no Engine-side ComputeDevice root.

## Engine Runtime

`backend::Runtime` is the process-local Engine Runtime shared by graphics and
compute Program paths. It owns the `VernonRhiDevice` and the Program runtime
context. Its public header is
backend-neutral; OpenGL bootstrap lives only in the Runtime `.cpp`.

Render texture policy types (`TextureStorage`, resident/virtual implementations)
live in `render`. Process-local defaults are `defaultResidentStorage()` /
`defaultVirtualStorage()`: lazily bound to `Runtime::rhiDevice()`, flushed each
frame through a Runtime frame-end hook (`Runtime::flush()`), and released through
a pre-shutdown hook. Window/tests only call `Runtime::initialize` / `flush` /
`shutdown`; they do not bootstrap texture storage.

Vernon always links the common Program runtime. Backend-specific ownership and
code paths are compiled only when `Vernon::Runtime` exports a
`VERNON_HAS_<BACKEND>_RUNTIME` macro; whether a graphics device's Programs are
cooked, and so whether a process may ask for it, is
`VERNON_COOKS_<TARGET>_PROGRAMS` (`program/design.md`).

Only one native `MainWindow` may exist at a time. `Application` initializes
`backend::Runtime` before any window (`app/design.md`); for OpenGL the runtime
creates the context on a hidden window, and `MainWindow` makes that same context
current on its visible window, which presents on the runtime's device and fails
to open without one. `Application` first destroys systems; `GUI` then destroys
UI and asset GPU resources before the `MainWindow`, and the application shuts
the asset service and then the runtime down last. A completed shutdown permits
a later application or test to initialize a new runtime.

`ProgramProvider` finds a Program by its id: the copy of `a/b/name` is the
version-1 bundle `a/b/name/name.program.json` under a mounted root (see
`specs/program.md`). A copy is inspected for its target and loaded on its
Program's first load, with its parent directory so VernonRuntime alone resolves
and validates external artifacts.
OpenGL/OpenGL ES programs use the graphics runtime context, while CPU and CUDA
use provider-owned contexts created on first use. Assets, executables,
invocations, and persistent tensors retain shared runtime state so native
handles are destroyed before their context. Provider shutdown clears bundle
assets before releasing its context references.

## Persistent Program tensors

`ProgramTensor` is a move-only, context-bound runtime allocation. It stores
its reflected dtype/access, shape, and contiguous byte strides, and rejects
zero or overflowing shapes and out-of-range transfers. Creation through a
resolved executable validates reflected static shape; persistent binding additionally
rejects dtype, access, shape, kind, and context mismatches.

CUDA tensors use runtime allocation and host copies and may be uploaded and
downloaded across multiple invocations. OpenGL engine buffers remain separate
engine allocations because runtime allocation is not an engine-owned OpenGL
buffer substitute.

CPU AOT programs use the same persistent tensor and invocation API. Manifests
reference content-addressed target relocatable objects. Each object registers
its own entries with Runtime from a compiler-emitted static constructor, so a
CPU Program is a manifest plus objects, like a PTX or GLSL Program is a
manifest plus modules. Runtime validates the external descriptor and resolves
the registered function rather than parsing object files. Host-native-library descriptors support Python's ephemeral
LLD-finalized execution. The provider retains the CPU runtime context until all
assets, executables, and tensors are released. CPU dispatch is
currently serial; reflected workgroup sizes are reserved for a later shared
runtime thread-pool scheduler.

Only DSL sources live in the repository. Cooked Programs are target-specific
(CPU objects are native code for one triple), so they are cooked at build time
into the binary tree with `vernon_add_program_asset`. The VernonRuntime CMake
project ships this helper, so the engine, VernonDSL's own fixtures and its
external-engine example share one cook rule:

```cmake
vernon_add_program_asset(
    ProgramTestCpuScale
    SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/programs/test_programs.py:scale"
    TARGET cpu
    OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/programs/cpu_scale")
target_link_libraries(ProgramRuntimeTests PRIVATE ProgramTestCpuScale)
```

`cmake/IncludeProgram.cmake` configures the cooker with the same VernonDSL as
the Runtime. A `VERNON_DSL_SOURCE_DIR` checkout cooks with its own Python
sources and compiler module; otherwise the project's installed vernon-lang
cooks. The helper returns an INTERFACE target, and linking it orders the
consumer after the cook. A CPU Program's object names are content hashes known
only after cooking, so the helper packs the objects into a fixed-name archive.
The target links that archive through `$<LINK_LIBRARY:WHOLE_ARCHIVE,...>`,
which propagates through static libraries to the final link. Nothing
references the registration constructors, so a plain archive link would drop
every object.

Engine built-in Programs, such as `pipelines/cube_map` from
`frontend/python/engine/render/shader/cube_map.py`, cook into
`<build>/assets/builtin/`, which mirrors the source `assets/builtin/` layout.
`createEngineAssetConfig()` mounts the authored root under `vernon_base_dir`
and the cooked root from `VERNON_COOKED_ASSET_DIR`, which `VernonApp` compiles
in. The asset service
rejects duplicate ids across mounts, so a stale cooked copy in the source tree
fails loudly instead of shadowing the build output. A packaged application
installs both roots; neither is generated at runtime.

## Texture ownership

`Texture2D`, `Texture3D`, `TextureCubeMap`, `Texture2DArray`, and
`TextureCubeArray` are values sharing one `TextureResource`. Copying
shares its allocation; creating again on one value installs a new resource only
on that value. The final resource reference asks its creating storage to release
the allocation. Allocation and device handles use generations so reused slots
reject stale handles.

`TextureStorage` owns allocation policy and deferred release while talking to
the `VernonHalDevice` directly for image, view, and sampler operations;
textures expose only HAL objects, never native API names. Cube kinds and arrays are
resident only.

`TextureStorage::upload` writes regions of a live allocation, validated
against the info it was created with, and does not regenerate mips. It exists
for ImGui's font atlas, whose updates mark rectangles of a texture that draws
recorded in earlier frames still read; recreating the atlas per update would
re-upload it whole and drop the sets that cache it. Virtual and imported
storage reject it. `ImportedTextureStorage` adopts a HAL image and view
another owner created (a surface image) and only forgets them on release.
HAL handles are objects with no registry to ask whether they still live, so
the owner releases the adoption before it destroys the image, as a surface
image is released before its present.

All five dimensions use dimension-parameterized texture, upload, and sampler
descriptors. Each `TextureUploadDescriptor` identifies one mip and array
layer, so cube faces (`cube * 6 + face`) and array layers use ordinary layer
uploads rather than special payloads. Storage translates descriptors into
HAL calls and destroys the texture view, sampler, and texture if
publication fails. Code holding a dimension-erased `TextureCreateInfo`, such as
the asset providers, creates typed textures through
`typedTextureDescriptor<D>`, which rejects any info the typed descriptor
cannot represent exactly instead of truncating layers or depth. Program image
bindings for every texture type come from one `programImageBinding` helper so
dimension and format mapping cannot diverge between call sites.

`VirtualTextureStorage` is lifecycle-compatible but deliberately creates no
resources: 2D returns `Unsupported` and 3D returns `UnsupportedDimension`.
There is no resident fallback for an explicitly virtual asset.

A `ResidentTextureStorage` may outlive its device. `vernonHalDestroyDevice`
refuses to destroy a device that still has objects. So every resident storage
registers itself, and a Runtime pre-shutdown hook releases the textures of
every storage on the device being shut down. The storage survives as an empty
object, and its textures report invalid. The Program runtime asserts on the
status `vernonHalDestroyDevice` returns, and `Runtime::shutdown` on a Program
runtime still held, so any other resource kept past shutdown (for example a
`SamplerCache` sampler) is reported at shutdown rather than leaked.

## Backend-neutral texture creation

`TextureDescriptor` describes only GPU pixel storage: extent, storage format,
usage flags, and mip count. `TextureUploadDescriptor` independently describes
transfer aspect, offset, extent, source data format and type, and payload.
`SamplerDescriptor` owns address, minification, magnification, mip filtering,
and anisotropy rules. A high-level texture may retain a `default_sampler`, but
the texture and sampler remain separate device resources.

Native constants are mapped when translating descriptors into HAL
descriptors; invalid enums fail descriptor validation before any HAL call.
`TextureFormat` names exact GPU storage formats and never derives storage from
the upload data type. `TextureDataFormat` and `TextureDataType` describe only
the source or destination transfer layout. `TextureUsage` is a bitmask matching
HAL image usage; asset uploads request transfer destination explicitly, while
runtime mip generation additionally requires transfer source. Descriptors state
their mip count explicitly: render targets and ordinary uploads default to one
level, precomputed assets publish their payload count, and runtime generation
must opt into the full count and both transfer capabilities.

Color content (diffuse, albedo, emissive maps) is stored as `rgba8_srgb`, so
the sampler decodes to linear light and filtering and mip averaging happen in
linear space. Shaders must therefore not gamma-decode color maps again
(`pow(texture(...), 2.2)`); the only encode is the final display transform.
`linear` content keeps its stored values unchanged.

## Readback

Frame attachments are FrameGraph textures (frame_graph.md); there is no
Engine render-target or framebuffer type. `captureTexture` downloads the
storage-native transfer layout the HAL requires, then quantizes to BGRA8
on the CPU for tests and tools; it does not ask the HAL to invent SDR
conversions.

Runtime sampled-texture imports cross an explicit portability boundary:
`TextureDimension` and sized color `TextureFormat` values are mapped by name to
VernonRuntime dimensions and formats. Engine and runtime enum ordinals are
independent; unsized and depth formats are rejected.
Resolved executables query Program Version 1 reflection:
dimension must match, while format is checked only when the manifest declares
the optional canonical `texture_format` constraint.
Program bindings pass HAL image views and samplers without transferring
ownership. Frame attachments pass image views through invocation
graphics controls, including floating-point scene attachments.

## Persistent Program bindings

`ProgramBindingSet` owns stable resource associations and their runtime bridge
handles. It validates reflected tensor, stream, texture, and sampler slots once,
retains engine resource ownership, and may be shared by multiple sequential
invocations. Scalars and Eigen matrices are copied into aligned binding-set
storage and changed explicitly through `update`. `ProgramInvocation` requires
a binding set and contains only render targets and draw or dispatch dimensions.
Parameter binding on invocations is intentionally unsupported.
Binding a `Texture2D`, `Texture3D`, or `TextureCubeMap` imports its texture view.
Source-declared sampler parameters remain explicit and must be bound separately
with `bind(name, descriptor)`. The texture's default sampler is available for
that binding but is not coupled to a Program parameter by naming convention.

A texture-only replacement atomically prepares a new imported texture view,
then replaces only that texture argument and retained ownership. Explicit
sampler arguments are not touched. Explicit samplers use
their own `update(name, descriptor)` overload, which requires an existing
explicit binding and replaces only that sampler argument. No sampler-slot
reflection, coupled compatibility update, or parameter naming convention is
required by the engine.

Backends lower this lifetime split independently: Vulkan descriptor sets and
Metal argument tables may persist directly; OpenGL retains imported wrappers and
sampler objects while issuing required state binds per draw; CUDA and CPU retain
validated tensor allocations while marshalling launch arguments per invocation.
Binding sets must outlive invocations created from them.

### Per-draw binding sets

A recorded pass (architecture section 8.4) binds some parameters once per
draw, which instance slot state cannot hold. `ProgramBindingSet` therefore
also seals the parameters it has bound into a VernonRuntime binding set,
validated by the same rules; there is no second binding API in the Engine.

- A sealed set is immutable. `update` on the `ProgramBindingSet` produces a
  new sealed set on the next seal; recordings that already reference the old
  one keep it alive until their invocation completes. The Runtime keeps the
  caller's host pointer instead of copying, so `seal` copies host values into
  the sealed set and retains device resources.
- `ProgramGraphicsPipeline` holds its pass and source executables, because
  the Runtime refuses to destroy an executable a pipeline or set still uses.
- Every parameter of a recorded node still needs an invocation binding: for
  a per-draw parameter it is the recording's initial binding, used by draws
  no set covers. The FrameGraph binds a set for every per-draw parameter of
  every draw, so it binds Engine-owned placeholders (a degenerate mesh, zero
  object constants, a default material) as initial bindings instead of
  asking VernonDSL to allow unbound per-draw parameters, which would touch
  the Runtime's boundary binding and pass materialization. The cost is that
  a draw missing a set draws the placeholder instead of failing, so
  `FrameGraph::validate()` checks set coverage itself. Revisit if the
  placeholders grow with the number of pass or geometry kinds.
- A recorded node leaves its draw state unset. Setting both is rejected
  instead of letting the recording silently win.
- Sets are owned by the data they describe: one per mesh section for its
  geometry params, one per material instance for its surface params.
  They are created at load or on change, never per frame.
- A set is matched to a pipeline by parameter name and reflection, so one
  geometry set serves the depth, shadow and forward pipelines.
- Shader leaves declare their native group by update frequency
  (`uniform(set=N)`, `resource(set=N)`; VernonDSL
  `specs/language/placement.md` sections 2 and 3):

  | Set | Owner | Leaves |
  |---|---|---|
  | 0 | pass | view, lighting, shadow constants, shadow atlas |
  | 1 | instances | the instance table textures of `Instances` |
  | 2 | geometry | skinning bones, terrain patch and heights, terrain surface data |
  | 3 | material | surface params and maps, `OpacityMask` |
  | 4 | shadow cascade | `ShadowCascade` |

  A binding set covering exactly one of these binds as one native object.
  A per-draw leaf left in set 0 shares it with pass-wide bindings and forces
  the Runtime to compose set 0 per draw. The cascade has its own set rather
  than joining the instance set because each shadow pass draw binds one
  cascade set per cascade, while an instance set serves every batch of its
  pass that starts at its offset.
  Vertex attributes belong to no set.
- Per-draw resources are read-only in the frame invocation. A buffer a frame
  node writes, such as skinned positions, is bound to the pass as a
  pass-wide parameter and indexed per draw, not put in a per-draw set.

## External shader artifacts

Every graphics asset is a VernonDSL Program loaded through `ProgramProvider`
from a version-1 manifest; the Engine compiles no shader source. The GLSL or
SPIR-V files remain opaque to Vernon and are resolved, verified, and consumed
by VernonRuntime.

Render integration fixtures under `Vernon/render/tests/assets/pipelines` are
complete outputs produced by the external VernonDSL cooker. Vernon CMake only
points tests at those directories; it does not build the compiler or cook
assets. `ProgramProvider` ignores retired `*.pipeline.json`, `pipeline.bundle`,
and `shader.json` files; the retained negative fixtures verify that discovery
boundary.

Program reflection and binding plans are parsed by VernonRuntime, not by
Vernon. Engine adapters map buffers and textures to reflected slots. Manifest
discovery and duplicate-ID
behavior have non-GUI coverage; tests that require a real graphics context may
still be run manually by the developer.

`ProgramTensorView` is the internal numeric binding boundary. Binding sets
retain device allocations and copy host values into aligned owned storage.
Eigen plain matrices preserve their native row/column strides in that copy.

## HDR scene alpha and the display target

The frame's HDR color keeps whatever alpha the passes blended; it is not
opacity. The display transform writes the `RGBA8UNorm` display image with
a = 1, and UI presents only that image (`SceneViewport::display()`), because
ImGui multiplies by texel alpha. `pipelines/display_resolve` is a plain HDR
copy that the frame-graph tests use as an overlay feature.

Windows are HAL surfaces that only `UiRenderer` writes: each frame its `imgui`
pass clears an acquired surface image and draws ImGui into it, and the HAL's
present blit is the only write to framebuffer 0
([frame_graph.md](frame_graph.md) section 17).

## ImGui renderer

- `ImDrawIdx` is 32-bit through `IMGUI_USER_CONFIG`
  (`app/ui/imgui_config.h`), set by the root `CMakeLists.txt` for every
  translation unit, because ImGui is a submodule whose `imconfig.h` is not
  edited and a translation unit with another `ImDrawIdx` would break the ODR.
- `ImTextureID` is the address of the shown texture's `TextureResource`. Every
  holder of a key (the frame's registrations, ImGui's managed textures, a
  window's cached set) also holds the resource, so an address cannot be reused
  while a key for it is alive.
- Texture sets are cached per window, not per renderer: a sealed set belongs
  to one pipeline, and each window's graph conforms its own. A window drops a
  cached set after a frame that did not draw it; draws already recorded retain
  the set and its texture until their frame retires, so ImGui's
  `WantDestroy` releases the atlas at once.
- The renderer does not call `RenderPlatformWindowsDefault`: the SDL3
  backend's `Platform_SwapBuffers` would swap secondary windows a second time
  after the HAL present.

## RenderScene proxies

`RenderScene` stores proxies in dense arrays for iteration and addresses them
through a slot table with generational handles. The GPUScene mirror is
indexed by **slot**, not dense position: swap-removal moves dense records but
never a slot, so removals publish one invalidated row and nothing else.
Retired slots go to a LIFO free list; a slot whose generation would wrap is
never reused.

Dirty state lives on the slot, and the dirty list holds each dirty slot
exactly once. `consumeDelta()` is the frame boundary. It returns removed slots
and updated slots; consumers apply removals first, because a slot freed and
reused in one frame appears in both. A proxy added and removed within one
frame was never published and appears in neither.

`previous_transform` is the transform at the last frame boundary. The first
`setTransform` in a frame copies the current transform to it. A proxy that
moved in the last delta and not in this one still has an older previous
transform, so `consumeDelta()` settles it (previous = current) and publishes
it once more; otherwise motion vectors of a proxy that stopped would never
reach zero.

Section materials live in one flat array; each proxy owns a span. Changing
the section count appends a new span and leaves a hole, and the array is
compacted once holes outnumber live entries. Spans therefore stay contiguous
per proxy, which is the GPU table layout.

A proxy's scale may be negative but not zero, since normals map by
`rotation * scale^-1`. **Mirrored proxies do not draw yet**: an odd number of
negative scales reverses the winding, and the depth and color pipelines cull
back faces. Drawing them needs a clockwise-front-face copy of each culled
pipeline, which VernonDSL can only give by cooking every such bundle twice,
because rasterization is static Program state; it is deferred until assets
need mirrors, and is best done as a DSL state variant sharing the compiled
shaders. The shadow pipelines cull nothing, so mirrored proxies already cast.

## Scene render tables

`RenderTables` (`scene/render_tables.h`) holds the RenderScene,
GeometryTable and MaterialInstanceTable a FrameGraph draws, mirroring a
world's mesh and material records and its derived proxies one-to-one
(scene/design.md, "Render records"). `synchronize` applies the world's
changes once per frame, so a burst of edits uploads once. A changed mesh
record is written into its row with `GeometryTable::write` when
`checkWrite` accepts it and set as a new row otherwise; a material
change rebuilds no geometry, and a slot without a material record draws
`materials/default_lit`, loaded once. Not drawn: double-sided (the frame
culls back faces), mirrored transforms' winding, point and spot lights.

## Geometry kinds

Roadmap step 7 (architecture.md section 6), built. A geometry kind is an
entry of one process-wide registry instead of a value of an enum, so a new
kind (point clouds, splats, a plugin's) adds an entry without editing
`GeometryTable`, `RenderScene` or the scene passes. StaticMesh, SkinnedMesh
and Terrain are its built-in entries, generalized from the three rather
than designed from one; each registry (`NamedRegistry`) adds its built-ins
when it is first used, so they are present before any lookup.

- **Identity is the DSL vertex group.** An entry is keyed by its vertex
  group's type identity (`frontend.python.engine.render.shader.geometry:
  StaticMesh`) and names its surface data group; the pair is the
  `GEOMETRY` variant of every material Program. `GEOMETRY_KINDS` in
  `geometry.py` stays the list the cooker builds variants for. Rows and
  keys hold a `GeometryKindId`, the address of the registered entry, so
  comparing kinds compares pointers; `geometryKind(name)` finds one and
  names an unregistered kind in its error, and a Program without the
  kind's variant fails its pipeline preparation naming the kind.
  `makeGeometry` refuses a kind that is not the registered entry of its
  name (unregistered, or an impostor of a taken name), so validating a row
  refuses it too. `material::GeometryIdentity` stays in the material
  library, which does not link the scene library;
  `geometryIdentity(kind)` in `geometry_kind_passes.h` converts.
- **Two halves, one name.** The CPU half (`render/scene/geometry_kind.h`)
  checks a description and derives a row: its sections, bind bounds and
  payload; it says whether a row can be written in place, which instance
  data a proxy of it needs and its bounds under that data, and which mesh
  attributes cooking must produce (`mesh_build`'s requirements). The frame
  half (`render/frame/geometry_kind_passes.h`) mirrors a row to the device
  and binds it. They register separately under the same name because
  `GeometryTable` must not depend on the frame graph; a row whose kind has
  no frame half, or whose frame half makes no state, fails the frame's
  synchronization naming the kind.
- **Rows keep their input and a derived payload.** A description is the
  kind, the usage and a kind-defined input (`MeshInput{mesh}`,
  `TerrainInput{patch}`), with `meshGeometry`, `skinnedMeshGeometry` and
  `terrainGeometry` making the built-in ones. `Geometry` keeps the kind,
  the input, the sections, bind bounds, usage and write count, plus a
  `GeometryPayload` the kind derives from the input and only it reads: the
  representative-corner indices and, skinned, the per-joint bounds for the
  mesh kinds; none for terrain. The input stays on the row so a
  description is recoverable (`describe`) and validation rebuilds the row
  from it and compares sections, bounds and payload (`samePayload`).
  `inputAs<T>()` and `payloadAs<T>()` check the type before handing it
  out; `geometryMesh` and `geometryPatch` read the built-in inputs.
- **Writes in place are the kind's call.** `checkWrite` requires both rows
  Dynamic and of one kind, then asks the kind; a kind that is not
  `dynamic()` makes no Dynamic rows. StaticMesh is the only dynamic
  built-in, accepting a mesh with the same corner points and sections.
- **Proxies carry kind-defined data.** `RenderProxy::kind_data` is
  a `std::shared_ptr<const GeometryKindData>` that validates itself, and
  the kind's `kindDataBounds` decides whether it is required: a kind
  without kind data refuses any, SkinnedMesh requires a `SkinPose`.
  It is immutable once shared, so mirrors and `DrawnProxy` comparison key
  it by address, and a derivation reuses the previous pose when its bones
  are equal. `setKindData` marks `ProxyDirty::KindData`. Deriving a
  `SkinPose` from a `Skin` stays in the scene, which knows the component.
- **New kind data keeps the batches when it keeps the geometry set.**
  Batches and recorded passes name geometry sets by address, and
  rebuilding them walks every proxy of the scene, so a character posed
  every frame must not rebuild them: one animated walker in the town cost
  49 ms a frame that way. SkinnedMesh writes a pose with the same joint
  count into the bones texture its set already binds (queue-ordered, as
  instance rows are), and `ScenePasses` rebuilds batches after a
  KindData-only change only when the proxy's geometry set is no longer the
  one it was batched with.
- **The frame half owns its device state.** For each row it makes a
  `GeometryRowMirror` that draws a section, returns the geometry set a
  proxy draws with (built per proxy for kinds with kind data, as
  SkinnedMesh's pose sets are), returns the color passes' surface data set,
  takes a Dynamic row's writes in place and validates itself. State shared
  across rows of a kind, such as terrain grids by resolution, lives in a
  per-`ScenePasses` `GeometryKindState` the entry makes when a row of the
  kind is first mirrored; it also drops the per-proxy mirrors of removed
  proxies. The scene passes keep the pipelines, keyed by (pass, bundle,
  kind id), the material sets, the instance table and batches, culling and
  draw order; a kind
  reaches pipelines and the material resources through the
  `GeometryPassContext` it is given. The entry declares whether its color
  draws bind a surface data set, which the passes' validation checks each
  row and draw against. `SceneTelemetry::kind_data_uploads` counts the
  per-proxy sets built.
- **A skinned proxy's set is current while its pose and its row's buffers
  are.** The pose mirror holds both and compares them by address, so a new
  revision of the row, which makes new buffers, rebuilds the set under an
  unchanged pose, and neither address can be reused while it is compared.
- **Cooking requirements move to the kind.** `buildMesh` still chooses
  SkinnedMesh exactly when a mesh has joint influences, and resolves the
  attributes the chosen kind requires. Matching a kind's optional extra
  streams against the attributes a surface reads (architecture.md section
  6) waits for the first kind with extra streams.

Built in two slices, each leaving the suite green: (1) the CPU registry,
kind-defined payloads and instance data, with the scene passes still
branching on the three built-in ids; (2) the frame halves
(`mesh_geometry_passes`, `terrain_geometry_passes`), deleting the per-kind
members of the geometry mirror and the kind switches of the scene passes.
The scene passes name StaticMesh only for their own variant: pass-wide
placeholders and the material and instance sets are shaped against it.

## Skinned meshes

The SkinnedMesh kind is a static mesh plus four joint influences per
vertex (glTF JOINTS_0 / WEIGHTS_0; later sets are dropped). Weights must be
non-negative and sum to one within 1e-5; producers renormalize, since glTF
quantizes them to 8 or 16 bits. The geometry is shared, so the pose lives on
the proxy: an immutable `SkinPose` of row-major joint matrices that map bind
pose into the proxy's local space. A consumer compares poses by pointer and
holds the one it mirrors, so an unchanged pose costs no upload and a freed
pose's address cannot alias a live one. The pose is the proxy's kind data
(see "Geometry kinds").

Posed bounds are the union of each joint's transformed box over the drawn
vertices it weights. A skinned vertex is a convex combination of its joints'
images, so the union contains it; per-joint boxes are computed once per
geometry and joints that weight nothing are skipped.

The SkinnedMesh frame half mirrors a pose as one bones texture per new
`SkinPose` and a sealed set per proxy binding the mesh, joints, weights and
bones, rebuilt when the pose or the row's buffers change. `RenderProxies`
builds bones as inverse(mesh world) x joint world x inverse bind (glTF); the
first factor cancels the proxy transform, which would otherwise apply the
shared ancestors twice. A skinned mesh without a skin shows its bind pose
through identity bones. The bones texture is `RGBA32Float`, 4 texels wide
and one row per joint, each texel a matrix row, read with `texture_load`:
the compatibility tier has no storage buffers in a vertex stage, and a
texture serves both tiers with one Program.

## Deformed meshes

The DeformedMesh kind draws a render mesh that a deformable's particles
carry (`geometry::MeshEmbedding`, from the deformable cook): a
point is a weighted sum of up to four particles plus an offset turned by the
least rotation from its cooked axis to its current one (two particles' span),
so a cable's tube keeps its radius and an embedded surface rides its tets.
The geometry holds the rest mesh and the embedding; the proxy's kind data is
an immutable `DeformedPose` of particles in the proxy's local space, compared
by pointer like a `SkinPose`. Rejected: a compute pass writing positions,
normals and tangents into a Dynamic row, which needs storage writes the
compatibility tier lacks and a pass per deformable; the vertex shader draws
on every tier, as SkinnedMesh does.

- Per corner the mesh carries its point and a ring of four neighbors cooked
  nearest +u, +v, -u and -v in the rest tangent plane (within 67.5 degrees,
  else the point itself). The vertex shader places the point and its ring,
  five embedding evaluations, and takes the normal as the cross of the
  ring's diagonals and the tangent along +u, so normals follow folds with no
  adjacency pass.
- A cloth's render mesh has a back copy, its triangles and rings reversed,
  so a one-sided material draws both faces lit from their own side.
- The particles mirror into an `RGBA32Float` texture of 1024 particles a
  row, and the previous pose into a second one for motion vectors; the
  embedding is 4 texels a point (corners, weights, offset, axis), 256 points
  a row. Posed bounds are the particles' box grown by the embedding's
  largest offset and twice the box's diagonal times the largest weight
  extrapolation, which holds every point.

## Particle meshes

The ParticleMesh kind draws a continuum's points. Each corner names its
`owner` particle, and the mesh's position is the corner's offset from it. The
vertex shader adds the offset to the particle it fetches from the same
particle textures a DeformedMesh reads. The proxy's kind data is the same
`DeformedPose`, written by `DeformablePoses` from `ContinuumState`, and the
posed bounds are the particles' box grown by the longest offset.

- `drawContinuum` gives each point a smooth octahedron, its corner normals
  along the axes, in the material slot of the point's kind. That is 8
  triangles a point, 68k for the sand bed's 8480 points, drawn by the ordinary mesh
  passes. Rejected for now: camera-facing sphere impostors, which need a
  per-pixel depth write and a pass of their own. Octahedra draw on every tier
  with the existing passes and shadows.
- The offsets are not rotated with the material. A point carries no frame,
  and a sphere has none to show.

## Dynamic geometry

`GeometryUsage::Dynamic` rows take `GeometryTable::write`: new streams of
the same vertex and index counts and the same indices, under the same
revision. A row's `writes` counter tells ScenePasses to rewrite the row's
buffers in place; a new revision still allocates new ones. Host writes
(`vernonHalBufferWrite`) are ordered on the device's timeline, so frames submitted
before a write read the old streams and one buffer set per row suffices.
Rejected: one copy per frame in flight, which the queue order makes
redundant. Only `StaticMesh` rows may be Dynamic, because a skinned mesh
deforms through its pose. Proxies cache their local bounds, so a write that
moves the bounds is followed by `RenderScene::setGeometry`.

## Terrain

The Terrain kind draws a `TerrainPatch` (`render/scene/terrain_patch.h`):
one square of a cube-sphere face as a grid of `resolution` cells per side,
displaced above the sphere, with a skirt hanging `skirt_depth` below its edges
to hide cracks against coarser neighbours. The row has one section of slot 0.

- **Positions are made on the device.** Every patch of one resolution draws
  one shared grid whose vertices carry only (column, row, skirt); the vertex
  stage (`geometry.py`'s `Terrain.fetch`) projects the face point onto the
  sphere, adds the height and takes the normal and tangent from central
  differences of neighbouring points. This is the deleted `terrain_pass`'s
  scheme, so a patch uploads two small textures and no vertex buffer.
- **Positions are relative to the patch center on the sphere**
  (`terrainPatchOrigin`). The unit-direction difference is formed from the
  small face offset instead of subtracting two directions, which would lose
  about half a meter at Earth radius in f32. The proxy transform places the
  origin, so the face matrix may stay in the planet's frame.
- **Heights are R8UNorm**, one texel per grid vertex, quantized between the
  patch's lowest and highest height (`TerrainHeightCodes`), as the old pass
  did; chosen over R16 by user decision. A step is (max - min) / 255, so
  steep patches are the coarsest; the extremes decode exactly.
- **Layer weights are RGBA8**, one texel per grid cell, sampled bilinearly
  over the patch's uv: layers 1 to 4; layer 0 takes what their sum leaves.
  They are the kind's GEOMETRY_DATA (`TerrainSurfaceData`), a set bound per
  draw, so the one terrain material instance is shared by every patch and
  material rows do not multiply with patches.
- **`TerrainSurface`** blends five layers of one `2d_array` texture by those
  weights and returns DefaultLit. Its layer uv is the patch's surface
  position in meters wrapped to [0, 1024), so layers whose tile size divides
  1024 m tile seamlessly across patches while staying precise in f32.
  Material image bindings take their dimension from the Program's
  reflection, which is what lets a material bind an array.
- **Pages are per-patch 2D textures** on the compatibility tier. Shared
  height and weight page arrays (E5) need GPU-driven terrain LOD to pay off
  and move to phase 5 (architecture.md section 10).

## Frames in flight

`FrameGraph` submits each frame asynchronously and keeps two pending, waiting
for frame f - 2 before recording frame f (VernonDSL
`pipelined_submission.md` section 14.3). The depth is fixed at two: one frame
records on the CPU while the previous one runs on the GPU, and a third would
only add latency. The Runtime retains every resource a pending frame bound,
so the engine keeps no per-frame copies of buffers, sets or attachments, and
consecutive frames share attachments in queue order. Rejected: engine-owned
fences or per-frame resource rings, which would duplicate the Runtime's
lifetime authority. Every schedule call is asynchronous, and
`ProgramScheduleCall` is the RAII handle to its work.

Programs are the exception: a pending frame's sealed sets lease the
executables they were made from, and destroying an executable fails while
such a set lives (VernonDSL `recorded_draws.md` section 4). A destroyed
`FrameGraph` therefore waits for its pending frames before its features
release their pipelines; the other order leaked the executables and kept the
HAL device from being destroyed.

Every frame requests scope timings (VernonDSL `gpu_profiling.md`), and the
wait for frame f - 2 reads them into `RenderGraphTelemetry::timings` as one
span per graphics pass and one per run of consecutive compute passes, since
the Runtime does not report which canonical nodes each compute pass became.
The two timer edges per pass cost far less than a frame, so
profiling needs no switch; devices without timers report no timings. A
missing pass scope is an error, not a gap, because every pass always runs.
Forward draws sit in one debug group per run of a material instance, labelled
with its asset id; the depth pass has no groups, since its draws share a few
pipelines and their material is only the mask. Timings are read from the
submission, so they require asynchronous completion.

## Rendering performance architecture

Measured on the Editor drawing 1000 boxes (OpenGL, NVIDIA, no vsync): 7.6 ms
per frame on the CPU, of which 5.7 ms is Runtime Execute, 1.0 ms
`scene.prepare` and 0.4 ms UI; the GPU takes 1.8 ms, 1.5 ms of it the 4000
shadow draws. The driver calls that draw and bind take about 0.1 ms, so the
device abstraction itself is not the limit: the costs are per-command
validation and reference counting, per-Execute rebuilding, diagnostics that
wait for the driver thread, and drawing each object separately.

Order, each step measured on this scene and on the cave and acrobot scene
before the next starts:

1. **Diagnostics off the hot path** (VernonDSL
   `specs/runtime/hot_path_diagnostics.md`): no `glGetError`, query creation
   or debug groups per frame. The Editor creates its device with `LABELS`
   only under `--labels`, for capture tools.
   Done. Against the same build run with `--validation`, which restores the
   per-operation checks and labels: 1000 boxes 7.9 to 6.8 ms per frame
   (Execute 5.9 to 5.0 ms, GPU 1.8 to 1.2 ms, the shadow pass 1.5 to 1.0 ms
   without its debug groups); cave and acrobot 2.8 to 2.1 ms (Execute 1.8 to
   1.2 ms). Engine test processes that install their own GL debug callback
   clear `DevicePreference::owns_debug_output`.
2. **Recordings replayed by the HAL** (VernonDSL
   `specs/runtime/architecture_v2.md` sections 7 and 16.3): a steady-state
   Execute builds nothing and allocates nothing. The HAL device keeps the
   native recording of each pass and a call writes only the bytes that vary,
   so per-frame values (view, lighting, shadows) are payload rather than new
   groups. Culling is draw payload, not recording
   structure: the shadow, depth and forward passes record every candidate
   draw whatever the view (every Visible proxy, and every caster once per
   cascade), and a culled draw has an instance count of 0.
   ScenePasses keeps, per pass, the draws its recording was recorded from and
   the command of each. A frame whose sorted draws keep their structure
   (pipeline, set identities, tile, debug group, index range) sends only the
   changed draw values through `ProgramRecording::setDraw`; any other change
   records the pass again. Comparing draws
   rather than recordings is the choice: building a recording every frame
   to diff it cost more than the frame's culling (about 1 ms of 1.2 ms
   `prepare` for 1000 boxes, mostly command copies, allocation and set
   reference counts), while a draw names its sets by address, which stays
   unique because the recording holds every set it binds. `record` itself no
   longer diffs. So a moving view keeps the recordings' structure and
   replays them with patched payload.
   Translucent draws stay view-culled, because their back-to-front order
   depends on the view. The same recordings serve step 3's compute culling,
   which writes the counts on the GPU. With 1000 boxes and the camera
   orbiting at 90 degrees per second, Execute went from 1.73 ms (p95 4.8 ms)
   to 0.76 ms (p95 1.1 ms); a static view stays at 0.51 ms, and cave and
   acrobot measure 0.53 ms. Culled draws still bind their sets. Comparing
   draws took `ScenePasses::prepare` from 32% to 8% of the orbiting editor's
   main-thread samples (WPR sampling, about 1.2 to 0.25 ms per frame); what
   remains is collection, chiefly sorting the draws.
3. **Batched scene drawing** (below): one instanced draw per pipeline,
   material set, geometry and cascade, with culling writing the row indices
   instances read.
4. **Parallel encoding** on Vulkan, D3D12 and Metal, only if a profile after
   step 3 shows encoding on the critical path.

Gates for a steady-state frame: no plan builds, group creations, heap
allocations in Execute or per-frame GL object creations; device lookups
proportional to batches. Expected result, estimated from the profile shares
and not yet measured: about 1 ms CPU and 0.5 ms GPU for this scene.

### Batched scene drawing

Instances are drawn with plain instanced draws: one `drawIndexed` per batch
with an instance count. Culling selects which instances a draw covers
without copying their data: each instance reads its row index from a
per-instance attribute, and the scene Programs fetch the row from an
instance table. The indirection is Vernon's DSL code, not a compiler
feature, because whether to copy or index instance data, and how rows are
laid out, are renderer choices.

- **Instance tables.** Per-object sealed sets (`object_sets`,
  `ObjectConstants` as a set-1 uniform) are removed. An `InstanceTable`
  holds rows in an `RGBA32Float` texture and an `R32Uint` texture, read
  with `texture_load` as the bones texture of "Skinned meshes" is, which
  works on every tier. The built-in layout is origin high and low and the
  three rows of rotation-scale as float texels, and the pick id and flags
  (receives shadows) as integer texels; integer fields need no bit casts.
  The normal matrix is not stored: the vertex stage transforms normals by
  the cofactor matrix of rotation-scale, the inverse transpose times the
  determinant, which keeps their direction through normalization once a
  negative determinant's sign is undone.
- **Row indices are a per-instance attribute.** `contexts.py` declares an
  `Instances` params with `row: Annotated[vd.u32, vd.attribute(divisor=1)]`,
  the two table textures, and `fetch()` returning the instance's data, as a
  geometry kind's `fetch()` returns its vertex. The row attribute's buffer
  holds the index lists culling writes; each batch binds its own range of it
  by byte offset, so no draw needs a base instance, which OpenGL ES 3.0 and
  WebGL2 lack. An instance set binds the row buffer from its offset to the
  buffer's end, which the Runtime accepts because an instance input may hold
  more records than a draw reads (VernonDSL `specs/program/recorded_draws.md`);
  the draw count then changes through `setDraw` alone. Sets are sealed for
  each geometry kind's depth pipeline, since kinds place vertex attributes
  in different slots, and cached per pass by (kind, offset); a set no draw
  used in a frame is dropped.
- **Custom per-instance data is more columns.** A geometry kind or a
  surface extends the layout with further texels (tint, wind phase, a
  texture layer) and reads them through the same `fetch()`. A fragment stage
  that needs one receives it as a flat varying. Instanced draws that never
  cull may still use ordinary divisor attributes directly.
- **Tables per layout.** Rows of one layout live in one table: slots from a
  free list, CPU staging, and the dirty rows uploaded once per frame. Growth
  doubles the texture height and replaces the textures, which reseals the
  table's set and records the passes again; nothing else changes a table's
  textures. A layout is part of the batch key rather than optional columns
  of one wide table, which would cost every instance the widest row and
  couple unrelated content.
- **Proxies own instances.** An ordinary proxy owns one instance made from
  its transform. An instanced proxy (PCG scatters, foliage, terrain patches)
  owns many, each with its transform and custom columns, grouped by position
  into clusters of at most 64 whose bounds culling tests first. Manual
  instancing is a proxy owning many instances and automatic instancing is a
  batch merging the instances of many proxies: one mechanism, not two paths.
  What a proxy carries for its geometry kind (a `GeometryKindData` such as
  `SkinPose`) is `RenderProxy::kind_data`, since an instance is a row.
- **Batches.** A batch key is (pass, cascade, pipeline, material set,
  geometry set, index range, table). Membership follows scene deltas: adding
  or removing an instance, or changing its geometry, materials or flags,
  changes membership and records the passes again; moving instances only
  rewrites their rows. Each batch owns a range of its pass's index-list
  buffer sized to its members, so offsets, and with them the recording's
  sets, stay put while membership does.
- **Culling writes index lists.** Each frame, CPU culling writes the visible
  rows of every batch into its range and sets the draw's instance count
  through `setDraw`; a culled batch has count 0, and an unchanged range is
  not written. Depth and forward cull against one view but keep their own
  ranges, because their keys differ: opaque depth batches key on the opacity
  mask, not the material, so sections of different materials draw together
  there. Each shadow cascade has its own ranges. 1000 boxes become 6 draws (depth,
  forward and four cascades) and 4 bytes per visible instance per range. On
  the high tier a compute culling Node writes the same lists, then also
  indirect records and counts, once CPU culling shows in the profile; the
  table may move to a storage TensorView there, still behind `fetch()`.
- **Culling uses the geometry types.** World bounds are
  `geometry::AxisAlignedBound3d` (f64 min/max, so planet-scale positions keep
  precision) and a cull volume is a `geometry::Frustum3d` (six outward planes,
  Gribb-Hartmann from the view-projection, shifted by the eye) plus the draw
  classes it accepts. Only `CullTree` narrows a plane to f32 relative to a
  node's origin for its SIMD loop, widening the margin by the rounding of the
  normal, so no second box or plane type exists outside it.
- **Picking names instances.** The scene gives every instance a pick id,
  which the ID target stores with the selected bit on top (Object IDs
  below), so a pick resolves to (proxy, instance). Selecting a proxy
  rewrites the flag in its rows.
- **Translucency** sorts instances back to front across pipelines, writes
  them in that order into the translucent pass's index lists, and draws each
  run of instances with one batch key as one draw.
- **Terrain** is one proxy whose instances are its patches; its layout adds
  the face basis, center and extent, height range and a texture layer.
  Height and weight textures move into texture arrays per resolution (core
  since GL 3.0), allocated by layer from a free list and grown by doubling
  with a GPU copy of the existing layers, because a fixed budget would fail
  when planet streaming exceeds it. Every patch of one resolution then draws
  once per pass.
- **Skinned meshes** share one pose table, the bones texture of "Skinned
  meshes" with every pose in it: a column names the first row of an
  instance's pose, so proxies of one mesh batch together.
- **ImGui** writes its vertices and indices each frame into buffers each
  window keeps, instead of creating buffers (6.6% of the orbiting editor's
  main thread). `DeviceBuffer::write` is queue-ordered, so frames in flight
  keep reading what they were submitted with and the engine keeps no ring
  of its own. A frame that does not fit replaces the buffer with one at
  least twice its size, so only growth changes the recordings' index
  bindings.

Rejected: gathering the visible instances' data into contiguous ranges every
frame, which costs bandwidth in visible instances times row size times
passes, and needs base instance or one buffer per range; a compiler-made
instance index binding that lowers divisor attributes to indexed loads,
which would put a renderer policy into the compiler and cost every
instanced draw storage usage or texture mirrors; a manual-instancing path
beside per-object draws, which would duplicate culling, batching and
picking; and editing recordings per moved object, which rows make
unnecessary.

Built in this order, each step leaving the suite green and the golden images
unchanged: (1) instance tables and batches for static meshes with one
instance per proxy, removing the per-object sets; (2) instanced proxies:
the scene API, the ECS component, clusters and picking by instance;
(3) terrain on texture arrays; (4) skinned meshes on the pose table. Until
step 4 a skinned proxy's pose is per-proxy geometry data, so a pose change
rebuilds the batches like a geometry change. Mesh
pools with indirect multi-draw, and material parameter tables, change the
batch key in later steps, not this model.

Measured after step 1 on the orbiting 1000 boxes (WPR sampling of the
editor's main thread): `ScenePasses` fell from 8% to 3.8%, chiefly culling
and cascade fitting, with recording at 0.14% and instance uploads below
0.1%. The frame is no longer bound by scene drawing: the editor's hierarchy
panel listing every entity takes 17.5%, the Runtime's submission encoding
15.5% and its invocation values 5.5%.

### Instanced proxies

Step 2 of "Batched scene drawing": a proxy owns a list of instances.

- **Scene API.** `RenderProxyDesc::instances` lists instance transforms
  relative to the proxy transform; an empty list is one instance at the
  proxy. `setInstances` replaces the list, marking `ProxyDirty::Instances`,
  and the instances its count keeps keep their pick ids. There is no span
  rewrite: scatters are regenerated whole, and a list costs its local tree
  one bulk build either way. Relative transforms make an entity move its
  whole scatter; rows store the f64 composition, so moving a proxy rewrites
  its rows, which is cheaper than a second transform fetch in every vertex.
  World bounds are the union of the instances' bounds, rounded outward to f32.
- **Culling** tests instances, not proxies, through the two levels of the
  chunked culling below; a proxy of one instance is one scene entry.
- **Memberships and rows.** A batch lists its members, (proxy, pass) entries
  found through a per-(proxy, volume) range of memberships, and reserves
  room for every instance of them. Culling a proxy fills each member's
  batch with the rows of the instances its local tree reports, so a batch's
  draw covers visible instances, not visible proxies. Translucent instances
  sort one by one. A count change rebuilds batches, since the room changes;
  moving instances only rewrites rows and rebuilds the local tree.
- **Pick ids name instances.** The scene allocates every instance a pick id
  from one id space with a free list, independent of instance-table rows,
  which belong to a layout's table (terrain gets its own in step 3). The ID
  target stores id + 1 with the selected bit on top, and the scene resolves
  an id to (proxy, instance). Selection stays per entity: `Selected` sets the
  bit in every row of the proxy, and a pick of any instance selects the
  entity.
- **ECS.** A `MeshInstances { transforms }` component beside `MeshRenderer`
  carries the instances relative to the entity's `WorldFromLocal`; without
  it the renderer draws one instance. `RenderTables` resolves a pick to
  (entity, instance index). Importers and PCG spawn fields are later
  consumers of the same component.

### Chunked culling

Every instance is culled by one structure built from flat SIMD loops, with
just enough hierarchy to skip what a view cannot see: a SIMD R-tree.

- **Tree.** Leaves are chunks of at most 64 entries storing their bounds as
  structure-of-arrays f32 min and max corners; internal nodes have up to 8
  children whose bounds are stored the same way. Every node has an f64
  origin its contents are relative to, and planes move into a node's space
  in f64 once per node (`d + n . (origin - volume origin)`), so the loops are
  f32 and planet positions keep their precision. Corners round outward and
  each plane test allows `8 eps (|d| + |n|_1 reach)` for the f32 rounding,
  `reach` bounding the node's coordinates, so a cull may report an entry
  within rounding of a volume but never misses one.
- **Updates.** An entry is inserted down the child whose bounds grow least
  and a full node splits along the axis and position of least overlap, then
  least area (R*-tree, Beckmann et al. 1990); a leaf left with fewer than 16
  entries is dissolved and its entries reinserted. Many entries added at
  once are bulk loaded top down: the leaves are split into 8 groups by
  bisecting along the longest axis of the entry centers, recursively, so
  every leaf holds within one of the same count (as Sort-Tile-Recursive
  packing, Leutenegger et al. 1997, without its partly filled last tiles).
  A moved entry rewrites its slot; while it stays inside its leaf's lane in
  the parent nothing else changes, so the ancestors stay bounding but loose,
  never past a box they once fit exactly. A move past that lane refits the
  ancestors, stopping at the first lane that does not change, and one that
  would grow the lane's area by more than a quarter is reinserted instead.
  Leaves stay full and tight at any density, which a
  fixed grid cannot do, and nothing is ever rebuilt whole. Nodes come from
  free lists, so a steady state allocates nothing.
- **Two levels.** The scene tree holds an entry per proxy. A proxy of more
  than one instance also owns a bulk-loaded tree over its instances in its
  local space, as ray tracers split top and bottom levels: moving the
  entity moves one scene entry, and culling enters the local tree with the
  volumes that reach the proxy, moved into that space. A moved plane's
  offset gains slack for the f32 proxy rotation and scale, scaled by the
  local tree's reach, so the local cull may only over-report.
  `SceneTelemetry::view_culled_instances` counts the instances it rejects.
- **Leaf kernel.** A chunk against up to 8 volumes: fixed-size loops over
  the 64 lanes testing the corner furthest along each plane, branch-free,
  written for the compilers to vectorize (SSE, AVX2, NEON), with no
  intrinsics or library.
- **Many volumes in one walk.** The view frustum and each shadow cascade's
  caster volume, all given as planes, are culled together: a node carries
  the mask of volumes it may intersect and, per volume, the planes it lies
  fully inside, which its children inherit and skip (Assarsson and Moller,
  "Optimized View Frustum Culling Algorithms for Bounding Boxes", 2000). A
  node fully inside a volume accepts all its entries untested. Entries carry
  classes (drawn, casts shadows) and a volume tests only its classes, with
  each node holding the union of its entries' classes.
- **Output.** Per volume, the list of visible entries, in tree order. Batches
  fill their row lists from those lists through each proxy's memberships,
  so a frame costs in what is visible, not in what is batched.
- **The GPU path.** The high tier uploads the same leaf arrays and culls them
  in a compute Node, adding two-phase occlusion against a depth pyramid
  (Haar and Aaltonen, "GPU-Driven Rendering Pipelines", SIGGRAPH 2015),
  which frustum culling cannot replace in dense scenes.

Chosen over flat arrays alone (Frostbite, "Culling the Battlefield", 2011;
Unreal's CPU primitive culling), whose cost grows with the whole world, a
million planet instances costing milliseconds over five volumes; over a
per-entry dynamic BVH (Box2D, Bullet's dbvt, Godot 4's `DynamicBVH`), whose
deep pointer walk and per-move upkeep cost more than flat loops whenever much
is visible; and over a loose grid assigning chunks by cell, whose chunks run
nearly empty where entries are sparse. With everything visible it costs the
flat loop plus one node test per 64 entries; with little visible, it walks a
few wide nodes. The claim is checked by `VernonWorldBenchmark` scenes (1k
boxes, 100k scattered instances, a million planet instances while orbiting,
200 moving robots) against a flat baseline, which is the same leaf kernel
over every leaf. Measured (`VernonWorldBenchmark cull`, Release, one view
and four cascades, both report the same lists):

| scene | entries | build | cull | flat |
| --- | --- | --- | --- | --- |
| boxes1k | 1k | 0.1 ms | 4 us | 18 us |
| scatter100k | 100k | 22 ms | 46 us | 1.65 ms |
| planet1m | 1M | 268 ms | 0.37 ms | 16.9 ms |
| robots200 | 10.2k | 2 ms | 23 us | 173 us |

The 200 robots' moves cost 19 us a frame, about 0.1 us each.

In the orbiting editor on 1000 boxes (WPR, main thread), `ScenePasses` is
4.9%: the tree's cull is 0.6%, and filling the batches' rows from the
visible lists is 2.7%, of which cascade fitting (`includeCaster`) is 0.7%.
What remains scales with visible entries times their memberships, which is
the output the draws read.

## Render graph

The frame is a generic `RenderGraph` on which features declare passes and
textures (frame_graph.md section 14). The choices: passes are ordered by
stage and insertion, not by a dependency sort, because several passes write
the HDR color and their order has to be stated anyway; unused outputs are
compile errors rather than culled passes, because the topology is compiled
once from the settings; images stay bound rather than linked; and runs of
compute passes are timed as one span until the Runtime reports which
canonical nodes each graph node became.

## Cascaded shadow maps

The directional light's shadows on the compatibility tier are cascaded shadow maps
rendered by one recorded `shadow` node, the frame's first. All cascades share
one `D32Float` atlas, two tiles per row; a cascade switch records a viewport,
a scissor and the cascade's sealed `cascade.constants` set, so the node count
does not depend on the cascade count. `ShadowSettings` (cascades, tile
resolution) fix the atlas and are part of `FrameSettings`; the shaders are
compiled for at most four.

- **Splits:** the practical split scheme (Zhang et al. 2006, "Parallel-Split
  Shadow Maps"), lambda 0.75 between logarithmic and uniform splits, over
  [near, min(shadow distance, far)]. Each cascade after the first starts a
  blend band (10% of the previous cascade's range) early, so the receivers
  that cross-fade into it are inside it.
- **Stable fitting** (Valient 2008, "Stable Rendering of Cascaded Shadow
  Maps", ShaderX6): each cascade is the bounding sphere of its slice, fitted
  in view space from the projection alone. `FrameView` keeps the view
  rotation and the projection apart for this: a sphere fitted through an f32
  view-projection picked up rotation rounding that resized cascades while the
  camera turned. Radii are rounded up to 1/64 and the light basis depends on
  the light direction only. Box centers snap to a world-anchored light-space
  texel grid in f64, so camera motion moves casters by whole texels. Matrices
  are camera-relative, so planet-scale positions never enter f32.
- **Near plane:** scene-fitted instead of depth clamp (pancaking), because no
  Runtime backend supports `rasterization.depth_clamp`. A caster drawn into a
  cascade moves its near plane toward the light until it contains the
  caster, by at most `FrameShadows::caster_distance` beyond the box; casters
  further away do not draw into it. The cost is depth precision. Revisit
  when the backends support depth clamp.
- **Bias:** slope-scaled raster bias 2.0 with culling off, plus a receiver
  normal offset of `normal_offset` texels of its cascade scaled by
  (1 - n·l), clamped to at least 1/8. A surface facing the light has no depth
  slope, so without the floor nothing would cover the rounding between the
  receiver matrices and the rasterized caster depth, and the whole surface
  would flip between lit and shadowed with the sun's angle.
- **Filtering:** a 4x4 `texel_load` tent PCF, equal to the mean of a 3x3 grid
  of bilinearly filtered comparisons, clamped to the cascade's tile. It is
  hand-written because VernonDSL has no comparison samplers; hardware PCF
  would take four filtered taps.
- **Receivers:** visibility scales the direct radiance of the per-pixel
  `Lighting` passed to `shade`, so the shading-model contract is unchanged.
  Proxies opt in with `ProxyFlags::CastShadow` and `ReceiveShadow`; casters
  outside the view still draw into the cascades they reach.

## Object IDs

The forward pass writes an `r32_uint` object ID at color location 1, next to
the HDR color, so picking costs one more target write instead of a separate
pass (VernonDSL `specs/program/integer_targets.md`). The ID is the proxy's
slot index + 1, and 0 means no object, which is also the clear value. A proxy
without `ProxyFlags::Selectable` writes 0, so it still occludes what is behind
it but cannot be picked. The ID is an instance column, so a flags change
rewrites the proxy's row like a transform change. The ID carries no
generation: a reader resolves the slot to the proxy that holds it at readback,
so a slot reused since the frame was rendered reads as its new proxy. The frame exposes the target as
`FrameGraph::objectIds()`, and callers read it with `captureUIntTexel(s)`.
A Selected proxy also sets `selected_object_bit` (bit 31), which the outline
reads and a picker masks off.

## Scene viewports

`SceneViewport` (`scene/scene_viewport.h`) renders a world through
`RenderTables` over its records and proxies, and a FrameGraph with the
cube-map sky and the caller's extension features. The editor
(`EditorViewport`, which adds `SelectionOutline`) and the Python `PyScene`
both draw through it.

- **Camera and sun:** `render(camera)` draws from a `Camera` (`CameraLens` and a
  placement) the caller names, so a world may hold several cameras and the viewport owns
  none. A camera looks down its local -Z, and the aspect ratio is the
  display's, so a resize never has to reach the camera; the transform's scale
  is ignored, so a camera under a scaled model sees what an unscaled one
  would. A `Sunlight` entity lights along its local -Z, and `frameLighting`
  rejects a second placed sun rather than pick one, because the frame draws
  one; an unplaced sun lights nothing, as an unplaced renderer draws nothing.

- **Look:** by default fixed exposure at EV100 0, no bloom, grading or fog,
  so the viewport shows the scene's radiance unadapted, as the scene-frame
  goldens do. `viewport_set_look` sets the bloom, grading and fog an
  application wants; the exposure stays fixed, compensated by whole stops,
  so a scene's brightness does not drift as the camera turns. Its sky cube
  also lights surfaces (`FrameLighting::sky_light` 1).
- **Picking:** reads the object ID under the cursor from the last finished
  frame, and the tables map the ID to the renderer entity that drew it.
  `Application::update` runs GUI events before the systems render, so a
  click picks the frame on screen. Before the first frame, and after a
  resize until the next one, nothing is picked, because the ID target holds
  no frame of the current extent. Ray-cast selection was removed from the
  editor: IDs match what is drawn, including skinned poses and masked
  cut-outs, at no cost beyond the forward pass's second target.
- **Python lifetime:** the scene's GPU state must be destroyed before the
  window shuts the graphics runtime down, so `application_destroy` removes the
  systems, whose Python callbacks reach the scene, then destroys every
  viewport and terrain, and only then the window. Python holds the
  application and the viewport as handles, which own nothing, so no
  reference cycle through C++ decides the order.
- **Python content** lives in the scene's world: a `PyPlanetActor` and a
  `PyRobot` given the scene spawn their entities there and destroy them when
  they go, so each keeps its scene alive (`keep_alive`). A `PyRobot` without
  a scene has an undrawn world of its own.
- **Terrain** draws through the same tables as any mesh record
  ("Terrain"; scene/design.md, "Planet actor").

The editor adds:

- **Selection:** a list of entities, most recent last, each tagged
  `Selected`; the outline covers a selected entity and the entities it owns,
  so a model outlines as one. A destroyed entity leaves the selection.
- **Gizmo:** ImGuizmo (`editor/transform_gizmo.h`) instead of a recorded
  pass. It draws into the viewport window's ImGui draw list, so the UI
  renderer composites it with no frame pass, and it brings hover, drag and
  axis constraints that `Coordinator` reimplemented. The pivot is the most
  recently selected entity, given to ImGuizmo relative to the camera, as the
  frame's view is, so f32 holds only offsets from the camera at planet
  scale. An edit is applied as the world delta between the manipulated and
  the original pivot matrix, rather than through ImGuizmo's delta matrices: a
  rigid delta moves each selected entity not placed, at any depth, in another
  selected one, so the entities placed in it follow once, and a scale edit
  multiplies each such entity's local scale by the per-axis ratio of the
  column lengths. ImGuizmo scales only in local axes. Mouse events precede
  the paint that runs the gizmo, so the viewport yields the left button
  while `ImGuizmo::IsOver()`, which reflects the last frame's hover or drag.
- **Camera:** an ordinary camera entity with a `CameraRig` (focus distance
  and up), so the controls (`editor/editor_camera.h`) are functions on the
  world rather than a camera class. Turning (about the eye) and orbiting
  (about the focus) are arcball drags in camera axes, followed by a
  re-level that turns the camera about its view axis until its rows are
  perpendicular to up. The level row keeps the sign of the turned row, so an
  orbit over the pole goes on upside down instead of spinning half a turn.
- **Inspector:** hand-written (`editor/inspector.h`) for the components the
  editor knows: the name, the transform as editable translation,
  roll-pitch-yaw degrees and scale, and read-only renderer slots, lens, sun,
  joint, body inertia and articulation. Edited fields write the narrowest
  transform kind (rigid for unit scales, a similarity for equal ones), so an
  untouched robot link stays rigid. A generic inspector waits for the
  generated bindings (migration step 6).

## Translucency

On the compatibility tier, translucent and additive sections draw in one recorded
`translucent` node after forward. They are sorted per section, farthest
first, by the f64 squared distance from the camera to the proxy's
world-bounds center, and sections at equal distance draw in ascending
(proxy slot << 32 | section) order, so the order is deterministic. This is
the standard per-object sort; intersecting or self-overlapping translucent
surfaces can still composite out of order. Order-independent transparency
(weighted blended OIT, McGuire and Bavoil 2013) is the high tier's choice and
is not on this tier.

- **Blend:** translucent composites with (SOURCE_ALPHA, ONE_MINUS_SOURCE_ALPHA)
  and additive with (SOURCE_ALPHA, ONE). Alpha accumulates coverage with
  (ONE, ONE_MINUS_SOURCE_ALPHA) in both.
- **Depth:** tested LESS_EQUAL against the prepass depth and never written, so
  opaque surfaces hide blended ones and blended surfaces never hide each other.
- **Object IDs:** blended pipelines set write mask 0 on the ID target, so IDs
  keep naming the nearest opaque or masked surface; this matches the high
  tier, where the visibility buffer holds only opaque geometry. An integer
  target cannot blend in any case.
- **Shadows:** blended sections do not cast, and a proxy with only blended
  sections does not extend the cascades' near planes. They receive shadows
  through the same constants as forward.
- **Always-cooked bundles:** the builtin `unlit_translucent` and
  `unlit_additive` materials guarantee that both contexts are cooked for
  `UnlitSurface`. The first is also the translucent node's own variant.

## Atmosphere

The `Atmosphere` sky is Hillaire 2020 ("A Scalable and Production Ready Sky
and Atmosphere Rendering Technique", EGSR): Rayleigh and Mie scattering with
exponential densities, an ozone tent, and an Earth-like default medium. Four
compute LUTs, all `RGBA16Float`, are recomputed every frame:

- **Transmittance** 256x64, parameterized as Bruneton and Neyret 2008 so
  rays below the horizon are never stored; 40 midpoint steps.
- **Multiple scattering** 32x32 over (sun cos zenith, height): the second
  order with an isotropic phase, and every further order as the geometric
  series 1 / (1 - f_ms). The sphere integral is split at the planet's
  horizon, where the integrand jumps, into 8 sky rows (clustered toward it)
  and 8 ground rows, times 8 azimuths.
- **Sky view** 192x108 for the camera's height, with Hillaire's non-linear
  latitude densest at the horizon so sky and ground never filter into each
  other; 30 steps clustered at the camera.
- **Aerial perspective** 32^3 froxels over the view; slice k ends
  (k + 0.5)^2 / 32 * 4 km away, so slices are densest near the camera and the
  last reaches about 124 km. Each slice integrates 4 sub-steps.

Every march integrates each step energy-conservingly (Hillaire 2015, "Physically
Based and Unified Volumetric Rendering in Frostbite"). Choices:

- **Per-frame LUTs** rather than cached ones: their cost is far below a
  frame, and a sun or medium change needs no invalidation logic.
- **Camera above the atmosphere:** the view's LUTs only hold views from
  inside it, so the sky node marches each pixel from where its ray enters.
- **f64 host values:** the camera height and the sun's transmittance to
  surfaces are formed on the host, because a difference of two planet radii
  in f32 loses meters. Positions relative to the planet center are in
  kilometers.
- **Surfaces** receive the sun's radiance times its transmittance at the
  camera's height, or at the ground below the camera when it is above the
  atmosphere, since from orbit the surfaces it sees are on the ground. Clamping
  to the top instead would light them with unattenuated sun. Per-pixel
  transmittance would need
  the transmittance LUT in every surface Program.
- **The sun disk** is a uniform disk whose luminance is the transmitted
  illuminance over its solid angle, 1 / (2 pi (1 - cos r)).
- **Translucent surfaces** draw after the sky node, so aerial perspective
  does not haze them. Applying it in the translucent contexts is the fix if
  distant glass shows it.
- **Sampling:** one bilinear sampler clamped on all three axes serves every
  LUT, so the volume's last slice never blends with its first.
- **LUTs as fragment passes:** transmittance, multiple scattering and sky
  view each draw a fullscreen triangle into their LUT on both tiers, so one
  Program serves both and needs neither compute nor storage images.
- **Aerial perspective per tier:** the high tier writes the volume from a
  compute kernel (`pipelines/high/sky/aerial_perspective`), one invocation
  per froxel column. A fragment pass cannot write a 3D texture, so the
  compatibility tier draws the slices as 32x32 tiles of a 256x128 atlas, 8
  to a row (`pipelines/compatibility/sky/aerial_perspective`). Each atlas
  texel marches its column through its own slice by the same per-slice
  segments as the kernel, so both tiers hold the same sums, at about 16
  times the march work (the mean slice count) on 32k texels. Its composite
  (`pipelines/compatibility/sky/atmosphere`) filters between the two nearest
  slices by hand and keeps each bilinear tap half a texel inside its tile.
  Rejected: one pass per slice continuing the previous slice's sums, which is
  32 passes a frame.
- **Context version:** drivers such as NVIDIA's create exactly the requested
  core version, so the window asks for 4.6 down to 3.3 and takes the first
  that succeeds.

## Sky light

A cube map sky also lights surfaces, as UE's mobile sky light does (mobile
has no Lumen), scaled by `FrameLighting::sky_light`:

- **Diffuse:** order-2 spherical harmonics irradiance (Ramamoorthi and
  Hanrahan 2001, "An Efficient Representation for Irradiance Environment
  Maps"). The `sky_irradiance` Precompute pass projects the cube into a 9x1
  `RGBA16Float` texture every frame: 16x16 samples per face from the mip about
  16 texels wide, weighted by solid angle, with the band factors pi, 2 pi / 3
  and pi / 4 folded in. It is a GPU pass because cooked textures lack
  `TransferSource`, so the host cannot read a cube back, and per-frame it
  follows a sky change with no invalidation.
- **Specular:** the cube's own box-filtered mips at LOD roughness times the
  last level, times Karis' analytic EnvBRDFApprox ("Physically Based Shading
  on Mobile", 2014) instead of a split-sum LUT. Rejected: GGX-prefiltered
  mips, which cost a bake per cube for a difference stylized skies hide.
- Only frame graphs compiled with a CubeMap sky have the projection pass;
  the others bind black placeholders, so a sky-less frame pays nothing.

## Height fog

A CubeMap sky's composite pass also fogs opaque surfaces: exponential height
fog (as UE's ExponentialHeightFog), density d(h) = density * exp(-falloff *
(h - height)) along `FrameFog::up`. Its optical depth along a ray of length
L rising by r from the camera is d(camera) * L * (1 - exp(-falloff * r)) /
(falloff * r), in closed form, with d(camera) formed on the host in f64.

- **Color:** the sky cube itself, from the mip about 8 texels wide in the
  ray's direction lifted to at least 0.05 above the horizon, so the haze
  matches the sky behind it and warms toward the sun's glow without a
  separate inscattering term, and the cube's ground half never tints it.
- **Translucent surfaces** draw after the sky pass and are not fogged, as
  with aerial perspective.

## Post-processing

The FrameGraph's HDR color reaches the display target through the bloom
chain's fragment passes (`pipelines/post/bloom_downsample`,
`pipelines/post/bloom_upsample`), the `exposure` pass, and the `display`
pipeline (`pipelines/post/display`), which composites bloom, exposes, tone
maps and dithers to `RGBA8UNorm`.

- **Bloom** (Jimenez 2014, "Next Generation Post Processing in Call of Duty:
  Advanced Warfare"): 6 `RGBA16Float` levels, level k sized
  ceil(extent / 2^(k + 1)), so odd extents never lose an edge and no level
  reaches zero. The downsample is the 13-tap filter of five overlapping
  boxes; on level 0 the boxes are weighted by 1 / (1 + luma) (Karis 2013),
  so a single bright texel cannot flicker through the chain. The upsample
  adds a 3x3 tent of the coarser level into each level in place, so level 0
  ends holding the sum of all six levels; display divides it by 6, so a
  uniform image is unchanged by bloom, and lerps toward it by
  `FramePost::bloom_intensity` (default 0.04). In-place accumulation needs no
  second image per level.
- **One draw per level, frame-owned levels:** each downsample draws a level
  from the one above it, level 0 from the HDR scene under the `karis`
  specialization, and each upsample adds into its level, preserved, by
  ONE/ONE blending. A pass's extent is its attachment's, and the levels are
  frame-relative textures, so a resize rebinds and never recooks or relinks.
  Both tiers run these passes.
- **Metering** (high tier): a 128-bin histogram of log2 luminance over [-16, 16] of bloom
  level 0, which is already low-passed and half resolution. Each workgroup
  counts its tile in shared memory before one device atomic per bin. The
  target is the mean log2 luminance of the texels ranked between
  `low_fraction` (0.1) and `high_fraction` (0.9), so dark corners and
  highlights do not drive it, as EV100 = log2 L + 3 (ISO 100, K = 12.5),
  clamped to [`min_ev100`, `max_ev100`].
- **Exposure** (Lagarde and de Rousiers 2014, "Moving Frostbite to PBR"):
  scale = 2^(compensation - EV100) / 1.2. `ExposureMode::Fixed` uses
  `fixed_ev100` and snaps to it.
- **Exposure on the compatibility tier:** metering needs compute and a
  storage buffer, so the tier has none. Its exposure pass draws the fixed
  EV100's state into the texel (`pipelines/compatibility/post/exposure`)
  whatever `ExposureMode` asks; fixed exposure is what the absent feature
  declares in its place (architecture.md section 8.3).
- **Eye adaptation:** EV100 approaches the target exponentially,
  1 - exp(-dt * speed), with `speed_up` when the target is brighter and
  `speed_down` when darker; the first frame snaps. The host passes the frame's
  delta seconds, and 0 holds the adapted value, which makes frames
  reproducible in tests.
- **Exposure state** is one `RGBA32Float` texel the FrameGraph owns (adapted
  EV100, scale, whether adapted). The exposure pass updates it in place and
  display loads it. It is an image because VernonDSL links tensors between graph nodes only
  through output boundaries and rejects writable aliasing between distinct
  Storages, while one image bound to several nodes is ordered by node order
  (frame_graph.md section 3). UE and HDRP keep their exposure in a 1x1
  texture as well.
- **Tone mapping:** AgX (Sobotka) through Wrensch's 2023 polynomial fit:
  inset matrix, log2 encoding over [-12.47, 4.03] EV, the sixth-order
  sigmoid, outset matrix. The fit's output is already display-encoded, so it
  is written to the `RGBA8UNorm` target without a further power 2.2. Middle
  grey 0.18 maps to 0.498. AgX was chosen over ACES fits because it
  desaturates highlights toward white instead of skewing hues.
- **Look:** Wrensch's ASC CDL stage between the sigmoid and the outset, with
  unit slope and no offset: the curve raised to `contrast`, then its chroma
  about Rec. 709 luma scaled by `saturation`. 1 and 1 keep base AgX; his
  "punchy" look is 1.35 and 1.4. Base AgX is deliberately muted, which a
  saturated stylized scene must undo.
- **Dither:** interleaved gradient noise (Jimenez 2014) of half an 8-bit step
  either way breaks the bands quantization draws in the sky's gradients.
- **GLSL:** the bloom, display and compatibility exposure Programs cook for
  GLSL 330 like every Program both tiers run; only the high tier's metering
  Module needs 4.30 (frame_graph.md section 16).

## Temporal antialiasing

`FrameSettings::antialiasing` (`Antialiasing::Temporal`) jitters the camera's
passes and resolves the HDR color against its history before bloom
(`pipelines/post/temporal`). Scene viewports turn it on by default. Frame
graphs, and viewports whose tests compare images exactly, leave it off.

- **Why TAA:** the aliasing that crawls as the camera moves is mostly
  sub-pixel: grass blades, alpha-tested needles and leaves, distant fences
  and roof lines. Post-process filters (FXAA, SMAA) only see edges that one
  frame resolves, so they cannot stop that crawl. MSAA covers neither
  alpha-tested coverage nor sub-pixel triangles without alpha-to-coverage and
  per-sample targets on every backend. Temporal accumulation supersamples
  all of it in one fragment pass at both tiers.
- **Jitter:** points 1 to 8 of the Halton (2, 3) sequence, each within the
  pixel around its center, as Unreal uses. Point 0 is skipped because it is
  the pixel's corner in both bases. The jitter is applied as a normalized
  device offset on `FrameView::jitter`, which the scene's raster passes and
  the sky's screen-to-world map use. Culling, the shadow cascades and the
  overlays keep the unjittered projection, so cascade texel snapping and
  selection outlines do not move with it.
- **Reprojection from depth** (Karis 2014, "High Quality Temporal
  Supersampling"): a texel takes the motion of the nearest depth in its
  3x3 neighborhood, so an edge follows the object in front of it. The motion
  comes from the depth reconstructed through the jittered inverse
  view-projection, moved by the camera's motion, which the host subtracts in
  f64, and projected by the previous frame's unjittered view-projection. It
  is measured from the point's unjittered position in this frame, not from
  the texel's center, because the texel's sample lies a jitter away from it.
  Measured from the center, a still camera's history would move by each
  frame's jitter and be resampled at a new offset every frame. That blurred
  a still edge to about twice the width of the jittered average.
- **Object motion:** the forward pass writes `FrameTargets::object_motion`
  (RG16Float, location 2). It holds only the motion that depth reprojection by
  the camera leaves out: the previous frame's projection of the surface where
  it was, minus its projection where it is now, both through the previous
  view-projection. The resolve adds it at the same nearest texel. Static
  surfaces write 0, so only moved draws pay for it. The clear is 0, and the
  translucent and additive passes leave it.
  Unreal and HDRP default to this split: a camera-only motion from depth and
  a velocity for what moved.
  - Rigid movers: instance rows hold the placement of the previous frame
    (texels 5 to 9) and a moved bit. The bit is set while
    `RenderProxy::previous_transform` differs from the transform. The vertex
    shader projects both placements only for moved instances and for kinds
    that deform; the rest pass zero clips.
  - Skinned meshes skin the previous position with `previous_bones`, written
    from `RenderProxy::previous_kind_data`. `RenderScene` settles the previous
    pose a frame after the last change, as it settles the transform, so a
    proxy that stops shows no motion.
  - Changing a proxy's instances, and the wind displacement, move nothing:
    the displacement is applied to both positions. Wind and other sub-frame
    animation are left to the history clipping below, as both engines do by
    default.
- **History** is sampled with Catmull-Rom in five bilinear taps (Jimenez
  2016, "Filmic SMAA"), because bilinear history blurs a little more every
  frame. It is clipped toward the mean of the current 3x3 neighborhood in
  YCoCg, to a box of one standard deviation (Salvi 2016, variance clipping;
  Pedersen 2016, clipping toward the center keeps the history's hue).
- **Blend:** the current sample takes 0.1, weighted together with the
  history by 1 / (1 + exposed luminance) (Karis 2014), so a bright sample
  does not flicker through. The exposure is the previous frame's, because
  this frame's is metered from the resolved color. A history coordinate
  outside the image, or behind the previous camera, takes the current sample
  alone.
- **History storage:** the resolve cannot write the image it reads, so it
  writes a frame texture that the bloom and the display read, and a copy pass
  carries that texture into a persistent frame-relative `RGBA16Float`
  history. The copy costs one full-screen pass. It is preferred to
  ping-ponging two histories, which the graph cannot do because its passes'
  bindings are fixed at compile time. The history is zero, which no resolve
  writes (its alpha is 1), after creation and after every resize, so a
  resized frame starts over.
- **Recovering detail:** averaging jittered samples low-pass filters the
  image by about half a texel, and the Catmull-Rom history and the clipping
  keep that from growing but cannot undo it. Two things give the detail
  back, as Unreal and FidelityFX do. Material textures sample half a mip
  level sharper (`FrameView::texture_bias`, -0.5 under TAA), through VernonDSL's
  `texture_sample_bias` in `surface()`. The bias is in the shader rather
  than in the sampler, because Metal, OpenGL ES and WebGPU samplers have no
  LOD bias. Opacity masks in the depth and shadow passes stay unbiased: the
  shadow map is not resolved temporally, and its passes share the mask's
  fragment. The display then sharpens with contrast-adaptive sharpening
  (Lottes 2019, FidelityFX CAS), `FramePost::sharpness`, which is 0.5 by
  default. Its weight is a 5-tap cross on compressed exposed luminance,
  scaled down where the cross already has contrast so edges do not ring.
  The sharpened difference is added to the linear HDR sample before tone
  mapping. Without TAA there is nothing to recover, so both are off.

## Image row order

VernonDSL stores image row 0 at normalized device y = +1 on every target. So:

- `captureTexture`, `captureFloatTexels` and `captureUIntTexels` return
  storage order, top row first.
- Shadow receiver matrices map light-space up to a cascade tile's first row,
  where the shadow pass rasterizes it.
- Rejected: a row-origin flag on `Texture2D` (hidden state that both kinds
  of producer may write into one texture), and rendering the frame graph
  bottom-first (against VernonDSL's convention, so every new fullscreen
  pass would have to flip too).

## Materials

Material and MaterialInstance are JSON assets beside the texture and cube-map
conventions (`*.material.json`, `*.material_instance.json`). `surface` is the
DSL type identity of a surface params class, `<module relative to its
pyproject root>:<Class>`, the same string a cooked variant key carries.
`parameters` mirrors the params class: a Struct field is an object, a
numeric leaf a number or nested row-major array, a texture an asset id and a
sampler a sampler object in the `*.texture.json` schema. A Material gives
every field; an instance overrides any subset, merged by object path.

The cooked Program reflection is the only parameter schema. C++ checks a
material against the `material.*` parameters of the Program it binds to and
packs Struct values from the reflected canonical leaves; the Runtime moves
them to each backend's physical layout. The Python cooker validates only the
material schema and the surface identity, so no second copy of the schema
can drift.

### Cook partitioning

A bundle is one (context, surface type) pair, with one variant per geometry
kind. The depth and shadow passes' own Programs, `depth` and `shadow`, are
one more bundle each, keyed by geometry kind only ("Material vertex
functions"). Bundle ids follow from the
pair: `programs/materials/<context>/<identity with '.' and ':' as '/'>` and
`programs/materials/<context>` for the pass Programs. C++ derives the id
the same way, so there is no cooked index to go stale.

- A new surface type cooks only its own bundles; library bundles never import
  content and never re-cook because content changed.
- Geometry kinds are few and engine-owned, so the variant axis inside a
  bundle stays bounded.
- The cooker enumerates contexts from the blends of the materials that use a
  surface: Opaque and Masked need `forward`, `depth`, `masked_depth`,
  `shadow` and `masked_shadow` (a runtime instance may derive the other
  of the two blends), Translucent `translucent`, Additive `additive`. The
  pass Programs are cooked whenever any material is, so the frame never
  depends on which blends the content uses.
- A Program id may be mounted only once, yet the builtin materials and an
  application's content cook into separate roots. A content cook therefore
  names the builtin materials as `provided` (`--provided`, CMake
  `vernon_add_material_programs(... PROVIDED ...)`): it plans their bundles
  and leaves them out, so a content material on a library surface reuses the
  builtin bundle and `depth` exists once.
- Geometry kinds fetch the mesh columns as vertex attributes and the skinned
  kind reads its bones from a texture, so material bundles cook for GLSL 330
  / GLSL ES 300 and serve both tiers (architecture.md section 8.3). Phase 6
  adds high-tier bundles with vertex pulling.

### C++ side

`render::material` holds `Material` (one `*.material.json`, schema-checked at
mount so a broken asset fails at startup) and `MaterialInstance`.
`MaterialBindings::compile` is strict in both directions: every `material.*`
slot needs a parameter, and every parameter key and Struct member needs a
slot or leaf, so renaming a params field breaks the material loudly
instead of leaving a default. Geometry-only contexts compile no material
parameters. Textures resolve through `AssetService` and samplers through a
`SamplerCache` that shares one HAL sampler per descriptor; bindings retain
both. Built-in materials reference neutral textures, `textures/white` and
`textures/flat_normal`, so a material without its own maps still binds every
texture slot.

Imported models (glTF, OBJ, URDF) decode their images at runtime through
`Texture2DProvider::import`. An import's id, `transient/texture/<hash>`, hashes
the content, the import options and the sampler, the same inputs as the GPU
resource it names, so one id never names two resources. The provider resolves
the id until it is cleared, so a material instance references an imported
image exactly like a cooked one. Cooked ids may not use the prefix.

Instances chain: `parent` names a material or another instance, and loading
resolves the chain once and caches the merged parameters. Instance and
material ids share one namespace; a material id loads as an instance without
overrides, so a proxy can reference either, and an id naming both is an error
rather than a silent preference. Overrides cannot change blend, surface or
opacity mask, which is what lets every instance of a material share its
Programs.

### Surface materials built in code

Importers describe a material by factors and maps, not by an asset, so
`makeLitMaterial` derives an instance from `materials/default_lit` or
`materials/default_lit_translucent`, and `makeUnlitMaterial` from
`materials/unlit` or its translucent or additive sibling (the siblings exist
because blend is per material, not per instance). Instance ids are
`transient/material_instance/<hash of parent and overrides>`, so equal
descriptions share one id and a table row. The builders override every key
of each sampler they set, so every built-in parent spells out complete sampler
objects; instance merging rejects keys the parent lacks.

Importers map onto these descriptions; there is no other material type.
- glTF maps one to one. BLEND is translucent and MASK masked with its cutoff.
  KHR_materials_transmission draws as translucent, the closest alpha blending
  comes, and clearcoat is dropped. A primitive without a material gets glTF's
  default material, which the lit description's defaults are (metallic and
  roughness 1), not `default_lit`.
- Phong sources (OBJ/MTL, Assimp's non-PBR materials, URDF colors) go through
  `phongLitMaterial`: a dielectric with the diffuse color, opacity in alpha
  (translucent below 1) and roughness = (2 / (n + 2))^(1/4). That maps the
  Phong exponent n to the microfacet alpha sqrt(2 / (n + 2)) (Walter et al.
  2007, "Microfacet Models for Refraction through Rough Surfaces"), with
  alpha = roughness². A missing exponent is 32. Ambient, specular and
  refraction terms have no counterpart and are dropped. Assimp's opacity is
  `AI_MATKEY_OPACITY`; `TRANSPARENCYFACTOR` is its complement.
- Textures import through `Texture2DProvider::import` and are referenced by
  the returned id. An importer panics when a material it reads cannot be
  built, as it does for its geometry.

A masked lit material needs its own `opacity_mask` (the base color map and
cutoff), which instances cannot override. `Material::masked` derives the
in-memory material `transient/material/<hash of parent and mask>` from the opaque one;
its Programs are the opaque material's, because a mask changes only bound
data. The mask samples the map alone, so the base color factor's alpha
divides the cutoff instead of scaling the sample.

### Vertex colors

`color0` is glTF's `COLOR_0`: an optional linear RGBA corner column that
multiplies the base color and alpha of `DefaultLitSurface` and the color of
`UnlitSurface`, so a model shaded by vertex colors alone needs no uvs or
textures. It is optional on the CPU, so meshes built in code and the many
meshes without it carry no column; the frame binds a white stream for them,
which makes the multiply exact and leaves every golden image unchanged.
Representative corners key on it, so a point whose corners differ in color
splits like a uv seam. The masked depth and shadow passes multiply the mask
texel by the vertex alpha before the cutoff test, which is glTF's alpha
(factor alpha folded into the cutoff, as above). Terrain has no column and
feeds white.

### Shading models

The shading model is the surface output Struct (`shading.py`): `DefaultLit`
and `Unlit`. The library surface types that produce them are named
`DefaultLitSurface` and `UnlitSurface`, so a content surface type can produce
`DefaultLit` without sharing its name.

`DefaultLit` is the UE4 model (Karis 2013, "Real Shading in Unreal Engine 4"):
GGX distribution with alpha = roughness² (clamped at 1e-3), Schlick-GGX
visibility with k = (roughness + 1)² / 8 for analytic lights, Schlick Fresnel
with F0 = lerp(0.04, base color, metallic), and Lambert diffuse weighted by
(1 - F)(1 - metallic). Ambient is a flat `Lighting.ambient` term until the
phase-2 environment lighting replaces it. Occlusion scales only the ambient
term, because the shadow map already occludes the direct light, and emission
adds after lighting.

`DefaultLitSurface` takes glTF 2.0's metallic-roughness maps unchanged
(roughness in green, metalness in blue, occlusion in red, emission and normal
maps with their factors), so glTF imports map one to one and other importers
convert to the format with the most content. Each map has its own sampler,
because glTF gives each texture reference its own.

Normal maps are in tangent space. Meshes carry a per-corner tangent with a
bitangent sign (the `tangent` column, w = ±1), which producers supply:
the render module validates tangents but never derives them, so it has one
source of frames and no dependency on geometry. Mesh builds generate them
with `geometry::GenerateTangents`, Lengyel's method (2001, "Computing Tangent
Space Basis Vectors for an Arbitrary Mesh"): per-triangle position
derivatives along u and v summed per vertex, Gram-Schmidt against the
normal, the sign from the v sum. The surface
re-orthogonalizes the interpolated frame per pixel. MikkTSpace, the frame glTF
normal maps are baked against, would match baked maps exactly on split
vertices; Lengyel's method matches it on smooth, consistently mapped meshes
and needs no dependency. Derivative-based frames were not an option, because
VernonDSL has no fragment derivatives.

### Contexts

Forward runs after a depth prepass with an `EQUAL` depth test and no depth
write, so it shades each pixel once and masked materials need no discard in
the forward Program; the prepass alone clips them. `EQUAL` also holds under
either clip-space depth convention, so the reverse-Z decision stays with the
phase-2 frame. Translucent and additive test depth without writing it.

Masked raster (`masked_depth`) is one Program per surface, as every
material context is, for the surface's `vertex()`; the mask itself is no
surface code: its `OpacityMask` params hold the standardized mask data,
a one-hot channel selector and the cutoff as constants, so a material's
`opacity_mask` is bound data. It
samples the mask with the mask texture's own sampler, because the material
schema gives the mask no sampler and the texture asset already owns one. It
discards when the selected channel is below the cutoff. Materials whose
opacity needs surface code would get their own raster Program (architecture
section 6).
`EQUAL` needs the prepass and forward Programs to produce bit-identical
positions; VernonDSL marks every vertex position output `invariant` for this
(VernonDSL `specs/compiler/design.md`), and both context templates compute it
with the same expression.

Geometry kinds are params classes (VernonDSL `specs/language/placement.md`)
whose `attribute()` fields are vertex inputs bound from the geometry's
binding set, so a context template reads `geometry.fetch()` and never sees
`vertex_index`. A row binds one vertex per corner: point columns (position,
joints, weights) gathered to corner order, corner columns (normal, tangent,
uv0) as stored. Its index buffer names a representative corner for each
triangle corner, so corners that would weld share one vertex-shader
invocation. Recorded passes draw each section with `draw_indexed` over its
index range and the row's geometry set; offsets stay in the index range, so
no draw depends on how a backend counts `SV_VertexID` or `gl_VertexID`.
A Dynamic row's `write` uploads only the ranges of the columns that
`MeshAttributes::changedSince` reports since the mirrored mesh, and rewrites
positions or indices only when they changed.

Instance rows and `ViewConstants` carry the f64 object origin and camera
position as f32 high and low parts, and the view-projection is rotation-only,
so planet-scale positions never reach the GPU as absolute f32
(frame_graph.md section 4).

### Material vertex functions

Grass and foliage sway, flags and water bob by deforming their vertices,
which the material decides. The engine knows no effect: wind, shrinking
ground cover with distance and the like are content surface types built on
shader helpers, never context or geometry-kind code.

- A surface type defines a vertex function,
  `vertex(VertexInputs, VertexContext) -> VertexInputs` (`surface.py`),
  as Godot's `vertex()` and Filament's `materialVertex`: it returns the
  vertex it draws, in the mesh's space, with any of position, normal,
  tangent, uv and color changed, so foliage bends its normals as it bends.
  A static surface returns its input. It is required, not optional,
  because VernonDSL params classes inherit no methods and type
  specializations cannot be asked whether a method exists.
  A material does not write vertex entry points: they own the invariants
  every pass needs (instance fetch, high/low camera-relative placement,
  identical depth and forward positions, shadow cascades), and per-material
  entry points would multiply with every pass and geometry kind and break
  whenever the frame adds a pass. Each context instead composes fetch,
  the material's vertex function, then its own placement.
- It is the vertex half of a symmetric contract: `surface(SurfaceInputs,
  GEOMETRY_DATA, SurfaceContext)` is the fragment half, as Godot's
  `vertex()` and `fragment()`. Each stage function reads the clock and
  placement through its context's methods, as a UE material calls Time or
  Absolute World Position nodes. Methods both contexts have share name and
  meaning (`scene_seconds()`, and `world_position(point)` for a point in
  the stage's own input space: the mesh's for vertices, camera-relative for
  pixels), so a content helper taking an unannotated context serves either
  stage through VernonDSL's typed method resolution. `VertexContext` adds
  `object_position`, `local_to_world` and `world_to_local`. New inputs are
  new methods, so neither signature grows.
- Later: custom varyings, a struct the vertex function returns beside the
  vertex that the color contexts pass to `surface()`; and an optional
  `opacity(SurfaceInputs, SurfaceContext) -> f32` that the masked depth and
  shadow contexts run, so procedural cutouts clip in the prepass.
- What drives an effect is the surface's own parameters: wind is a
  parameter of the foliage materials, changed at runtime through material
  overrides, not an engine global. `ViewConstants` gains only what every
  material may need: the scene clock, wrapped every `TIME_PERIOD` seconds,
  and the camera wrapped every `SPACE_PERIOD` meters, which only
  `world_position` and `object_position` read. Both stay precise in f32;
  frequencies that are whole multiples of TAU over those periods never see
  the wrap.
- Every material context is specialized by the surface (MATERIAL), the
  depth and shadow ones included: an opaque or masked material draws with
  `depth/<surface>`, `masked_depth/<surface>`, `shadow/<surface>` and
  `masked_shadow/<surface>`, whose vertex stage runs `vertex()`, as Unreal
  compiles depth-only and shadow shaders per material. Every context runs
  it through one call (`material_vertex`) before placing, which keeps
  `EQUAL` exact. C++ has one naming rule and no per-surface flag: whether
  the surface deforms is compiled into its Programs, and what a depth or
  shadow draw binds is what that Program reflects (`material.*`, with
  `opacity_mask.*` when masked).
- Rejected alternatives: a cooked per-surface document saying whether
  `vertex()` exists (a second source of truth beside the Programs, and a
  new asset type for one bit); a boolean feature specialization selecting
  a deformed branch (C++ would still have to know which value to request);
  program metadata (VernonDSL Program Assets carry none, and reflection
  cannot tell a deforming vertex stage from a static one, since both bind
  `view`).
- Cost: static surfaces no longer share one depth and shadow pipeline per
  geometry kind, so the depth and shadow passes hold a pipeline per
  (surface, kind) and do not batch across surfaces, and each Program
  reflects and binds the whole material set even where `vertex()` reads
  none of it. The surfaces are few, so this was taken for the single
  rule. The geometry-only `depth` and `shadow` Programs remain as the
  passes' own: graph conformance, instance-set sealing and geometry kinds
  without a material use them, and their placement must match a surface
  whose `vertex()` returns its input.
- A material's `max_vertex_offset` (meters, default 0) bounds how far its
  vertices move; the proxy's cull bounds grow by it, as Unreal's Max World
  Position Offset Displacement.

### Wind

`FoliageSurface` (`materials/foliage_bark`, `foliage_leaves`, `grass`) is
DefaultLitSurface plus a `wind` uniform, swayed by `wind.py`'s `sway`. The
model is Crysis's vegetation bending (Sousa, "Vegetation Procedural Animation
and Shading in Crysis", GPU Gems 3, ch. 16):
- Main bend: an offset along the wind's part in the plant's ground plane,
  `strength * (1 + gust * g) * b²`, with b the height above the pivot over
  `bend_height`, capped at 1.5. The result is rescaled to the vertex's
  distance from the pivot, so the plant rotates rather than stretches.
- Gusts g in [0, 1] travel along the wind as a sine of time minus
  `dot(object position, direction) / gust_length`, so neighbors lag.
- Detail: leaves flutter along the normal, `flutter * min(b, 1)`, phased by
  world position.

Choices:
- No sway weights in vertex data, because kit assets have their pivot on
  the ground and +Y up, so height is the weight. Assets whose trunks should
  stay rigid up high would need a vertex color channel, which the kit uses
  for color today.
- The wind is material parameters, not a view global. A site varies it by
  deriving instances, and the context templates stay free of effects.
  Leaves and bark share every main-bend value, so canopies move with their
  trunks.
- Frequencies are multiples of 1/4096 Hz and gust lengths divide 1024 m, so
  the wrapped clock and positions (`surface.py`) never jump.
- `max_vertex_offset` covers `strength * (1 + gust) * 1.5² + flutter`. An
  instance raising `strength` must stay under its material's offset, because
  instances cannot change it.

Models select it by name: a glTF material's `extras.vernon_material` sets
`LitMaterialDesc::parent`. The recipe then derives from that material with
the same overrides as from `default_lit`, masking included, since FoliageSurface
has DefaultLit's parameter names. Parents are limited to `litMaterialParents()`
because a cook copies masked parents, and it hashes exactly that list to know
when to recook. The parent's blend must be the description's (opaque for masked).

### Ground cover

`PlanetActor` scatters grass clumps on leaf tiles in two tiers, as open-world
games split vegetation. Ground cover follows the terrain layers, like
Unreal's Landscape Grass Type. Gameplay vegetation follows authored areas,
which here are spawn fields.
- Lawn (kit `grass_card_a`/`b`, 24 triangles, `materials/ground_cover`):
  - The server's Grass layer weight is the lawn's density map, as in Horizon
    Zero Dawn (van Muijden, GDC 2017). The client adds no noise of its own,
    so the server's data alone decides where grass and wildflowers grow.
  - `layer_weights.py`'s vegetation noise shapes the weight at full leaf
    resolution after the soft-sample upsample, so its features are not
    4.8 m blocks, and before roads and water are painted from their
    distance fields, so their edges stay exact.
    It has two value-noise fields, each of two octaves:
    - Clearings (18 m and 6 m) move up to 40% of the grass weight to dirt,
      so the terrain shows earth where the lawn thins.
    - Lush pockets (22 m and 7 m) fill the weight to 255.
    - Each covers about a tenth of green ground (Grass weight 128 to 180
      and up). The noise is keyed to global cube-face cells, because bake
      partitions have their own local frames. The old sine variation in
      local metres had seams between partitions.
  - The lawn thickens from weight 96 to full at 200 (2.5 clumps per m²).
    Its long-card share and scale grow toward 250.
  - Wildflowers sprinkle the pockets, starting at weight 232 and reaching
    1 per m² at 255. Each 10 m square takes one dominant colour (0.75), so
    a pocket reads as one splash. They grow with the farther tier, like the
    field flowers.
- Tall grass (kit `grass_tall`, 36 triangles, `materials/encounter_grass`):
  - It grows inside `monster` spawn fields, at 2 clumps per m², and
    replaces the lawn there. Tall grass marks where monsters appear, as
    encounter grass does in the Pokémon games.
  - A field's area follows VirtualPlanet's sampler: a disc around one
    point, otherwise a band along the polyline.
  - The rim is pushed in and out by noise (0.75 to 1.15 radii) and thins
    over 2.5 m, so a patch is no disc. It stops where pavement, sand and
    water weights sum to 128 or more.
- Each clump is seeded from its global finest cell (SplitMix64), and both
  tiers draw from the cell's one stream. The grass is therefore the same
  on every visit, on every client, and whichever tier spawns first.
- Like VirtualPlanet's dense foliage, each mesh is one entity per chunk
  carrying `MeshInstances`. Chunks are 1/8 of a leaf tile (about 19 m) and
  exist per tier.
  - Lawn chunks spawn within the cover radius (56 m) and tall-grass chunks
    within 115 m. Each is destroyed half a chunk beyond its radius, so the
    ring is hysteretic and does not churn at its edge.
  - Far-tier chunks visit every cell, since lush pockets need no field.
    This costs about 2 ms per frame at the viewer's start.
- `FoliageSurface`'s `distance_fade` shrinks each instance toward its pivot
  by camera distance: 30 to 42 m for the lawn, 80 to 100 m for tall grass.
  - This hides the chunk squares, so a fade must end inside its tier's
    radius minus half a chunk diagonal.
  - It runs in the shader because chunk entities are static, and per-frame
    CPU instance updates would cost as much as the drawing.
  - `materials/grass` (placed kit props), the trees and the bark set the
    range beyond any view.
- Lawn roots are tinted near the terrain's lit grass colour, so the carpet
  reads as the ground growing. Tall grass is darker, so its patch stands
  out from afar.
- Flower meadows (kit `flower_card_red`/`yellow`/`blue`, 24 triangles,
  `materials/meadow`, fade 75 to 95 m):
  - The server's `MeadowPolicy` (`game_runtime.py`) gives parks, meadows,
    grass and gardens one `vegetation` field per 900 m², up to 6. Each is a
    disjoint disc 3.5 to 7 m across, mostly (0.75) one colour, so a bed reads
    as one splash from afar, as flower beds do in the Pokémon games.
  - The client maps a vegetation field's labels to flower cards. A field
    naming none, or with zero density, grows nothing. Fields grow with the
    tall-grass tier (115 m), with the same ragged rim, and never inside
    monster fields.
  - Flowers draw from a stream of their own (the cell's seed `^ 0xf10e`), so
    adding beds does not move the lawn or tall grass.
  - The lawn thins to 30% in a bed; at full density it hid the flowers.
- `FoliageSurface`'s `patch_tint` blends a plant's colour toward a dry tint
  by up to its strength (0.8 lawn, 0.4 tall grass, 0 everything else).
  - The blend follows warped sines in world space whose periods (32, 64 and
    128 m) divide `SPACE_PERIOD`, so the patches stay continuous where world
    positions wrap.
  - About half the lawn stays untinted. A uniform colour still read as a
    carpet after the density noise; drier patches tens of metres across
    read as ground.
- `addSpawnField`'s Python binding takes payloads as `bytes`. After the
  nanobind migration it was bound with `str`, and every bake containing
  spawn fields failed.

### Water

The terrain draws water as a layer of `TerrainSurface` (`water.py`), not as
a separate surface. The ground under water lies at the water level, so the
water draws level, and its depth comes as data beside its flow.
- Rejected: carving the bed and reading depth from the height, which drew
  the water following the bed, a trough lower mid-stream than at its banks.
  Also rejected: height in the vertex colour. A terrain drawn with any other
  material multiplies its tint by the vertex colour, so it must stay white.
- Motion is flow mapping (Vlachos, "Water Flow in Portal 2", SIGGRAPH 2010).
  The ripple normal map (`scripts/make_water_normal.py`, 4 m tile) and the
  water layer's texture are each sampled twice, displaced along the flow by
  two phases half a 2 s period apart, and cross-faded so neither phase's
  jump back shows. Rejected: panning layers in fixed directions, which
  cannot make a river run along its course.
  - The flow is server data: `TerrainTile::water`, three bytes per cell,
    flow coded 128 + 127 * speed / 2 m/s along the face's a and b axes,
    then depth coded 255 * depth / 4 m, empty where a tile is dry. It is not
    a layer weight. Weights say how much of a cell is water; this says which
    way it moves and how deep it is, which a lake and a river of the same
    weight differ in.
  - The patch uploads it as an RGBA8 texture (`geometry_data.water`), one
    dry texture per dry patch.
  - All water also drifts with a wind of (0.07, 0.03) m/s, so lakes move.
  - A finer layer (2 m tile, turned a quarter) pans at whole tiles per
    `TIME_PERIOD`, so the clock's wrap is seamless and the 4 m tile does not
    read as one repeat.
  - Slopes are summed, not normals, and turned into the terrain's tangent
    frame, whose tangent and bitangent run along the layer uv like the flow.
- The colour is the flowing water layer texture in the shallows, blending to
  deep blue by 2.5 m, the deepest the server bakes. Foam shows within 0.35 m of the shore, broken where the
  ripples are steep.
