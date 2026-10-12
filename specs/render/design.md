# Render resource design

Overall render architecture (scene proxies, materials, passes, frame graph):
[architecture.md](architecture.md). This file covers resources and Runtime.

## Target hardware architecture

Vernon rendering uses two independent lower layers:

- `VernonRHI` owns devices, queues, resources, views, pipelines, descriptors,
  commands, barriers, and completion. Compute, Graphics, and NativeInterop are
  separate capability facets.
- `VernonRuntimeCore` owns ProgramAsset reflection and binding plans. Vernon
  connects it to VernonRHI through `VernonRuntimeRHIAdapter`.

RenderGraph / RenderPass naming is retired in favor of a heterogeneous
**ExecutionGraph** / **ExecutableNode** (graphics, compute, autodiff vjp, or
module). See [execution/design.md](../execution/design.md). Material, Scene, and
asset policy remain Engine systems and must not move into RHI or RuntimeCore.
Engine resources hold VernonRHI generational handles directly, so Runtime
programs and native Engine rendering share one allocation and state tracker.

RuntimeCore depends only on its opaque `RuntimeDeviceProvider` SPI, not on
VernonRHI. Other engines may implement that SPI with their own RHI or adopt
VernonRHI and the official adapter.

The optional `backend::ImmediateTargets` capability and context-owned
VernonRuntime backends are migration sources, not parallel long-term
abstractions. OpenGL implements immediate FBO scopes; other backends may leave
the capability Unsupported until Engine passes move onto VernonRHI render
passes. Engine texture storage talks to `VernonRhiDevice` directly; there is no
Engine `Device` resource CRUD layer. OpenGL moves first to preserve current
Engine behavior; CUDA is compute-only, while D3D12 and Vulkan provide Compute
and Graphics as RHI capability facets on one device. There is no Engine-side
ComputeDevice root.

## Engine Runtime

`backend::Runtime` is the process-local Engine Runtime shared by graphics and
compute Program paths. It owns the `VernonRhiDevice`, Program runtime context,
and an optional `ImmediateTargets` capability. Its public header is
backend-neutral; OpenGL bootstrap lives only in the Runtime `.cpp`.

Render texture policy types (`TextureStorage`, resident/virtual implementations)
live in `render`. Process-local defaults are `defaultResidentStorage()` /
`defaultVirtualStorage()`: lazily bound to `Runtime::rhiDevice()`, flushed each
frame through a Runtime frame-end hook (`Runtime::flush()`), and released through
a pre-shutdown hook. Window/tests only call `Runtime::initialize` / `flush` /
`shutdown`; they do not bootstrap texture storage.

Vernon always links the common Program runtime. Backend-specific ownership and
code paths are compiled only when `Vernon::Runtime` exports
`VERNON_HAS_CUDA_RUNTIME` or `VERNON_HAS_VULKAN_RUNTIME`; there is no separate
Engine-wide Program runtime feature macro.

Only one native `MainWindow` may exist at a time. It initializes
`backend::Runtime` after making its OpenGL context current and shuts the runtime
down immediately before destroying that context. `Application` first destroys
systems; `GUI` then destroys UI and asset GPU resources before the `MainWindow`.
A completed shutdown permits a later application or test to initialize a new
runtime.

Program manifests are inspected before loading. `ProgramProvider` discovers
only version-1 `*.program.json` assets. Every manifest is loaded with its parent
directory so VernonRuntime alone resolves and validates external artifacts.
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
and the cooked root from VCore's `VERNON_COOKED_ASSET_DIR`. The asset service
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
`VernonRhiDevice` directly for image, view, and sampler operations. Native
OpenGL IDs remain a temporary compatibility escape hatch for ImGui and legacy
bind paths. Cube kinds and arrays are resident only. Texture buffers remain on
their explicit legacy OpenGL view path.

All five dimensions use dimension-parameterized texture, upload, and sampler
descriptors. Each `TextureUploadDescriptor` identifies one mip and array
layer, so cube faces (`cube * 6 + face`) and array layers use ordinary layer
uploads rather than special payloads. Storage translates descriptors into
VernonRHI calls and destroys the texture view, sampler, and texture if
publication fails. Code holding a dimension-erased `TextureCreateInfo`, such as
the asset providers, creates typed textures through
`typedTextureDescriptor<D>`, which rejects any info the typed descriptor
cannot represent exactly instead of truncating layers or depth. Program image
bindings for every texture type come from one `programImageBinding` helper so
dimension and format mapping cannot diverge between call sites.

`VirtualTextureStorage` is lifecycle-compatible but deliberately creates no
resources: 2D returns `Unsupported` and 3D returns `UnsupportedDimension`.
There is no resident fallback for an explicitly virtual asset.

A `ResidentTextureStorage` may outlive its device. VernonRHI refuses to destroy
a device that still owns images, and a leaked device makes the RHI device
registry abort at process exit. So every resident storage registers itself, and
a Runtime pre-shutdown hook releases the textures of every storage on the device
being shut down. The storage survives as an empty object, and its textures
report invalid. `Runtime::shutdown` checks the status `vernonRhiDestroyDevice`
returns, so any other resource kept past shutdown (for example a `SamplerCache`
sampler) is reported at shutdown rather than as a silent abort at exit.

## Backend-neutral texture creation

`TextureDescriptor` describes only GPU pixel storage: extent, storage format,
usage flags, and mip count. `TextureUploadDescriptor` independently describes
transfer aspect, offset, extent, source data format and type, and payload.
`SamplerDescriptor` owns address, minification, magnification, mip filtering,
and anisotropy rules. A high-level texture may retain a `default_sampler`, but
the texture and sampler remain separate device resources.

Native constants are mapped when translating descriptors into VernonRHI;
invalid enums fail descriptor validation before any RHI call.
`TextureFormat` names exact GPU storage formats and never derives storage from
the upload data type. `TextureDataFormat` and `TextureDataType` describe only
the source or destination transfer layout. `TextureUsage` is a bitmask matching
RHI capabilities; asset uploads request transfer destination explicitly, while
runtime mip generation additionally requires transfer source. Descriptors state
their mip count explicitly: render targets and ordinary uploads default to one
level, precomputed assets publish their payload count, and runtime generation
must opt into the full count and both transfer capabilities.
Native IDs, readback, and texture buffers remain explicit temporary OpenGL
compatibility paths.

## Render targets

`RenderTarget` owns backend-neutral color and depth/stencil texture attachments.
Color attachments use logical locations starting at zero; native framebuffer
attachment enums never cross this boundary. Depth/stencil attachments are
textures rather than renderbuffers so later Program nodes can sample or bind
their image views. Resize recreates every attachment from its retained
descriptor and sampler.

Scene color stays HDR (`RGBA16Float`) for lighting and bloom. Immediate
`backend::ImmediateTargets` scopes (used by `RenderTargetScope`; OpenGL
implements them today) save and restore viewport/scissor so nested passes
(shadow maps, bloom ping-pong) cannot leave a clipped parent target.
`captureTexture` downloads the storage-native transfer layout required by
VernonRHI, then quantizes to BGRA8 on the CPU for tests and tools; it does not
ask the RHI to invent SDR conversions. Display-referred LDR resolve remains a
follow-up attachment once tonemap is a first-class pass.

`LegacyOpenGLFramebuffer` is a temporary adapter that materializes an OpenGL
FBO for an existing `RenderTarget`. It owns no attachment policy and exists
only for passes that still issue immediate OpenGL commands. Scene exposes its
`RenderTarget` separately so Program invocation and readback do not depend on
the legacy FBO wrapper.

Runtime sampled-texture imports cross an explicit portability boundary:
`TextureDimension` and sized color `TextureFormat` values are mapped by name to
VernonRuntime dimensions and formats. Engine and runtime enum ordinals are
independent; texture buffers, unsized formats, and depth formats are rejected.
Resolved executables query Program Version 1 reflection:
dimension must match, while format is checked only when the manifest declares
the optional canonical `texture_format` constraint.
OpenGL Program bindings pass VernonRHI image views and samplers without
transferring ownership. Render targets pass image views through invocation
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

## External shader artifacts

New VernonDSL graphics assets use `ProgramProvider` and version-1 Program
manifests. Their GLSL or SPIR-V files remain opaque to Vernon and are resolved,
verified, and consumed by VernonRuntime. `ShaderProvider` executes only built-in
or explicitly registered source and no longer scans `shader.json`.

Render integration fixtures under `Vernon/render/tests/assets/pipelines` are
complete outputs produced by the external VernonDSL cooker. Vernon CMake only
points tests at those directories; it does not build the compiler or cook
assets. `ProgramProvider` ignores retired `*.pipeline.json`, `pipeline.bundle`,
and `shader.json` files; the retained negative fixtures verify that discovery
boundary.

Completed:

- `Shader` compiles source strings with `Result` diagnostics and preserves the
  previous program when compilation or linking fails.
- `ShaderProvider` registers generated source under a logical asset ID and
  invalidates its cached handle when replacing that ID.
- VernonDSL can explicitly target the GLSL version required by the active
  OpenGL runtime.

Program reflection and binding plans are parsed by VernonRuntime, not by
Vernon. Engine adapters map buffers and textures to reflected slots and retain
named uniforms only for legacy shaders. Manifest discovery and duplicate-ID
behavior have non-GUI coverage; tests that require a real graphics context may
still be run manually by the developer.

`ProgramTensorView` is the internal numeric binding boundary. Binding sets
retain device allocations and copy host values into aligned owned storage.
Eigen plain matrices preserve their native row/column strides in that copy.

## Scene clear and ImmediateTargets begin

`ImmediateTargets::begin` (legacy OpenGL escape hatch) replaces old
`Framebuffer::bind` + `glClear`. LoadClear must disable scissor and force
writable color/depth masks *before* clearing. `RenderColorAttachment::clear_color`
defaults to `{0,0,0,1}` to match the former `glClearColor(0,0,0,1)`.

Long-term attachment begin/end and pipeline state belong on Program + RHI, not
ImmediateTargets or Engine `glEnable`. Display vs HDR alpha contract:
[execution/design.md](../execution/design.md).

## HDR scene alpha (interim)

Until Program-backed producers and/or an opaque display resolve land, the editor
may still composite HDR `color(0)` via ImGui. Interim Engine workarounds (force
alpha after the graph; restore blend/depth after CubeMap Program) are migration
tax only — do not extend them. Target design is in
[execution/design.md](../execution/design.md).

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

## Materials

Material and MaterialInstance are JSON assets beside the texture and cube-map
conventions (`*.material.json`, `*.material_instance.json`). `surface` is the
DSL type identity of a surface binding group, `<module relative to its
pyproject root>:<Class>`, the same string a cooked variant key carries.
`parameters` mirrors the binding group: a Struct field is an object, a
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
kind. Contexts that do not read the surface, depth and later masked raster,
are one bundle each, keyed by geometry kind only. Bundle ids follow from the
pair: `programs/materials/<context>/<identity with '.' and ':' as '/'>` and
`programs/materials/<context>` for geometry-only contexts. C++ derives the id
the same way, so there is no cooked index to go stale.

- A new surface type cooks only its own bundles; library bundles never import
  content and never re-cook because content changed.
- Geometry kinds are few and engine-owned, so the variant axis inside a
  bundle stays bounded.
- The cooker enumerates contexts from the blends of the materials that use a
  surface: Opaque and Masked need `forward`, Translucent `translucent`,
  Additive `additive`. `depth` is cooked whenever any material is.
- A Program id may be mounted only once, yet the builtin materials and an
  application's content cook into separate roots. A content cook therefore
  names the builtin materials as `provided` (`--provided`, CMake
  `vernon_add_material_programs(... PROVIDED ...)`): it plans their bundles
  and leaves them out, so a content material on a library surface reuses the
  builtin bundle and `depth` exists once.
- Material bundles target GLSL 4.30 / GLSL ES 3.10 at least, because geometry
  kinds pull vertices from storage buffers. The Engine window still asks for a
  3.3 core context and relies on drivers returning a newer one; the phase-2
  frame must request 4.3 explicitly. macOS OpenGL stops at 4.1 and cannot run
  these Programs, which phase 4 (Metal) resolves.

### C++ side

`render::material` holds `Material` (one `*.material.json`, schema-checked at
mount so a broken asset fails at startup) and `MaterialInstance`.
`MaterialBindings::compile` is strict in both directions: every `material.*`
slot needs a parameter, and every parameter key and Struct member needs a
slot or leaf, so renaming a binding-group field breaks the material loudly
instead of leaving a default. Geometry-only contexts compile no material
parameters. Textures resolve through `AssetService` and samplers through a
`SamplerCache` that shares one RHI sampler per descriptor; bindings retain
both. Built-in materials reference `textures/white`, so a material without
its own maps still binds every texture slot.

Instances chain: `parent` names a material or another instance, and loading
resolves the chain once and caches the merged parameters. Instance and
material ids share one namespace; a material id loads as an instance without
overrides, so a proxy can reference either, and an id naming both is an error
rather than a silent preference. Overrides cannot change blend, surface or
opacity mask, which is what lets every instance of a material share its
Programs.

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
phase-2 environment lighting replaces it.

### Contexts

Forward runs after a depth prepass with an `EQUAL` depth test and no depth
write, so it shades each pixel once and masked materials need no discard in
the forward Program; the prepass alone clips them. `EQUAL` also holds under
either clip-space depth convention, so the reverse-Z decision stays with the
phase-2 frame. Translucent and additive test depth without writing it.
`EQUAL` needs the prepass and forward Programs to produce bit-identical
positions; VernonDSL marks every vertex position output `invariant` for this
(VernonDSL `specs/compiler/design.md`), and both context templates compute it
with the same expression.

Geometry binding groups carry their index range (`first_index`,
`base_vertex`) and fetch from `vertex_index` starting at zero. HLSL
`SV_VertexID` excludes the draw's first vertex while GLSL and SPIR-V include
it, so a draw-offset contract would not be portable.

`DrawConstants` hold a camera-relative model matrix and a rotation-only
view-projection, both computed on the CPU in f64 on the fallback tier, so
planet-scale positions never reach the GPU as absolute f32.
