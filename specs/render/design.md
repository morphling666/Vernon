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

CPU AOT programs use the same persistent tensor and invocation API. Version-1
manifests reference content-addressed target relocatable objects.
`vernon_link_cpu_program_assets` links those objects into the game target and
generates a stable-symbol registration translation unit; Runtime validates the
external descriptor and resolves the registered function rather than parsing
object files. Host-native-library descriptors support Python's ephemeral
LLD-finalized execution. The provider retains the CPU runtime context until all
assets, executables, and tensors are released. CPU dispatch is
currently serial; reflected workgroup sizes are reserved for a later shared
runtime thread-pool scheduler.

Cook a host CPU fixture from the VernonDSL checkout with:

```powershell
uv run --frozen vernon-cook-program `
  python/tests/program_asset_fixture.py:scale_asset `
  --target cpu `
  -o ../Vernon/Vernon/program/tests/assets/programs/compute/cpu_scale
```

The cooker writes the Program JSON and content-addressed `.obj`/`.o`; it does
not emit a `.cmake` file. CMake reads the same manifest directly:

```cmake
vernon_link_cpu_program_assets(
    ProgramRuntimeTests
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/programs/compute/cpu_scale/cpu_scale.program.json")
```

The helper validates the target triple, adds each referenced external object to
the target, and generates the static entry registration translation unit.

## Texture ownership

`Texture2D` and `Texture3D` are values sharing one `TextureResource`. Copying
shares its allocation; creating again on one value installs a new resource only
on that value. The final resource reference asks its creating storage to release
the allocation. Allocation and device handles use generations so reused slots
reject stale handles.

`TextureStorage` owns allocation policy and deferred release while talking to
`VernonRhiDevice` directly for image, view, and sampler operations. Native
OpenGL IDs remain a temporary compatibility escape hatch for ImGui and legacy
bind paths. Cube maps are resident storage resources with six upload faces.
Texture buffers remain on their explicit legacy OpenGL view path.

2D, 3D, and cube-map resources use dimension-parameterized texture, upload, and
sampler descriptors. Each `TextureUploadDescriptor` identifies one mip and
array layer, so cube faces use ordinary layer uploads rather than a special
six-pointer payload. Storage translates descriptors into VernonRHI calls and
destroys the texture view, sampler, and texture if publication fails.

`VirtualTextureStorage` is lifecycle-compatible but deliberately creates no
resources: 2D returns `Unsupported` and 3D returns `UnsupportedDimension`.
There is no resident fallback for an explicitly virtual asset.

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
