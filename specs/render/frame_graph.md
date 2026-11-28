# FrameGraph slice 1: opaque and masked compatibility-tier frame

Status: implemented on OpenGL through section 17. First slice of phase 2 ([architecture.md](architecture.md)
section 13). It builds the `FrameGraph` of architecture section 9 for the
smallest frame that exercises every structural rule: a depth prepass and a
forward opaque and masked pass as recorded passes, then the display resolve, linked into
one `ProgramGraph` and driven from `RenderScene`. Later slices add nodes to
this frame; they do not change its shape.

## 1. Scope

In:

- `FrameGraph`, its compile to one `ProgramGraph`, `validate()`, and the
  per-frame record/invoke/commit loop with two frames in flight.
- Pass nodes made from the built-in depth and forward bundle variants
  (section 3).
- `GeometryTable` behind `GeometryHandle`: static meshes and their sections
  (section 5).
- Per-object and per-view constants split (section 4).
- Pipeline and binding-set caches keyed so that content changes never relink
  (section 6).
- The display resolve as the last node, sampling the HDR color the forward
  pass rendered.

- Masked sections (E12): the masked raster Program in the depth pass, the
  surface's forward Program in the forward pass (section 6).

Added by later slices: ID output (E5), CSM (section 10), translucent and
additive passes (section 11), sky (section 12), post (section 13), the render
graph (section 14), outline (section 15), editor debug draw (section 16) and
ImGui as a recorded pass (section 17).

Added since, outside this document: skinned meshes, the component-to-proxy
bridge and the scene viewports that the editor and `py_scene.cpp` draw
through (design.md). `RenderSystem` and the legacy OpenGL passes are deleted;
the FrameGraph is the only renderer.

## 2. Frame

``text
view constants, lighting, shadow constants (host)
        |
shadow   recorded pass   depth: clear 1.0, store        pipelines: {shadow, masked_shadow} x surface x geometry kind
        |  shadow_map image (sampled by forward and translucent)
depth    recorded pass   depth: clear 1.0, store        pipelines: {depth, masked_depth} x surface x geometry kind
        |  scene_depth image
forward  recorded pass   depth: load, EQUAL, no write   pipelines: forward x surface x geometry kind
        |  hdr_color, object_ids, object_motion images (color: clear, store)
translucent recorded pass  depth: load, LESS_EQUAL, no write   pipelines: {translucent, additive} x surface x geometry kind
        |  hdr_color (color: load, blend, store), object_ids, object_motion (load, write mask 0)
display  graphics        samples hdr_color -> display target
``

- One node per row, added in this order. Topology depends only on
  `FrameSettings` (extent class, formats, tier); loading a surface type, a
  geometry kind or a material instance never changes it.
- `hdr_color` (`RGBA16Float`) and `scene_depth` (`D32Float`, the format the
  context templates declare) are images the FrameGraph owns. Each node binds
  them directly: depth and forward bind `scene_depth` in their render-pass
  controls with their own load operations, forward binds `hdr_color` as its
  color attachment, and display binds it as `scene_color`.
- Depth and forward cannot fuse (different color attachments); forward and
  display cannot fuse (display samples forward's color). The expected
  telemetry is one render scope per node.

## 3. Pass nodes

The pass nodes are the cooked bundles themselves: the `StaticMesh` variant
of `programs/materials/depth` and the `DefaultLit x StaticMesh` variant of
the forward `DefaultLitSurface` bundle. The display node is
`pipelines/post/display` (section 13).

- A pass node's own Stage is pipeline 0 and is never drawn: every draw binds
  a pipeline prepared from the bundle of the draw's surface and geometry
  kind, including the pass node's own variant. Its `geometry.*`,
  `object_data.*` and `material.*` parameters are per-draw because no node
  writes them; `view` and `lighting` are pass-wide.
- The variants are fixed built-ins, so topology never depends on which
  surface type loaded first.
- Attachments are bound, not linked: a plain `vd.pipeline` Program has no
  attachment output boundary, so the graph has no Storage or Value edge
  between the nodes. Execution follows node order, and the Runtime derives
  barriers and layout transitions from the resources each command accesses
  (`buildCommandBarriers`), so binding the same image to several nodes is
  ordered and synchronized correctly.
- Every node parameter is exported as `<node>.<parameter>` (`depth.view`,
  `forward.material.params`, `display.scene_color`), so the invocation binds
  each node's pass-wide parameters and the initial bindings of its per-draw
  ones. Sets are sealed against the bundle variant and use its unprefixed
  names. `FrameGraphLinkTest` checks the whole arrangement.
- Rejected for now: library pass Modules returning `vd.color_output` and
  `vd.depth_output`, and a VernonDSL change letting pipeline assets expose
  attachment outputs. Graph edges become necessary only for Runtime-owned
  transient attachments (E6 aliasing) or cross-node scope fusion; until
  then they add VernonDSL work without changing the frame.

## 4. Constants

View constants and instance data are separate, following architecture
section 4.2, so a camera move rewrites no instance row and re-seals no
per-draw set:

- `ViewConstants` (pass-wide, bound per frame): the rotation-only
  view-projection and the camera position as f32 high and low parts.
- `InstanceData` (a row of the instance table, read through contexts.py's
  `Instances`): the object origin as f32 high and low parts, the
  rotation-scale rows, the pick id and whether it receives shadows. Normals
  use the cofactor matrix of rotation-scale (design.md "Batched scene
  drawing").
- The vertex template forms `(origin_high - camera_high) + (origin_low -
  camera_low) + R * p`, so planet-scale positions never become absolute f32.
  Both `depth_vertex` and `surface_vertex` keep one shared expression,
  because forward tests `EQUAL` against the prepass.

A move or flag change then rewrites only the proxy's row, which
`RenderScene::consumeDelta()` already reports.

## 5. GeometryTable

`GeometryTable` (`render/scene/geometry_table.h`) is the table behind
`GeometryHandle`, with the same generational slot scheme as `RenderScene`:

- A geometry row is CPU data: a shared immutable `SurfaceMesh`, its geometry
  kind and usage, the triangle indices of its faces as representative corners,
  its sections (`first_index`, `index_count`, material `slot`, ascending by
  slot) and bounds over the referenced points. Every `set` issues a new row
  revision, unique over the table's lifetime; a Dynamic row's `write` keeps
  the revision and counts in `writes`.
- The device buffers and one sealed geometry set per row (the kind's vertex
  group) are a `FrameGraph` mirror keyed by slot and revision, so
  `VernonRenderScene` stays CPU-only and a second frame (an editor viewport)
  can mirror the same table. Skinned rows get one set per proxy, because the
  bones are per pose.
- `GeometryTable::validate()` checks slot/generation consistency, revisions,
  that each row is what `makeGeometry` makes of its mesh, and that only
  Dynamic rows were written; `FrameGraph::validate()` checks that every
  mirrored row has its set.
- `MaterialInstanceTable` is the same scheme over shared
  `MaterialInstance`s; its sets are mirrored the same way.
- Draws are indexed draws of a section's index range (design.md, Contexts).

## 6. Pipelines and sets

All caches live in `FrameGraph` and are dropped together on relink.

| Cache | Key | Built | Invalidated |
|---|---|---|---|
| pipeline | (pass node, bundle id, geometry kind) | first draw that needs it, or at material load | relink |
| geometry set | (geometry row, section) | geometry add | row revision |
| material set | (material instance, color pass of its blend) | instance add | row revision |
| mask set | material instance, Masked only | instance add | row revision |
| instance row | proxy slot | proxy add | Transform or Flags dirty |
| batches | pass, cascade, section key | membership change | add, removal, Geometry, Materials, Instance, Visible or CastShadow change |
| instance set | pass, depth pipeline of the kind, row-list offset | first batch at that offset | table growth, row-list growth, unused for a frame |

- A set is sealed against one pipeline and reused by every pipeline whose
  endpoints correspond: geometry and instance sets are sealed for the depth
  pipeline of their kind and serve every forward pipeline too, and one
  material set serves every geometry kind of its surface.
- Each pass draws one instanced draw per batch over its range of the row
  lists, which culling fills each frame (design.md "Batched scene drawing").
- Recording order in both passes: (pipeline, material or mask set,
  geometry). Sets are sticky, so consecutive draws rebind only what changed.
- Opaque and masked sections draw, in the depth and shadow passes with their
  surface's `depth`, `masked_depth`, `shadow` or `masked_shadow` pipeline of
  the geometry kind, which runs the surface's `vertex()`; the material's
  raster set (the `material.*` that Program reflects, with `opacity_mask.*`
  when masked) takes the material slot of the draw. A masked section's
  pipeline samples the material's opacity mask (texture, one-hot channel,
  cutoff) with the mask texture's own sampler and discards below the
  cutoff. In the forward pass it draws with its
  surface's forward pipeline like an opaque section: `EQUAL` with no depth
  write shades exactly the pixels the prepass kept, so the forward Program
  never discards and masked and opaque materials of a surface share it.
- The surfaces' depth and shadow Programs conform to the node's own
  geometry-only Program by adding only per-draw `material.*` and
  `opacity_mask.*` parameters (recorded_draws.md section 4), so materials
  add pipelines, not nodes, and geometry and instance sets serve every
  pipeline of the pass.
- Translucent and additive sections draw in neither pass (section 11).
  `validate()` reports a material without a set sealed for the prepared
  pipeline of its blend's color pass, a material that casts depth without a
  raster set or another blend with one, a depth or shadow draw whose raster
  set does not match its pipeline, a draw whose pipeline belongs to another
  node, and depth and
  forward batches whose members or drawn instances differ in total.

## 7. Per-frame loop

1. `consumeDelta()`; release removed proxies' rows, write the rows of added,
   moved or reflagged proxies, and mark the batches stale on membership
   changes. The table uploads its dirty lines, and stale batches rebuild.
2. Bring the geometry and material mirrors up to the tables' revisions,
   then update `ViewConstants` and `Lighting` in place. The placeholders
   (section 8) and `display.scene_color` are bound at compile and resize; the
   attachments and the display target are invocation targets.
3. Record the depth and forward passes from the visible proxies (the view
   and cascade caster volumes culled in one walk of the SIMD R-tree over world
   bounds, design.md "Chunked culling"; GPU culling is phase 5).
4. Wait for frame f - 2, then invoke once asynchronously, commit, and keep the
   submission in a ring of two. Nothing else is submitted for the frame.
   `finish()` waits for both pending frames.

Two frames are in flight (`pipelined_submission.md` section 14.3). Nothing
the CPU rewrites is read by a pending frame:

- `ViewConstants`, `Lighting` and every value in a set are host values the
  Runtime copies when it binds them, so frame f + 1 rewrites them freely.
- A mirror rebuild creates new buffers and sets; the Runtime's retained
  leases keep the ones a pending frame bound alive until it completes
  (VernonDSL `runtime/design.md` section 13). The FrameGraph keeps no
  per-frame copies of them.
- Consecutive frames share `scene_depth`, `hdr_color` and possibly the
  display target. They run in queue order, and the Runtime's barriers order
  each frame's accesses after the previous frame's.
- A frame's device failure is reported by the render that waits for it, or
  by `finish()`, as `frame <n> failed on the device`.

Waiting for f - 2 rather than f - 1 lets the CPU record frame f while the
GPU runs frame f - 1. The ring bounds latency, the engine's pacing policy;
the Runtime's own bounds limit only its resources.

## 8. Decisions

1. **Placeholder initial bindings.** The Runtime requires every Program
   parameter of an invocation to be bound, and for a per-draw parameter that
   binding is the recording's initial value (`recorded_draws.md` section 3).
   The frame has no meaningful initial geometry, instances or material, so
   `FrameGraph` owns placeholders, created and bound on each pass node at
   compile: a degenerate `StaticMesh` (one vertex, one index; the
   HAL rejects zero-size buffers),
   a one-row instance table with its row list, and a default
   `DefaultLitSurface` instance. The recorder binds geometry, instance and
   (forward) material sets before every
   draw, and `FrameGraph::validate()` checks that coverage, because a draw
   missing a set would otherwise draw the placeholder instead of failing.
   Rejected for now: a VernonDSL Runtime change letting such parameters stay
   unbound; revisit if placeholders grow with pass or geometry kinds.
2. **Bundle variants as pass nodes with bound attachments** (section 3)
   instead of library pass Modules or a VernonDSL attachment-output change.
3. **Constants split** (section 4), which changes the context templates and
   re-cooks every material bundle.

## 9. Gates

Automated, on OpenGL through `run_on_desktop.ps1`:

- A scene of `assets/builtin/models/` meshes with `DefaultLit` and `Unlit`
  material instances renders a new golden image (added only after approval;
  until then `FrameGraphTest` asserts pixels under ambient-only lighting).
- Masked raster: a masked quad whose mask cuts its left half shows the
  object behind it there, and itself elsewhere.
- Telemetry: one render scope per node; forward pipeline binds equal the
  number of distinct (surface, geometry kind) pairs drawn.
- Structure stability: adding and removing proxies, geometry and material
  instances across frames causes zero relinks and zero pipeline rebuilds.
- `GeometryTable::validate()` and `FrameGraph::validate()` after mutations;
  `GeometryTable` joins the proxy fuzz target's operation set.
- Frames in flight: 64 frames rendered without a wait, each moving a
  proxy and binding its own lighting into its own display target; each
  shows only its own values.
- Planet-scale precision: an object 6371 km from the origin, viewed from
  10 m away, renders the same pixels as the same scene at the origin.

## 10. Slice 2: cascaded shadows

The algorithm and its parameters are in design.md, "Cascaded shadow maps".

- The `shadow` node is the `StaticMesh` variant of `programs/materials/shadow`
  and records every cascade into `shadow_map`, which the FrameGraph owns
  (`D32Float`, sampled; a 1x1 image when `ShadowSettings::cascades` is 0).
  Forward binds it as `forward.shadow_map`, and `shadow.shadows` and
  `forward.shadows` take the same `ShadowConstants`.
- Cascades are fitted after the view constants, and their near planes move
  while draws are collected, so `ShadowConstants` are packed after
  collection.
- Shadow draws use the geometry, object and mask sets of the depth pass plus
  one sealed `cascade.constants` set per cascade, made at link. Recording
  order is (cascade, pipeline, mask set, geometry), so the viewport, scissor
  and cascade set change once per cascade.
- `validate()` checks that every shadow draw has a cascade set and a
  pipeline matching its mask.

Gates, on OpenGL: a caster darkens only the direct light on the floor behind
it; proxy flags and a zero shadow distance switch shadows off; a caster
outside the view still shadows what the view sees; shadows hold at
planet-scale camera positions; a frame without cascades draws no shadows;
and the cascade fitting tests in `cascaded_shadows_test.cpp`.

## 11. Slice 3: translucent and additive

The ordering and blending rules are in design.md, "Translucency".

- The `translucent` node follows forward. It is the `UnlitSurface x
  StaticMesh` variant of the translucent bundle, with `materials/unlit_translucent`
  as its placeholder material. It binds `scene_depth` and both color targets
  with load operation Preserve, and takes the same `view`, `lighting`,
  `shadows` and `shadow_map` as forward.
- Translucent and additive pipelines conform to the node like forward
  pipelines conform to forward: the contexts differ only in blend state. A
  material's set is sealed for the pipeline of its blend's color pass, so
  `forward` and `translucent` draws never share a material set.
- Blended sections skip the depth and shadow passes, and a proxy with only
  blended sections does not extend the cascades. In view, they are recorded
  back to front, so pipelines and material debug groups change per draw;
  geometry sets are those of the depth pass, and each run of equal sections
  draws as one instanced draw over its rows of the translucent row list.
- `validate()` checks that translucent draws are sorted.

Gates, on OpenGL: two overlapping translucent quads composite in depth
order, and swapping their depths swaps the result with zero relinks; an
opaque section in front hides a translucent one; two quads at equal
distance draw in slot order, the nearer one first, and the farther still
blends over it because neither writes depth; an additive quad adds its
alpha-weighted color; translucent and additive draws leave the object IDs of
the opaque surface behind them; a translucent caster casts no shadow.

## 12. Slice 4: sky

The atmosphere model and its parameters are in design.md, "Atmosphere".

``text
transmittance       graphics  draws transmittance_lut        (Atmosphere only)
multi_scattering    graphics  draws multi_scattering_lut     (Atmosphere only)
sky_view            graphics  draws sky_view_lut             (Atmosphere only)
aerial_perspective  compute   writes the aerial perspective volume (Atmosphere, high tier)
                    graphics  draws the aerial perspective atlas   (Atmosphere, compatibility tier)
shadow, depth, forward        as in section 2
sky                 graphics  samples scene_depth; hdr_color: load, blend, store   (CubeMap or Atmosphere)
translucent, display          as in section 2
``

- `FrameSettings::sky` (`None`, `CubeMap` or `Atmosphere`) chooses the
  nodes, so changing it recompiles the frame; `FrameSky` holds each kind's
  per-frame inputs, and each kind reads only its own.
- Each LUT pass draws one fullscreen triangle into its LUT, load Discard,
  since it covers every texel. The high tier's aerial perspective is a
  kernel-only Module writing the volume the FrameGraph binds to its `volume`
  input, which VernonDSL publishes `in_place`, so the frame is still invoked
  asynchronously. A LUT pass's label is also the name of the parameter
  through which later passes sample its texture, such as
  `sky.transmittance`. Pass order puts each LUT's write before its readers
  (section 3).
- The LUTs are recomputed every frame from the `medium`, `view` and `rays`
  values, so moving the sun or changing the medium updates values and never
  relinks.
- The `sky` node draws one fullscreen triangle as a bound draw. Where
  `scene_depth` is 1 it writes the sky with alpha 0, and elsewhere it returns
  the in-scattered light with the transmittance as alpha. One blend,
  (ONE, SOURCE_ALPHA) on color, serves both cases. A `CubeMap` sky binds
  `FrameSky::cube_map` as `sky.environment`, and rebinds it only when the
  frame shows another cube map; a `CubeMap` frame without one fails.
- Under `Atmosphere`, the radiance that `lighting` gives forward and
  translucent is the sun's, times its transmittance at the camera's height,
  computed on the host in f64.
- Each LUT pass is a graphics pass and so a span of its own in
  `FrameTimings`. The sky node is a bound draw, so it has a timed span but no
  graphics telemetry.
- `validate()` checks that the LUTs, the cube map and the sampler cache
  exist exactly for the compiled sky kind.

Gates, on OpenGL: a cube map sky shows each face toward its direction, with
+y at the top of the image, and swapping the cube map rebinds it with zero
relinks; a noon atmosphere is blue at the zenith and a sunset one reddens
toward the sun; the sun disk's luminance is its transmitted illuminance over
its solid angle; from orbit, space above the limb is black, the limb blue and
the day side lit; the haze in front of a black wall grows with distance, and
a far white wall keeps the air's grey mean transmittance; lit surfaces take
the transmitted sunlight and none at night; a planet-centered frame matches
the same frame at the origin; timings run in node order, and sun and medium
changes cause zero relinks; unphysical media are rejected; the compatibility
tier's atlas hazes walls from 200 m to beyond the last slice within 0.4% of
the high tier's volume. The CPU transmittance is checked in
`atmosphere_test.cpp`, and the LUT Programs against float64 references in
`test_atmosphere.py`.

## 13. Slice 5: post

The algorithms and their parameters are in design.md, "Post-processing".

``text
..., translucent              as in sections 2 and 12
bloom_down0..5      graphics  draws bloom level k from hdr_color or level k - 1
exposure            compute   meters bloom level 0; writes the exposure texel   (high tier)
                    graphics  draws the fixed exposure into the texel           (compatibility tier)
bloom_up4..0        graphics  adds level k + 1 into level k (load Preserve)
display             graphics  samples hdr_color, bloom level 0 and the exposure texel -> display target
``

- The high tier's `exposure` is a compute Module with no outputs: its
  kernels write the image the FrameGraph binds to `exposure`, published
  `in_place` like the aerial perspective's write. The histogram is a
  Module-local tensor, so it never leaves the node. It runs before the
  upsamples, which add the coarser levels into the level it meters.
- The bloom levels are frame-relative attachments: `resize` recreates and
  rebinds them with `hdr_color`, and `prepare` sets the metering's
  `level_size` and `groups` values from level 0. The exposure texel is
  created once at compile, zeroed, and never recreated, because it carries
  the adaptation from frame to frame.
- `FramePost` holds the per-frame inputs: `FrameExposure`, the bloom
  intensity and the frame's delta seconds. `render` validates them and packs
  one `PostConstants` value for both nodes, so changing them never relinks.
- Every post pass is a span of its own in `FrameTimings`.
- `validate()` checks every level's size against the extent and that the
  exposure texel and the sampler cache exist.

Gates, on OpenGL: middle grey at unit exposure shows 126 or 127 with every
channel within a step; AgX rises strictly from black to near white; fixed
exposure and compensation scale by whole stops; auto exposure meters the
first frame at once, then adapts at its up and down speeds, and holds with a
zero delta; bloom leaves a uniform scene unchanged and spreads a bright
sphere symmetrically; a resized frame post-processes like a freshly compiled
one; settings outside their domains are rejected; pipelined frames each show
what they show when rendered alone; the compatibility tier exposes an Auto
frame exactly as a Fixed one.

## 14. Render graph and frame features

Slices 1 to 5 grew one closed frame: a fixed pass enum, and parameter
bindings chosen by comparing pass and parameter names. This slice splits it
into a generic render graph and the features that declare passes on it, so
the editor and applications add passes without editing the frame.

- `RenderGraph` (`render/frame/render_graph.h`) knows Programs, textures,
  samplers, values and attachments, and nothing about scenes. It is built
  once by `RenderGraphBuilder` and compiled into one `ProgramGraph`.
- A `FrameFeature` declares its passes and textures (`setup`), finishes what
  needs the linked frame (`linked`), and sets values and recordings every
  frame (`prepare`). The built-in features are `ScenePasses` (shadow, depth,
  forward, translucent), `SkyPasses` (the LUTs and the sky) and `PostPasses`
  (post and display).
- `FrameGraph` composes the built-in features chosen by `FrameSettings`,
  then `FrameSettings::extensions`, and keeps the public API of the earlier
  slices. A feature instance belongs to one frame.
- Features share only `FrameTargets`: `hdr_color`, `scene_depth`,
  `object_ids`, `object_motion` and the imported display target. The textures a feature
  declares itself are its own.
- Tiers (architecture.md section 8.3): `FrameSettings::tier` forces one; none
  runs the high tier when the device reports compute and storage buffers,
  else the compatibility tier, and a forced tier the device cannot run fails
  the compile. The built-in features take the tier and choose their Programs
  by it: tier-specific ones live under `pipelines/high/` and
  `pipelines/compatibility/`, and Programs both tiers run keep their
  untiered ids. A feature declares the capabilities its Programs need
  (`FrameFeature::requirements`); the compile rejects one its tier lacks,
  naming the feature's index and the capability, so no pass branches on
  capabilities at run time.

Textures:

- A texture has a dimension, a format, an extent, fixed or frame-relative
  (ceil(frame extent / divisor) on both axes), and a lifetime. A `Frame`
  texture's contents are undefined when the frame begins, so some pass must
  write it before any pass reads it. A `Persistent` texture starts at zero
  and keeps its contents across frames. A frame-relative one is created
  again at zero when the frame resizes, so what it carries, like the
  temporal antialiasing history, starts over.
- Usage flags are derived from the declared accesses. A storage binding whose
  reflection has a sample result class other than NONE is also sampled by the
  Program (image_resources.md section 3), so it gets `Sampled` too. An
  exported texture, which the caller reads after the
  frame, also gets `TransferSource`.
- An imported texture is supplied every frame, like the display target or
  `FrameSky::cube_map`. One bound as a Program parameter binds a zero
  placeholder at compile and is rebound only when the supplied resource
  changes. One used as an attachment must have its declared format, because
  the pipeline was cooked for it.

Passes:

- A pass has a label, a stage, a Program (and its variant), and a kind:
  compute, recorded graphics (draws recorded every frame), or bound graphics
  (a fixed vertex count without vertex input). It is exported under its
  label, as in section 3.
- Each parameter of the Program is declared exactly once: as a texture,
  whose access (sampled, storage read, write or read-write) comes from the
  Program's reflection; as a sampler; as a value, zero until a feature sets
  it; or under a per-draw group prefix with a placeholder binder (section 8,
  decision 1). An undeclared parameter, and a declaration naming none, is a
  compile error.
- A graphics pass declares its color attachments (location, texture, load
  operation and clear value) and at most one depth attachment.

Order: passes run in stage order (`Precompute`, `Shadows`, `Depth`,
`Opaque`, `Sky`, `Translucent`, `PostProcess`, `Display`, `Overlay`) and, within a
stage, in the order they were added. Rejected: ordering by dependencies. The
forward, sky and translucent passes all write `hdr_color`, so a dependency
sort would still need the order of writers stated, and stages are exactly
that statement for an extension. Unity's `RenderPassEvent` and Unreal's scene
view extension hooks are the same idea.

Compile checks:

- a `Frame` texture read before any pass writes it (sampled, storage read, or
  an attachment with load operation Preserve). A read-write binding counts as
  a write, because a Module reads only what it wrote itself;
- a `Frame` texture that no pass reads and the caller does not export;
- graphics passes whose attachments differ in extent.

Rejected: culling unused passes. The topology is compiled once from the
settings, not rebuilt every frame like Unreal's RDG, so a feature already
decides at setup which passes exist, and an unused output is a declaration
error rather than something to skip silently.

Per frame, features set values by pass and parameter, every recorded pass
gets its recording, and every imported texture gets its texture; the graph
then invokes the frame and keeps frames in flight as in section 7. `resize`
recreates the frame-relative textures and rebinds every parameter bound to
one; attachments are invocation targets and need nothing.

Telemetry is per graphics pass, by label. Timings are spans: one per
graphics pass, and one per run of consecutive compute passes, because the
Runtime reports scopes by canonical node and does not say which canonical
nodes a compute child became. The span lists the passes it covers. The scene
counters (pipeline builds, uploads, set builds, culled proxies) belong to
`ScenePasses`.

Images stay bound, not linked (section 3). `Frame` textures are the ones
that become graph-owned transient storage when VernonDSL's E6 lands, so
aliasing will need no change to the declarations.

Gates, on OpenGL: every earlier gate holds through the built-in features; an
extension feature adds an `Overlay` pass that draws over the display target
with zero changes to the built-in code; a pass added to an earlier stage
after a later one still runs first; and each compile check above rejects its
case with an error naming the pass and texture. On the `opengl33` test
device (architecture.md section 14) every frame test runs the compatibility
tier on a GL 3.3 core context against the same goldens, and the context
stays within the device's version.

## 15. Selection outline

`SelectionOutline` (`render/frame/selection_outline.h`) is the first editor
feature. It is not built in: an application adds it through
`FrameSettings::extensions`, and the frame does not know it exists.

- The selection travels in the ID target. The forward pass already writes
  the proxy slot + 1 of each selectable proxy; the top bit
  (`selected_object_bit`, outline.py's `SELECTED`) is set when the proxy is
  `Selected`. Changing the selection rewrites that proxy's instance row, as
  any flag change does, and never relinks. Readers of the ID mask the bit off.
- One bound fullscreen pass, `outline` in the `Overlay` stage
  (`pipelines/editor/outline`), loads the IDs and blends the outline color
  over the display target (load Preserve). A pixel outside the selection is
  outlined when a selected texel lies within the outline width (a disc, in ID
  texels), so the outline hugs the visible part of the selection and never
  covers it. Display pixels map to ID texels by their normalized position,
  because the display target may have another extent.
- Rejected: a per-frame buffer of selection bits indexed by ID. The render
  graph would need buffer declarations, and the host would upload it every
  frame, for information the object constants already carry. Rejected: a
  separate selection mask target, written by a second draw of the selected
  proxies (Unity's and Unreal's editors); on this tier the forward pass writes
  the IDs anyway, so the mask costs one more draw per selected proxy for no
  new information. The high tier's visibility buffer stores clusters, not
  proxies; there the outline reads the instance's selection flag instead,
  with the same pass shape.
- The outline color is display-encoded, so it is exact whatever the
  exposure. Hidden parts of the selection are not outlined.

Gate: the outlined image equals the plain one with the outline color on
exactly the pixels the reference computes from the ID target, and clearing
the selection restores the plain image without relinking.

## 16. Debug draw

`DebugDraw` (`render/frame/debug_draw.h`) draws editor lines: proxy bounds,
colliders, anything an application computes. Like the outline it is an
extension, added through `FrameSettings::extensions`.

- Immediate mode: `line`, `box` (local bounds under a `ProxyTransform`, as a
  proxy's bounds are placed) and `sphere` (three great circles) queue lines,
  and the next frame draws and consumes them, also when it rejects them. A
  retained mode would need handles and removal for lines an editor recomputes
  every frame anyway.
- One recorded pass, `debug_lines` in the `Overlay` stage
  (`pipelines/editor/debug_lines`, line topology), draws over the display
  target. Its per-draw group `lines.` is a vertex group of three attribute
  columns: camera-relative position (made relative in f64 on the host, so
  planet-scale ends stay precise), a depth-test flag, and the
  display-encoded color.
- A tested line is discarded where its depth exceeds the scene depth's texel.
  Rejected: a depth attachment. The display target may have another extent
  than `scene_depth`, and a pass's attachments share one extent. Rejected:
  drawing into `hdr_color` before post-processing, which would expose and
  tonemap debug colors.
- Each frame uploads new column buffers; the sealed set retains them until
  the frames reading them retire, so no frame in flight sees another's
  vertices. Frames without lines record no draw.
- Attributes rather than storage buffers keep the Program at GLSL 330, so
  both tiers draw lines with it. Every built-in Program both tiers run cooks
  for GLSL 330; only the high tier's compute Programs (aerial perspective
  volume, exposure metering) cook for 4.30.
- `DeviceBuffer`, `upload` and `table` moved to `render/frame/device_buffer.h`,
  shared by the scene passes and debug draw.

Gate: tested lines leave every pixel of a nearer proxy untouched while
always-visible ones cover it; a frame without new lines equals the plain
frame; box edges land on the projection of the transformed bounds, with
scale applied before rotation; and bad ends or colors are rejected by name.

## 17. ImGui on window surfaces

Status: implemented on OpenGL. `UiRenderer` (`app/ui/ui_renderer.h`) is Dear
ImGui's renderer backend. It draws ImGui's draw data with one recorded pass
into window surfaces (VernonDSL `specs/runtime/presentable_surfaces.md`),
replacing `imgui_impl_opengl3`, the immediate surface scope and the GUI's own
swap. It is the last native GPU path of architecture section 2, principle 1.

Windows:

- One `WindowSurface` per ImGui viewport: the main window, and one per
  platform window that multi-viewport creates, made in
  `Renderer_CreateWindow` and destroyed in `Renderer_DestroyWindow`. Each is a
  HAL surface over its SDL window. Its GL callbacks make the device's context
  current on that window (`SDL_GL_MakeCurrent(window, device_context)`), swap
  with `SDL_GL_SwapWindow` and report `SDL_GetWindowSizeInPixels`.
- The main window presents `FIFO` and the others `IMMEDIATE`, so only the
  main window paces the frame, as the stock backends set swap interval 0 on
  secondary windows. `GUIConfig::vsync` off presents the main window
  `IMMEDIATE` too, so frames are unpaced for measurement (the Editor's
  `--no-vsync`).
- Each frame a window acquires, draws and presents. A zero size skips its
  frame; `SURFACE_OUT_OF_DATE` configures it to the window's size and
  acquires again. Two images per window, so acquire never waits on the GPU
  with the frames in flight of section 7.
- The SDL3 platform backend still initializes for OpenGL: secondary windows
  must be created with `SDL_WINDOW_OPENGL`, in the main window's pixel format,
  to accept the device's context. It also creates a GL context per secondary
  window, which nothing makes current. Accepted; patching the vendored
  backend was rejected.

Graph:

- Each window has its own `RenderGraph`: one imported texture, `window`
  (`RGBA8UNorm`), and one recorded pass, `imgui` (`Overlay`,
  `pipelines/editor/imgui`), whose color attachment clears to the UI's grey.
  The graph's extent follows the window's size. Rejected: one graph invoked
  once per viewport. An invocation is one frame of the frames-in-flight
  accounting, and recordings and imported textures are supplied per frame.
- The acquired image enters the graph as a `Texture2D` that adopts a HAL
  image and view the engine does not own (`ImportedTextureStorage`; releasing
  only forgets them). The texture is dropped before present. Submissions
  that used the image finish before the surface frees it (VernonDSL
  `image_resources.md` section 7).

Program and draws:

- Vertices are attribute columns of the `geometry.` vertex group, as in debug
  draw. The host widens each `ImDrawVert` to position, UV and RGBA color over
  255 while it concatenates the draw lists, because kernels have no bit cast
  or shift to unpack the packed color. Indices are 32-bit
  (`ImDrawIdx` is `unsigned int`), because VernonRuntime's index type is
  `u32` only.
- One vertex buffer and one index buffer hold every draw list of a window's
  frame. Each `ImDrawCmd` sets its scissor, binds its texture's set, and
  draws `ElemCount` indices from its index offset, with `base_vertex` the
  list's vertex offset plus `VtxOffset`.
- The scissor is the clip rectangle minus `DisplayPos`, times
  `FramebufferScale`, clamped to the window. A command with an empty
  rectangle is skipped. Image row 0 is the window's top row (VernonDSL
  `presentable_surfaces.md` section 5), so no flip is needed.
- Per-draw groups: `geometry.` holds the vertex buffer (one set per window
  per frame, uploaded like debug draw's lines) and `texture.` holds a sampled
  texture with a linear clamp sampler (one set per texture). The pass value
  `projection` holds the scale and translation from `DisplayPos` and
  `DisplaySize`.
- Blending is source alpha over, with alpha `One, OneMinusSrcAlpha`. There
  is no depth and no culling, as in `imgui_impl_opengl3`. ImGui's vertex
  colors and the textures it shows are display-encoded and the surface is
  `rgba8_unorm`, so values pass through unencoded, as before.

Textures:

- `ImTextureID` is the address of the texture's `TextureResource`, not a
  native name.
- The font atlas follows ImGui's `RendererHasTextures` protocol: a request
  creates an `RGBA8UNorm` `Texture2D`, an update uploads only the rectangles
  it marks (`Texture2D::uploadTexture`), and a destroy releases the renderer's
  reference at once; the recordings and sets of frames still in flight retain
  the texture until those frames retire.
- Engine `Texture2D`s that widgets show (`Painter::fillRectImage`, the
  cursor) register for the frame through `uiTexture` and receive an ID. Each
  window caches a texture set per ID and drops it after a frame that does not
  draw it.

Capture: `GUI::captureNextFrame(viewport, reader)` hands `reader` the image of
the next frame drawn into that viewport's window, after the `imgui` pass is
submitted and before present, top row first. A frame that draws nothing keeps
the reader waiting; destroying the window drops it. This replaces
`downloadDefaultSurface`, which read framebuffer 0 after the swap, when the
contents of the back buffer are undefined.

Deleted: `imgui_impl_opengl3`, `ImmediateTargets::beginSurface` and
`downloadDefaultSurface`, `captureDefaultRenderSurface`, and the GUI's
`SDL_GL_SwapWindow` and context save/restore.

Gate, on OpenGL: the editor window golden (`editor/tests`
`module_lib_test`) holds within its tolerance; a secondary viewport presents
its own image; a resize reconfigures without a failed frame; and nothing
draws into framebuffer 0 except the HAL's present blit. The last three are
`app/tests/ui_renderer_test.cpp` and a source check. The editor window
golden was later deleted together with the reflection-driven `ModuleLib`
inspector it captured.

## 18. Frame cost

Measured offscreen on OpenGL, Release, scenes of N lit boxes with shadows
(about 3.9 draws per box across shadow, depth and forward), against the legacy
GL renderer on the same scenes:

| Boxes | Before | After | Legacy |
| ----- | ------ | ----- | ------ |
| 0     | 1.0 ms | 1.0 ms | 0.28 ms |
| 100   | 13.3 ms | 7.4 ms | 0.45 ms |
| 1000  | 122 ms | 50 ms | 3.4 ms |

The Editor's 60 fps was vsync (`--no-vsync` lifts it). "Before" created a
native binding set per recorded draw (about 30 µs each) and copied every set
frame of a pass into every draw, which grew quadratically. VernonDSL now
builds a sealed set's native state once (partial binding sets, VernonDSL
`specs/program/recorded_draws.md` section 12) and shares one argument record per
pass. The remaining about 11 µs per draw is VernonDSL's per-draw planning
and value filling, the OpenGL provider's per-draw retains and state lookups,
and recording validation; the recorded-draws contract allows planning once
per pass, which is the next step when draw counts matter.
