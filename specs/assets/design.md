# Texture assets

## Authored sources and cooked artifacts

Textures follow the Program model: authored data is a cook input, and the
runtime mounts only cooked artifacts.

- One authored kind, `*.texture.json` (schema 3), covers every dimension:
  `2d`, `2d_array`, `3d`, `cube`, and `cube_array`. A per-dimension manifest
  type would duplicate usage, format, mip, sampler, and streaming handling for
  what differs only in how sources map to layers. Sources are PNG/JPEG/BMP,
  Radiance `.hdr`, or `.cube` LUTs. The runtime never reads authored files,
  and so never decodes images for mounted assets.
- The build-time cook writes `<stem>.texture.cooked.json` (schema 2) into the
  same relative directory of a cooked mount, and the payload into
  `artifacts/<content hash>.vtex` (version 5) beside it. The cooked manifest
  carries id, dimension, streaming, the full sampler, and one entry per
  encoding, `artifacts.<encoding> = {uri, content_hash}`; the uri must be a
  relative `.vtex` path without `.`/`..` parts. Carrying dimension and sampler
  lets the registry answer typed loads without opening any artifact.
- The runtime requires the `uncompressed` encoding. Target encodings such as
  BC7/ASTC are later entries beside it, chosen per target like a Program's
  ArtifactSystem, and need no authored-format change.

Authored manifests name `usage` (color, linear, normal, data, hdr) rather than
a color space; usage picks the default format (`rgba8_srgb`, `rgba8`, `rgba8`,
8-bit or 32-bit float by source, `rgba16f`), the sRGB decode, and the mip
filter. An explicit `format` keeps the leading channels after expanding to
RGBA (gray replicates, missing alpha is 1).

## Compiler conventions

- Mips are filtered in linear light: sRGB-encoded sources are decoded before
  `INTER_AREA` downsampling and re-encoded for `rgba8_srgb`, otherwise mips of
  color textures darken. Normal-map mips are renormalized. 3D depth mips
  average the slices `[j*d/d', (j+1)*d/d')`. A chain stops once its largest
  side reaches `max(mips.min_size, 1)`.
- Layers are `cube * 6 + face` with faces ordered +X, -X, +Y, -Y, +Z, -Z.
  A 3D texture has one layer whose subresource holds all slices z-major. The
  payload is mip-major then layer, each subresource aligned to 16 bytes.
- Equirectangular projection uses `u = 0.5 + atan2(d.x, -d.z) / 2pi`,
  `v = acos(d.y) / pi`, so the image center faces -Z, the OpenGL cube-map face
  directions, wrap addressing in u and clamping in v.
- `.cube` LUT entry `r + g*N + b*N^2` (red fastest) becomes texel
  `(x=r, y=g, z=b)`. Only `LUT_3D_SIZE` with the default domain is accepted;
  1D LUTs are rejected rather than silently stretched.

Artifacts rather than a runtime cache, because the payload is a deterministic
function of authored data, is needed on platforms that cannot decode or write
(mobile, packaged builds), and must be validated before shipping rather than on
first load. A runtime cache would also write derived data next to or outside
read-only mounts.

The cooker is the standalone host tool `VernonTextureCooker`, built from
`VernonTextureAssetFormat` (the format and cook code only). It cannot live in
the engine's module libraries because the engine links the cooked built-ins it
produces. Cross-compiled
builds pass a host-built cooker as `VERNON_HOST_TEXTURE_COOKER`.
`vernon_add_texture_assets()` cooks one authored root into one cooked root.
The cook first cooks everything, and only then prunes the cooked texture
manifests and artifacts it did not produce, so a failed cook leaves the
previous outputs loadable. Pruning is why two texture cooks may not share or
nest output roots; other cooked asset types may share them. Duplicate ids
within a source root fail the cook before anything is written, across all
dimensions, because they share one id space. Cooked manifests are rewritten
only when their bytes change.

Authored descriptors are parsed from JSON only. Binary serialization of
authored descriptors was dropped: a package cooker embeds cooked artifacts,
never authored data.

## Artifact identity

The content hash is FNV-1a 64 over compiler version, dimension, the settings
that change texels (usage, format, flip_y, mips, tiles, cube size), and the
source bytes. Asset ID, streaming, sampler, and file location are excluded, so
identical texture content shares one artifact under `artifacts/`. GPU
resources are keyed by `textureResourceHash(content hash, streaming,
sampler)`, since the default sampler and the storage are part of the created
resource. The artifact header repeats the hash: the cook skips decoding
when the existing artifact's header matches, and loading rejects an artifact
whose header differs from its cooked manifest. FNV-1a is used only for
rebuildable identity, not for trust or security decisions.

`.vtex` is explicitly little-endian and versioned. It uses fixed-width fields,
an offset/size table, and validates all ranges before allocating payloads.

## Runtime boundary

Texture cooking, manifests, registries, and providers live under
`Vernon/render/texture/asset` because they use render texture descriptors and
`TextureStorage`. Image decoding and mip generation happen in
`TextureCompiler`, which only the cooker, import validation, and transient
`Texture2DProvider::import` run. Mounted loads only read the artifact and
upload the complete mip batch; GPU creation remains synchronous on the thread
that owns the active graphics context. Procedural textures bypass assets.

One `TextureAssetProvider<T>` template serves all five texture types. There is
no CPU texture cache: artifacts are read once per GPU resource and dropped
after upload, so a CPU cache would only duplicate payloads the GPU already
holds. Providers cache shared GPU resources by resource hash; they do not own
allocations, the selected `TextureStorage` does. Clearing a provider only
drops its references, so textures copied by callers remain valid. A typed load
of an id cooked with another dimension fails instead of reinterpreting layers.
Transient imports hash the encoded bytes and options first and decode only on
a cache miss.

The Python tooling lives in `frontend/python/engine/assets` and runs as
`python -m engine.assets import`. It copies sources, writes schema-3
manifests for every dimension, and validates them by compiling in memory
through `libvcore`; it writes no artifacts, which the build cooks. Validation
shares the C++ compiler with the cooker, so the import tool cannot accept data
the cook rejects. A failed import, including a failed validation after a
forced overwrite, restores every file it touched. The material Program cooker
moved beside it as `engine/assets/materials.py`.

## Unified typed service

`Vernon/asset` contains only the generic, process-wide `AssetService`,
`AssetHandle`, and provider interfaces. Calls use
`AssetService::load<T>(AssetId)` and return `AssetHandle<T>` so repeated loads
can share one cached resource.

Asset types are supplied by `TypedAssetProvider<T>` implementations. Providers
own type-specific registries, compilers, libraries, and caches; the service only
routes by `std::type_index` and replays mounted roots, so the same public load
API can later host MeshAsset without changing the service.
Asset IDs are isolated by type, but duplicate IDs for one type across mounted
roots are rejected.

## Configuration and module boundary

`AssetServiceConfig` is a move-only list of providers and mount roots. Service
initialization registers providers in config order before mounting roots; any
failure shuts down every initialized provider and leaves the service
uninitialized. The empty `AssetService::init()` remains available for headless
tools and tests.

The module owning a concrete asset type owns its provider factory. Render
exposes `addRenderAssetProviders(AssetServiceConfig&)`; the arch-level
`createEngineAssetConfig()` composes those providers with the authored and
cooked built-in mounts.
Generic `AssetService` includes no render, geometry, or scene resources. Adding
an asset type requires a provider and registration in the owning layer's
factory, not another runtime or module abstraction.

Bootstrap order is `backend::Runtime`, `createEngineAssetConfig()`, then
`AssetService::init(config)`, which `Application` runs (`app/design.md`).
Shutdown destroys `AssetService` before `Runtime`, keeping provider GPU
resources inside the graphics runtime lifetime. `createEngineAssetConfig()` is
the only engine configuration: with no graphics device it registers the
material providers in place of the render ones, so a CPU application still
loads scenes and Programs but has no texture providers, which upload to the
graphics device.

# Model assets

## Model cook

An authored `*.model.json` (schema 1: id, source relative to the manifest)
cooks, through the host tool `VernonModelCooker`, into the split assets
(`specs/scene/design.md`): `<id>.vprefab`, the meshes, skeletons and
animations under `<id>/`, one material instance per imported material, a
masked material beside it when the material cuts by alpha, and each image as
a cooked texture `<id>/textures/<leaf>`. The manifest has no `options` yet;
they come with the first importer option.

- Up to date means unchanged inputs, and the inputs are the cook and
  artifact versions, the manifest, every file under the source's directory,
  and the built-in lit materials. A model file references buffers, material
  libraries and images by relative path, and parsing it to find them would
  cost the import the check avoids; masked materials copy the lit parents'
  parameters, so the parents are inputs too.
- `<id>.<type>.cooked.json` lists the outputs and is written after them, so an
  interrupted cook reads as stale. A model whose listed outputs are missing or
  carry another content hash recooks.
- Pruning runs after every model cooked and removes only cooked-model file
  kinds, including cooked textures. A model cook output root is therefore
  exclusive like a texture cook's, and both register in one overlap list.
- Duplicate ids, and ids under another model's id, fail before anything is
  written, as a model names its parts under its id.

The driver is not model-specific. A `CookKind` gives a manifest suffix, a
type and version (both hashed, so bumping either recooks only that kind), the
file kinds it may write beyond the shared ones, and a parser turning a
manifest into a `CookJob`: the id, the input directories, and the cook
itself, which writes through a `CookWriter` (artifacts, JSON documents,
materials with their textures, imported scenes). `*.robot.json` (id, URDF
source, base, actuator groups; `specs/robotics/design.md`) is the second
kind; its inputs are the URDF's directory and those of the meshes it names.
The robotics module defines its kind, so scene does not depend on robotics,
and the cooker binary takes every kind and any number of `--source-root`s,
whose ids share one namespace and one output root.

## Build dependency

The cooker links the module libraries it cooks with, and none of them links a
cooked built-in, so no cook it runs can depend on itself. The cook output is
its own mount root, `builtin_models/`. The INTERFACE target
`VernonBuiltinAssets` holds every cooked built-in: the Programs, the textures
and the model cook. `VernonEngine` (the module libraries plus
`VernonBuiltinAssets`) is what executables and modules that create an engine
asset config link, which orders them after the cooks.

## Shared artifact and document providers

Cooked binary assets of every module share `asset/artifact.h`: the 24-byte
header (magic, version, content hash, body size), the decoder, and the
read and write templates, with each type's `encode` and `decode` found beside
the type. `ArtifactAssetProvider<T>` serves them by `<id><extension>`.
Authored JSON assets share `asset/asset_document.h` (the `schema_version`,
`type` and known-keys check, asset ids) and `DocumentAssetProvider<T>`. The
physics module's `.vcollider` and `.vbody`, motors and physics materials use
them without
depending on scene, and the version lives per type, so changing the model
encoding does not invalidate physics artifacts.

## Terrain prop kit (applications/robot/props_kit)

Terrain props are procedural Blender scripts, not hand-made or AI-made meshes,
so one palette and one set of shape rules keep the art style consistent
(Scarlet/Violet-like: soft, saturated, rounded, no outlines), and each GLB is
tens of KiB instead of tens of MiB. Build them headlessly:
`blender --background --factory-startup --python nature.py -- [names] [--preview]`
(likewise `decorations.py`); output goes to `assets/props/meshes/kit/`, which
is gitignored, so the scripts are the source.

- Authored in meters, pivot on the ground (at the footprint center, or at the
  post of one-sided props), front toward -Y in Blender, i.e. glTF +Z after the
  Y-up export, which is the heading `PlanetActor` gives a site.
- Color is linear `COLOR_0` multiplying a white base color; there are no
  textures, and one material per surface response (roughness, emission).
  Foliage is painted with height, outward-facing and sky-facing terms, which
  stand in for AO and keep crowns readable at a distance.
- Organic bodies are blobs fused by voxel remesh, smoothed, then decimated
  to a per-asset triangle budget (small props under 1k).
- Trees (`trees.py`) are SpeedTree-like, not blobs: a recursive skeleton after
  Weber & Penn, "Creation and Rendering of Realistic Trees" (SIGGRAPH 1995):
  children in phyllotaxis (137.5°) or whorls, a down angle, length from a
  crown envelope (spherical, conical), per-segment random bend and tropism.
  It carries 300–1000 leaf-cluster cards, cut by a generated neutral texture
  (broadleaf fan, conifer spray) that the vertex colors tint. Each card is
  two faces rather than a double-sided material, since the engine culls back
  faces; both share shading normals bent 60–75% toward the crown's bounding
  ellipsoid, so the canopy lights as one soft volume with a leafy outline.
  An opaque core inside the crown was tried and dropped: it showed through
  as a smooth blob; cards on the main branches fill the core instead.
- Blender's exporter does not infer `MASK` from a texture's alpha, so
  `kit.export_glb` writes `alphaMode`/`alphaCutoff` into the GLB's JSON.
  Cycles renders the cards' back faces black (their normals face away), so
  foliage is previewed in the engine: `terrain_shot.py --views kit --kit <names>`.
- Leaf color is a material parameter, not baked: leaf vertex colors are a
  neutral light/shade ramp, the hue is the Leaves material's
  `baseColorFactor` (also patched in by `export_glb`), and the leaves are a
  separate glTF node `leaves`, so one model recolors without touching bark.
  `PlanetActor` gives a label a list of sRGB `leaf_tints` and picks one per
  site by a hash of cell and site index; each tint is a mesh variant whose
  `leaves` materials are `deriveMaterials` records (meshes and other
  materials shared), cached per label and tint. Scripts recolor any spawned
  model with `prefab_part(instance, "<root>/leaves/leaves:material0")` and
  `material_override` (`terrain_shot.py --leaf-tint R G B`).
- Baked tiles store placement labels, so `planet_actor.cpp` maps each label
  to a kit file with a standard extent of 0 (authored scale); product meshes
  keep normalization to a per-label extent. Kit sizes match the old standard
  extents, so baked `size_scale`s still give plausible sizes.
