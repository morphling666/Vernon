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
  `artifacts/<content hash>.cooked.vtex` (version 5) beside it. The cooked manifest
  carries id, dimension, streaming, the full sampler, and one entry per
  encoding, `artifacts.<encoding> = {uri, content_hash}`; the uri must be a
  relative `.cooked.vtex` path without `.`/`..` parts. Carrying dimension and sampler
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

`.cooked.vtex` is explicitly little-endian and versioned. It uses fixed-width fields,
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

The host tool `VernonModelCooker` cooks Layer 2 roots with one kind per
document type (`assetCookKinds`): `*.mesh.json` to `.cooked.vmesh`,
`*.skeleton.json` to `.cooked.vskeleton`, `*.animation.json` to
`.cooked.vanimation`, and `*.prefab.json` to `.cooked.vprefab` with its
colliders, bodies, primitive meshes and deformables. The builtin roots are
`assets/builtin/{models,robotics,physics/prefabs}`; the Layer 1 files beside
the imported folders (raw models, URDF/MJCF and their `*.robot.json`
import descriptors) hold no cook document.

- Up to date means unchanged inputs: the kind and artifact versions, the
  document, the files its job names (a mesh's or animation's source, the
  meshes a prefab's colliders and deformables read), and the built-in lit
  materials. A document edit recooks that asset alone.
- `<id>.<type>.cooked.json` lists the outputs and is written after them, so an
  interrupted cook reads as stale. A job whose listed outputs are missing or
  carry another content hash recooks.
- Pruning runs after every job and removes only cooked file kinds, and once
  the names of the replaced model and robot kinds (`.model.cooked.json`,
  `.robot.cooked.json`, and the physics materials and motors they copied,
  which are now documents read from their authored root). A cook output root
  is exclusive like a texture cook's.
- Ids are unique per kind, and no two jobs write one file: a part a prefab
  names under its id (`<id>/meshes/<renderer>`) colliding with a document's
  asset fails rather than one overwriting the other. Parts of an import do
  live under its prefab's id, so ids may nest.
- The prefab cook reads the meshes it is made from through `CookSources`: a
  Layer 2 mesh in a source root is read from its document and source (and
  cooked in memory where a cooked mesh is needed), so a non-drawn collision
  mesh needs no cooked form; others load through the `AssetService`.

A `CookKind` gives a document suffix, a type and version (both hashed, so
bumping either recooks only that kind), the file kinds it may write beyond
the shared ones, and a parser turning a document into a `CookJob`: the id,
the input files and directories, and the cook, which writes through a
`CookWriter`. Python runs the same cook over roots with
`libvcore.cook_asset_roots`.

## Build dependency

The cooker links the module libraries it cooks with, and none of them links a
cooked built-in, so no cook it runs can depend on itself. The cook output is
its own mount root, `builtin_models/`. The INTERFACE target
`VernonBuiltinAssets` holds every cooked built-in: the Programs, the textures
and the model cook. `VernonEngine` (the module libraries plus
`VernonBuiltinAssets`) is what executables and modules that create an engine
asset config link, which orders them after the cooks.

## Three-layer asset model

Vernon follows Unreal's split of source files, editor assets and derived
data. Layer 2 is Vernon's `.uasset`: an asset holds everything its cook
needs, so the Layer 1 file it was imported from may be deleted.

1. **Layer 1 — raw sources (checked in, read only by import):** `.fbx`,
   `.dae`, `.stl`, `.ply`, `.obj`, `.gltf`/`.glb`, URDF/MJCF with the meshes
   they name, raw images and LUTs.
2. **Layer 2 — assets (checked in under `assets/`):** one asset per logical
   asset, a JSON document plus, for bulk data, a binary source file of the
   same stem. The JSON holds identity, references and settings, so humans,
   diffs and agents edit it directly. The binary holds what import found in
   the source (UE's MeshDescription, FTextureSource).
3. **Layer 3 — cooked data (`VERNON_COOKED_ASSET_DIR`, gitignored):** a
   function of Layer 2, its settings and the cooker version, what UE keeps
   in the DDC and cooked packages.

**The editor loads Layer 2, as UE's editor loads `.uasset`s.** It mounts
the authored roots, so every id resolves to its document; what a document
derives (meshes, skeletons, animations, prefabs) loads from a derived-data
cache beside them, which UE calls the DDC. The cache is Layer 3 made by the
build's own cook (`mountAuthoredRoots`, `assetCookKinds`), keyed by the
cook's content hash, so the editor draws what ships, an up-to-date cache
costs only the check, and an edit re-derives only its asset. The cache is
not a second declaration of ids: it holds only cooked files and the
authored roots only documents. Development builds of the engine mount the
builtin authored root and the build's cooked roots the same way
(`engineBuiltinAssetRoots`).

**Packaged builds (mobile, WASM, shipping) mount only Layer 3**, by
`AssetId`. Every asset they load needs a Layer 3 form, JSON documents
included: types that need no transform cook by validation into
`<name>.<type>.cooked.json`. A package then holds no authored data,
validation happens in the build rather than on first load, and Layer 2
schemas may change with the cook upgrading them while a package reads only
the cooked version.

| Asset | Layer 2 | Layer 3 |
|---|---|---|
| mesh | `.mesh.json` + `.vmesh` | `.cooked.vmesh` |
| skeleton | `.skeleton.json` | `.cooked.vskeleton` |
| animation | `.animation.json` + `.vanimation` | `.cooked.vanimation` |
| texture | `.texture.json` + `.png`/`.jpg`/`.hdr`/`.exr`/`.cube` | `.texture.cooked.json` + `artifacts/<hash>.cooked.vtex` |
| material | `.material.json` | `.program.json` per backend |
| material instance, physics material, motor, scene | `.material_instance.json`, `.physics_material.json`, `.motor.json`, `.scene.json` | `.<type>.cooked.json` |
| prefab (colliders, bodies, deformables inline) | `.prefab.json` | `.cooked.vprefab`, `.cooked.vcollider`, `.cooked.vbody`, `.cooked.vtetmesh`, `.cooked.vpolyline`, `.cooked.vderived` |

Tet meshes, polylines and deformable derivations are Layer 3 only: they
derive from prefab settings (`tetrahedralize: {mesh, cell}`, `line`), so
they get a source format only when an importer of external volume meshes
exists.

### Layer rule

Layer 2 binaries hold source data, never data a setting changes: if editing
a setting in the JSON would require running import again, that data belongs
in Layer 3. A `.vmesh` is a serialized `geometry::SurfaceMesh` (polygons,
per-corner attributes, `material_slot`, joint weights); creased normals, UV
unwrap, tangents, vertex splitting and sections are `buildMesh` output in
`.cooked.vmesh`, controlled by `build` in `.mesh.json`. The `.vmesh` of
model artifact version 13 holds `render::Geometry`, which is derived data,
so that format becomes `.cooked.vmesh`.

Import options (unit scale, up axis) are not settings: they normalize the
source to engine conventions before it becomes Layer 2, so they are baked
into the binary and recorded only as provenance.

Engine-owned source binaries rather than glTF: import already yields C++
data (`ImportedScene`, `geometry::SurfaceMesh`), and glTF stores only triangles,
has no creases or n-gons, and cannot hold tet meshes or polylines, so a glTF
step would be a lossy round trip. Images stay in standard formats because
those already store source pixels losslessly. The price, as for UE, is that
source formats are versioned forever (below).

### Asset documents

A document holds the asset's id, references, settings, and the relative
uri of its source binary. Settings never live in the binary, so editing
them never needs the source again. The document carries no hash of the
binary; the cook hashes its input files, so replacing a binary needs no
document edit, as replacing a texture's image does not.

Ids are the explicit `id` field, independent of the file's location, as in
today's documents (`models/gltf/ball/ball.model.json` is `models/ball`):
moving files breaks no reference, and duplicate ids across mounted roots
are rejected. Renaming an id is a tool's job, since references to it must
change.

```json
{
  "schema_version": 1,
  "type": "mesh",
  "id": "characters/hero/meshes/body",
  "source": "body.vmesh",
  "materials": {"Skin": "characters/hero/materials/skin"},
  "build": {"crease_angle": 45}
}
```

A mesh names no skeleton: its source names the bones it is weighted to, so it
binds to any skeleton with them, and the prefab says which skeleton poses
each renderer. Materials key slots by their names in the source, as names
survive edits that renumber slots. Skeletons are JSON only (bones, joints,
loops, tendons, couplings); they are small, and a robot's joint limits and
dynamics are what people edit. Each document type's keys are listed beside
its parser (`MeshDocument`, `SkeletonDocument`, `AnimationDocument`,
`PrefabDocument`), and writers leave out values equal to their defaults.

- **A prefab names what import gives it.** Imported nodes and renderers may
  be unnamed or share names (glTF allows both, and robots repeat visual
  names under different links), so a reference names a node by its name
  only where no other node has it, and by index otherwise; a bone is its
  name with its skeleton's index. Writing a prefab never renames nodes,
  since spawned part paths are their names.
- **Rotations are written to 15 significant digits.** A rotation is kept as
  a matrix, and the quaternion read back from it differs in the last bits;
  without rounding, rewriting an unchanged document would change its text.

### Source binaries

Source binaries share `asset/source_file.h`: a 16-byte header (magic,
version, reserved, body size) and a body. Unlike an artifact's, the header
carries no content hash, as nothing derives a source, and decoders accept
every version from the type's `oldest` to its current one.

- **`.vmesh` stores a `SurfaceMesh` with all its columns**, whatever made
  them: glTF's flat normals are import's reading of the file, not a cook
  setting. Polygons are face sizes and corner points face after face, the
  order `SurfaceMesh::fromPolygons` numbers corners and edges in, so corner
  and edge columns are written in that order and load onto the elements
  they were written for. Edges outside faces cannot be stored. Column
  element types are a closed list of tags, so a tag never changes meaning.
- **`ImportedGeometry` holds the source mesh**, not built geometry: the
  importers stopped calling `buildGeometry`, and what consumes an imported
  scene (`splitScene`, the robot build) builds it, as a mesh cook will.

Layer 2 binaries have stable names beside their document; content-hash names
are for Layer 3, where they deduplicate. In git a hash name would turn each
edit into a delete and an add.

### Import

Import is a one-shot copy. It writes a new folder `<dest>/<name>/` holding
a `.prefab.json`, which composes the parts, and the meshes, skeletons,
animations, material instances and textures it uses; it refuses an existing
folder unless `--replace` is given, which deletes the folder first and so
loses its edits. Importing one source twice gives two unrelated folders.
After import every file is the user's to edit; nothing ties it to the
source. URDF/MJCF imports write a prefab too, with actuator groups as
ordinary prefab data, so `*.model.json` and `*.robot.json` disappear.

- Parts are named from source keys (node, material and image names,
  sanitized and made unique), never indices, so names are readable and do
  not change when the source is reordered.
- `.prefab.json` expresses everything a cooked prefab holds, so import
  writes its composition as a prefab document. Today's schema (nodes,
  collisions, bodies, deformables, attachments, continua) still lacks the
  skeletons, animations, joints and actuators that skinned models and
  robots need.
- Import runs in C++ (`importScene`): Python reads the formats C++ does not
  into a `libvcore.ImportedScene` and hands it over, so splitting and
  writing have one implementation. Files are written into
  `<folder>.importing` beside the target, read back and cooked in memory
  there, and only then renamed into place, so a failed import leaves no
  folder and cannot write what the cook rejects. Images are copied as they
  are (embedded ones by their signature: PNG, JPEG, BMP) beside a
  `.texture.json`; the builtin texture cook's root is all of
  `assets/builtin`, so imported textures cook with no build change.
- `python -m engine.assets import <model or robot>` imports into
  `--destination` (or `<asset-root>/<stem>`) with `--force` replacing;
  robots take `--base` and `--collision-from-visuals`, and a
  `*.robot.json` gives its id and actuator groups. The Layer 1 to Layer 3
  `cook-model` and `cook-robot` commands are gone.
- **Robot colliders are recipes over collision meshes.** A URDF mesh
  collision is cut into convex pieces and an MJCF mesh geom collides as
  its hull; both are derived from the mesh, so a prefab collider names a
  collision mesh asset (`{"convex_decomposition": {mesh, min_thickness?}}`,
  `{"convex_hull": {mesh}}`, `MeshShape`) and the prefab cook computes the
  shapes (`cookCollider`). The robot build still computes them, because
  MJCF bodies' inertias are filled from them; it records the recipe beside
  each collider, and a test holds that every builtin robot's recipes cook
  to exactly its computed colliders. Bodies are inline (`inertia`), so an
  imported robot holds no cooked data.
- **Collision meshes are `"draw": false` meshes**: a surface only
  colliders are cut from has no cooked form, so it is not built for drawing
  (a closed collision mesh cannot be uv-unwrapped); the prefab cook reads
  its source (`CookSources`).
- The prefab records `import: {source, content_hash, importer, options}`
  for provenance only. The build ignores it and the cook leaves it out of
  the cooked prefab and its content hash.

Reimporting a composition in place, which keeps user edits through
overrides addressed by source keys (Unity's prefab overrides, UE's FBX
scene reimport), was rejected because it cannot be made correct: glTF and
URDF identify nodes only by name, so a rename or reparent in the DCC tool
silently detaches the overrides, and an override and a source change of the
same property have no right merge. Every tool editing a prefab would also
have to write overrides instead of edits.

The one reimport that is exact, and may be added later, replaces a single
asset's source binary in place (UE's "Reimport With New File"): it rewrites
`body.vmesh` from a new file and keeps the document, its settings and id, so
every reference survives. Its failures are local and checked: slot
materials match by slot name, and a mesh or animation naming a bone its
skeleton lost fails validation. Textures already work this way: overwriting
the image beside a `.texture.json` recooks it.

### Naming

Source binaries are `<name>.v<kind>`; cooked files are
`<name>.cooked.<ext>`, the pattern of `.texture.cooked.json`. The final
extension always names the format, so `path::extension()` dispatch and
editors keep working; `<name>.v<kind>.cooked` was rejected because every
cooked kind would share the extension `.cooked`. Since `*.vmesh` matches
both layers, code choosing a layer matches the full suffix (`.cooked.vmesh`),
and source and cooked formats have different magics, so a misplaced file is
rejected by its header.

### Versioning

Source formats have their own magic and version. Their decoders read every
older version and upgrade in memory (UE's custom versions), and
`python -m engine.assets resave` rewrites files at the current version;
a committed asset never breaks on an engine update. Cooked formats keep
`model_artifact_version` and the per-type artifact versions, which change
freely: a bump recooks.

### Import and build order

Import runs offline, never in the build. `python -m engine.assets import`
parses with `assimp-py` the formats C++ does not (C++ dropped Assimp,
`specs/dependencies.md`) and passes the scene to `libvcore`, where the C++
split (`splitScene`, `splitRobot`) writes Layer 2 and validates it by
cooking in memory, as texture import does, so import cannot accept data the
cook rejects. Import may link `libvcore` because its outputs are checked
in. The build-order constraint is only on cooking: built-ins are cooked
before `libvcore` exists (`VernonModelCooker` / `VernonTextureCooker` →
`VernonBuiltinAssets` → `VernonEngine` → `VernonApi` → `libvcore`), so the
host cookers read only Layer 2, including cross builds through
`VERNON_HOST_MODEL_COOKER`.

The editor edits Layer 2 files and re-derives what changed through the same
cook code into its derived-data cache ("The editor loads Layer 2" above).

**Saving a document changes only what was edited.** Documents keep
rotations as quaternions and the engine keeps them as matrices; the
conversions are not exact in floating point, so a document regenerated from
what was read has wandering last digits, which differ by platform math
library (macOS's libm and MSVC's disagree). Exact rewriting is therefore not
a property the writer can promise. A tool that rewrites an existing document
saves through `document::keepAuthored`, which takes back every number that
differs from the authored one only by conversion noise (relative 1e-9), and
round-trip tests compare documents by meaning (`document::sameDocument`), not
text. Making `utils::Rotation` keep its quaternion would remove the
conversion but touches the whole engine for a document concern.

Cooks are one asset to one output, by per-type cook kinds whose inputs are
exact: the document, its binary, and the assets it reads ("Model cook").

### Migration

1. (Done.) Rename cooked binaries to `.cooked.<ext>` (`.vmesh`, `.vtetmesh`,
   `.vpolyline`, `.vskeleton`, `.vanimation`, `.vprefab`, `.vcollider`,
   `.vbody`, `.vtex`, `.vderived`). Scans that compare `path::extension()`
   (`asset/artifact_provider.h`, `texture_cook.cpp`) match the full suffix,
   and pruning removes the old extensions once so stale build directories
   do not keep them. This lands before step 2, so `.vmesh` never means both
   formats in one commit.
2. (Done.) Add the source formats and documents: `.vmesh` (`geometry::SurfaceMesh`),
   `.vanimation`, `.mesh.json`, `.skeleton.json`, `.animation.json`, and
   the prefab keys for skeletons, animations, joints and actuators.
3. Import writes a new Layer 2 folder (prefab and parts); `cook-model` and
   `cook-robot` stop writing Layer 3. (Done.)
4. (Done.) Per-type cook kinds; import the sources of `*.model.json` and
   `*.robot.json` once into prefabs and remove the `model` and `robot`
   kinds. The builtins are imported into `assets/builtin/models/<name>/` and
   `assets/builtin/robotics/<name>/`; `*.robot.json` stays beside its URDF
   or MJCF as the import's descriptor (id, options, actuator groups).
5. (Done.) The editor mounts authored roots through its derived-data cache
   (`mountAuthoredRoots`), and after an edit `reloadAuthoredRoots`
   re-derives what changed and starts the `AssetService` again (providers
   cannot forget a root; handles loaded before keep their assets). A
   packaged layout (`AssetLayout::Packaged`) mounts only cooked roots: the
   build cooks the documents loaded as they are (materials, material
   instances, physics materials, motors; `documentCookKinds`) into
   `builtin_documents/` as `<id>.<type>.cooked.json`, which the document
   providers read like authored ones. Their records are
   `<id>.<type>.document.cooked.json`, so a record never takes a cooked
   document's name.


## Runtime vs. offline import/cooking boundary (models & robots)

Runtime and Editor (`veditor`, mobile, WASM) load **`.cooked.vprefab` assets by
`AssetId`** (`PrefabInstance.asset`), not raw authoring files (`.fbx`, `.dae`,
`.stl`, `.ply`, `.urdf`, `.xml`).

- **Why:** C++ dropped Assimp (`specs/dependencies.md`), so C++ `importFile()`
  only parses `.gltf`, `.glb`, and `.obj`. Real-world URDF and MJCF robots
  routinely reference `.stl` and `.dae` link meshes for visuals and collision
  hulls.
- **Import path:** see "Import and build order" above; import writes
  Layer 2 assets and no Layer 3 data, and `VernonModelCooker` cooks every
  Layer 2 root into Layer 3 at build time.
- **Python cooks Layer 2 roots, not sources:** `libvcore.cook_asset_roots`
  runs the build's cook over source roots, for tests that cook an edited
  description (`test_go2_mujoco.py` writes a `*.robot.json` beside it).
- **General-purpose C++ utilities:** `tinyxml2` remains in the C++ dependency
  set alongside `nlohmann_json` as a lightweight XML utility for engine and
  gameplay code, independent of whether raw URDF/MJCF runtime loading exists.
- **Editor & runtime boundary (implemented):**
  1. **Editor (`applications/robot_simulator/editor.cpp`):** Browses and spawns
     mounted `.cooked.vprefab` assets (via `PrefabAssetProvider::mountedIds()`
     and `PrefabInstance.asset`) alongside `.scene.json` scene files, matching
     `assets/builtin/robotics/scenes/go2.scene.json`.
  2. **Runtime prefab loading (`Vernon/api/prefab_instance.cpp`,
     `Vernon/robotics/robot_assets.{h,cpp}`, `Vernon/bindings/python/src/py_robot.{h,cpp}`):**
     Runtime raw `.urdf`/`.xml` loading (`importRobot`, `spawnRobot`,
     `PrefabInstance.path` for `.urdf`/`.xml`, and `PyRobot::importFromURDF`) is
     removed. Every runtime robot spawns from a `.cooked.vprefab` `AssetId`
     (`spawnAssetInstance` / `api.spawn_prefab` / `PyRobot::loadPrefab`).
  3. **Offline compiler stays in C++:** `UrdfModel`, `MjcfModel`, `RobotBuild`,
     `splitRobot`, and `robotCookKind()` remain intact as the build-time
     cooker backend inside `VernonModelCooker`, and can be gated out of
     shipping mobile/WASM runtime binaries if desired.
  4. **Tests & samples:** `editor_test.cpp`, `prefab_instance_test.cpp`,
     `mp_controller_test.cpp`, `test_robot.py`, `test_go2_mujoco.py`,
     `play.py`, and `simple_app.py` spawn cooked robot prefabs (while
     `urdf_test.cpp` and `mjcf_test.cpp` retain full offline compiler coverage
     via `UrdfModel::read` / `MjcfModel::read` / `splitRobot` /
     `robotCookKind()`).

## Shared artifact and document providers

Cooked binary assets of every module share `asset/artifact.h`: the 24-byte
header (magic, version, content hash, body size), the decoder, and the
read and write templates, with each type's `encode` and `decode` found beside
the type. `ArtifactAssetProvider<T>` serves them by `<id><extension>`.
Authored JSON assets share `asset/asset_document.h` (the `schema_version`,
`type` and known-keys check, asset ids) and `DocumentAssetProvider<T>`. The
physics module's `.cooked.vcollider` and `.cooked.vbody`, motors and physics materials use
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
