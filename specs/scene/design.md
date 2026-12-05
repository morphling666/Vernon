# Scene design

## Mesh build

`buildMesh` turns a MeshDescription into resource content through
requirement resolution (geometry/design.md): position, corner normal, uv0
and tangent, plus point joint indices and weights for a skinned mesh. The
mesh is taken by value, so resolution never alters the caller's copy.

- Faces are drawn as `MeshDescription::faceTriangles` (geometry/design.md,
  "Polygon triangulation"), the same triangles `GenerateTangents` and
  `UnwrapUVs` use, so tangents and charts match what is drawn.
- Corners with the same point and bit-equal normal, uv0 and tangent share
  one vertex; any difference splits it, which is where seams and creases are.
- One section per material slot that has faces, in ascending slot order.
  Empty slots are dropped, so `section_slots` records each section's slot.
  A mesh without the `material_slot` face attribute is all slot 0.
- Joint weights are divided by their sum, as render requires
  (render/design.md, "Skinned meshes"); negative weights, no weight, or a
  negative joint index are errors.
- The default operators are `ComputeNormals(pi / 3)`, `UnwrapUVs` and
  `GenerateTangents`. Shapes and imported meshes without normals get the same
  60 degree creases.
- Slot names (geometry/design.md) are carried into the resource, so a
  renderer assigns a material to a slot by name.

## Mesh renderers

`MeshRenderer` (`scene/render_components.h`) draws a mesh record with a
material record per slot at its entity; a skinned mesh shows its bind pose
unless the entity has a `Skin` (render/design.md, "Skinned meshes").

- **Transforms move only the frame.** The proxy takes the entity's
  `WorldFromLocal`; vertices change only through `Mesh::set` or a
  `Dynamic` write. The SurfaceMesh components instead applied a transform
  to their vertices and then reset the frame, so two holders of one mesh
  could not be placed apart and every move re-uploaded geometry.
- Renderers name records (below), so two holders of one mesh share its
  record and its row.

## Render records

Migration step 5, following architecture.md 7.1 ("Resources are records
too") and 7.3. Mesh and material resources are entities of the world, and
what each renderer draws is derived state of it.

- **Records are traits.** A mesh is an entity with a `MeshResource`
  holding its `render::Geometry`, seen through
  `class Mesh : public Trait<Mesh, Reads<MeshResource>>`
  (`scene/render_records.h`): `Mesh::spawn(world, name, owner, geometry)`
  makes it from what `makeGeometry` or `buildGeometry` made, `set` replaces
  it, keeping its usage since consumers choose their buffer strategy by it,
  and `write` writes a `Dynamic` one in place (`writeGeometry`). A material
  is an entity with a `MaterialResource`, one immutable `MaterialInstance`
  that is never null, seen through the `Material` trait; a change sets a
  new instance. Records carry no revision: the world's change ticks say
  that a record changed, and the mirror compares it with its row to say
  how (see the tables below).
- **Renderers name records.** `MeshRenderer{Entity mesh; std::map<u32,
  Entity> materials}`. A renderer whose mesh entity holds no `MeshResource`
  draws nothing, as an unplaced one does; a slot without a material, or
  naming an entity without a `MaterialResource`, draws the default lit one.
- **Renderers are no trait.** `RenderProxies` reads components directly:
  a derivation updates on a const world, where no trait casts, and it must
  derive every renderer, the unplaced and record-less ones included, so a
  `Drawable` trait's members would be too few to validate. A mesh being a
  record is another entity's state, which no `accepts` may read.
- **Records are per world.** Two worlds loading one asset hold two records
  sharing the CPU `SurfaceMesh`, so nothing is global and no record
  outlives its world. Loaders still need no world: they return an
  `ImportedScene` holding its geometry and materials, whose renderers index
  them, and `spawnResources` makes the records. Scenes spawned from one
  `SpawnedResources` share its records.
- **Lifetime is ownership.** Whoever makes a record owns it through
  `OwnedBy`, and destroying the owner destroys it: an `ImportedScene`'s
  records by the entity it is spawned under, a URDF mesh visual's by its
  link and a URDF material by the robot root, an editor shape's by its
  object, a terrain patch by its tile. `PlanetActor` spawns each site
  asset's records once, owned by its root, and every site's renderers name
  them. There are no counts: a renderer outliving its mesh draws nothing
  instead of keeping it alive, so every lifetime is visible in the world
  and a saved reference to a record is well defined (world/design.md,
  "Scene files"). Records are not placed, so editor listings show only
  entities with a `ParentFromLocal`.
- **Derived proxies.** The `RenderProxies` derivation (`scene/render_proxies.h`)
  derives a `DrawnProxy` on each placed renderer whose mesh is a record:
  the mesh entity, the material entity per mesh section (none for the
  default), the proxy transform from `WorldFromLocal`, the skin pose and
  posed bounds, and whether it is selected (`Selected` on it or up its
  `OwnedBy` chain). A pose is replaced only when its matrices change, so an
  unchanged one uploads nothing. It re-derives only what changed, through
  reverse indices it keeps: a renderer, transform or skin change
  re-derives that renderer; a mesh record change the renderers drawing it
  (bounds follow `Dynamic` writes); a material record's arrival or removal
  the renderers naming it; a `Selected` or `OwnedBy` change the owned
  subtree; a joint's `WorldFromLocal` the skins naming it. Dirty renderers
  are derived in change order, so mirrored slots are deterministic. One
  derivation serves every viewport of the world, each reading it through its own
  cursor. The world's owner adds it next to `TransformHierarchy`;
  `RenderTables::synchronize` fails on a world without it.
- **Undrawable renderers say why.** A derivation cannot fail, so a renderer that
  would draw but cannot, a skin naming fewer joints than its mesh weights
  or an unplaced joint, derives an `UndrawnProxy` holding the reason
  instead, and `synchronize` returns it as its error after mirroring the
  rest.
- **Viewport tables are mirrors.** `RenderTables(world)` keeps a
  `RenderScene`, `GeometryTable` and `MaterialInstanceTable` per frame
  consumer, one row per record and one proxy per `DrawnProxy`, applied from
  change cursors in `synchronize`: rows of added and changed records first,
  then proxies, then rows of removed records, so no proxy ever names a
  removed row. A changed mesh is written into its row in place when both
  are `Dynamic` of one kind with equal sections and corner points, what
  `writeGeometry` accepts and the only case keeping the device buffers
  valid, and set as a new row otherwise, resetting the proxies drawing it;
  comparing contents rather than counting writes stays right when a
  replacement and writes fall between two synchronizations. Every record is
  mirrored whether drawn or not; the default lit material is one extra row,
  loaded on first use. Picking maps proxy slots back to entities.
  `validate` checks the maps against the world's records and proxies
  one-to-one.
- **Why a mirror.** architecture.md 7.1 makes `GeometryTable` the mesh
  resource table itself. Until columns are GPU-resident (roadmap step 10)
  the frame graph draws per-viewport tables, so step 5 keeps them as plain
  copies and removes what was bookkeeping: `RenderSource`,
  `WorldRenderBridge`, `MeshRegistry`, `MeshHandle`, the per-row counts,
  deferred releases and material content keys. Equal materials in distinct
  records get distinct rows; sharing one is a loader making one record.
- **Frame inputs are read off the world** (`scene/camera.h`): the
  `Camera` trait (`const CameraLens`, `const WorldFromLocal`) makes the
  `FrameView`, and `frameLighting` the sun's `FrameLighting`.

The three planned slices (proxies, mesh records, material records) landed
together, since the bridge served all three and keeping it for one slice
would have meant porting it twice.

## Tile worlds (engine/scene/world.py, pcg/terrain/landscape.h)

`Planet` and `FlatWorld` are two `TileWorld`s: the OSM bake, region cache,
footprint caches, payload serialization and ancestor bakes are written once
in the base, and each world gives its frame, `Tile`, native commit, storage
folder and pcg domain mapping. `TileIndex.fid` is the chart: the cube face
on a planet, always 0 flat.
- Native records are shared too: `PyTerrainRecords` holds the mesh, spawn
  field and tile data submission, and `PyPlanet` and `PyLandscape` add only
  their commit. The flat commit returns the touched leaves as
  `(0, lod, u, v)` so the Python side handles both alike.
- Spawn fields are stored by `SpawnFieldStore`, which both `Planet` and
  `Landscape` own. A field is written once under `spawn_fields/` and listed
  on every leaf it touches, ids persisting across sessions. Before it,
  `Landscape` had no spawn fields, so flat dressing could not commit.
- Storage folders differ (`face{f}` and `surface{f}`), so a planet and a
  flat world can share a storage root without colliding.
- **A tile's meshes and field ids are ordered containers** (`std::map`,
  `std::set`). The tile cache writes every tile it evicts, keeping memory
  bounded at Earth scale, and a tile read back held its hash map in another
  order, so an unchanged tile re-saved to different bytes and viewing baked
  terrain rewrote it. Ordering lives in the tile, not the serializer, as
  `BTreeMap` does in Rust: the serializer writes containers as iterated. A
  tile holds at most 2000 meshes, so tree lookups cost little; a dense
  per-cell array would not do, as a leaf has 65536 cells.

## Dressed tiles (terrain/dressed_tiles.h, pcg/terrain/terrain_surface.h)

`PlanetActor` and `LandscapeActor` draw tiles, sites, buildings, kit
modules, roads, railings, decks and ground cover through one
`DressedTiles`, over a `TerrainSource` (the world's tiles, spawn fields and
ground height) and its `TerrainSurface` (the datum's geometry).
- **A surface is geometry only.** A foot is a datum point: the unit
  direction on a `SphereSurface`, (x, y, 0) on a `PlaneSurface`. Up, the
  east-north-up axes, lifting by a height, a chart's foot at face coordinates
  and the tile under a foot are all the dressing asks, so it never branches
  on the world. The sphere's arithmetic is the old actor's, operation for
  operation, so planet drawing stayed pixel-identical apart from wind and
  water animation.
- **Road planes are keyed by the payload anchor**, which the surface
  validates (`anchorPlane`): a unit direction on the sphere, a point inside
  the landscape with z 0 on the plane. A plane point goes to its foot by
  `planeFoot`, so planes anchored apart meet exactly on both.
- **`setFrame(basis, origin)`** maps surface points into the root's space
  as basis^T (p - origin): the anchor's ENU frame for a planet, identity for
  a landscape, whose tiles are already in its parent's space.
- **Content comes from the app's prop catalog** (`terrain/prop_catalog.h`),
  named by the terrain component's `props` field: the mesh, extent, tint
  node and tints, and paint node of each label, and the ground cover's
  clumps, flowers (by spawn label), encounter and meadow categories and tall
  grass radius. The engine keeps no label table, so a game's vocabulary
  never lives in it; baked tiles store labels only, so swapping a mesh needs
  no rebake. An unknown label draws nothing and is logged once rather than
  guessing a file name. The catalog is JSON because the C++ side has no YAML
  parser; the robot's (`applications/robot/assets/placement/props.json`) is
  checked against its `assets.yaml`, site footprints and spawn vocabulary by
  `tests/test_props_catalog.py`. What stays in the engine is what the
  algorithms own: the building grammar's module slots (their names are
  catalog labels), the slot materials (built-in assets) and the ground cover
  tuning, which follows the engine's own layer weights.
- **Loaded meshes are keyed by file and extent**, since the extent sets the
  base scale: two labels sharing a file at different extents (`building` at
  12 m, `simple_cottage` as authored) would otherwise take whichever loaded
  first.

## Planet actor

`PlanetActor` (`terrain/planet_actor.h`) mirrors a `Planet`'s selected terrain
tiles and their PCG site meshes into a world. Each `update` selects tiles
around the anchor, for a `TerrainCamera` (`regionSelection`) or as a given
list, bakes ancestors, destroys tiles no longer selected with their sites,
and rebuilds new tiles and tiles whose version changed. `LandscapeActor`
does the same for a `Landscape`, its chart 0.

- **The camera is a plain value**, a rigid pose in the anchor's
  east-north-up frame with its lens and image size, so tile selection
  depends on no camera class; `terrainCamera` reads one off a world's
  `Camera`, which must be placed rigidly, and the Python wrapper
  selects for its scene's camera that way.
- **One root entity places planet coordinates** (ECEF) in world space, the
  anchor's east-north-up frame. Tiles sit in it at their patch origins and
  sites in their tile, all at fixed planet poses, so moving the anchor
  changes only the root's `ParentFromLocal`; the f64 chain keeps
  planet-scale positions exact before the proxies narrow them.
- **Ownership:** the root owns the tiles, a tile owns its sites, and a site
  owns its spawned asset, so destroying a tile, or the root when the actor
  goes, takes everything below it.

- **Vertex heights are the tile heightmap sampled at the vertex uv**
  (column / resolution, row / resolution), bilinear and clamped to the edge,
  as the deleted `terrain_pass` did. The (resolution + 1)^2 vertices span
  the same [0, 1] uv as the resolution^2 cells.
- **Layer weights:** the tile's pavement, grass, sand and water rows fill
  RGBA; dirt is layer 0 and takes the remainder, matching the layer order
  of `textures/landscape/layers`.
- **The patch face stays in ECEF** with the root rotating it, so moving the
  anchor re-uploads nothing.
- **Sites stand on the sampled height** at their cell's tile uv, with up
  the cube direction. The PCG yaw is radians counterclockwise from east, the
  direction the site faces; assets are glTF (+y up, front +z), so the axes
  are (up x heading, up, heading). The yaw is widened to f64 before its
  cosine and sine: in f32 they are a unit pair only to f32 rounding, and the
  axes then fail the rotation check, which panicked on server-baked sites.
- **Ground height** (`groundHeight`) is where the world's vertical line
  through (east, north) meets the leaf terrain, sampled as the patches draw
  it (`sampleTileHeight`, shared with the patch build and
  `Planet::sampleHeight`). The terrain is stored per direction, and the
  direction depends on the height sought, so it takes two samples: along the
  radial through the ground plane, then through the height that found. Each
  shrinks the error by slope x distance / radius, so the second is exact to
  well under a millimetre on the Earth. An iteration to a fixed tolerance was
  dropped: a nanometre tolerance sits at the rounding of Earth-sized ECEF
  coordinates and never converged at some points.
- **Roads lie on the drawn terrain.** A road vertex stands at
  max(client ground, the server's grade height) + 6 cm, so it follows the
  ground the client draws, not the server's relief. Triangles are split
  until edges are at most 2 m: a hill bows the ground ~16 cm over the
  server's 8 m grid, enough to poke through. Each edge is split by its own
  length, so triangles sharing it split it alike and leave no cracks.
- **A kerb's back stops under its road**, at most 0.3 m below it, not at the
  ground: on a deck the ground is metres below, and kerb backs reaching it
  walled every bridge in from deck to ground.
- **Walkable decks:** deck triangles are kept per tile; `surfaceHeight(east,
  north, below)` returns the highest deck no higher than `below`, else the
  ground. The walker asks with its feet + 0.5 m step, so it walks onto a
  deck from its ramp and under one along the street below. A tile keeps the
  bounds of its decks, so the query skips tiles whose decks miss the line.
- **Selection prunes by distance.** Tiles draw only within 1 km of the
  camera, and a descendant's bound centers within the parent bound's
  diameter of its center, so `regionSelection` stops at a node more than
  1 km plus that diameter away instead of visiting every subtree the frustum
  keeps. A visited node reads only its metadata, never a copy of the tile.
- **Buildings grow on workers.** Sampling the ground loads leaves into the
  terrain's cache, which only the main thread touches, so a tile's build
  samples every footprint first, grows the models and builds their geometry
  in parallel, samples the ground reach of the grown parts, then spawns the
  entities on the main thread.
- **Prototypes are whole assets.** A site spawns its cached glTF import
  (`spawn(world, ImportedScene, site)`); a failed load is cached as empty so
  it is reported once.

## Mesh import

The OBJ, glTF and Assimp loaders fill one `ImportedMesh` (points, and faces
of corners with optional normal, uv and color) and `describeImportedMesh` turns it
into a MeshDescription, so the attribute rules live in one place.

- **A corner without a uv takes (0, 0).** A file without texture coordinates
  leaves textures nothing to address, and unwrapping a model the author did
  not unwrap would invent a layout no texture matches.
- **Authored normals are kept.** The SurfaceMesh loaders replaced them with
  area-weighted normals smoothed across every face of a position, which
  erased the creases and seams an author set; the Marry goldens were
  regenerated when the loaders started keeping them.
- **Normals are all or nothing per mesh.** Without any normal the build
  computes them; with some, a corner without one takes its face's flat
  normal. glTF primitives without `NORMAL` are described without normals
  and get `ComputeNormals(0)`, which is flat shading, as glTF specifies.
- **Points are welded at distance 0 with equal joint influences.** glTF and
  Assimp split vertices along uv and normal seams; welding restores the
  shared points, so the description's topology is the surface's, while the
  per-corner attributes keep the seams.
- Faces `addFace` rejects (a repeated point, fewer than three) are dropped
  with one warning per mesh.
- **Vertex colors** (render/design.md, "Vertex colors") come from glTF
  `COLOR_0` (VEC3 takes alpha 1; normalized integers are scaled), Assimp's
  first color set and OBJ's `v x y z r g b` extension (a lone fourth number
  is a weight, not a color). Assimp and OBJ colors are taken as linear, as
  stored: neither format says, and converting would make the two disagree
  with glTF on the same numbers. A mesh gets `color0` when any corner has a
  color; the others are white.
- **Assimp's root is a node when it holds meshes or a transform.** Formats
  without a hierarchy (PLY, STL) put their mesh on the root; only an empty
  identity root is skipped as a container.
- **Slots:** one per glTF primitive, named after its material; one per OBJ
  `usemtl` name, in first-use order, with `o` starting a new renderer; one
  per Assimp mesh.

## Scene import

`importFile` parses a model into an `ImportedScene`, which belongs to no scene
model: nodes with a parent index and a parent-from-local transform, each with
its renderers (mesh and slot material indices, optional skin), the meshes
and materials they index, plus skins,
skeletons and clips that name nodes by index. The loaders know nothing of
entities or assets; `splitScene` turns the scene into model assets and
`spawn` places a prefab.

- **One file becomes several assets, as an Unreal import does**: material
  instances, a mesh asset per (mesh, skin) pair, a skeleton asset per
  skeleton, an animation asset per (clip, skeleton), and a prefab holding
  the hierarchy. Parts are named `<model>/meshes|skeletons|animations/<leaf>`
  with sanitized unique leaves, so a cooked artifact's id follows from its
  path. Splitting is what lets one mesh be posed by another skeleton and an
  animation play on every skeleton with its joints.
- **A glTF joint node is a bone and the joint moving it.** The bone is the
  frame skins bind to; the joint is affine, its state the node's whole local
  transform, which animations key. Robots use the same skeleton with other
  joint types (`specs/robotics/design.md`).
- **Meshes name bones and animations name joints, never index them.** A skinned mesh
  binds to any skeleton that has every bone it names, and spawning fails
  naming the missing bones rather than drawing a partial skin (strict
  binding, chosen over skipping unknown bones, because a silently unweighted
  vertex collapses to the origin). Validation of everything precedes placing
  anything, so a failed spawn leaves the world unchanged.
- **Joint nodes become bones and stop being nodes.** A skeleton is anchored
  at its roots' parent node, so the hierarchy keeps its placement; what a
  joint node drew becomes a node attached to its bone, and children of joint
  nodes are attached to their bones.
  Roots with different parents, a joint in two skeletons, a skin spanning
  skeletons and a skeleton under another's joint are split errors.
- **Animations pose only skeletons**: a channel on a node that is no joint is
  dropped. A clip in a file without skins therefore yields no animation (a
  known gap for animation-only files).
- **Materials:** a mesh asset holds each slot's default instance; a renderer
  stores only the slots it overrides. `spawnResources` makes one record per
  mesh and per instance, shared by every renderer, or takes a single material
  record that every section draws instead (the URDF override).
- **Transient imports** (`importModel`) are inserted into the providers under
  `transient/model/<hash of path>`, with material instances under their
  content-hash ids, and resolve until the providers are cleared; cooked
  assets share the same load path, so callers cannot tell them apart.
- **A node is an entity; a renderer is a child entity of its node** with an
  identity `ParentFromLocal`, its `Name`, `MeshRenderer` and optional `Skin`.
  A node with several meshes stays one space, and a renderer is found from
  its node by `sources<OwnedBy>`. Every part is `OwnedBy` its parent node, so
  destroying a root destroys the model.
- **Transforms keep their kind.** glTF TRS nodes become vector-scale
  transforms (the normalized quaternion's nearest rotation); matrix nodes, in
  glTF and Assimp, stay affine instead of being decomposed, since a shear or
  a mirror has no TRS (utils/design.md, "Transform categories and promotion").
- A skin or skeleton naming a node that was not imported, or a matrix that is
  not invertible, is an import error, not a partially spawned model.

## Transform hierarchy

- **"Frame" means a rendered image.** A coordinate frame is never a type
  named `Frame`; it is named by the spaces it maps between, `BFromA`
  mapping A's coordinates to B's (`ParentFromLocal`, `WorldFromLocal`,
  `destinationFromSource`), so composition reads right to left and a
  mismatched product shows in the names. Robotics may say "frame" in prose
  and local names.
- `ParentFromLocal{parent, transform}` is the tree of spaces: a `Detach`
  relation to the spatial parent, mapping the entity's space to the
  parent's, or to world space while `parent` is null. The tree is separate
  from ownership (`world::OwnedBy`, world/design.md, "Ownership").
  `WorldFromLocal` is a derived component, kept by the `TransformHierarchy`
  derivation (world/design.md, "Derivations"): reading one refreshes the world
  transforms of every entity whose `ParentFromLocal` changed, and of its
  descendants, parents first, so no system has to run before readers. A
  world that places entities adds the derivation once. An entity is placed, having a world transform, when it has
  a `ParentFromLocal` and its parent, if any, is placed; there are no
  transformless groups, since a group is an ownership, not a space.
- Destroying a spatial parent detaches its children: each becomes a root
  whose transform is the parent's world transform composed with its own,
  so it stays where it was. A destroy refreshes the derivation first, so a parent
  moved just before it is destroyed detaches at its new pose. It replaces `FrameNode`, which kept a
  second tree beside the world.
- **Transforms are `utils::TransformVariant<f64, 3>`**, the narrowest
  category the chain allows (utils/design.md): a rigid chain stays rigid, so
  physics and robots take `transformAs<RigidTransform>` and reject anything
  else instead of decomposing a matrix. f64 keeps planet-scale positions;
  `proxyTransform` narrows to f32 at the proxy.
- **Mirrors are vector-scale or affine transforms; zero scales are none.**
  Every transform is invertible (utils/design.md), so
  `destinationFromSource` exists between any two placed entities. Mirrored
  proxies are not drawn yet (render/design.md, "RenderScene proxies").
