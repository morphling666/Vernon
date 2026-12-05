# Engine architecture: geometry, world and extensions (long-term)

Status: proposed. Covers how geometry flows from import to the frame, what
components hold, and how plugins and VernonDSL Host code extend the Engine.
The frame itself is [render/architecture.md](render/architecture.md); target
and dependency layout is [module_layout.md](module_layout.md).

## 1. Problem

The old `geometry::SurfaceMesh`, removed in migration step 3 (the name is now
the column-based mesh of section 3), was at once an editing
document (`BMesh`, n-gon faces, edge contraction), an attribute store with a
fixed tag set, a query structure (BVH, ray and region selection) and the
render source the scene bridge walked. `SurfaceMeshComponent` owned one and,
for deformable meshes, rewrote every vertex when its transform changed. As a
result:

- every runtime object paid for editing topology;
- custom attributes were limited to the tags `VertexAttrTag` knew;
- moving an object was a mesh edit;
- geometry that is not a triangle mesh (terrain height pages, skinned
  poses) had no place to live.

Topology is still needed: imported data (OBJ, glTF, URDF) may carry
positions only, and normals, tangents, UVs, curvature and user attributes are
derived from connectivity. It belongs to whatever builds a mesh (an
importer, the cooker, the editor or a runtime generator), not to the
components that draw it.

## 2. Layers

```text
Import / authoring   SurfaceMesh: typed columns on domains, topology among them,
                     optional RadialEdgeAdjacency
  | mesh operators, run by requirement resolution
Store                one typed store: entities and resources (meshes, materials, textures) as
                     records in per-type columns, each column CPU- or GPU-resident
  | derived views (proxies, world transforms, bounds), maintained incrementally
Graphs               simulation tick, frame, inference, background: Programs whose nodes
                     (Host systems, physics, render passes) read and write the store,
                     ordered by their effects under one scheduler
```

Resources are loaded from cooked assets or built at runtime (section 5).
The frame never sees the radial-edge cycles. It binds a SurfaceMesh's
columns as vertex attributes, point columns gathered to corner size (section
10, step 3); the high tier will read them in place.

## 3. SurfaceMesh

One polygon mesh type for import, processing, editing and the frame; its
decisions are in [geometry/design.md](geometry/design.md),
"Surface mesh", "Mesh edits" and "Mesh attributes".

- **Everything is a column.** `MeshAttributes` holds typed, tightly packed,
  copy-on-write columns on the Point, Edge, Corner, Face and Mesh domains.
  Topology is reserved columns in the same store (`corner_point`,
  `corner_edge`, `corner_next`, `face_first`, `face_size`, `edge_points`),
  so data and topology serialize, snapshot and upload the same way, and
  VernonDSL kernels read either in place. Corner attributes carry split UVs
  and hard normals without duplicating points; material slots are a face
  column named by a Mesh-domain name table.
- **Topology admits what BMesh did**: isolated points, edges without faces
  and non-manifold edges; faces are simple loops of at least 3 points.
- **`RadialEdgeAdjacency` is optional derived columns** in the same store:
  the radial-edge cycles of BMesh (edges around a point, corners around an
  edge), kept up to date by local edits. Whoever builds it releases it:
  requirement resolution builds it for the operators that navigate it and
  releases it afterwards, and owners that edit (an editor session, a
  runtime generator) hold it while they edit, so a mesh that is never
  edited keeps none. Resource revisions never carry it (section 5).
  Imported meshes are often non-manifold, and half-edges cannot represent
  an edge with more than two faces, so they are not used.
- **Undo is a journal of column changes.** Every edit reduces to five column
  primitives (set elements, resize a domain, replace, add or remove a
  column); recording an edit journals them as one `MeshChange`, whose
  entries swap with the current state, so applying it undoes and applying
  it again redoes. Only source columns are journaled: operator outputs
  (normals, tangents) are dropped on apply and recomputed by requirement
  resolution. Cost is proportional to the edit, and a failed edit rolls
  back.
- **Columns log their changed ranges by revision**, so device mirrors
  upload only what an edit touched.
- **Elements are always dense.** Removal swaps the last element into the
  freed slot and reports the move; batch removals return one
  order-preserving remap. Tool state (selection, pins, quadrics) lives in
  columns and moves with its element; code holding indices outside the mesh
  applies the reported moves. There are no dead slots, so counts are exact
  and kernels dispatch without masks.
- **No references across mutation**: adding elements may grow a column and
  move it, so code holds indices, never `T&` or pointers into columns,
  across any topology change. Indices are typed (`PointIndex`, `EdgeIndex`,
  `CornerIndex`, `FaceIndex`).
- **`validate()`** checks column sizes, face cycles, edge agreement and,
  when the cycles exist, every disk and radial cycle both ways.

## 4. Mesh operators and requirement resolution

A mesh operator declares the attributes it reads and writes, with domains:
`ComputeNormals(angle)`, `GenerateTangents`, `UnwrapUVs`, `ComputeCurvature`,
`Weld`, `Simplify` (QEM), and user operators.

Consumers declare requirements: a geometry kind (position, normal, uv0), a
material surface type (an extra UV set, a custom `wind_weight`), a collision
shape (positions only). The cooker diffs requirements against what the mesh
has and runs the operators that produce the gap, in dependency order. An
attribute no registered operator produces is a cook error naming the
attribute and its consumer. Offline cooks and every runtime build of a mesh
resource from a SurfaceMesh (section 5) run the same resolution.

**Operators written in VernonDSL are compute kernels** over attribute and
topology tensors; Host code only orchestrates which operators run. Bulk data
then stays in device storages, which Host code allocates, views and passes
to launches (VernonDSL `plans/host_language.md`, "Device resources") but
never loops over element by element. One operator then runs on the CPU
backend for cooking and on the GPU for live edits. C++ operators register through the same interface.

## 5. Mesh resources and cooked assets

A mesh is a **resource**: a record of the store (section 7.1) holding its
current data, named by its entity and owned by whoever made it. An
asset is one way to make a resource, not the only one, as Unity's `Mesh`
and Godot's `ArrayMesh` are the same type whether loaded or built in code.
A resource comes from:

1. **A cooked asset.** The asset system maps each `AssetId` to one shared
   resource.
2. **A SurfaceMesh at runtime**, through the requirement resolution an
   offline cook runs (section 4): runtime imports, procedural generators,
   Python and Host scripts, the editor.
3. **Render-ready streams**, skipping topology, for producers that already
   emit triangles: marching cubes, fluid surfaces, CPU cloth, debug geometry.

Updating a resource replaces its content, topology included, and bumps its
revision; consumers re-upload on a new revision, as `GeometryTable::set`
does. Saving a runtime resource writes it as an asset, so persistence is
optional. Resource kinds:

- `StaticMesh`: vertex streams named by the geometry kind's requirements,
  sections, bounds; later clusters and LODs (render architecture section 5).
- `SkinnedMesh`: static streams plus joint indices and weights; the pose is
  per instance, not part of the resource.
- `DeformedMesh`: static streams plus each corner's point and normal ring,
  and the embedding that carries the points by a deformable's particles; the
  particles are per instance.
- `CollisionShape`: convex hulls or a triangle BVH, built separately because
  physics wants a different, often simplified, representation.
- `TerrainSource`: height and layer-weight pages; never a SurfaceMesh.

Content changes at three rates, each with its own mechanism:

| Rate | Example | Mechanism |
|---|---|---|
| Rarely | a cooked prop; an edited mesh after each edit | a new immutable revision and new GPU buffers |
| Every frame, on the CPU | CPU cloth, a mesh a script regenerates | `Dynamic` usage: one set of device buffers, rewritten in place |
| Every frame, on the GPU | skinning, a deformable's particles, morph targets, a DSL deformer | per-instance kind data the vertex shader reads (section 6) |

`Dynamic` exists because a new revision allocates new buffers, which is
right for edits and wasteful at frame rate. A write uploads into the same
device buffers in queue order, so the up to `frames_in_flight` earlier
frames still read the old streams and no per-frame copies are needed. A
`Dynamic` resource keeps its stream sizes and indices between writes; a
size change is a new revision.

Picking uses the frame's object-id target. CPU queries that remain (physics,
editor snapping) use query data built with the resource, not editing
topology.

A resource revision holds a SurfaceMesh without its `RadialEdgeAdjacency`:
committing an edited mesh drops those columns from the copy, which costs
column pointers, while the editor's own copy keeps them. A resource also
drops its CPU columns once its device copy exists, unless it is created
**readable** (physics, picking, scripts that read it back), as Unity's
`isReadable` and UE's "Allow CPU Access" do; most props are drawn only and
need no CPU copy at all.

## 6. Geometry kinds are a registry

A geometry kind is registered under a type identity (`<module>:<Class>`, as
surface types are) and provides:

- a DSL binding group with a `fetch` method (where positions come from);
- the C++ row type it reads from a mesh resource, with its uploader;
- a bounds provider;
- the attribute requirements it imposes on cooking;
- optionally, later, a cluster source.

StaticMesh, SkinnedMesh, DeformedMesh and Terrain are built-in registrations; point clouds,
splats or plugin kinds add entries without changing the FrameGraph.
GeometryTable keeps one handle space with rows tagged by kind.

A geometry kind may declare optional extra streams, and a surface type
declares the attributes it reads; the material cooker requires them to match,
strictly in both directions as `MaterialBindings::compile` does for
parameters. This is how a custom attribute reaches a shader.

Deformation is explicit: an update producing a new resource revision, a
`Dynamic` resource written each frame, or a GPU
deformer (skinning, morph targets, a DSL compute pass) writing a per-instance
position buffer the kind's `fetch` reads. A transform change never touches
vertices.

## 7. World: a compiled data model

Engines today (Unity DOTS, Bevy, Flecs, Unreal Mass) store components in
tables and schedule systems from access lists declared per component type,
running their bodies blind. Vernon compiles its game logic, and VernonDSL
already derives region-precise effects, proves write injectivity and
differentiates programs, so the world is designed for an engine that sees
inside its systems. Opaque code (C++, Python, native plugins) still plugs in
at type granularity; every layer below beyond the first is opt-in per
system.

Class hierarchies are not the world's data model: a Python, Host or plugin
module cannot derive from an Engine C++ class across the C ABI. Inside the
Engine, inheritance remains fine for implementation code.

### 7.1 One store

- **Records**: entities are generational handles. Components are plain data
  types registered with a schema (fields, layout, version) from C++,
  Python, Host DSL or plugins through one API. The schema is the reflection
  that serialization, undo, the inspector and networking use.
- **Resources are records too.** Meshes, materials and textures live in the
  same store as entities' components, so the GeometryTable is the mesh
  resource table and the MaterialInstanceTable the material table, not
  mirrors of them.
- **Columns have residency.** A column is CPU- or GPU-resident (or both,
  with uploads from change ticks); GPU-resident columns bind as Program
  tensors directly, so the frame reads world data where it lives.
- **Storage is one sparse-indexed table per type** (EnTT style), not
  archetypes. Archetypes buy iteration over millions of entities and pay on
  every component add or remove, which an editor does constantly. Vernon's
  worlds hold thousands of entities; high-volume data is in GPU columns and
  dense resource tables.
- **Each column keeps change ticks**, so a consumer asks for what changed
  since the tick it last read.

### 7.2 Traits and relations

- **Traits** give polymorphic queries without inheritance. The registry
  records that a type provides a trait (`SphereShape` provides `Collider`)
  with the trait's functions (bounds, support point, ray test) as a function
  table, which has a C ABI form. `query<Collider>()` returns every shape,
  including ones a plugin registers later. A trait is one declaration used
  by world queries, CPU systems and device code alike, as geometry kinds'
  `fetch` is.
- **Relations are first class**: `OwnedBy(owner)`, `ParentFromLocal(parent)`, `JointOf(skeleton)`,
  `AttachedTo(socket)`. Hierarchy is no longer re-implemented by each
  component, as the deleted `Object` and `Transform3f` trees did.

### 7.3 Derived views

A derivation is a pure function from records to a derived column, kept up
to date incrementally from change ticks and relations:

- `WorldFromLocal = fold(ParentFromLocal over its parents)`;
- `RenderProxy = f(MeshRenderer, WorldFromLocal, Visibility)`;
- `Bounds = f(mesh, pose)`.

Derivations are restricted to per-record maps and folds over relations,
which keeps incremental maintenance tractable (rust-analyzer's Salsa and
differential dataflow are general versions). The compiler checks a Host
derivation is `pure`; C++ derivations declare it as a `Derivation` over its
inputs, refreshed by the store before any read of its outputs, and trait
membership is the same mechanism for per-entity predicates (world/design.md,
"Facts, derivations and traits"). The render synchronization is such a derivation
(`RenderProxies`, scene/design.md, "Render records"), which deleted the
reference counting and deferred release of `RenderTables`; the RenderScene
itself becomes one with GPU-resident columns, correct by construction
instead of checked by `validate()`.

### 7.4 Versioned snapshots

CPU columns are copy-on-write chunks. A graph reads an immutable snapshot
of tick N while the simulation writes tick N+1, which replaces hand-written
game-thread and render-thread proxies. The same deltas give editor undo and
redo, network sync for `applications/robot`, and deterministic record and
replay with time-travel debugging for robotics tests. GPU columns do not
snapshot (copy-on-write on the device is too costly); they are rewritten in
place in queue order, as `Dynamic` resources are (section 5).

### 7.5 Compiled systems

A Host DSL system over columns carries region effects, so:

- systems writing disjoint fields of one type run in parallel, where
  type-granular scheduling serializes them;
- a system whose writes are proven injective per record (the
  `dispatch_contract` proof of VernonDSL device code) is split across
  threads automatically, not by an opt-in `par_iter`;
- a per-record body is the shape of a compute kernel, so particle
  integration, crowd steering, transform propagation or batched robot
  simulation can lower to the GPU over GPU-resident columns;
- a system lowered to DSL Programs is differentiable by the VernonDSL VJP,
  giving gradient-based MPC, system identification and policy learning on
  the scene the editor shows (render architecture section 10 is the
  rendering half).

### 7.6 One scheduler

Systems, the physics step and render passes are nodes of Programs ordered
by their effects on the store. Rates differ, so there are several graphs
(simulation tick, frame, inference, background) under the one multi-graph
scheduler of render architecture section 11, not one DAG; a graph reading
another's output reads its published snapshot. Adding a record changes only
dispatch sizes; adding a system or frame feature recompiles the graph's
topology, as `FrameGraph::compile` does.

### 7.7 What stays separate

`RadialEdgeAdjacency` (derived columns inside one SurfaceMesh, never a
world-store column), cooked formats on disk (they outlive any in-memory layout), and
the C ABI boundary where opaque code enters. Incremental and differentiable
execution stay opt-in; making every system either costs more than it
returns.

### 7.8 The editor

The editor edits a SurfaceMesh per edited mesh, with its
`RadialEdgeAdjacency` built, records each edit as a `MeshChange` on its
undo stack, and writes the result into that mesh's resource as a new
revision; copy-on-write columns make the revision share every column the
edit did not touch, and per-column revisions re-upload only the touched
ones. Undo and redo apply a change and write a revision the same way.
Mutability is an operation on a resource and "editable" a property of the
editor session, not mesh types, so `NonDeformableMesh`, `DeformableMesh`
and `EditableMesh` have no successor.

## 8. Extensions

Three tiers, one registry model keyed by type identity:

1. **Data**: materials, assets, settings.
2. **VernonDSL**: device code (surface types, geometry-kind `fetch`, frame
   features, mesh operators as kernels) and Host code (`@vd.host` systems
   and tools, run as CPython in development and compiled ahead of time for
   deployment, behind one reflection table in both; VernonDSL
   `specs/host/design.md` and `plans/host_language.md`). Python systems
   extend desktop apps too, but not mobile or web. world/design.md
   "Systems from plugins" has the adapters, plugin manifests, build
   profiles and reload.
3. **Native plugins**: shared libraries exposing a versioned C function
   table.

Every non-Engine caller, Host DSL, Python and native plugins, uses one
schema-defined Engine C API: opaque handles (`EntityHandle`, `MeshHandle`,
`AssetId`),
ABI-stable component structs, and registration of component types, systems,
geometry kinds, mesh operators, importers and frame features. The schema
generates the C thunks, the nanobind development module and the Host extern
declarations, so the Python bindings (today hand-written in
`Vernon/bindings/python`) and the deployed binary cannot drift.

A system declares what it reads and writes: opaque systems at component
type and trait granularity, Host DSL systems by the component types their
call sites reach and later by derived region effects (section 7.5); the
scheduler derives ordering and parallelism from them
(section 7.6).

Native plugin hot reload needs the versioned function table with
`struct_size` that the Host language spec defers; native plugins ship after
it exists.

## 9. Developing apps

Unreal's costs for app authors come from its workflow, not its renderer:
tests need an editor build and a booted editor, authored data is binary
(`.uasset` files edited only through the editor or commandlets), and every
C++ change is a compile, link and restart. Each requirement below has an
acceptance test, so the properties are tested rather than hoped for.

1. **An app is a text project.** A project directory holds a manifest
   (name, entry systems, the Engine version), Host DSL and Python sources,
   scenes, materials and settings. `vernon new app` creates one that runs
   and whose tests pass. The entry point is a Host or Python function that
   builds the initial world; there is no game-mode or player-controller
   hierarchy to subclass.
2. **Three concepts to start**: entities with components, systems, and
   resources. Everything else defaults: residency is inferred from a
   column's readers, built-in derivations (world transforms, render
   proxies, bounds) always run, and ordering is derived. Traits, custom
   derivations, region effects and GPU systems are learned when needed.
3. **Every authored file is text**, deterministic and mergeable: scenes are
   store records with stable ids and sorted keys, and materials (already
   JSON), input mappings and settings are text too. Saving an unchanged
   scene rewrites identical bytes. Binary files are source art (`.glb`,
   `.png`) and cooked caches, which are derived and never committed.
4. **Headless first.** A world runs without a window or GPU, on the
   VernonDSL CPU backend. A logic test is a plain pytest or gtest function:
   build a world in one line, step N ticks, assert on records; it runs in
   milliseconds. Rendering tests render offscreen and compare goldens. No
   test boots the editor.
5. **Determinism.** Fixed timestep, seeded random streams per system, and
   systems with no effect dependency ordered by registration, so a replay
   file or a golden reproduces on every run and machine class.
6. **Diagnostics name the fix.** A schema mismatch, effect conflict, failed
   injectivity proof or derivation cycle fails when the system or type is
   registered, never mid-frame, with a message naming the records, systems
   and fields involved and what to change. User mistakes are `Result`
   errors, never crashes.
7. **One inspection interface for tools and agents.** A structured protocol
   (JSON over stdio or a socket) launches an app headless, steps ticks,
   queries and edits records, captures a frame, prints the schedule with
   the effect that orders each pair of systems, and explains why a derived
   value changed. The editor's panels use the same protocol, so whatever a
   person can inspect, an agent can. The `vernon` command-line tool is a
   client of it.
8. **Python and Host DSL have separate roles**: Python for tooling,
   notebooks, tests, and systems that need its ecosystem (an RL policy),
   which desktop releases ship in an embedded interpreter; Host DSL for
   logic that ships everywhere, run as CPython in development and compiled
   for deployment with the same type and effect checks (VernonDSL
   `specs/host/design.md`). The compiled build is authoritative for
   determinism. Mobile and web ship Host DSL only; a Python dependency
   there goes behind an extern with a native binding (world/design.md,
   "Systems from plugins"). Both use Python syntax, so moving code from
   Python to Host DSL means meeting the Host subset, not rewriting it.

**Hot reload keeps the world.** State lives in the store, not in systems, so
reloading a system's code replaces only the system. A changed component
schema migrates existing records: added fields take their defaults, and a
removed or retyped field is a diagnostic naming the records it affects.

Acceptance:

- `vernon new app`, one system and one test: the test passes headless in
  under a second, with no editor and only text files.
- An agent, through the inspection interface alone and without a screen,
  runs that app, finds an entity, moves it, steps ten ticks and reads back
  the moved world transform and a captured frame.
- Saving a loaded scene unchanged leaves its file byte-identical.
- The same replay file produces identical records on two runs.
- Editing a system while the app runs keeps every entity's state.

## 10. Migration

Interleaved with render architecture section 13, phase 2:

1. **Skinned meshes** become the second geometry kind, still an enum value;
   the pose lives on the proxy (render/design.md, "Skinned meshes").
2. **Editor and Python on the FrameGraph**, through the scene bridge.
3. **Mesh resources instead of owned meshes**: a polygon mesh with
   requirement resolution, the mesh registry with `StaticMesh` and
   `SkinnedMesh` resources built from cooked assets or at runtime, `Dynamic`
   usage, components referencing resources and MaterialInstances. Removes
   `SurfaceMeshComponent` and the mesh variant types. Done: components hold
   MaterialInstances, the legacy GL path is deleted, and `MeshComponent`
   draws registry resources built at runtime by every loader and shape, with
   the old `SurfaceMesh`, its creators and `MeshManager` deleted
   (scene/design.md, "Mesh components"). The mesh refactor is done too:
   the dead-slot `MeshDescription` (BMesh on index arrays) became the
   column-based `SurfaceMesh` of section 3, with dense elements, topology
   columns and an optional `RadialEdgeAdjacency`. The compatibility-tier
   render switch is done too: geometry kinds are vertex groups, render binds
   the mesh columns through vertex attributes, gathering point columns to
   corner size, and the mesh build's stream repack is deleted
   (geometry/design.md, "Render consumption"). It is phase 2b's geometry
   fetch (render architecture section 13), so attribute fetch is written
   once, over columns. Left, in order:
   - *The render switch, high tier*: vertex pulling reads the columns in
     place, after a measurement of pulling on skinned meshes; it arrives
     with the high tier (render architecture phase 6).
   - Cooked mesh assets and their cooker, and the BVH query data, which
     arrive with their first consumer.

   Render phases 2b and 3 (the GLSL 330 floor, then terrain) follow the
   compatibility-tier render switch and come before step 4: terrain is
   the planet the applications are built around and needs nothing from
   steps 4 to 6. It is the third value of the `GeometryKind` enum, as
   skinned meshes were the second.
Steps 4, 5 and 7 come first, then step 6 and render phase 4; step 6's Host
systems and render phase 4 build on the VernonDSL Host language. Until step 6 the store, derivations and
geometry kinds register from C++, and Python reaches them through the
hand-written bindings; Host DSL and plugin registration arrive with step 6.

4. **The store with traits and relations** (sections 7.1 and 7.2) replaces
   `Scene`, `Object` and the component hierarchy; the bridge keeps working
   against it until step 5. The text scene format, headless worlds and
   deterministic ordering (section 9, items 3 to 5) arrive with it. Design
   and slices: world/design.md. Mesh resources stay in `MeshRegistry` until
   step 5, when the GeometryTable becomes the resource table.
5. **Derived views** (section 7.3) replace the bridge's event subscriptions,
   dirty marks and reference counting; the RenderScene becomes a derived
   view, and mesh resources become records of the store (section 7.1).
   Done: mesh and material records owned through `OwnedBy`, the
   `RenderProxies` derivation deriving what each renderer draws, and per-viewport
   `RenderTables` mirroring both one-to-one; `RenderSource`, the bridge and
   `MeshRegistry` are deleted (scene/design.md, "Render records"). The
   RenderScene stays a mirror until GPU-resident columns (step 10).
6. **Engine C API schema**: generated Python bindings, then Host systems,
   then native plugins. The inspection interface, the `vernon` tool, project
   templates and hot reload (section 9) are built on the schema, and scene
   files save by its field descriptors. Design and slices: api/design.md.
   The generated Python bindings need nothing from the Host language; Host
   systems wait for it.
7. **The geometry kind registry.** `GeometryKind` becomes a registry,
   generalized from the three kinds that exist by then (static meshes,
   skinned meshes, terrain) rather than designed from one. Design and
   slices: render/design.md, "Geometry kinds". Done: the registry keyed by
   vertex group, kind-defined row inputs and payloads, kind-defined proxy
   instance data (`SkinPose`), and frame halves registered under the same
   names that own each kind's device state.
8. **Versioned snapshots** (section 7.4).
9. **Compiled systems** with region effects and proven parallelism (section
   7.5), after the VernonDSL requirements of section 11 are specified.
10. **GPU-resident columns** read in place by the frame, then
    **differentiable systems**.

## 11. Open requirements on VernonDSL

VernonDSL `plans/host_language.md` plans first steps toward both; each still
needs its full design there before the step that depends on it.

- **Region effects on Host functions.** Host functions have `pure`, `read`,
  `write` and `io` only; device code already has `read(owner, region)` and
  `write(owner, region)`. The roadmap's call-site type reflection gives
  Host systems type-granular reads and writes, which is enough for step 6.
  Section 7.5 needs region effects for Host functions over component
  columns, and the injectivity proof applied to them.
- **General traits.** VernonDSL interfaces are graphics interface metadata
  only. The roadmap's Host `Protocol`, lowered to function-pointer tables,
  covers Host code. Section 7.2 also needs the same declaration usable from
  device code.

## 12. Uncertainties

- **Recompiling graph topology** when a system or feature is added must be
  fast enough for the editor, which does it often.
- **Debugging an incremental, compiled world** needs first-class tooling:
  the editor must show what each tick recomputed and why.
- **Snapshot memory** must stay bounded by chunk size under heavy per-tick
  writes.
- The criterion for the design holding: an unplanned feature (point clouds,
  cloth, networked multiplayer, learned controllers) must enter as a new
  record type, trait or graph node, never as a new store or scheduler.
