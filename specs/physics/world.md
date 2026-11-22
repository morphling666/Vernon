# Physics worlds: composition, assets and batching

Status: approved; phases W1 to W6 (section 10) implement it. It replaces the parts of `architecture.md` (3.4, 8, 11)
and `design.md` ("In the engine", "Continua in the engine") that describe per-asset deformable and continuum Programs,
each as the phase that changes it lands.

## 1. Goal

- One world holds any mix of articulations, free bodies, mesh deformables (cloth, rods, soft solids) and continua
  (sand, snow, clay, liquids), and they interact.
- Training steps thousands of such worlds at once (4096 LittleDog worlds already run at 1.2 to 5 ms per 20 ms step
  on CUDA); the editor and the C++ engine step one. Both run the same cooked Programs.
- Physics is authored in prefabs, with the entries and assets the rigid side already uses, and scenes place the
  prefabs. There is no separate physics manifest.
- Rigid and deformable worlds run in real time on the GPU; the continuum runs close to it (section 9).

## 2. Composition

The model follows OpenUSD Physics (`UsdPhysics` with the OmniPhysics deformable schema, which is staged for it):
geometry has no physics meaning of its own; what it does (drawn, collides, simulated) and the kind of body it belongs
to are set where it is attached. A `PrefabAsset` already works this way for rigid bodies: its places (a node or a
bone) are USD's prims, `collisions[]` is `CollisionAPI` and `bodies[]` is `RigidBodyAPI` with mass. Deformables and
continua are two more entries beside them.

| Concern | Rigid body or link | Mesh deformable | Continuum |
|---|---|---|---|
| Prefab entry | `bodies[]` at a node (free) or a bone (link) | `deformables[]` at a node | `continua[]` at a node |
| Where the matter is | the place's `collisions[]` | the simulation mesh | the region: a primitive or a closed mesh |
| What collides | the place's `collisions[]` | the simulation mesh | the material points |
| What is drawn | the place's renderers | the place's renderers, carried by the simulation mesh | the points, or a surface over them |
| Material | per collider shape | one, on the entry | one, on the entry |
| Explicit mass | `.vbody` inertia (optional) | a total mass (optional) | none |
| Connections | the skeleton's joints, `actuators[]` | `attachments[]` | contacts only |

- **The simulation mesh's kind is the deformable's model**, as USD's volume and surface simulation APIs: a tet mesh
  is a soft solid, a triangle mesh a cloth or shell, a polyline a rod. Nothing else declares it, so a jelly box and a
  cloth box differ only in their simulation mesh.
- **A deformable collides through its simulation mesh**, as USD's surface deformables do; a `collisions[]` entry at a
  deformable's place is an error.
- **Materials are assets referenced by id.** `*.physics_material.json` grows from a contact response into one
  material with optional sections, as a USD physics material carries several material APIs:
  - `contact`: today's `ContactMaterial`;
  - `density` (kg/m^3);
  - `elastic`: Young's modulus, Poisson ratio, damping (deformables, and the continuum's elastic and snow kinds);
  - `shell`: thickness, bending stiffness;
  - `granular`: friction angle, packing (sand);
  - `plastic`: snow's hardening and stretch limits, clay's yield stress;
  - `fluid`: bulk modulus, Tait exponent, viscosity (the continuum's liquid kind).

  Each section is read by a solver that exists; one is added with the solver that reads it.

  An entry checks that its material has the sections its kind needs. Density moves from `.vbody` into the material:
  a rigid body without a `.vbody` fills its colliders with their materials' densities, and `.vbody` keeps only
  explicit inertia, as `MassAPI` overrides density in USD. A deformable's or region's mass is its material's density
  times its volume, unless the entry gives a total mass. On the device, materials are rows of one material table per
  world template, and every pool row holds a material index.
- **`attachments[]` connect a deformable to a place.** An entry names the deformable, a box at rest in its place
  selecting the vertices it holds, the node or bone they are held to (or none for the world), and a stiffness, 0 for
  a hard pin. It is to deformables what a joint is to links. A box holds the rest points within 1e-6 times the larger
  of 1 and the point's largest coordinate of it: mesh assets store positions in f32, and a cloth generated from a grid
  is derived from its stored mesh, so a flat box on an edge authored in f64 misses the edge by its f32 rounding under
  any tighter widening.
- **Runtime components are derived, not authored.** `physics::spawnPhysics` makes them from the entries, as it makes
  `Collider`, `BodyInertia`, `RigidMotion`, `Articulation`, `Joint` and `Actuator` now; the deformable and continuum
  components (with their state) name an entry instead of a cooked asset. An instance may override their parameters
  (section 4), never their state. The entry's kind selects the solver family
  (architecture.md 3.1): rigid kinds go to Newton-SAP, deformables to block descent (or to Newton-SAP when promoted,
  architecture.md 7.4), and continua to MPM.
- **World settings are a scene component.** `PhysicsSettings` holds the rigid step, the coupling interval, the
  solver iteration counts and the continuum's grid spacing and points per axis, since all continua of a world share
  one grid. It replaces `PhysicsOptions`' defaults and each manifest's options, and is the one physics component a
  scene holds outside its prefab instances.

## 3. Geometry assets

A model's geometry assets sit together under `<id>/meshes/`, typed by kind and not by role. The two new kinds are the
asset forms of types `vernon_geometry` already has:

| Asset | Geometry type | Simulated as | Sources |
|---|---|---|---|
| `.vmesh` | `MeshAsset` (`render::Geometry`), triangles | cloth, shells | an imported mesh (OBJ, glTF), or a grid generator |
| `.vtetmesh` | `geometry::TetMesh` | soft solids | a closed triangle mesh, tetrahedralized by a BCC lattice carved by winding numbers; or a box generator |
| `.vpolyline` | `geometry::Polyline` | rods, cables | glTF line primitives, OBJ `l` lines, or a line generator |

- Each asset holds only its geometry and has its type's `validate()`. Render, collision and editor tools read them.
- A collider's mesh shapes (triangle mesh, the closed mesh of a signed distance shape, a convex hull's source) name
  a geometry asset by id instead of holding the mesh, so a mesh that is drawn and collides is stored once. What
  collision derives from it (the hull, the SDF, the BVH) is cached by digest as the solver's derivation is.
- **Generators run at cook time.** A prefab source may give a deformable's simulation mesh as a generator (a grid,
  a box of cells, a line, or a mesh to tetrahedralize, with a resolution) instead of a mesh; the cook writes the mesh
  asset, so a cooked `deformables[]` entry always names a mesh, as MuJoCo's `flexcomp` expands into a `flex`.
- A cloth simulates a `.vmesh` directly: its `geometry::SurfaceMesh` has one point per position, with normals and
  uvs per corner, and its faces are taken as `faceTriangles`. It is the place's render mesh when they share a
  resolution, or a coarser mesh carrying the render meshes. The cook checks that every edge borders at most two
  triangles, as the hinges need.
- What the solver derives from a mesh is not part of the asset: the elements (hinge edges, bending triples, a tet
  mesh's boundary), the vertex coloring, the per-vertex element adjacency (CSR) and the embedding of the place's
  render meshes (`geometry::MeshEmbedding`). It depends on the solver, so a change to the coloring rule re-derives it
  without re-cooking any mesh. It is cached by the digest of the meshes and the derivation's version, and it has a
  `validate()` run after deriving and after loading.
- Rest data that depends on the material (rest matrices, Lame parameters, masses) is computed on the device when the
  deformable spawns (section 5), so a material edit needs no re-derivation.
- A deformable is drawn by the place's render meshes, with their own uvs, normals and materials: the embedding moves
  each render point with four simulation vertices' weights (and an offset turned with them), and rebuilds its normal
  and tangent from neighbouring points, so a render mesh may be finer than the simulation. A generator also writes a
  render mesh with uvs for a place that has none. Without either, the System draws the simulation mesh's boundary
  surface, which has no uvs.

### Cooking

- Cooking is C++, in one place: the generators, the tetrahedralizer and polyline import in `vernon_geometry`, and the
  solver's derivation in `vernon_physics`. The editor imports a mesh or a prefab source with no other process.
- Python calls the same code through the engine's nanobind module, for tests and training, and has no cook of its
  own. The C++ cook matched the Python cook it replaced exactly on the five demos and a carved bunny before that
  cook was removed.
- Derived data is cached by digest, as imported models are under `transient/model/<hash>`. Built-in prefabs derive
  theirs at build time.

## 4. Prefabs and scenes

- **A prefab is cooked from a source** into `<id>.vprefab` with its parts under `<id>/` (`meshes/`, `materials/`,
  `skeletons/`, `colliders/`, `bodies/`, `motors/`), as `importRobot` does now. The sources are:
  - a URDF named by a `*.robot.json` manifest, as now;
  - a glTF model, as now; physics extras (`KHR_physics_rigid_bodies`, and Vernon extras for deformables and
    regions) import into its entries;
  - a `*.prefab.json` document, authored by hand or by the editor, for prefabs no model file describes: its nodes,
    renderers, `collisions`, `bodies`, `deformables`, `continua` and `attachments`, with geometry given by asset id,
    by a model file's mesh, or by a generator: a simulation mesh's grid, box, line or tetrahedralized mesh, or a
    renderer's or collider's box, sphere and capsule primitives (`model/prefab_cook.h`).
- **Scenes place prefabs** with `vernon:PrefabInstance`, and save a part's edits as for any part. A part's physics
  parameters (its material ids, mass, an actuator's gear and gains, an attachment's stiffness) are components the
  scene registry saves, so an instance can override them as USD overrides an attribute. Physics state (velocities,
  `q` and `v`, particle and point positions) is never saved: loading spawns it again at rest, as an articulation's
  is now.
- **One serialized world.** A `.scene.json` is the only file that says what a world spawns. The C++ engine and Python
  read it with the same code (`readSceneFile`, which Python calls as `api.scene_load` through the engine module) and
  spawn it through the same `PhysicsSystem`, so a scene steps alike in the editor, the tests and training. Python
  keeps no spawn format or spawn path of its own. Nothing cooked beside a Program is a world either: the engine
  allocates the storages a Program's parameters name and binds them by name. Which world an entity steps in
  (`PhysicsWorld`) is set when a batch spawns its worlds, not saved. The Python pools' own tests still build pools
  in code, since they test the step and not a world.
- The built-in deformable demos and the sand bed are `*.prefab.json` sources placed by `.scene.json` files;
  `*.deformable.json` and `*.continuum.json` are removed. A continuum is a `Continuum` component (a region and a
  material with a `granular`, `elastic` or `fluid` section) on a placed entity, like any other kind.

## 5. The world Program

- **Pools.** Every kind's data lives in pools whose rows carry `(world, active)`: articulation rows in cap classes
  of 16, 32 and 64 links and dofs, free bodies, shapes, particles, elements (triangles, hinges, tets, segments),
  attachments, material points, and the continuum's per-world grid blocks. Rows are world-major, so a world's rows
  are contiguous and its result does not depend on the batch.
- **A world is an environment.** A training environment is one world, so nothing in it touches another's: the
  broadphase pairs only shapes of one world, and resets and randomization write only its rows. One world with every
  environment's robots, kept apart by collision filters as PhysX scenes are in Isaac Lab, would put every robot in
  one broadphase and make each robot's result depend on the batch. Several robots in one environment share its world.
- **Static shapes may belong to every world.** A static shape's world is a world index or every world, as a Newton
  shape in world -1 is. A shared shape (a training terrain) is stored and its hierarchy built once, and the
  broadphase pairs it with each world's shapes. Its geometry is an asset, so scenes that name the same asset share
  it in memory. A world is placed on its part of a shared terrain by its spawn poses; the renderer draws each world
  at its own display offset, which the physics never sees.
- **Topology is data, with an exact fast path.** In the engine world, a mesh's elements, colors and adjacency are
  pool data, so any simulation mesh spawns at run time without a re-cook. One launch per color covers that color in every
  mesh of every world; the color count is a capacity. A training template can mark a kind exact, so its counts
  fold to constants, as `EXACT 1` does for articulations today.
- **One Program per world template.** A Program is cooked per (template or capacity tier, world count, precision,
  backend). Capacity tiers now cover every pool (particles, elements, points, blocks), and the System moves between
  tiers as it does for bodies. No Program is cooked per asset.
- **Spawning.** The host uploads an asset's arrays as they are (a simulation mesh's positions with its derived elements and colors, a
  material's values, a region's shape) into staging storages, with the target rows. A spawn kernel writes the pool
  rows: the rest data of each element, the vertex masses, the attachment rows, and the material points sampled in a
  continuum region at the grid's spacing. C++ never computes a physics row.
- **Outputs.** Each step writes, per world, the motion of every kind, the contact forces per body, the sensors of
  architecture.md 11, and the deformed positions the render meshes read. The host reads them asynchronously, one
  step late.

## 6. The step

The step is composed at cook time from the kinds the template has (architecture.md 9). With rigid step `h` and
coupling interval `k h`, both fixed at cook time:

1. `k` rigid steps at `h` (1 ms in the engine, for the 1 kHz controllers).
2. When the interval closes, on the device and in this order:
   1. Collider selection: the rigid broadphase, with each deformable's and region's bounds as one more shape kind,
      lists the shapes near each, per world. Their motion over the interval comes from the rigid steps' poses.
   2. The continuum step: one implicit Mixed MPM solve per interval, with free bodies and articulation trees as
      unknowns, their systems built from the rigid rows' packed inertia.
   3. The deformable substeps, with free bodies touching a deformable as 6-dof blocks in the VBD sweeps (d1). An
      articulation link stays a proxy and takes the reaction as a wrench over the next interval.
   4. The reactions written to the body and articulation rows.
3. Sense.

There is one implementation of each part, in VernonDSL. The C++ coupling (`selectColliders`, `motionBetween`,
`respondFree`, `ContinuumSystem` assembly) and the Python coupling layer's copies of it are removed. Substep loops
run inside the Program; on a single world they replay a recorded dispatch schedule (Part C).

## 7. The C++ engine

`PhysicsSystem` is a binder between the world's entities and the world Program:

- It picks the capacity tier, gives each entity rows from the pools' free lists, uploads spawns and component edits
  as dirty ranges, launches the step, and writes the asynchronous results into the runtime components.
- It loads materials, collider assets and geometry assets through the asset providers, derives the solver's data
  from a simulation mesh (section 3), and cooks hulls and SDFs for
  meshes that arrive at run time (`geometry::ConvexHull`, `geometry::SparseSdf`), as now.
- It knows no storage list of its own: it allocates every storage the step's parameters name, at the extents the
  tier file's capacities give, and `BatchPhysics` binds them by name. `WorldRows`' mirrored row layout goes once
  spawning moves to the device.
- `DeformableStep`, `ContinuumStep`, the per-asset world files and `PhysicsOptions::deformable_files` and
  `continuum_files` are removed. Deformables and continua are pooled (`DeformablePools`, `ContinuumPools`) over
  cooked capacity tiers, and both write their collider tables and rigid rows through one shared unit
  (`pool_tables`).

## 8. Training

- A training batch is a scene used as a template: `api.scene_load` reads it, the cooker builds an exact world Program
  for N worlds, and the vectorized environment steps it. On CUDA, torch reads and writes its storages through DLPack,
  as `legged_lab/vernon` does now. As Isaac Lab clones one environment's prims per environment, every world of a
  batch spawns the template's prefabs into its own rows.
- A batch's terrain is one static shape of every world (section 5), and each world's robot spawns on its own tile of
  it, so a terrain curriculum moves a world between tiles without copying the terrain.
- Each world can randomize its material rows, its masses and its spawned objects within the template's capacities.
- A batch can enable deformables or a continuum in only some of its worlds (a curriculum fraction), since an
  inactive row costs nothing but memory.
- The continuum's memory decides how many worlds a batch holds: each world allocates its bed's points, blocks and
  solver history. A tier of 32768 points per world takes 99 MiB per world in f32 (191 MiB in f64); the cones'
  Jacobians and gains and the cells' 8-wide blocks are more than half of it, and the Anderson history (`mix.x`,
  `mix.g`) 18%. So a batched bed is local to the robot and moves with it, with a few thousand points per world.

## 9. Real-time budget

| Kind | Measured now | What closes the gap | Target |
|---|---|---|---|
| Rigid | 4096 LittleDog worlds: 1.2 to 5 ms per 20 ms step (CUDA), 1.8 to 2.5 ms (Vulkan, D3D12) | the one-step merge keeps it within 10%; replay for the single editor world | real time, 4096 worlds |
| Deformable | hammock 3.8 times slower than real time on Vulkan, jelly cube 1.0, strip curtain 0.9, cable 0.58; bound by the 0.5 ms coupled-substep cap | d1 lifts the cap (estimated 1.1 and 0.3); one workgroup for a small mesh's sweeps (d4); replay; batching shares launches | real time |
| Continuum | 18 to 21 ms per 5 ms interval on CUDA at 100 sweeps; about 190 assembly launches and about 20 launches per sweep, launch-bound | fused assembly sorts; replay; a 10 ms interval, where Gate 3 passes; a bed local to the robot | about 1 to 1.5 times real time for one world; batched throughput bounded by memory |

Gate 1 (a finer grid must not sink more) fails today: the plate sinks 93.3, 59.7 and 75.2 mm on 3, 2 and 1.5 cm
cells. It is resolved before the continuum is promised for sim-to-real.

## 10. Phases

Each phase ships a working engine and ends with a measured check.

1. **W1, one rigid step.** `ContactStep` cooks at N worlds, with world-indexed pools and a per-world broadphase. The
   training template is its exact specialization, and `model.py`'s separate `Batch` and `Step` path is removed.
   `PhysicsSystem` accepts any world count up to its largest tier's, and its static shapes may belong to every
   world (section 5).
   Done when a 20 ms step of 4096 standing LittleDog worlds (4 substeps, CUDA, f32) takes at most 8 ms and
   the world tests pass on the CPU and the GPUs. The removed `Step` took 3.52 ms on that workload, with the ground
   cooked into each robot's rows; the general step's grouping, its articulated islands' solve and its launch count
   are reduced after W1 and in W5. The step with its sensors takes 7.80 ms there. Under the untrained policy's
   random actions it takes 14.0 ms: the islands' Newton solve takes up to 18 iterations (1 standing) and the rows'
   solve 3.7 on average, up to 17 (0.7 and 1 standing), and each launch waits for its slowest world. A LittleDog
   training iteration (4096 envs, 24 steps) takes 0.52 s on the scene (0.45 s collecting) against 0.23 s on the
   removed `Step` (0.17 s collecting).
2. **W2, materials and deformables.** The material asset sections with density moved out of `.vbody`; the
   `deformables[]` and `attachments[]` prefab entries and the `*.prefab.json` source; the `.vtetmesh` and
   `.vpolyline` assets; the C++ generators, tetrahedralizer and derivation (tested against the Python cook, which is
   then removed); the particle and element pools with the spawn kernels; and d1 (free bodies in the VBD sweeps). The
   five deformable demos become prefabs placed by scenes. Done when the demos run in real time and the 0.2 kg box on
   the hammock settles at 1 ms with its weight carried within 2%.
3. **W3, coupling on the device.** Collider selection, motion and reactions move into the step. The C++ and Python
   coupling copies are removed. Done when the coupling tests pass with no host work between rigid steps.
4. **W4, continua.** The `continua[]` prefab entry and `PhysicsSettings`' grid, the point and block pools keyed by
   (world, cell), regions sampled on spawn, the robot-local bed, and Gate 1 resolved. The sand demo becomes a prefab
   placed by a scene. Done when SandDogTest passes from its scene and the per-world memory is measured.
5. **W5, launch overhead (Part C).** Recorded dispatch replay, indirect dispatch from device-written counts, and the
   fused assembly. Done when the single-world numbers of section 9 are re-measured.
6. **W6, training scenes.** The vectorized environment over a scene template with deformables and continua in a
   fraction of its worlds, with per-world randomization. Training spawns only from scenes (section 4): the Python
   robot cook (`cook.add_robot` from a `*.robot.json`) and the training worlds built from it are removed, as W2
   removed `*.deformable.json` and W4 removed `*.continuum.json`.

W1 to W4 are integrated: every kind spawns from scenes and steps through pooled tiers with its coupling on the device,
and the paths they replace are removed. Their accuracy and speed gates are solver tuning that follows:

- W2: the hammock demo's box rests at 0.465 m where its test asks below 0.45 m, and the demos are not yet real
  time (section 9).
- W3: the hinged arm on a deformable conserves momentum to 16%.
- W4: Gate 1 (section 9); Anderson acceleration per world rather than over the batch; regions bounded by closed
  meshes; and the robot-local bed, which W6 needs for batch sizes beyond a few worlds.

## 11. Open questions

- Whether a collider shape holds a material id only, or keeps an inline `ContactMaterial` as an override of its
  asset.
- The glTF extras that carry deformables and regions.
- How a `*.prefab.json` names a mesh inside a model file rather than a cooked mesh's id.
