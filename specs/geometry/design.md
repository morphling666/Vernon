# Geometry design

Long-term layering and the place of SurfaceMesh in the Engine:
[architecture.md](../architecture.md), sections 3 and 10. This file records
decisions made while implementing it.

## Surface mesh

One class, `SurfaceMesh`, is the polygon mesh everywhere: what loaders and
shapes produce, what operators read and write, what components and the
registry hold, and (target, see "Render consumption") what render binds.
Everything it holds is a column in one `MeshAttributes` store, so copying,
snapshots, undo and upload have one mechanism:

```text
MeshAttributes          typed columns per domain (Point, Edge, Corner, Face, Mesh)
  data                  position, normal, uv0, ... and user attributes
  topology              reserved: corner_point, corner_edge, corner_next,
                        face_first, face_size, edge_points
  RadialEdgeAdjacency   reserved, derived, optional: point_edge, edge_disk_next/prev
                        (per endpoint), edge_corner, corner_radial_next/prev,
                        corner_face, corner_prev
MeshChange              journal of the column changes of one edit (see "Mesh edits")
```

Two separate mesh forms (a dense canonical type and a radial-edge editing
type converting into each other) were rejected: they were peers that each
owned attributes, and a third read-only index (`SurfaceAdjacency`)
duplicated the editing form's cycles. The adjacency is one structure, and it
belongs to the mesh.

- **Topology is stored as reserved columns**, as Blender stores
  `.corner_vert` and `.edge_verts`. Only the mesh writes them; the generic
  attribute API cannot, and `keys()` does not list them.
- **What topology admits is the old BMesh's.** Isolated points and edges
  without faces (wires) are valid, and an edge may border any number of
  faces (non-manifold). A face is one simple loop of at least 3 distinct
  points, with no holes, so no face uses an edge twice. Imported meshes are
  often non-manifold, and wires are what removing faces while keeping their
  edges leaves, as BMesh's non-aggressive `removeFace` did.
- **Faces are linked corner runs.** A face is `face_first` and `face_size`;
  `corner_next` links its corners in ccw order. Contiguous corner runs
  cannot survive dense removal (a face's run can only be refilled by a run
  of the same length), so consumers never assume contiguity. Bulk
  construction and bulk edits emit contiguous runs as a by-product, which
  only makes walks cache-friendly.
- **Edges are elements, not derived data.** Edge attributes (creases,
  seams) need an identity that survives edits, and wires exist only as
  edges, so `edge_points` and `corner_edge` are part of the topology even
  though rendering never reads them. Bulk construction derives them in one
  hash pass, in first-use order.
- **Elements are always dense.** Every domain is numbered [0, count) with
  no dead slots: counts are exact, compute kernels dispatch over the count
  without alive masks, element indices are matrix rows (DDG), and
  serialization needs no compaction. Removing an element moves the last
  element of its domain into the freed slot and patches every reference to
  it, which the radial-edge adjacency makes local (O(valence) for a point,
  O(size) for a face). Dead slots with an explicit `compact()` were
  rejected, because every dense consumer and GPU kernel would have to skip
  them.
- **Edits return their moves; there are no listeners.** A local edit
  returns the elements it moved (`ElementMoves`, at most a few per
  domain); a bulk edit returns one order-preserving `ElementRemap`.
  Per-element tool state that is undone with the mesh (selection, pins)
  lives in columns and moves with its element for free. State that lives
  only for one algorithm run stays outside the mesh and applies the
  returned moves (`applyMoves`, `ElementMoves::follow`), such as QEM's
  quadrics and pair lists per merge, so it never reaches the journal.
  Listeners were rejected: they are hidden state that copies and snapshots
  would have to carry or drop.
- **`RadialEdgeAdjacency` is optional** (Weiler's radial-edge structure, as
  in BMesh; half-edges cannot represent an edge with more than two faces).
  The name states the data structure. It is reserved derived columns in the
  same store, so copies share it, a snapshot keeps it and undo restores it
  like any other column. `buildRadialEdgeAdjacency()` adds it and
  `releaseRadialEdgeAdjacency()` removes it. A const mesh never builds it
  implicitly: navigation needs either a built adjacency or a mutable mesh,
  so no read mutates hidden state. Keeping it always would roughly double
  the topology memory and build time of every loaded mesh.
- **Whoever builds the adjacency releases it; owners decide retention.**
  The mesh holds no retention policy, since a mesh cannot know its future
  use and a flag would be hidden state copies must carry. UE keeps
  `FMeshDescription` only in the editor and Unity keeps no adjacency at
  all, for the same memory reason.
  - Requirement resolution builds it when a planned operator declares that
    it needs it (normals and unwrapping do; tangents, weld and heat
    geodesics read only faces and corners), and
    releases it afterwards unless it was present before, so a mesh built
    from positions alone gets its normals and ends without the adjacency.
  - Local edits build it if absent and keep it, since a local edit is
    usually followed by another.
  - Bulk edits leave it present exactly when it was present, rebuilding it
    over the new topology, so they never override the owner's choice.
  - The editor builds it when an editing session opens and releases it
    when the session closes, so the undo journal never sees it vanish
    mid-session; a runtime owner editing over many frames does the same.
  - Mesh registry revisions never hold it (architecture.md section 5).
  - Mesh telemetry reports its bytes per mesh, so a missed release is
    visible.
- **Construction is bulk or local.** `SurfaceMesh::fromPolygons(positions,
  face_sizes, corner_points)` takes the arrays loaders and shape generators
  already hold, and a face's corners follow the given order, so producers
  write corner columns by position. `addPoint`, `addEdge` and `addFace`
  build locally. There is no builder type.
- **Bulk edits return remaps.** `remapPoints` sends each point to a target
  (targets must target themselves), collapses consecutive corners that land
  on one point into the corner whose point did not move, drops faces left
  with fewer than 3 points or a repeated point, removes the moved points,
  and remaps the edges: an edge whose ends meet is removed, and edges that
  now join the same points merge into the lowest-numbered one, which keeps
  its attributes. `removeFaces` drops faces by mask. Both take `Dangling`:
  `Keep` leaves the edges and points the dropped faces used, as wires and
  isolated points, and `Remove` removes those nothing uses any more. `Weld`
  is a cluster map handed to `remapPoints`.
- **Rebuilding local edits create new faces.** `joinFaces`, `dissolveEdge`
  and `mergePoints` remove the affected faces and add new ones rather than
  splicing corners in place. Corner and face attributes are copied from the
  source corners and face, and `mergePoints` copies edge attributes onto the
  edges it re-creates around the kept point; an edge that already existed
  keeps its own values. Splicing in place would need its own code path per
  operation for every cycle and every attribute domain.
- **Vocabulary:** points, edges, corners and faces, with typed
  `PointIndex`, `EdgeIndex`, `CornerIndex` and `FaceIndex`; they are the
  attribute domains too. A corner is the old BMesh partial edge (BMesh's
  loop): a face's use of a point and of the edge leaving it. It is named
  after the domain its data lives on, because per-face-point data (split
  uvs, hard normals) is what render draws as a vertex; "loop" also names a
  face's boundary cycle. "Point" avoids "vertex", which on the GPU means a
  welded corner. It is surface topology and lives in `surface_mesh/`;
  volume meshes (`volume_mesh/`) do not build on it.
- **`validate()` checks every structure that must agree:** column sizes
  against element counts, each face's corner cycle closing at its size over
  at least 3 distinct points, each `corner_edge` joining its point to the
  next corner's, unique edges with distinct ends, and, when the adjacency
  exists, every disk and radial cycle both ways and every derived column
  against the topology. `surface_mesh_fuzz_target` interprets local and
  bulk edits under recording, checking after each one that the mesh
  validates and that columns followed the returned moves and remaps, and
  at the end that undoing every change restores the initial mesh and
  redoing them restores the final one.

## Mesh edits

Undo and redo are a property of the store, not of each operation. Every
change to a mesh, topology, data or adjacency, reduces to these column
primitives, and recording journals those:

| Primitive | Journal entry holds |
|---|---|
| set elements of a column (one, a range or an index list) | those elements' other values |
| resize a domain | the elements beyond the smaller size, in every source column |
| replace a whole column (`writable()` spans) | the other column, shared copy-on-write |
| replace a domain (bulk edits: new size, gathered data, new topology) | the domain's other size and source columns, shared |
| add a column | nothing until undone; then the column |
| remove a column | the column |

- **Local writers set elements; only bulk writers take `writable()`.** A
  brush moving a few thousand positions journals those positions, whereas
  a `writable()` span journals the whole column, since the store cannot see
  which elements a span wrote.
- **Columns are sources or derived, and only sources are journaled.** A
  column is *derived* while its contents are what a mesh operator wrote to
  meet a requirement (normals, tangents, generated uvs); any other write,
  including a loader's or a user's edit of custom normals, makes it a
  source, since hand-made data cannot be recomputed. Journaling an
  operator's output would keep a whole old column alive per undo step,
  which the editor's reruns after every edit would turn into O(mesh)
  memory per step.
  - Operators write through `produce(outputs, inputs)`, whose guard must be
    committed; an uncommitted guard (a failed run) removes the outputs.
    Committing stores each input's revision in the outputs.
  - A derived column is *fresh* while its inputs keep those revisions and
    every derived input is fresh itself, since a stale input will be
    recomputed and change. `resolve` re-runs the operators whose outputs
    are stale.
  - Applying a resize entry keeps derived columns at their domain's size
    (truncated, or grown with the column's fill) without restoring
    contents, so they are stale but never out of step with the topology.
    Applying a domain entry removes the domain's derived columns, since
    after a bulk edit none of their elements correspond any more.
  - A user write to a derived column first journals the whole column, so
    undoing it restores the operator's output and its derived state.
- **The adjacency is journaled like topology**, although it is derived:
  the mesh, not an operator, keeps it in step through local edits, so its
  entries are as small as the edit and undo restores it without a rebuild.

- **Applying an entry swaps** the stored state with the current one, so one
  `apply` serves both directions: undo applies a change's entries last to
  first, redo first to last. Swap-removal needs no inverse code: the
  journal restores raw values and sizes.
- **An edit is recorded as one `MeshChange`** by
  `mesh.record([&](SurfaceMesh &m) { ... })`. If the edit returns an error,
  the entries recorded so far are applied back before the error is
  returned, so a failed edit leaves the mesh unchanged. Recordings do not
  nest, since an inner change could be undone independently of the outer
  one that contains it. Without a recording, the primitives cost one null
  check.
- **Cost is proportional to the edit.** A local edit journals the
  elements it touched; a bulk edit journals one column pointer per replaced
  source column, keeping the old column alive; operator outputs cost
  nothing.
- **A change applies only to the state it was recorded against.** It stores
  the mesh's change counter before and after, and `apply` returns an error
  on a mismatch, so an out-of-order undo cannot corrupt the topology.
- **The history stack belongs to the editor** (architecture.md section
  7.8), which pushes each `MeshChange` and applies it on undo and redo. Tool
  state in columns, such as selection, is undone with the mesh, as in
  Blender's edit mode; indices held outside the mesh are invalid after an
  apply.
- Rejected: hand-written inverse commands per operation (an inverse for
  every operation across every domain and the adjacency, the code a missed
  case corrupts), a full mesh snapshot per step (O(mesh) time per local
  edit; Blender's edit-mode undo pays it and deduplicates the memory
  afterwards), and chunked copy-on-write columns (snapshot cost per chunk,
  but columns stop being contiguous, which render, DDG and VernonDSL
  kernels need).

## Mesh attributes

`MeshAttributes` holds typed columns per domain: Point, Edge, Corner, Face and
Mesh (one element, for per-mesh data such as `material_slot_names`). Only the
mesh resizes it, so every column matches its domain's element count.

- **Columns are tightly packed plain data**, so a column is uploaded or
  bound without conversion and VernonDSL kernels read it in place with an
  explicit stride.
- **Columns are copy-on-write.** Copying a mesh shares every column; the
  first write to a column copies that column only. Snapshots (resource
  revisions, the old columns an undo journal keeps) cost nothing until they
  diverge. A reference from a column write is invalidated by copying the
  attributes.
- **Each column carries a revision and a bounded log of changed ranges.**
  Every write advances the revision; element sets and resizes also append
  one entry of the element range they changed (32 entries kept). A device
  mirror asks for the ranges changed since the revision it last uploaded
  and uploads only those, so dragging a point re-uploads a few elements,
  not the column. A whole-column replace, a revision older than the log,
  or a revision the column never took answers "everything". Keying the log
  by revision rather than clearing a dirty flag lets several mirrors
  (views, devices) consume one column independently.
  - Entries are never merged: copies share revision numbers until they
    diverge, and only a log that keeps every revision tells a revision of
    this column's history from one of a diverged copy's.
  - A shrink logs the empty range at the new end. It changes no surviving
    element, but it must advance the revision, or a mirror would keep rows
    past the end.
  - Undo and redo are writes too: restoring elements logs their ranges,
    restoring a whole column clears the log.
- **`Attribute<T>{name, domain}` is a typed key**; the built-ins
  (`attributes::position`, `normal`, `tangent`, `uv0`, `material_slot`,
  `joint_indices`, `joint_weights`, `material_slot_names`) are constants, so a
  wrong element type is a compile error at every built-in use. Positions are
  required and cannot be removed. Names are unique across domains.
- **Material slot names are a Mesh-domain attribute**, not a mesh member:
  `material_slot` stays a face column operators copy like any other, and the
  names map its values. A name table per mesh is what loaders have (glTF
  materials, `usemtl`), and it travels through the mesh build into the
  registry, so components assign materials by name.

## Render consumption

Render consumes the columns directly; the mesh build no longer repacks them
into vertex streams. The compatibility tier's binding below is implemented
(`render/scene/geometry_table.h`, `render/frame/scene_passes.cpp`) and is
today the only tier; per-tier cooking comes with phase 2b, and the high
tier switches with render phase 6 (architecture.md section 10).

- **High tier: vertex pulling.** The vertex stage reads
  `position[corner_point[c]]` and the corner columns for corner `c`, so no
  CPU-side vertex streams exist. Fixed-function vertex attributes cannot
  read the columns in place: they index every attribute with the same
  index, but positions (and joint weights) live on points and normals, uvs
  and tangents on corners, so one side would have to be copied to the
  other's domain.
- **Compatibility tier: gather point columns.** GLSL 330 has no vertex-stage
  storage buffers (render/architecture.md section 8.2), so point-domain
  columns, and face columns a shader reads, are gathered to corner size on
  the CPU (the tier has no compute) and every column binds as a vertex
  attribute; corner columns are still bound in place. A gather is redone
  only when its source column's revision changes. The tier is chosen by the
  geometry kind's cook parameter and by `GeometryTable` from the same
  capability, so a Program and its mesh upload always agree. Rejected for
  now: point columns as 2D float textures read with `texelFetch`, which
  avoids the copy but needs vertex-stage texture fetch and integer
  attributes; it is the measured optimization if the gather's memory or
  upload time matters on the Jetson Nano.
- **CPU storage is tier-independent.** The columns are the one layout; each
  tier only derives its device mirror from them. Corner columns upload as
  they are on both tiers, since every tier binds each attribute from its own
  buffer at its own stride, and the representative-corner index buffer
  serves both. Edge columns and Mesh-domain data are never uploaded;
  material slots become draw sections by index order.
- **A column render reads may have any VernonDSL storage layout** (a
  scalar, Vector, Struct or fixed Tensor element), with two limits. Leaf
  scalar types follow the target's capabilities (VernonDSL
  `VernonProgramCapabilities.h`: no `f64` on SPIR-V targets, no `f16` on GPU
  targets). On the compatibility tier a column binds as vertex attributes at
  the record stride, and VernonDSL splits each leaf into consecutive
  locations of up to 4 components (`attribute_layout`), so leaf shape is
  free; what is bounded is the draw's total location count, which the
  Runtime checks against the device (16 guaranteed on GL 3.3 and WebGL 2).
  Columns render never reads have no limit.
- **The only derived render data is a triangle index buffer** over
  representative corners: corners at one point with equal values (normal,
  uv0, tangent) share one representative, so they share one vertex-shader
  invocation as a welded vertex would, without copying any column.
- **Costs accepted:** corner columns of an editable mesh take about 3x the
  device memory of a deduplicated vertex buffer, and vertex pulling must be
  measured on a skinned mesh before render switches. Cooked static assets
  have their own cook-time format (quantized, meshlets), loaded instead of a
  SurfaceMesh, so they are a different format rather than a second copy.
- **VernonDSL already supports it:** vertex stages take `TensorView`
  parameters (VernonDSL `specs/program/graphics_storage_reads.md`), and a
  TensorView of `Vector[f32, 3]` has the canonical 12-byte stride, so packed
  position columns bind as they are. Cooked static meshes use
  fixed-function attributes over their own welded streams on both tiers.

## Quadric error metric

Garland and Heckbert, "Surface Simplification Using Quadric Error Metrics",
SIGGRAPH 1997.

- Face planes are unweighted (no area weighting); a polygon's plane normal
  uses Newell's method so that non-planar n-gons get their best-fit plane.
- Valid pairs are the edges plus, when `aggregation_threshold` is positive,
  vertex pairs no farther apart than it (default 0: no aggregation).
- When the summed quadric is singular, the target is the cheapest of the two
  endpoints and their midpoint.
- After a contraction every pair of either endpoint becomes a pair of the
  kept vertex, re-evaluated with the summed quadric, and pairs are added for
  the kept vertex's new neighbours. Dropping the killed vertex's pairs
  instead would lose aggregation pairs, which are not edges, and would leave
  pairs naming a dead vertex.

## Primitive shapes

The round shapes (sphere, cylinder, cone, capsule, torus, arrows) are
profiles given to one `latheMesh`, so poles, the uv seam and the outward
winding are handled once. Box and plane are written directly. Shapes carry
uv0 and `material_slot` 0 only: normals and tangents come from the default
mesh build, so a shape's creases follow the same smoothing angle as an
imported mesh. The plane's v grows toward -z, so seen from above its uvs
wind the way its faces do and the tangent frame is right-handed.

## Convex decomposition

`convexDecompose(mesh, options)` turns a SurfaceMesh into the validated
`ConvexHullf` pieces a collider holds, so no caller rebuilds or rechecks
hulls. The options are only those with a collision meaning; V-HACD's other
knobs (fill mode, shrink-wrap, recursion depth, edge length) keep its
defaults, and options out of V-HACD's ranges are an error rather than
undefined.

- **One tolerance decides both splits.** A closed mesh filling all but
  `max_volume_error` (default 0.1) of its hull is that hull, without
  voxelizing; otherwise V-HACD 4 runs with the same value as its own
  stopping error, so a piece it keeps whole would also have been kept whole
  here. Defaults: 16 pieces, 100000 voxels, 64 points a piece.
- **Only closed meshes reach V-HACD.** An open mesh encloses no volume to
  compare, and V-HACD's flood fill leaks through holes, so it is its hull.
- **A flat mesh is thickened only on request.** When the hull bounds no
  volume and `min_thickness` is set, the points are spread to it along the
  principal axes thinner than it, and the result says so; a solid hull is
  never spread, however thin.
- V-HACD's own triangles are not used: each piece's points go through
  `QuickHull`, whose triangles `ConvexHull` joins into facets, and pieces
  that bound no volume (V-HACD slivers) are dropped.
- **QuickHull seeds from extreme points.** The initial tetrahedron is the
  farthest pair among the six axis-extreme points, the point farthest from
  their line, and the point farthest from that plane, each beyond 1e-10 of the
  pair's distance. Taking the first points in hash order that passed absolute
  collinearity and coplanarity tests found no seed for the glider's fuselage
  plate (0.44 x 0.11 x 0.0025), leaving it an empty hull.

## Discrete exterior calculus

`DifferentialOperator::build` follows the discrete exterior calculus lecture
of Crane's DDG course on a SurfaceMesh, whose element indices are matrix
rows. It requires triangles without zero-area faces, so every Hodge star is
finite; other meshes are rejected with an error rather than triangulated
implicitly.

## Convex hull support function

`ConvexHull::support` hill-climbs from point 0 over the hull's compressed
point adjacency, moving while a neighbour lies farther along the direction;
on a convex polytope a local maximum of the dot product is the global one.

## Convex hull facets

- **Face normals are summed in double** over each face's fan, from the points
  the hull stores. A hull over a finely sampled outline (a glider fin: a
  plate millimetres thick under a curved rim) has sliver faces, and a float
  cross product tilts their normals by 1e-4, putting hull points outside
  their own planes.
- **Coplanar faces join into facets by distance, not angle.** Two face sets
  join across an edge when every point of the absorbed set lies within
  1e-5 of the hull's size (at least 1) of the surviving root face's plane;
  `validate()` checks facets against ten times that. An angle threshold let
  a gently curved rim chain into a facet millimetres out of plane, and
  rejected tiny faces that are flat within tolerance at any angle.
- A feature inside a facet is the facet's first face, so a box-shaped hull
  names the same faces a box does, and its supporting face is the whole
  facet polygon: QuickHull triangulates, and a triangle would clip a
  resting box to 3 points.

## Mesh operators and requirement resolution

- **Operators declare what they read and write as (name, domain) keys.**
  `MeshOperatorRegistry::plan` can then order them without running them: a
  depth-first walk from each requirement appends an operator after the
  producers of everything it reads. Attributes the mesh already holds on the
  requested domain are not produced again; one held on another domain is an
  error, not a conversion. An operator also declares whether it navigates
  the `RadialEdgeAdjacency`, so `resolve` builds it once for the plan
  rather than per operator.
- **Each attribute has at most one producer.** `add` rejects a second one,
  so a plan never depends on registration order.
- **Errors name the attribute and its consumer** (a requirement's consumer
  or the operator that reads it), so a missing producer is diagnosable.
- `resolve` checks after each run that the operator produced what it
  declared.
- Corner normals, tangents and uvs use the names `normal`, `tangent` and
  `uv0` (`attributes::normal`, `tangent`, `uv0`); positions are the point
  attribute `position`.

## Polygon triangulation

`SurfaceMesh::faceTriangles` triangulates a face with
`triangulatePolygon`, without interior vertices, so every consumer derives
from the drawn triangles.

- **Constrained Delaunay in the Newell plane** (CDT library, insertion in
  loop order for determinism). Among the triangulations of a simple polygon
  it maximizes the smallest angle, so the shading interpolation and the
  tangent frames avoid the slivers a fan or ear clipping makes. A strictly
  convex quad takes its Delaunay diagonal by one in-circle test, which is
  CDT's answer without building a triangulation per quad.
- **Liepa's minimum-dihedral program as the fallback** (P. Liepa, "Filling
  Holes in Meshes", SGP 2003; the dynamic program of Barequet and Sharir
  1995). It handles what has no simple projection: loops that cross in the
  Newell plane, coincident points, and loops with no Newell normal. The
  weight is (largest dihedral angle between adjacent triangles, total area),
  compared lexicographically, so a bent face splits along its crease.
  Dihedrals against the neighbouring faces are left out, since their
  triangles depend on this one's. O(n^3), paid only by faces CDT rejects.
- CDT's output is accepted only if `isPolygonTriangulation` holds (n - 2
  triangles in the loop's orientation using each loop edge once); anything
  else falls back, so a near-degenerate projection cannot drop or flip
  triangles.

## Normals

`ComputeNormals(max_smooth_angle)` writes corner normals. Corners of a
vertex join one smooth group across each edge whose two face normals are at
most the angle apart (union-find over corners). A group's normal is the
corner-angle-weighted sum of its face normals (Thurmer and Wuthrich 1998),
so a vertex's normal does not depend on how its faces are triangulated.

## Tangents

Lengyel 2001, in `GenerateTangents`, the only tangent producer:
render-ready streams carry their tangents, and the render module never
derives them. `GenerateTangents` gives corners with equal vertex, normal and
uv one tangent slot, which is what a split vertex stream would share.

## Weld

`Weld(distance)` merges a vertex into the lowest-indexed earlier *kept*
vertex within the distance whose other point attributes are equal (grid
hash with cells as wide as the distance). Kept vertices never move and
merged vertices never become targets, so clusters do not drift along chains
of close vertices, and welding never loses point data.

## Bijective parameterization

Su, Ye, Liu and Fu, "Efficient Bijective Parameterizations", SIGGRAPH 2020,
following their reference implementation; chosen over Smith and Schaefer
2015 because the coarse shell gives global bijectivity with the cost of a
local-injectivity solver, without Smith and Schaefer's boundary collision
detection.

- Charts are scaled to unit surface area, so the constants below are
  scale-free. The initial embedding is uniform Tutte on a circle by arc
  length; each hole is filled by one virtual vertex for Tutte only.
- The shell is the constrained Delaunay triangulation (CDT library) of the
  boundary loops and a frame circle 1.05 times the Tutte radius with
  clamp(boundary vertices / 10, 11, 200) points; chart interiors are erased
  and holes kept, so the chart cannot fold into its own holes. No Steiner
  points: CDT refinement would split the constrained boundary edges. Shell
  triangles take their initial uv shape as reference, or an equilateral one
  when their area is below a quarter of the shortest squared boundary edge.
- Energy: area-weighted symmetric Dirichlet on the mesh, one weight for all
  shell triangles (initially mesh energy / shell triangles / 1000; after the
  convergence rate drops to 1e-3, 4e-5 / shell triangles), and a barrier
  (coefficient 1e-8, active below a quarter of the mean frame edge) keeping
  frame vertices off non-adjacent frame edges, evaluated by brute force over
  the at most 200 frame vertices.
- Newton steps use the composite majorization proxy Hessian (Shtengel et al.
  2017) and, while the rate is at least 1e-2, progressive references (Liu et
  al. 2018, distortion bound 250). The step starts at min(1, 0.95 times the
  first time a triangle degenerates or a frame vertex crosses a frame edge)
  and backtracks by halving under the Armijo condition (c = 0.2). Capping at
  1 differs from the reference code, which lets a full Newton step be
  exceeded. Stop when the mesh energy changes by less than 1e-5 relatively.
- SLIM, the paper's alternative solver, is not implemented.
- `UnwrapUVs` does not cut seams: every face-connected component must
  already be a disk, possibly with holes. Each chart gets its own shell, and
  the charts' boxes are shelf-packed and scaled into [0, 1]^2, so charts
  cannot overlap without one shell spanning all of them.
- Later: the energy and its derivatives are written by hand in C++. Once
  VernonDSL programs can run CPU compute, the per-triangle energy can become
  a DSL kernel with derivatives from its VJP.

## Heat geodesic distance

Crane, Weischedel and Wardetzky, "Geodesics in Heat", 2013, on
`DifferentialOperator`: (M + t L) u = sources with t the squared mean edge
length, then L phi = -div(-grad u / |grad u|) with L = d0^T h1 d0 positive
semidefinite. Both systems are solved only on face-connected components
that hold a source, with one source per component pinned in the Poisson
system; distances are shifted so the nearest source is 0, and other
components get +infinity. Points are always dense, so the operators are
built on the mesh itself and distances index its points directly.

## Bounds and convex collision

- **Bounds are standalone value types.** `AxisAlignedBound` stores its two
  corners only and `SphereBound` its center and radius; neither derives from
  a shape. They are the bound type everywhere (BVH, culling, UI rects);
  `Eigen::AlignedBox` is not used beside them.
- **Shapes are local; a collider is a shape plus a pose.** Sphere, box,
  capsule, cylinder and convex hull are centered in their own frame with no
  placement inside them, and triangle mesh, heightmap and plane are in
  their own frame too. `collide(a, pose_a, b, pose_b)` and
  `contacts(a, pose_a, b, pose_b, max_distance)` take rigid poses and work
  in A's frame in double through `RelativePose` (B's rotation and
  translation relative to A), so world coordinates far from the origin
  never meet float shape data, and results map back through `pose_a`.
  Baking a placement into each shape duplicated the transform in every
  shape type and made moving a body rebuild its shapes.
- **No collider classes or dispatch table.** The pair functions are free
  overloads: sphere and capsule pairs have closed forms in
  `collision/*_vs_*.hpp`, a plane against a convex shape uses its support,
  and every other convex pair (box-box included) goes through
  `convexCollision`. Callers that hold a variant visit it, and the overload
  set is the dispatch.
- **One `CollisionResult`.** `normal` is the unit direction A moves to
  separate (from B toward A), `distance` is negative when overlapping, and
  `witness_b = witness_a - distance * normal` in both cases. Each side carries
  an optional `Feature` (vertex, edge or face plus its id), so a contact
  tells vertex-face from edge-edge. Smooth shapes report none.
- **Feature ids are the polytope's own numbering.** A box corner is the bit
  mask of its positive local axes; an edge runs along axis a and is
  a * 2^(DIM-1) plus the other corner bits packed in axis order; a 3D face is
  2a + side. A hull uses its mesh's point, edge and face indices, a feature
  inside a facet being the facet's first face. A feature
  is the smallest one holding the support vertices that carry weight in the
  final simplex.
- **GJK** (Gilbert, Johnson and Keerthi 1988) uses the signed-volume distance
  subalgorithm (Montanari, Petrinic and Barbieri 2017): barycentric weights
  from signed areas or volumes, and only the faces opposite non-positive
  weights are searched. The simplex is a fixed array. GJK runs in double for
  float shapes. It stops when the support no longer improves by 1e-12
  relatively, on a repeated point, or when a step fails to get nearer (it
  keeps the previous simplex). It reports overlap when the nearest point is
  within 1e-9 of the size of the Minkowski difference, or when the simplex
  fills the space.
- **Margins.** A sphere is a point core grown by its radius and a capsule a
  segment core, so GJK and EPA see only polytopes, and the margins are
  subtracted from the core distance afterwards.
- **EPA** (van den Bergen 2001) keeps a convex polytope by removing every
  facet the new support point sees and joining the rim of the hole to it. It
  stops when the support gains less than 1e-9 of the size along the nearest
  facet's normal, or when rounding would leave the origin outside a new facet.
  It returns the explored normal whose support point is least deep along it,
  not the nearest facet: that support is the exact depth along its normal and
  bounds the penetration from above, while a facet's distance only bounds it
  from below. Late in an expansion against a curved shape, rounding can leave
  a stale facet nearer than the true polytope, and returning it gave a depth
  shallower than the true one. Only EPA's normal and depth are used. In
  a flat face of A - B, the nearest facet is one triangle of that face, which
  need not hold the origin's projection, so weights on it give wrong
  witnesses. Instead, A is moved along the normal by the depth plus 1e-3 of
  the size, and GJK on the separated pair gives the deepest points and
  their features: moving along a face normal keeps the nearest point on the
  same face.
- **Flat A - B.** When the overlapping simplex cannot grow to full
  dimension, the sets only touch: the distance is 0 (before margins) and
  the normal is the direction across the flat difference.

## Contact manifolds

- **Up to four points per manifold, from clipping the supporting faces.**
  The deepest contact of a convex pair gives the normal; each shape's
  supporting face along it (a polygon, segment or point) is found in A's
  frame, the face more aligned with the normal is the reference, and
  Sutherland-Hodgman clipping of the other against its side planes gives
  the candidates, projected onto the reference plane. A side plane is an
  edge crossed with the contact normal (Jolt), not with the face's own
  normal: a point then projects along the contact normal without leaving the
  face, so no candidate is deeper along the normal than the pair's gap. Two
  segments clip only when they are near parallel across the normal
  (|a x b| <= 0.1 |a||b|); crossing segments touch at one point, the
  deepest contact. Points within
  `max_distance` are kept, each with its geometric feature on both sides.
  The deepest contact joins them when none reaches as deep. A one-point
  manifold cannot hold a box flat, and the solver uses every point.
- **Reduction** keeps the deepest point, the one farthest from it, and the
  points spanning the largest area on either side of the line between
  them (Jolt's `PruneContactPoints`, without its rotation weighting).
- **Surfaces are one-sided and made of triangles.** A triangle mesh and a
  heightmap (Z-up, rows along y, columns along x) test B against every
  triangle whose bound meets B's, and each triangle carries an active bit
  per edge: an edge is active when it is a border or its faces bend
  convexly by more than acos(0.996) (Jolt's active edges), and a vertex
  when either edge of the triangle meeting it is. A
  contact on an inactive feature takes the triangle's outward normal and
  is measured from B's deepest point along it, so a box sliding across
  coplanar triangles never catches on the shared edge. Manifolds whose
  normals agree within 0.9998 merge, keeping shared points once.
- **Non-convex shapes are static.** Plane, triangle mesh and heightmap
  meet only convex shapes: concave against concave has no contacts.

## Bound tree

`BoundTree` is a static BVH over item bounds: binary, split by the surface
area heuristic over 12 centroid bins, at most 4 items per leaf, nodes stored
depth first so the first child follows its parent. Physics rebuilds it from
the colliders' world bounds every step and queries each bound; unbounded
planes are tested against every bounded collider. Against the render
`CullTree` (a dynamic 8-wide R-tree with 64-entry leaves, queried 8 boxes per
walk), building took the same time and box queries were 3 to 10 times
faster for 200 to 20000 boxes, sparse or dense, so the broadphase uses the
static tree. `CullTree` keeps culling, where entries persist across frames
and volumes are frusta.

`nearest` walks the tree depth first, nearer child first, and skips a node
whose bound lies no nearer than the best distance found. The SDF cooker uses it
for each sample's closest triangle.

## Deformable meshes

A deformable's simulation mesh is one of three kinds, all cooked in Python
(frontend/python/engine/physics) and loaded as flat arrays:

- **Cloth** is a `SurfaceMesh` of triangles: the cooked particles are its
  welded points, so the render mesh can be the simulation mesh itself.
- **Solids** are a `TetMesh`: points and positively oriented tets, every face
  shared by at most two tets, the face opposite corner i wound outward
  (`face_corners`), the neighbor across each face, the unshared faces as the
  boundary, and a `BoundTree` over the tets. It replaces the old pointer graph
  of string-keyed facets, which nothing used. A render mesh rides on a solid by
  embedding: each render point keeps its tet and barycentric weights from
  `locate`, or from `nearest` when it lies just outside (the weights then
  extrapolate, which an affine tet reproduces), so the cage can be a coarse
  lattice while the render mesh keeps its detail.
- **Rods and cables** are a `Polyline`: strands as a CSR over points. A render
  tube rides on it by each render point's segment and parameter (`nearest`)
  and its offset in the segment's frame.

Validation is part of each type: `TetMesh::validate` checks orientation,
neighbor symmetry across one face with opposite windings, the boundary and the
tree, and `create` refuses what would fail it.