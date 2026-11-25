# Physics architecture on VernonDSL

Status: reviewed design. Nothing here is implemented yet.

## 1. Goal

One physics engine, written once in VernonDSL, that:

- simulates rigid bodies, articulations (open trees and closed loops),
  cloth, elastic solids, fluids and granular material, and their
  interactions;
- steps thousands of independent worlds at once for robot learning, and one
  large world for the editor and gameplay, with the same code;
- runs on every VernonDSL compute backend (CPU, CUDA, Vulkan, D3D12, Metal),
  in Python mode and as cooked Programs; on OpenGL and OpenGL ES only the
  deformables run, since the rigid stacks' kernels bind more than the 16
  storage buffers OpenGL portably allows;
- grows by adding physics kinds against fixed interfaces (section 9), not by
  editing the core.

[`design.md`](design.md) holds the semantics of rigid and articulated
physics: SAP compliant contact, joint dynamics and actuators, limits,
`frictionloss`, speculative contacts. The editor's world and training both
step through this engine (section 11).

Not covered yet: sparse matrix tensors (section 7 avoids them), derivatives of
the step (section 10 keeps them possible), and Eulerian smoke and fire.

## 2. Principles

1. **One model, several solvers.** No single solver is best for everything.
   Newton methods suit stiff, small, coupled systems such as robots. Local
   block descent suits huge cloth and soft meshes. Grid methods suit fluids.
   What the solvers share is the important part: the data model, collision,
   the constraint vocabulary and the coupling protocol. That keeps adding a
   solver cheap and keeps the physics kinds interacting.
2. **Everything is batched.** Every element carries a world index. A training
   run is many small worlds. The editor is one world. There is no separate
   batched mode.
3. **Islands are the unit of solving.** Each substep, the connected
   components of the interaction graph (joints, contacts, attachments) are
   recomputed. An island never spans two worlds. An island's contents pick
   its solver and its kernel variant.
4. **Structure is static where possible and dynamic where needed.** Robot
   types known at cook time get kernels with constant sizes and indices. Free
   objects, contacts and islands are dynamic: they use fixed-capacity pools
   and kernels specialized by size class.
5. **No host round trips in the step.** All counts, compaction and
   scheduling stay on the device. The host only writes (spawns, controls,
   resets) and reads asynchronously one step late.
6. **Deterministic.** Results do not depend on thread scheduling. Float
   accumulation uses sorted gathers, not float atomics, so a world's result
   is independent of the batch it runs in.

## 3. Data model

A scene cooks into a **Model** (read-only during a step), a **State**
(advanced by a step), a **Control** (written by the host or policy each
step), and per-step **scratch** that never leaves the device. All are
structure-of-arrays `TensorStorage`.

### 3.1 Degree-of-freedom kinds

Every simulated quantity is one of three DoF kinds. Physics kinds differ in
the energies and constraints they attach to them, not in new DoF kinds.

| DoF kind | Coordinates | Used by |
|---|---|---|
| Articulation | reduced coordinates `q`, `v` of a joint tree | robots, ragdolls, vehicles, mechanisms |
| Free body | pose and twist of one rigid body (6 dof) | debris, props, piles |
| Particle | position and velocity (3 dof) | cloth vertices, FEM nodes, rods, MPM material points for liquids and granular material |

- A free body has a floating joint's coordinates and equations of motion,
  so it agrees with a one-link articulation. It has its own pool and its own
  kernels, a lane per body, so that piles of thousands of bodies are dense
  rows of a fixed size rather than trees of different sizes, each holding a
  workgroup.
- Grid fields, such as an MPM background grid or Eulerian velocity and
  pressure, are solver scratch rather than DoFs. They are rebuilt or advected
  by the solver that owns them.

### 3.2 Elements

Elements are terms that depend on DoFs and contribute energy, force, or
both. Each kind is one pool with fixed-size records:

- joint springs, actuators and damping (articulations);
- springs, and rods (particles): position-only cables of stretch segments
  and a bending term over each three consecutive vertices, without twist,
  with Cosserat rods later;
- cloth triangles (membrane) and hinge edges (bending);
- tetrahedra (volumetric FEM);
- body forces: gravity, drag and aerodynamics.

An element exposes its energy, its gradient and a positive semidefinite
Hessian block over its DoFs. That is 9x9 for a triangle and 12x12 for a tet;
nonconvex elastic energies project each block to PSD (eigenvalue clamp). A
solver uses whichever of these it needs: forces only for explicit steps, the
gradient and Hessian for implicit ones.

### 3.3 Material points

Constraints, contacts and attachments refer to DoFs through **material
points**, the one abstraction that lets every kind interact with every
other:

- a frame on an articulation link or a free body;
- a barycentric combination of up to four particles, which is a point on a
  segment, triangle or tet.

A material point's velocity Jacobian comes from its DoF kind: the link
Jacobian through the tree, the 6-dof rigid map, or the barycentric weights.
A constraint between any two points (robot hand on cloth, cloth pinned to a
pole, a tet surface touching the ground) is then one code path.

### 3.4 Worlds and pools

- Every pool row has a world index and an active flag. A world can hold any
  mix of kinds.
- Model parameters may carry a world axis (masses, friction, gains,
  gravity), for domain randomization without re-cooking.
- A training batch instantiates one cooked world template many times. A
  heterogeneous batch is allowed, at the cost of the static fast path for the
  templates it mixes.
- In C++ the physics System gives each entity its pool rows from the
  pool's free list (section 11). A spawn writes the cooked object into free
  rows through `TensorStorage` item assignment, so only the dirty byte
  ranges upload. A full pool doubles with a device copy. Pools compact
  rarely, at an epoch the System chooses; entities keep their objects,
  and row references into a compacted pool are rewritten (`design.md`,
  "Pools of free bodies and shapes").

## 4. The substep

A substep runs these stages. Each stage is a set of kernels, one per kind
present in the scene (section 9).

1. **Predict.** Each DoF kind computes its free motion and the terms a solver
   needs:
   - for articulations, kinematics, the mass matrix by CRBA with armature and
     implicit damping, and the bias force by RNEA with the floating-joint
     correction, giving `v*`;
   - for free bodies, gyroscopic terms and `v*`;
   - for particles, the inertial target `x + h v + h^2 g`.
2. **Collision** (section 5): narrowphase by shape-pair kind over the
   candidate pairs of the step's broadphase, which is built once per step,
   and contact points as constraint rows.
3. **Constraints** (section 6): every row source (contacts, joints, loop
   closures, limits, attachments) writes rows in one format.
4. **Islands.** Connected components over the interaction graph, by label
   propagation with `atomic_min`, then sorted by island so each island's DoFs
   and rows are contiguous. Islands are bucketed by size class and solver
   family (section 7).
5. **Solve**, per island, by its solver family (section 7). Solver families
   with different rates run their own sub-substeps (section 8).
6. **Integrate.** Each DoF kind advances its positions: tree integration with
   frame re-expression and quaternion renormalization, rigid pose updates, or
   particle positions. Solvers that work in positions (block descent, MPM)
   derive velocities here.

Static fast path: a world template whose structure is known at cook time
(a robot on terrain) gets stages specialized on that structure. Its
collision pairs come from a cooked pair list with no broadphase, its island
is the template, and its dense solve has constant sizes. The general
kernels handle what remains, such as objects spawned into a training world.
In a scene with pools, each articulation is one island member whose links
carry pool shapes; while no pool shape touches it, its island has no
contacts and its row's own solve runs it. The engine world's articulations
are rows of cap classes (16, 32 and 64 links and dofs) whose topology is
data, so robots of any template come and go without a recook; a training
batch is one template, whose counts fold to constants (`design.md`,
"Batched physics on VernonDSL").

## 5. Collision

- **Shapes.** Sphere, capsule, box, cylinder, convex hull, triangle mesh,
  heightfield, SDF, particle (sphere of a radius), and the cloth triangles
  and tet surfaces of deformable meshes. Meshes, hulls and SDFs are cooked
  on the CPU (convex decomposition, BVH, SDF grid) and uploaded once.
- **Broadphase.** Nothing is maintained incrementally. Every step builds
  its structures from the pools' active rows, so a spawn or despawn changes
  only pool rows and the active mask, and appears in the next build. No
  tree insert, remove or rebalance exists, on the host or on the device.
  Each world takes one of these tiers by its count of dynamic shapes:
  - **Cooked pairs.** Pairs known at cook time (an articulation's
    self-collision list, a template's fixed objects against its robot) are
    tested directly, with no broadphase.
  - **All pairs within the world** for a world of up to 128 dynamic shapes,
    which is every training world. The dynamic shapes are sorted by world,
    and each shape's lane tests the later shapes of its world; that needs no
    tree and no atomics. Newton puts the same switch at about 100 shapes per
    world.
  - **LBVH** (Karras 2012) for a larger world, such as the editor or a
    debris pile:
    - Built once per step over the world's active dynamic shapes.
    - Each bound is grown by the shape's motion over the step, so all
      substeps reuse one build.
    - Shapes are ordered by world, then Morton code, then their order in
      the world sort, so worlds never pair and the build is deterministic.
    - A build is three radix sorts, a linear pass and a fixed number of
      bottom-up refit sweeps, the cost that makes rebuilding cheaper on a
      GPU than maintaining a tree.
  - **Static geometry** (terrain, level meshes) uses a BVH cooked on the CPU
    with the surface area heuristic. Its quality is better than an LBVH's
    and it is rebuilt only when the static shapes change; dynamic shapes
    query it.
  - **Particles** use MPM's sparse block grid (7.3), built by sorting
    block and cell keys. Liquids, granular material and cloth
    self-collision share it.
  - Collision groups and masks filter pairs in every tier.
- **Narrowphase.**
  - Candidate pairs are sorted by shape-pair kind, so neighboring lanes run
    the same branch of one kernel; a kernel per kind would need a count and
    a launch per kind for the few pairs of each in a training world.
  - Sphere and capsule pairs use closed forms. Other convex pairs use GJK
    with EPA, then clip the supporting faces, as `geometry::contacts` does
    (`specs/geometry/design.md`). Planes use a closed form. Mesh and
    heightfield triangles are leaves of the static BVH, so each one pairs
    like a convex shape. Their edges carry cooked active bits, and touching
    triangles of one surface merge into one manifold per normal. An SDF
    pair samples: the field's surface points against the other shape, and
    the other's points against the field, reduced to four points per normal
    bin, each point with its own normal.
  - Contacts within the speculative margin, the distance a 10 m/s approach
    covers in a step, are kept, as in `design.md`.
- **Hydroelastic contact.** Pairs that opt in get contact patches instead of
  points (Elandt et al. 2019; Masterjohn et al. 2022, both Drake):
  - Each body has a pressure field over a thin compliant layer, linear in
    its SDF's depth.
  - The surface where the two pressures balance is cut by marching
    tetrahedra from the finer field's stored brick cells.
  - Its pieces, each a linearized point with area-weighted stiffness, sum
    into the pair's 24 slots by normal bin, solved by SAP like any other
    contact (`design.md`, hydroelastic contacts).

  Distributed patches give stable flat-on-flat contact and real torsional
  friction. Drake runs this with SAP, and Newton 1.0 uses it on GPUs for
  connector insertion and in-hand manipulation, where point contacts
  transfer poorly to hardware. It needs SDFs cooked from the CAD mesh and
  watertight volumetric shapes, and costs a surface extraction per touching
  pair, so it is per pair rather than a default.
- **Output.** Each candidate pair owns one manifold's slots (up to four
  points), and the i-th SDF pair in kind order owns 24 more, so contacts
  are in a fixed order with no atomics and no sort, and the order is the
  same on every run and backend. The pair buffer's capacity and the SDF
  pairs' capacity bound the slots, so their overflow counts are the only
  ones: the host reads them asynchronously and grows the buffers for later
  steps.
- **Fast motion and penetration.** Rigid bodies rely on speculative
  contacts. Cloth, shells and rods use Offset Geometric Contact (section
  7.2), which guarantees no penetration without CCD.

## 6. Constraints

### 6.1 Rows

Every constraint is a group of rows between at most two material points.
Each row has:

- a Jacobian per endpoint, in the DoF kind's local form (link Jacobian,
  rigid 6-vector, or barycentric weights);
- a type: equality, one-sided, interval (`frictionloss`), or a friction cone
  (elliptic, with rolling and torsional rows);
- regularization `R` (near-rigid or compliant) and a target velocity
  (restitution, drift correction), with the same rules as `design.md`.

Row sources: contacts, joint limits, `frictionloss`, loop closures (6.2),
welds and distance constraints, attachments between kinds, and later
tendons and motors. A solver sees only rows, so adding a row source does not
touch any solver.

### 6.2 Closed kinematic loops

A closed loop is a constraint added to a tree. A cyclic joint graph is cut
into a spanning tree, and each cut joint becomes an equality row group
between its two link frames. The group has `6 - k` rows for a joint with
`k` dof, and its Jacobian is `J_a(q) - J_b(q)` through the tree. Both
endpoints are in the same articulation, so the island and the dense solve
are unchanged. The Hessian is already dense over the tree, so a loop adds
rows but no fill-in.

Calling it "just a constraint" is mostly right. Four things need care, and
the design handles each one:

1. **Drift.** The solve enforces closure at the velocity level, so position
   error accumulates. Each loop row's target velocity is `-C(q) / tau`, with
   `tau` a few substeps, as for near-rigid contact in `design.md`. This uses
   no extra projection pass.
2. **Redundancy.** Many loops over-constrain. A planar four-bar modeled in 3D
   has 5 closure rows and only 2 independent ones, so `J` loses rank. Hard
   constraint solvers then need SVD or row elimination. SAP's regularization
   `R > 0` keeps the cost strictly convex, so the solve is well posed and
   redundant rows share the load. This is the main reason loops fit SAP
   cleanly.
3. **Assembly.** URDF poses and randomized resets do not satisfy closure. A
   damped Gauss-Newton projection onto `C(q) = 0` runs at cook time, and in
   the reset kernel after randomization, before the first step.
4. **Description.** URDF cannot express loops. The `KinematicGraph` gets a
   loop-joint edge that is excluded from the spanning tree. It is filled from
   MJCF `equality connect/weld`, SDF, or a Vernon prefab field.

Actuators driving a joint inside a loop, as in parallel legs, four-bar knees
and delta robots, need the near-rigid `R` so that stiff closure does not
soften the drive. Disney's Kamino solves loops natively in maximal
coordinates instead. Section 15 explains why loops stay rows here, and
Kamino serves as the reference for validating loop mechanisms.

Joints between free bodies use the same row groups, so chains and ragdolls
of free bodies are loops with no special case.

## 7. Solver families

An island's solver family is chosen by its contents. All families read the
same rows and elements. Section 15 records the other methods evaluated for
each family and why they were not chosen.

### 7.1 Newton-SAP (rigid, articulated, small deformables)

This family takes articulations, free bodies, closed loops, and small
volumetric deformables coupled to them. Each substep minimizes the
incremental potential `1/2 |v - v*|^2_A + h^2 Psi(x(v)) + l_R(J v)`. This is
SAP (Castro et al., TRO 2022) extended with element energies, the
formulation Drake uses for rigid-deformable contact (Han, Masterjohn,
Castro, RA-L 2023). Newton with the exact line search keeps the robustness
of `design.md`.

A convex primal problem is also where the strongest GPU robot solvers
landed. MuJoCo Warp solves the same kind of regularized convex problem
(Todorov 2014) by Newton with dense per-tree Cholesky, and Toyota Research
Institute's SAP Warp ports SAP itself to GPUs. Convexity gives a unique
solution and global convergence, which complementarity (NCP) solvers do not
(section 15).

Its linear solve depends on the island's size:

- **Dense.** Islands with at most 64 dof use Cholesky of the dense Hessian.
  Size classes are 6, 12, 18, 48 and 64. Each kernel variant is specialized
  on its class size and pads with identity rows, so padding wastes at most
  half.
  - Up to 18 dof, one invocation solves one island. That covers a free body,
    a stack of three and a quadruped (LittleDog is 18). An 18x18 packed
    factor is 171 floats, too many for registers, so it lives in the
    invocation's slice of a device scratch buffer, which the caches hold.
    The island's vectors stay private; at 24 dof NVIDIA's compiler spills
    them to 24 KB of local memory per lane, and with another kernel's local
    memory in the same submission the Vulkan device is lost.
  - From 19 to 64 dof, one workgroup solves one island, with the packed
    factor in workgroup storage. That covers a humanoid with hands (the G1
    with hands is 49 dof), and a robot holding or pushing a few bodies. A
    64-dof packed factor is 2080 floats (8.3 KB), within the 16 KB of
    workgroup storage every Vulkan device guarantees.
  - 64 is the cutoff MuJoCo Warp measured for its dense tile Cholesky per
    kinematic block; above it, its single 108-dof tree gains nothing from
    the dense path.
- **Matrix-free.** Larger islands use preconditioned conjugate gradients
  with Hessian-vector products assembled per element and per row. The
  preconditioner is per block: each articulation's mass matrix plus the
  `J^T G J` of its own rows and its links' contacts, factored densely as
  `L D L^T`, and a 3x3 or 6x6 block per particle or free body. MuJoCo
  Warp's equivalent block preconditioner cut its cloth CG iterations by a
  third to a half.
- **Promoted soft solids** (section 7.4) always take the matrix-free path,
  their tets adding their Hessian-vector products to the CG product and a
  3x3 block per vertex to its particle's preconditioner block. Han et al.
  2023 instead eliminate the deformable's interior by a Schur complement,
  so contact couples only the DoFs it touches. That needs a sparse
  factorization per step, which the matrix-free path avoids at the 3000
  dof of a promoted solid.

### 7.2 Block descent (cloth, rods, large soft bodies)

Cloth, shells, rods and large soft bodies use Vertex Block Descent (Chen et
al., SIGGRAPH 2024). It does Gauss-Seidel sweeps over a vertex coloring
cooked on the CPU, each vertex minimizing the incremental potential locally
with its 3x3 Hessian. Like Newton-SAP it minimizes the incremental
potential, so the two agree as resolution and iterations grow. It needs no
global linear solve, so the cost per sweep is linear and fully parallel
within a color. It is what Newton 1.0 ships for cables, cloth and rubber
parts in robot manipulation.

A rigid body touching cloth joins the sweeps for the deformable step: a free
body as a 6-dof block, an articulation tree as one block over its dofs, its
inertia and motion columns from the rigid step that closed the interval
(section 7.4). Outside the deformable step it stays in Newton-SAP.

VBD's documented weakness is global convergence: a sweep moves information
one color, so stiff, high-resolution meshes and high stiffness ratios
converge slowly. Three remedies are part of the family:

- Chebyshev acceleration of the sweeps, from the VBD paper.
- AVBD's progressive stiffness ramp, for stiff elements and hard
  attachments.
- Periodic Anderson acceleration (Yang, Navkar, Deng, HPG 2026): one small
  least-squares mix of the last two iterates every 16 sweeps, at under 5%
  overhead, which corrects the mesh-wide error modes the sweeps miss. Its
  authors advise disabling it in contact-dominated scenes, so it is on per
  island when contact rows are few.

For stiff volumetric solids, JGS2 (Lan et al., SIGGRAPH 2025) is the
candidate replacement behind the same element interface. It converges
near second order: 38 iterations where VBD needs 2264 on their Armadillo
test, and VBD fails at 20 times the stiffness where JGS2 needs 64. It costs
a precomputation per mesh (1 minute at 394k elements, 52 minutes at 6M),
which cooking absorbs but meshes created at run time cannot. Phase 3
decides between it and accelerated VBD on the grasp scenarios.

Contact for codimensional objects (cloth, shells, rods) in this family is
Offset Geometric Contact (Chen et al., SIGGRAPH 2025), by the same authors
as VBD and designed for it:

- Each face is offset along its normal into a volumetric contact shape, so
  normal forces stay orthogonal to the face. That allows a contact radius
  large enough to keep the contact energy soft, unlike IPC's shrinking
  radius.
- Penetration is ruled out by a conservative displacement bound per vertex,
  computed from its distances to nearby faces and edges, and each sweep
  truncates the vertex's step to it. That replaces IPC's continuous
  collision detection and global line search, so every operation stays
  local and parallel. The paper reports its cloth benchmarks more than two
  orders of magnitude faster than GPU IPC, with a near-constant cost per
  step.
- The per-vertex bound is what makes it local, so it works only in a
  vertex-local solver. A global Newton step cannot truncate single vertices.
  This is why cloth stays in this family rather than being promoted to
  Newton-SAP (section 7.4).
- A fast vertex with few contacts moves at most part of its distance to its
  nearest neighbor per iteration, so fast free-falling cloth needs more
  iterations or substeps; the paper names this as its main limitation.

Neighbor queries for the bounds use the particle hash grid and the
triangle BVH of section 5.

### 7.3 Continuum (fluids and granular)

MLS-MPM (Hu et al., SIGGRAPH 2018) simulates liquids, sand, snow, mud and
very soft solids with one particle-grid method and per-material constitutive
models. It handles large deformation and topology change without remeshing,
and it is proven on GPUs (Taichi, Genesis, Newton).

**Which solver owns an object.** Both families can model an elastic or
mildly plastic solid, so ownership follows the object's topology, not its
material:

- An object whose topology stays (cloth, rods, a solid that keeps its shape,
  a panel that dents and stays dented) is a mesh deformable (7.2, 7.4). A
  mesh keeps a sharp surface, a penetration guarantee and a cost that
  follows its vertices.
- Material that flows, splits or mixes (liquid, sand, snow, mud, clay) is
  MPM. Its elastoplastic models yield until the material flows.
- MPM's elastic model serves an elastic body that must mix with other MPM
  material (a soft ball buried in sand), since materials on one grid couple
  through it, and checks MPM against the tet solids.

**Sparse block grid.** The grid follows the material rather than a cooked
box, so material can leave any region and memory follows what is filled:

- Nodes come in blocks of 4 x 4 x 4 (Gao et al. 2018; Claymore and Taichi
  use the same). Each substep the particles are radix sorted by block and
  then by the cell of their B-spline base node, the occupied blocks and their
  forward neighbors are activated by a sort and a compaction, and each block
  gets a table of its neighbors. Nothing is maintained between substeps.
- A node gathers its mass and momentum from the particles of the 27 cells
  whose kernels reach it, in sorted order. Every sum has a fixed order with
  no atomics, so the step is deterministic and the same on every backend.
  Sorting the particles alone costs a 27th of sorting their node
  contributions, which a segmented reduction would need.
- The grid's capacity in blocks is a tier, as the rigid world's are: a
  substep that activates more blocks counts the overflow, and the host moves
  to a larger tier.
- The same sorted cells serve as the particle neighbor grid of section 5.

**Contact and coupling to rigid bodies** use the convex formulation of Yu,
Du, Zong, Castro, Jiang and Han (IROS 2025, in Drake), rather than impulses
at grid nodes:

- MPM advances explicitly at its own substep, the fewest within the step
  that respect its materials' wave speed (CFL), while the rigid bodies'
  motion over the step is given.
- Each substep, a particle inside or within a margin of a collider or the
  ground is a contact point, a SAP friction cone (7.1) on the particle's
  velocity, which the grid-to-particle transfer gives from the nodes'. The
  nodes' velocities minimize `1/2 |v - v*|^2_M` plus the cones' costs, a
  strictly convex problem since the lumped `M` is diagonal. Newton with
  preconditioned conjugate gradients directions and an exact line search
  solves it, globally convergent, to the paper's loose relative tolerance:
  frictional cones on points that share nodes defeat even exact Newton
  directions (design.md, Continuum).
- The responding bodies are unknowns of the same convex problem: a free
  body's twist and an articulation's joint velocities, through the rigid
  step's mass matrix and link Jacobians, so a robot's whole tree yields to
  the sand within the substep. Each takes its summed change and the
  displacement it moved by at the step's end.
- Two-way coupling with a unique solution, where impulse coupling jitters
  with light bodies on heavy material. Genesis is retiring its impulse
  coupler for SAP and IPC couplers for the same reason.

The ground is one more collider of the same contact problem, so every
boundary takes the same friction cone.

**Granular material moves to Mixed MPM.** Explicit MPM's substep is limited
by the material's wave speed, so stiff sand under a robot's foot costs 6 to
11 substeps per 4 ms, each a convex contact solve. The explicit engine runs
24 to 80 times slower than real time, and its forces change with the
substep (design.md, Continuum). Mixed MPM (Daviet and Bertails-Descoubes
2016; Daviet et al., ACM TOG 2026; Newton's `SolverImplicitMPM`) takes its
place for sand, snow and clay:

- One implicit step per coupling interval, stable at any stiffness. The
  Drucker-Prager rheology and the contacts form one discrete Coulomb
  friction problem: a 6D cone (pressure and 5 deviatoric stresses) per
  stress node, plus the colliders' cones.
- The solve's cost follows active grid nodes, not particles.
- The step keeps what the explicit engine built: the sparse block grid, the
  materials, the collider tables, bodies and articulations as unknowns of
  the solve, the C++ `ContinuumStep` and `PhysicsSystem` plumbing, and the
  particle rendering. Newton couples its MPM to the rigid solver lagged by
  one step; solving the bodies inside the problem avoids that lag.
- The risk is convergence, not stability. An unconverged solve makes sand
  too soft, so its iteration count is set by measured convergence, never
  by speed (design.md, Continuum, Mixed MPM).

Explicit MLS-MPM stays for liquids and elastic continua until Mixed MPM
covers them, then is removed.

### 7.4 Coupling between families

Inside an island, one family owns every DoF, so coupling there is
monolithic. Two kinds of cross-family coupling remain:

- **Promotion.** An island is solved monolithically by Newton-SAP when:
  - it holds only rigid kinds (articulations and free bodies), which is
    always;
  - or its deformable part is volumetric (tets) with at most 3000 dof
    (about 1000 vertices). That covers a grasped or squeezed soft object.
    This is the strong-coupling case, where a light contact force decides
    whether the grasp holds, and it stays small enough for the matrix-free
    path.

  A promoted solid's vertices become particle bodies of the pools, and its
  tets are elements over their body rows. Spheres on its surface vertices
  are its colliders. Solids touch neither each other nor themselves, so
  self-contact stays with block descent. The tets join their particles
  into one island, which always takes the matrix-free class. Their Hessian
  is Gauss-Newton, the PSD part of the Stable Neo-Hookean Hessian, so
  Newton needs no eigenvalue clamp per tet.

  Larger volumetric deformables, such as a big soft mat, use staggered
  exchange; their coupling is weak relative to their own inertia. Cloth,
  shells and rods always stay in block descent with Offset Geometric
  Contact, since its penetration guarantee needs a vertex-local solver, and
  couple to robots by staggered exchange. A robot is heavy and driven, so
  the cloth's reaction on it is small and a staggered exchange stays
  stable. Newton 1.0 couples VBD to MuJoCo Warp the same way. MPM couples
  through its convex contact problem (section 7.3).
- **Staggered exchange.** Otherwise, solvers exchange data through material
  points, once per coupling step:
  1. Newton-SAP predicts rigid motion.
  2. The deformable solver treats the rigid points as moving
     boundaries with effective masses, and accumulates the impulses it
     applies to them. A free body responds to them within the
     deformable step, substep by substep, and ends at the pose and
     velocity its response took it to.
  3. Newton-SAP applies a link's impulses from block descent as known
     forces over the next step, since its joints share them. MPM's solve
     takes the link's tree as unknowns instead (7.3), so the tree ends the
     step at the velocities and configuration the sand allowed.

  One coupling layer runs this exchange for both deformable families,
  mesh deformables and the continuum. They share the collider tables, the
  body rows and the response, and each collider takes its shape material's
  friction.

  Staggered exchange is first order and can jitter when a light body
  touches heavy material. Promotion is the cure where it applies.
  Otherwise the exchange runs once per substep. It runs twice when the
  rigid body's mass is less than a tenth of the deformable mass it touches,
  which is the case that jitters.
- **Mesh deformables and MPM** couple once per continuum step, which is
  then the deformables' interval too. The continuum steps first, then the
  deformables (built; design.md "Deformables meeting continua"):
  1. Each deformable's surface opens over the step. A face moves from its
     vertices' positions to where gravity and their velocities carry them
     at the step's end, and its surface tree's boxes cover that sweep.
  2. MPM's points meet the faces as speculative contacts. A contact's
     boundary velocity is the barycentric blend of its face's vertex
     velocities. The touched vertices are unknowns of the Mixed solve, at
     the effective mass of a push held over the coming step, so momentum
     books exactly across the exchange.
  3. A touched vertex takes its share of the response as an acceleration
     held over the deformable step's substeps. Block descent then balances
     the contact against the elastic forces every substep, so a stiff
     cloth comes to rest on sand instead of resolving a kink in one
     substep.

  Unifying the representations instead (cloth as MPM particles with mesh
  forces, Jiang et al. 2017; one IPC contact for every solid) would give up
  either the mesh's penetration guarantee or MPM's flow, and Genesis couples
  its separate solvers pairwise the same way.

## 8. Time stepping

- Fixed `h` per step and a static substep count, both specialized at cook
  time.
- Each family can run a multiple of the base substep, for example MPM at
  four times the rigid rate for CFL. Families couple at their common
  substep boundaries.
- Adaptive stepping is out of scope: it would make the schedule data
  dependent.

## 9. Extending: physics kinds

A **physics kind** is a package of kernels and cook-time code. Adding one
means supplying some of these, and touching nothing in the core:

| Piece | Supplies |
|---|---|
| DoF kind | storage layout, predict, integrate, material-point Jacobian (rarely new; section 3.1) |
| Element kind | record layout, energy, gradient and PSD Hessian block |
| Shape kind | bounds, cooking, narrowphase kernels against the existing shape kinds |
| Row source | row generator kernel in the format of section 6.1 |
| Solver family | island solve over rows and elements, coupling hooks of section 7.4 |
| Cooker | turning prefab or asset data into Model records |

The step is composed at cook time from the kinds a scene uses. Each stage
runs one kernel per present kind over that kind's pool, and the scene's
composition cooks into one `vd.Module`, so fusion stays compile time. No
runtime polymorphism is needed on the device.

How the planned physics map onto this:

- **Cloth.** Particles, triangle and hinge elements, triangle shapes, block
  descent with Offset Geometric Contact, and staggered coupling to robots.
- **Elastic solids.** Particles, tet elements (stable Neo-Hookean), a
  surface shape, and Newton-SAP when grasped, otherwise accelerated VBD or
  JGS2.
- **Liquids and granular material.** Particles, the MPM family with its
  convex rigid coupling, and the particle hash grid.
- **Rods and cables.** Particles, rod elements, and block descent.
- **Vehicles.** An articulation of rigid hubs on suspension joints, with
  steering, engine and drivetrain row sources. Each tire is a soft body: a
  tet or shell carcass with an inflation pressure element on its inner
  surface, its inner ring attached to its hub, gripping through contact
  friction over the deformed patch with a slip-speed dependence on the
  rubber. Body panels and bushings are tet or shell elements attached to the
  chassis, optionally plastic: an element's rest shape yields toward its
  current shape past a yield strain, so a crash leaves dents. Elements do
  not break.
- **Tendons, motors.** New row sources and elements on articulations.

## 10. Precision, determinism and derivatives

- **Precision.** The scalar type is a type-valued specialization (VernonDSL
  contract §6.6). `f32` runs everywhere; `f64` runs on CPU and CUDA for
  validation and offline work, since the SPIR-V backends reject `f64`.
  Solver tolerances are relative, tuned for `f32`.
- **Determinism.** Sorted contact and island orders, gathers through cooked
  adjacency instead of float atomics, and fixed iteration orders. The
  float-atomic paths of section 12 are optional and marked
  nondeterministic.
- **Derivatives.** Out of scope, but kept possible. Kernels are pure
  functions of their inputs, solves have fixed iteration caps, and SAP's
  convexity allows implicit differentiation later.

## 11. Integration and migration

- **Kernels.** The kernels, the step Module and the cookers are Python
  VernonDSL code in `frontend/python/engine/physics`, beside the other engine
  kernels. They run there in Python mode and cook from there into the
  Programs C++ loads.
- **The physics System.** In C++, physics is a `Fixed` world System
  (`PhysicsSystem`): entities and their components (`Collider`,
  `BodyInertia`, `Joint`, `RigidMotion`, ...) are the source of truth, and
  there is no separate physics world. Each step the System packs the
  components that changed into the device storages, launches the step
  Program, and writes the results back into the motion components. The
  rows a pool gives an entity are the System's own state, derived from the
  entities; spawn and despawn are entities gaining or losing components.
  The DSL side holds only what runs on the device: collider and collision
  code and the step. C++ never calls DSL code once per object. The Python
  pools in `engine/physics` duplicate the System's packing for Python-mode
  tests and training.
- **Deformables in the engine.** A prefab's deformable entry is derived at
  cook time into its particles, elements, surface and render embeddings
  (`deformable_derivation.h`); an entity with a `Deformable` component
  names the derivation, and spawning it places those rows into the pools
  of a capacity tier (`deformable_tiers.py`, `deformable_pools.h`), whose
  substep, spawn, clear and reactions Programs serve every world and
  deformable alike. The deformables step at their own rate, once per coupling interval of
  several rigid steps, and on their own device. When an interval opens,
  the System writes the colliders near the particles into the collider
  tables, nearest first within the capacity, and the nearest plane as
  their ground (`deformable_colliders.h`), so any entity's collider meets
  any deformable. After the rigid step that closes the interval, it runs
  the asset's substeps, with the colliders' poses at the interval's start
  and end, with the bodies touching it as blocks of its sweeps: a free body
  takes its pose and velocity, and an articulation the change of velocity
  and displacement its block took. The positions land in `DeformableState`, which `DeformablePoses`
  hands to the entity's `DeformedMesh` record, whose vertex shader carries
  the render mesh by the particles.
- **Layering.** Dependencies point down, and generated code never depends
  on the target that consumes it:

  ```text
  VernonDSL runtime and language
  vernon_geometry (C++)       quickhull, contacts; no physics
  physics DSL library         Program assets
  vernon_physics, engine      physics System, scheduling, editor
  ```

  The library meets C++ in two ways. Data in is the default: C++ computes
  an input and passes it to a Program, so the library
  calls nothing in Vernon. An extern down is allowed only into a lower
  target such as `vernon_geometry`, kept a separate CMake target so the
  graph has no cycle; in Python mode it binds through the engine's
  nanobind module. Nothing calls up into `vernon_physics` or the engine;
  where the library needs engine behavior, the engine passes data or a
  callback handle in. The build cooks the library before compiling
  `vernon_physics`.
- **Cooked geometry.** Hulls, meshes, heightmaps and SDFs are cook-time
  inputs. C++ computes them with its own algorithms (`geometry::ConvexHull`
  for hulls, so physics sees the facets the rest of the engine uses) and
  fills the tables the kernels read. C++ keeps its own rows for those
  tables, the pools and the articulation rows, mirroring the DSL storages.
  It allocates each storage a tier's step names at the tier's capacities
  and binds it by name, so the storage list is the Program's alone; a
  storage of another type or extent fails at load.
- **Training.** A vectorized environment in `frontend/python/legged_lab`
  replaces Isaac Lab's PhysX scene. On CUDA it shares storages with torch
  without a copy.
- **Kinematics shared with animation.** Forward kinematics, Jacobians and
  the joint conventions are `@vd.func` libraries that the physics kernels
  and IK both import. IK has two entry points over them: a batched Program
  that solves a frame's queued requests in one dispatch before skinning,
  and a single solve for editor tools and gameplay queries, cooked for the
  CPU backend or written as Host code. Neither reads back from the GPU
  synchronously.
- **Editor and gameplay.** The editor world steps through the same kernels
  as training, cooked per capacity tier: its pools' bodies, shapes, pairs
  and SDF pairs, its worlds, and its articulation rows' classes. The physics
  System takes the smallest tier that holds the worlds and moves between tiers as
  it grows or shrinks. Where it runs is the compute backend's choice, CPU
  or GPU, like any VernonDSL Program; the physics code does not change
  with it. The physics System turns spawns,
  despawns and component edits into dirty-range writes; poses come back
  through asynchronous readbacks into the motion components. Sleeping is an
  island-level active mask.
- **Outputs and sensors.** Each step writes, per world, as device storages
  that observations read without a copy:
  - link and body poses and velocities, and joint positions, velocities and
    applied torques;
  - contact forces summed per body (foot contact sensors), from the solved
    contact impulses;
  - IMU readings (linear acceleration and angular velocity) at link frames;
  - height scans: rays cast down against every shape of the world, static
    and dynamic, but the robot's own (design.md "Sensors");
  - scene queries: batched rays, shape casts and overlaps against every
    shape kind, a Program beside each step tier (design.md "Scene queries").
- **Transfer to hardware.** Policies and controllers trained here run on
  real robots, so each family is measured against hardware, not only
  against itself:
  - Material parameters are identified at the solver settings training
    uses. Block descent stops before convergence at real-time iteration
    counts, so a cloth's effective stiffness and damping depend on its
    substeps and iterations; parameters measured on fabric do not carry
    over unchanged.
  - Reference benchmarks compare with recorded hardware: a cloth drape and
    bending test on real fabric, a gripper squeezing a soft object against
    a force sensor, and a body dropped on cloth filmed against a scale.
  - Identification tools fit material, friction and inertial parameters to
    those recordings by minimizing the trajectory error.
  - Actuator models (torque and speed limits, gearbox friction, backlash),
    control and sensor latency, and sensor noise sit between the
    controller and the step, each with a randomization range.
  - Sensors read physical quantities, not the stepping's artifacts: a body
    resting on a deformable reports its velocity averaged over the step,
    since its velocity at a step's end carries the step's gravity.
- **The editor.** The editor's robots run their controllers in a `Fixed`
  System ordered before the physics System, at the physics' step of 1 ms.
  Its deformables step every 1/60 s, on the GPU when its graphics backend
  has them cooked. The world tests (`physics_system_test.cpp`) run every case on the CPU
  backend in `f64` and on GPUs in `f32`.

## 12. Requirements on VernonDSL

Each requirement gets its design in VernonDSL's specs before the phase that
needs it.

| Requirement | Needed by |
|---|---|
| Dynamically indexed local values lowered to private arrays, not select-and-rebuild | phase 1, all dense math |
| Compile-time loops over static sizes | phase 1 |
| Sub-tensor loads into local values (`m = a[e]`), and `zeros` and `eye` in kernels | phase 1 |
| Vulkan and D3D12 compute launches as cheap as CUDA's | phase 1, on those backends |
| `tan`, `asin`, `atan`, `ceil`, `round`, `trunc`, `sign`, `fma`, `rsqrt`, `isnan`, `isfinite`, `tanh`, with autodiff rules | phase 1 |
| Zero-copy torch sharing (DLPack) on CUDA | phase 1, training |
| Device prefix sum, compaction, radix sort and segmented reduction, as library kernels | phase 2: broadphase, contacts, islands |
| Launch grids sized by a device-written count (indirect dispatch from a kernel's output; today the host writes the group counts) | phase 2: no round trips with dynamic counts |
| Subgroup operations (shuffle, reduce, ballot) | phase 2, workgroup-per-island solves |
| Small-matrix library in DSL: 3x3 SVD and polar decomposition, symmetric eigensolve | phase 3, FEM and MPM |
| `f32` atomic add (optional; sorted reduction is the deterministic path) | phase 4, faster MPM |

Not required: sparse tensors, since dense per-island blocks, matrix-free
PCG and cooked element adjacency cover every phase here. Compare-and-swap
is also not required, since `atomic_min` label propagation builds islands.

Already sufficient: `.at[...].set` local updates, workgroup storage and
barriers, integer atomics, range uploads, Modules, lane-exclusive stores,
and type-valued specializations.

## 13. Phases

Each phase ships something usable and builds the core the next one needs.

1. **Core, articulated robots and free bodies.**
   - Prerequisite: the phase 1 rows of section 12, designed and implemented
     in VernonDSL first.
   - The data model, worlds and pools, and the static fast path.
   - Free bodies share the articulation kernels for a one-link tree on a
     floating joint. Those in a cooked world template (boxes to push,
     obstacles, props) get cooked pairs like the robot's links.
   - Primitive collision against the ground and heightmaps, with cooked
     pair lists.
   - All row sources of `design.md`, plus loop closures.
   - Dense Newton-SAP, the sensors of section 11, and the training
     integration.
   - Done when a LittleDog policy trains on it: 4096 worlds, a four-substep
     step under 2 ms on CUDA (RTX 4090), within 1.5 times that on Vulkan and
     D3D12. A closed-loop mechanism (four-bar, delta) must match an analytic
     solution.
2. **General rigid scenes.**
   - The all-pairs and LBVH broadphase tiers, islands with size classes,
     matrix-free PCG.
   - Convex hulls (GJK/EPA) and meshes, and run-time spawn and despawn,
     which need the broadphase because their pairs are not known at cook
     time.
   - Hydroelastic contact for manipulation pairs, with the SDFs its
     pressure fields and sampled SDF contacts come from.
   - Done when the world tests pass on the CPU and the GPUs and the editor
     steps through the engine.
3. **Deformables.** Particles, cloth, rod and tet elements, VBD with its
   accelerations and Offset Geometric Contact, promotion and staggered
   coupling, and promoted soft solids in Newton-SAP. Done when cloth drapes
   on a moving robot without penetrating it or itself, and a gripper
   squeezes a soft object. The cloth drape and grasp benchmarks against
   hardware (section 11) and the identification of cloth parameters at
   the training settings come with it.
4. **Continuum.** MPM with elastic, liquid, sand, snow and clay materials,
   the sparse block grid, the convex rigid coupling, then mesh deformables
   meeting MPM (7.4, built: cloth lies on sand in Python and the engine). The
   explicit engine and its C++ port exist; sand,
   snow and clay move to Mixed MPM (7.3) behind three gates:
   - plate sinkage within 20% of Terzaghi-Vesic, stable across iteration
     counts and grid spacings, where a finer grid must not sink more;
   - the iterations for 5% convergence, and the cost per step at that
     count, projected to real time on a robot-sized bed;
   - LittleDog standing and walking with its tree as unknowns of the
     solve, at 5 ms and 10 ms steps.

   Done when a legged robot walks on validated sand with two-way coupling
   in real time on the GPU, and cloth lies on sand. It completes the solver
   families before the vehicle demo builds on them.
5. **Vehicles.** Built on phase 3's contact and coupling.
   - Stiff solids for the metal panels: VBD's sweeps leave them soft at
     real-time iteration counts, so JGS2 is evaluated against Anderson- and
     Chebyshev-accelerated VBD here.
   - The vehicle articulation: rigid hubs on suspension joints with spring
     and damper rows, steering, and engine and drivetrain row sources.
   - Soft tires: a tet or shell carcass, an inflation pressure element, the
     inner ring attached to the hub, and slip-speed-dependent friction at
     the contact patch.
   - Deformable body panels and bushings attached to the chassis, and the
     optional plastic yield of their rest shapes.
   - Real time on the GPU in `f32`: a small mesh such as a tire runs all its
     color sweeps in one workgroup between barriers, and coarse simulation
     meshes drive finer render meshes, since per-color launches over 20
     substeps of 10 iterations alone take most of a 60 Hz frame.
   - Done when a car drives a track in real time on the GPU with visibly
     deforming tires, and a wall crash dents its panels with nothing
     passing through.
6. **Later**, each when a use needs it: an IPC mode
   for offline fidelity, Eulerian smoke, derivatives, breakable elements
   (an element that stops contributing past a force or strain threshold,
   and fracture that splits the mesh), and the section 15 candidates.

## 14. Tuned by measurement

The thresholds of section 7 are starting values. The size classes, the
64-dof dense limit and the 18-dof invocation limit are checked by the
phase 1 and 2 benchmarks. The 3000-dof promotion limit and the mass ratio
that doubles the exchange are checked by phase 3's grasp and drape
scenarios.

## 15. Methods evaluated

The survey behind section 7, as of 2026. **Adopted** methods are in
sections 5 and 7. **Candidates** sit behind an existing interface and are
decided by a phase's benchmark. **Not adopted** methods were weighed and
set aside, each with the condition that would bring it back.

### 15.1 Adopted

| Method | Role | Why |
|---|---|---|
| SAP (Castro et al. 2022), Newton with exact line search | rigid, articulated, loops, grasped soft bodies | convex, unique solution, few iterations; MuJoCo Warp and SAP Warp show the convex primal form scales on GPUs; the world engine already uses it |
| Dense per-island Cholesky up to 64 dof, then PCG with tree-order block preconditioner | SAP linear solve | MuJoCo Warp's measured dense cutoff and preconditioner; no sparse tensors |
| Hydroelastic contact (Elandt 2019, Masterjohn 2022) | opt-in manipulation pairs | patch contact transfers better to hardware for insertion and in-hand work; native to SAP |
| VBD (Chen et al. 2024) with Chebyshev, AVBD stiffness ramp, periodic Anderson acceleration | cloth, rods, large soft bodies | local, fully parallel, production use in Newton 1.0; the accelerations target its known slow global convergence |
| Offset Geometric Contact (Chen et al. 2025) | contact for cloth, shells, rods | no penetration without CCD, local and parallel; reported at 5.5 ms per step where GPU IPC takes 1893 ms |
| Explicit MLS-MPM (Hu et al. 2018) | liquids, soft continua; sand, snow and clay until Mixed MPM passes its gates | one method for many materials, proven on GPUs |
| Mixed MPM (Daviet and Bertails-Descoubes 2016; Daviet et al., ACM TOG 2026) | sand, snow, clay under robots | one implicit step per interval at any stiffness; cost follows grid nodes; validated against bearing theory and measured snow in Newton |
| Convex MPM-rigid coupling (Yu et al. 2025) | MPM to rigid | same convex form as SAP, so two-way coupling is stable with a unique solution |

### 15.2 Candidates

| Method | Strength | Cost | Decided by |
|---|---|---|---|
| JGS2 (Lan et al. 2025) | near second-order convergence, 40 to 137 times faster than VBD on stiff solids | per-mesh precomputation of minutes, so cooked meshes only | phase 3, stiff solids |
| MPM Lite (2026) | grid quadrature without particles; 15.9 times faster than classic implicit MPM; couples with VBD | compared only to particle-quadrature MPM, whose cost Mixed MPM already avoids; return-mapping plasticity; no robot validation | if Mixed MPM's solve stays too costly at converged settings |
| Heterogeneous Subspace Corrections (Guo et al., SIGGRAPH 2026) | Newton-CG for deformables mixed with stiff affine bodies, near direct-solver convergence | low-rank coupling approximation and block-sparse assembly | if PCG converges poorly on large mixed islands |
| ComFree-Sim (2026) | closed-form contact per pair, linear in contact count, 2 to 3 times MuJoCo Warp's throughput in dense contact | an impedance heuristic over a polyhedral cone, little validation beyond its paper | if dense-contact training is the bottleneck |

### 15.3 Not adopted

Broadphase alternatives to the tiers of section 5:

- **Incremental dynamic AABB tree** (Box2D, Bullet, PhysX on the CPU):
  insert, remove and rotate with fattened bounds. It is the best choice for
  one CPU world with few movers, and it is what makes spawning cheap there.
  But its updates are serial pointer edits, which a GPU cannot parallelize,
  and it moves the spawn cost into the step.
- **Refit between rebuilds**: refitting is cheaper than a sort, but the tree
  degrades as bodies move, and a spawn needs a rebuild anyway. Revisit as an
  optimization if the LBVH build shows up in large-world profiles.
- **Sweep and prune** (Newton's SAP mode, PhysX's GPU broadphase): one sort
  along one axis, degrading toward all pairs when shapes line up along it,
  as a pile spread across a floor does. The LBVH has no preferred axis.
- **Higher-quality GPU builds** (PLOC and its successors): better trees for
  ray tracing, at a higher build cost. Broadphase queries are short AABB
  overlaps that gain little from tree quality, and static geometry already
  gets an offline SAH tree.
- **A uniform grid for rigid shapes**: ideal for equal sizes, which
  particles have, but poor when a terrain tile and a pebble share a grid.

Solver and contact methods:

- **Kamino** (Tsounis et al., Disney Research 2026): maximal coordinates,
  with the hard-contact complementarity problem solved by proximal ADMM,
  and closed loops native rather than added as rows. It shows loops
  matter: it trains a biped with six nested loops in 4096 worlds.
  - It is not adopted because the complementarity problem is nonconvex,
    with no unique solution.
  - Its accurate backend is the slower one by its own documentation, and
    it is in beta.
  - Loop rows in SAP (section 6.2) reach the same mechanisms with SAP's
    convergence guarantees, at the price of slight, tunable compliance in
    the closure.
  - Its heterogeneous worlds are already part of section 3.4.
  - It serves as the reference for validating loop mechanisms. Revisit if
    loop compliance shows up in sim-to-real gaps.
- **AVBD for articulations**: fast piles (110k blocks at 3.5 ms per step).
  - Newton's implementation lacks armature, joint friction, effort limits
    and equality constraints.
  - An independent engine port reports scene-dependent tuning, chain
    artifacts that depend on solve order, and violation of Newton's third
    law.
  - Free bodies stay out of it as well: they couple to block descent by
    staggered exchange (section 7.2).
- **Projected Gauss-Seidel** (PhysX, Newton's Steel solver): cheap
  iterations but first-order convergence. MuJoCo replaced it with its
  Newton solver, which its documentation calls "better in every way".
- **The IPC family** (GIPC, StiffGIPC, AGIPC and YASPS at SIGGRAPH 2026,
  Genesis's IPC coupler): guaranteed intersection-free contact for every
  kind of object.
  - Its global CCD line search costs one to two orders of magnitude more
    than OGC, with uneven cost per step, which batched training cannot
    absorb.
  - Revisit as an offline fidelity mode.
  - YASPS's idea of deriving Hessian layout from declared element-to-vertex
    relations matches section 9's element interface.
- **XPBD**: its stiffness depends on the iteration count, and VBD
  supersedes it at similar cost.
- **SPH and position-based fluids**: MPM covers liquids for robotics
  (pouring, wading). Revisit for large splashing visual water.
- **Higher-order B-spline cloth** (Meng et al., SIGGRAPH 2026): better
  wrinkles, but built on direct factorization and IPC for garment quality,
  not batched real time.
- **Eulerian smoke**: visual only, with no robotics use yet.

Granular alternatives to Mixed MPM (surveyed in November 2026):

- **Reduced terrain models** (resistive force theory, Li et al. 2013 and
  Agarwal et al. 2021; Bekker-Wong height fields such as Chrono's SCM):
  microseconds per foot, and hardware-validated for legged robots
  (GM-Loco 2026; Choi et al., Science Robotics 2023). They are not the
  engine's sand: they hold no flowing material, and their coefficients
  come from a fuller model or hardware. Revisit as a training proxy
  calibrated against Mixed MPM if MPM in the loop is too slow for
  training.
- **SPH continuum** (Chrono CRM): validated against rover experiments, but
  explicit with steps near 0.25 ms, historically 30 to 200 times slower
  than real time.
- **GPU DEM** (Chrono DEM-Engine): the highest fidelity in principle, about
  10^4 times slower than real time; an offline reference only. VeloxSim's
  NDEM claims real-time DEM but is proprietary, with no public method or
  validation.
- **GranularGym**: real time with tens of thousands of particles, but
  rigid bodies couple one way and nothing is validated.
- **Learned simulators** (graph network simulators, TRACE): 10 to 700 times
  faster than MPM, but no more faithful than the data they are trained on.