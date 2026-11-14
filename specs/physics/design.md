# Physics engine design

## Kinematic graph holds poses as data

`KinematicGraph` stores each joint's rest pose in its parent's frame (the parent bone's joint frame, or the base
bone 0) and each bone's origin in its joint frame, as plain `RigidTransform<f64, 3>` and vectors. It holds no scene
objects. `localPoses(q)` returns joint j's pose in its parent's frame as `rest[j] * motion_j(q)`: the joint first
moves to its rest placement, then moves along its own axis. Writing these poses back is the caller's job:
`poseLinks` writes them to the links' `ParentFromLocal`, and the animation skeleton to its joints. The graph therefore
doesn't depend on which object model the joints live in.

The graph is purely kinematic, so the physics skeleton and the animation skeleton can share it. Mass and inertia are
physics data: `BodyInertia` is the body component a link carries, with its rotational inertia about the center of
mass along the link's axes and `center`, the center of mass, in the link's frame. A link's frame is its joint's frame,
as in URDF, so the center of mass sits off the bone origin. The physics `Skeleton` is plain data pairing the graph with
one `BodyInertia` per bone; the multibody model reads the topology, joint degrees of freedom, state offsets and limits
from the graph and the inertias from the skeleton. `Robot::mass()`, `inertia()` and `centerOfMass()` combine those
inertias with the links' world poses, since callers want them in world space and the graph doesn't know where the
robot stands.

`restConfiguration()` is the zero configuration, except that spherical and floating joints get the identity
quaternion. An all-zero vector holds no rotation for those joints, so anything that starts a multibody or robot
from scratch takes its configuration from here.

## Physics on the world

Bodies, colliders and contacts live in the world store; the object-based simulator, its rigid bodies, particles and
collider components are gone. A rigid body or particle is an entity with `BodyInertia` and `RigidMotion` or
`PointMotion`; it sits in world space so its pose is its `ParentFromLocal`. A rigid body turns about its center of
mass, so its solver position is the center of mass and its entity origin follows at `-R * center` from it. A
`Collider` is its own entity, a spatial descendant of the body it moves with, so one link can carry several colliders
next to its meshes; a collider with no body above it is static. The physics System finds their contacts and steps
them ("The world's step" below).

A collider's shapes are local shapes, each with a pose in the collider's frame: sphere, box, capsule, cylinder,
convex hull, plane, triangle mesh and heightmap (`ColliderShape`). Plane, triangle mesh and heightmap are concave or
unbounded, so they bear no density and may not sit on a body: the physics System and `fillInertia` report them there.
URDF cylinders stay cylinders, and a URDF mesh collision becomes convex pieces (specs/robotics, "Mesh collisions
become convex pieces"). The collider artifact is version 2, which tags all eight shape kinds.

The kinds are traits (`physics_traits.h`). `Body` is any entity with a `RigidMotion`, `PointMotion` or `Articulation`
and accepts every one, so an entity with two of them is still visited and fails as `FreeBody` (a rigid body or
particle) or `ArticulationRoot`, whose `accepts` hold every check the step makes before it solves. A trait that
rejected it would hide a mistake the step must report; `PlacedCollider` likewise accepts a collider placed by a
non-rigid transform and reports it from `worldFromCollider`. Rigid bodies and particles are one trait because every
check is shared but one: a rigid body's rotational inertia must be positive definite, since the step inverts it. `colliderBody` walks with `Body::Access::hasAny` rather than `Body::cast`, which builds a rejection
message at every ancestor of every collider each step.

The step solves with SAP, the convex formulation of compliant contact of Castro, Permenter and Han, "An
Unconstrained Convex Formulation of Compliant Contact" (IEEE TRO 2022), as Drake does. It replaced a port of Macklin et
al., "Non-Smooth Newton Methods for Deformable Multi-Body Dynamics" (TOG 2019), whose Fischer-Burmeister rows scaled
the contact forces apart from the momentum balance, whose fixed 0.25 step and update-size test stopped short of a
solution, and which had no joint limits: an articulated robot under load never came to rest, and LittleDog kept
hopping after a gait's impacts. SAP's step is the unique minimum of a strictly convex cost, so Newton with an exact line
search always converges, and its constraints are the regularized ones MuJoCo also uses, which is what sim-to-real
transfer is tuned against. Bodies joined by contacts form islands solved together ("Islands" below), an
articulation's stops and dry friction are solved with its own rows, and the rest step alone.

- Settled free bodies sleep (Box2D's thresholds: under 0.01 m/s and 0.035 rad/s for 0.5 s, kept in `Rest`), and the
  System writes a sleeping body nothing, so neither the transform hierarchy nor the renderer sees it change. The
  schedule's `fixed_budget` complements it for scenes that stay awake: an editor frame stops taking fixed steps once
  they used its budget and drops the rest, rather than owe more time each late frame.

- The cost is `1/2 |v - v*|_A^2` plus each constraint's regularized cost of its velocity `J v`: `A` is the mass matrix
  with armature and `h * damping` on its diagonal and `v*` the velocity free of constraints. Its gradient is the
  momentum balance, its Hessian `A + J^T G J`. Newton steps are line-searched exactly (safeguarded Newton on the cost's
  slope, a step of at most 1.5), and the step converges when `|D grad| <= 1e-14 + 1e-6 max(|D A v|, |D J^T gamma|)`
  with `D = diag(A)^(-1/2)`, within 100 iterations.
- A contact point is a friction cone whose impulse is `R^(-1)(v_hat - J v)` projected onto the cone in the norm of
  `R`, analytic in its three regions (sticking, sliding, apart). A rigid contact is near-rigid (SAP's `beta = 1`): its
  normal regularization is `beta^2 / (4 pi^2)` of the Delassus operator's normal diagonal, as stiff as the step
  resolves, and its dissipation time `beta h / pi` damps it critically. Each direction takes its own Delassus
  diagonal; their trace mean made a light link on a heavy articulation too soft. Friction regularizes at `1e-3` of the
  tangential diagonal, so a sticking contact creeps at most that share of the velocity it holds back.
- A compliant contact (`contact_stiffness > 0`) uses `R = 1 / (h k (h + tau))` when that is softer than near-rigid,
  resting at `m g / k`. Two materials' stiffnesses combine in series, a rigid one adding nothing, and their
  dissipation times `damping / stiffness` add, as in Drake.
- SAP is inelastic, so restitution is a target velocity: a rigid contact closing within the step faster than
  `bounce_speed` (1 m/s, Box2D's) aims its normal at `e` times the approach of the free velocity, raised by the
  near-rigid regularization's shortfall `s / (1 + s)`, which is exact at a lone contact. Slower contacts stay
  inelastic, so resting and walking contacts never chatter; compliant contacts get their bounce from their damping.
  The default restitution is 0.
- Rolling and torsional friction (meters: torque per newton of normal force) add rows on the relative angular
  velocity about the tangents and the normal to the contact's cone, which becomes MuJoCo's elliptic cone
  `|(f_i / mu_i)| <= f_n` (condim 4 and 6). Each such row is regularized by `R_t mu_t^2 / mu_i^2`, MuJoCo's choice,
  which makes the cone circular in the `R`-norm, so the projection stays analytic in any number of friction rows.
  The cost is that spin and rolling share the sliding friction's budget and vanish where it is 0. Particles have no
  such rows.
- Contacts are speculative: the narrowphase keeps pairs within a margin, the distance a 10 m/s approach
  (`margin_speed`) covers in a step, and a point's target velocity `-distance / (h + tau)` lets its gap close in exactly
  the step. Without the margin a fast body sank a step's travel into the ground before any contact existed and was
  pushed back out bouncing.
- A rigid body's linear velocity is its center of mass's, and contact rows map it to the point through the lever arm.
  A manifold gives up to four points, each linearized from the witnesses found at the step's start, so the solver
  never collides shapes again; carrying the witnesses along as body points made a rolling ball's contact lag behind
  it by `r * omega * h` and spun it up. Friction is the colliders' dynamic friction, combined by the later of their
  `friction_combine` modes (Average < Min < Max < Multiply), which also combine the rolling and torsional frictions.

## Articulations

A robot is a tree of entities under a root entity holding the `Articulation`: the shared `Skeleton`, the links and
joints by bone, and `q`, `v`, `tau`. Links and joints are both entities:

- A link has `world::Name` and `BodyInertia`; its visuals, colliders and URDF reference frames are child entities.
- A joint has `world::Name` and `Joint{param}` and sits in the link before it (or the root), its `ParentFromLocal`
  being its rest pose. Its one child is the link it moves, whose `ParentFromLocal` is the joint's motion under `q`.
  This splits `KinematicGraph::localPoses` (`rest * motion(q)`) across the two entities, so `poseLinks` writes only
  the links and a joint stays where it was placed. Being entities, joints can be selected and inspected, and can carry
  actuator, transmission or sensor components later; a joint relation between two links is also where closed loops
  would go.
- A link sitting directly in the root has no joint entity and hangs by the floating joint the skeleton gives it.

`articulate` reads the joints' rest poses into the model once; moving a joint entity afterwards does not change the
model. `q`, `v` and `tau` stay whole vectors on the root because the solver works on them; a per-joint view can come
when the editor wants one. `Robot` is a handle over these entities rather than an object of its own, so the simulator,
the renderer and controllers all read the same state.

- The articulation's mass matrix, bias force and link Jacobians are evaluated once at the step's start and held over
  the solver's iterates, because the generalized velocities are expressed in the joint frames at that configuration;
  `KinematicGraph::integration` then re-expresses floating and spherical velocities in the moved frames.
- A floating joint's velocity is its link's twist in the link's frame (Featherstone, `S = I`). Re-expressing it holds
  the link origin's world velocity, which turns the linear part by `-w x v` exactly over the step, so the bias the
  solver uses is the inverse dynamics at that acceleration, `C + M (0, -w x v)`, rather than `C`. With plain `C` the
  turn is applied twice, which pumped energy into any link whose center of mass is off its origin: a tumbling chain
  landing on a body bounced higher than it fell. Dropping the re-expression instead would leave the turn to the
  explicit step and grow `|v|` by `sqrt(1 + (w h)^2)` a step.
- `articulate` starts a link hanging from the root's floating joint at the link's placement in the root, read into
  that joint's `q`; it used to reset the link to the root's frame, a trap for a tilted start.
- The root is the model's massless base, rigid and with +z up, since the model's gravity acts along its base's -z.
- An articulation's links are one body to the narrowphase and never collide with each other.

## Joint dynamics and actuators

Each step adds every joint's passive dynamics and actuator to the articulation's equations, following MuJoCo's Euler
integrator rather than a split explicit pass, so they stay consistent with contacts:

- `armature` adds to the mass matrix's diagonal for each of the joint's velocity coordinates. A spawned prefab
  already folds each actuator's reflected rotor inertia `gear^2 * rotor_inertia` into its joint's `armature`, so
  the physics System's rows take the joint's `armature` as it is; adding the motor's again
  made LittleDog's legs about twice as heavy to drive and flipped it trotting over bumps.
- `damping` is implicit: the diagonal also gains `h * damping` and the force `-damping * v`, which is damping of the
  velocity at the step's end. An explicit step reverses the velocity once `h * damping` exceeds the mass and grows it
  past twice the mass; implicit damping only slows it, however stiff. Because the augmented matrix is the one the contact solver uses, the
  contact impulses see the damped joint too.
- Springs (`stiffness` toward `springref`) and actuators are explicit forces at the step's start. An actuator's force
  is clamped (control range, effort limit, DC saturation), which an implicit servo could not honor; a stiff servo needs
  a small enough step, as Isaac Lab's explicit actuators do. A position servo's `kv` is explicit damping, so it
  reverses a light joint's velocity once `h kv` exceeds the joint's effective mass; a geared joint's armature keeps
  it below. Only revolute and prismatic joints have springs, as
  MuJoCo's ball joints need a quaternion spring that does not exist yet, and only they have actuators.
- `frictionloss` is an interval constraint `|lambda| <= h * frictionloss` on the joint's velocity, in the same SAP
  solve as the contacts and regularized like friction. A viscous or smoothed stand-in would creep without bound under
  a holding load and chatter when stiff; the constraint creeps only at its regularization. An articulation with dry
  friction is therefore solved even without contacts.

A revolute or prismatic joint's range (`JointLimit` lower and upper) is a one-sided constraint at each finite end,
near-rigid and speculative like a contact: every step carries it, and its target velocity lets the joint run freely
until the gap to the stop would close within the step.

A collider entity is named after its prefab collision when it has one shape and `<collision>_<i>` when it has
several, so a URDF collision keeps its name. `spawnSimulated` spawns a prefab with its physics and, when the physics
fails, despawns the prefab and its resources, so a rejected robot leaves nothing in the world.

The URDF split puts each link's frame on its joint and rotates the URDF inertia, given along the inertial origin's
`rpy` axes, into the link's axes as `R I R^T`. The old loader used the inertial frame as the link's frame instead.
Capsule and cylinder colliders lie along their shape's z axis as URDF specifies; the old loader turned them a further
quarter turn about x, laying them along y.

## Ground patches

A planet's terrain is drawn as level-of-detail tiles in planet space and is far too large to collide with whole, so a
robot walks on a `GroundPatch`: a static 4 m heightmap collider of 0.1 m cells sampled from the ground's height, which
moves under the robot again once it strays 1 m from the patch's center. The heights are relative to the patch's
center because the heightmap is single precision and a planet's surface lies kilometers from the origin. A patch
samples the drawn terrain, so the planet demo stands the robot only once the terrain under it has drawn, and the
robot spawns at the ground's height under its feet rather than at a fixed one, so it does not drop onto uneven
ground.

## Batched physics on VernonDSL

`frontend/python/engine/physics` steps many worlds of one cooked template on any VernonDSL backend
(`architecture.md`). Its rows follow the rules above (regularization, stabilization, restitution, material
combination).

- Each substep is three cooperative kernels, predict, constrain and solve, and each step ends with sense. Each runs
  one workgroup of `LANES` lanes per row (a training world, or one articulation of the engine world), so a row's
  links, dofs, rows or packed matrix entries split across lanes and its dense system stays in workgroup storage. A
  thread per world serialized the dense algebra, and a kernel per stage paid a launch and a global round trip for
  each small result. Lane `i` owns dof `i`, so a row has at most `LANES` links and dofs: a training template takes
  32 lanes, or 64 when it is wider (`model.batch_shape`).
- Kinematics composes each link's pose along its path from the root, a link per lane. Links are numbered depth-first,
  so link `l`'s subtree is the `spans[l]` links from it, and `l` is an ancestor of `m` exactly when
  `l <= m < l + spans[l]`. Spans replaced 32-bit ancestor masks, which capped a template at 32 links. Within one pass
  no lane waits on another lane's result; the composite inertias and RNEA forces likewise sum over subtrees, so a
  tree's depth never adds a barrier.
- Every row holds its own topology and counts (`Topology.sizes`) under the batch's extents. A training batch is one
  template (`EXACT` 1): its kernels read the one topology row and fold every count to a constant, so they are the
  kernels a one-template batch had. The engine world's articulations (`EXACT` 0) are rows of cap classes of 16, 32
  and 64 lanes (`tree_rows.py`), each class's launch specialized on `LANES = LINK_CAP = DOF_CAP` = its lanes, so a
  small robot's unrolled loops stop at its class rather than at the largest. One source serves both; robots of any
  template come and go at run time without a recook.
- At 64 lanes in f32 each kernel's workgroup storage is about 28 KB, within the 32 KiB limit of the GPU targets
  (VernonDSL `contract.md`): predict overwrites `A`'s factor with `L^-1` in place, each lane holding its column in
  registers across a barrier, rather than keeping a second triangle. Above 64 dofs the dense factor outgrows
  workgroup storage; the path there is a branch-sparse `L^T D L` along the tree (Featherstone 2005, "Efficient factorization of the joint-space inertia
  matrix"), whose fill
  stays within each dof's ancestors, or a class whose factor lives in global memory.
- `A = M + diag(armature + h damping)` is stored as a packed lower triangle, an entry per lane. Predict factors it as
  `L D L^T` and keeps `L^-1`: constrain gets `row A^-1 row^T` as `|L^-1 row|^2`, a product rather than a chain of
  divisions, and `v*` is two triangular products.
- The scratch is world-major with a static world extent, so an unrolled access at constant indices is an immediate
  offset from the world's base. The DSL's validator accepts a global store only at the lane's own index, so rows a
  lane found by counting are built in workgroup storage and copied out a row per lane.
- Rows are ordered contacts first, in shape order, then loop closures, then coordinate rows (joint stops and dry
  friction). Constraint `c` below the contact count is contact `c`, and only the dense rows have Jacobian rows.
  A coordinate row is `sign * v[dof]` and has no Jacobian row.
- The Newton solve warm starts from the previous step's velocity. Each iteration moves the rows' velocities and
  `M v` along the line by the changes the line search already computed, rather than recomputing them. The Hessian
  adds one contact at a time, so each `G` is read once. A contact adds to a packed entry only if both of that entry's dofs
  move its link, by their links' spans. The factorization eliminates a column per barrier and carries the forward
  substitution along as one more column. The back substitution is a short dependent chain, so every lane runs it
  unrolled rather than paying a barrier per column.
- When a world has no constraints, its step is the free velocity. The warm start alone would leave an airborne
  robot ignoring gravity and its actuators.
- A redundant loop row has a zero Jacobian and so a zero Delassus diagonal; a planar mechanism's out-of-plane rows
  are the common case. Its Delassus diagonal takes a floor of `1e-8` before the near-rigid scaling, so its `R` stays
  positive and the cost strictly convex. Loop closures
  are near-rigid equality rows on the cut joint's relative motion.
- f32 worlds solve to looser tolerances (20 Newton iterations, relative `1e-4`) than f64 (100, `1e-6`), since f32
  rounding stalls the stricter test.
- SAP's cone projection lifts a sliding contact: the normal velocity it leaves is `mu |v_t|`, the gliding artifact
  Castro et al. discuss and Drake's "similar" and "lagged" approximations remove. The engine keeps it; it shows as a
  sliding box hopping slightly.
- A Step is cooked per batch, a template at one world count, scalar type and substep count, because its sizes and
  world extent are static specializations (`programs.py`). Beside the Program, the cooker writes a world file
  naming every storage the Step binds by its dotted leaf, with its initial contents. `BatchPhysics` in
  `Vernon/physics` allocates and binds those storages generically, so the engine holds no physics layout of its
  own; a change to the kernels' storages needs no C++ change.
- The training environment (`legged_lab/vernon`) is an rsl_rl `VecEnv` over one batch. On CUDA, torch reads and
  writes the batch's state, command and contact-force storages through DLPack views, so a step copies nothing. The
  ordering relies on torch using the legacy default stream, which serializes with the Step's launches; a torch stream
  of its own would need an explicit event between them. On the CPU the views are copies that the env uploads before
  and downloads after each Step.

## Pools of free bodies and shapes

Objects spawned at run time live in pools (`pools.py`, `bodies.py`; `architecture.md` 3.4).

- A spawn takes the lowest free row (a min-heap), so a sequence of spawns and despawns lands in the same rows on
  every run and the row order, which later stages sort and accumulate by, is reproducible.
- A handle is a slot and its generation rather than a row, so it survives a pool doubling and a compaction. A
  despawn bumps the slot's generation, so a kept handle to a despawned object is refused rather than naming
  whatever reuses its row.
- Growth and compaction move rows with device copy kernels over flat views of each column. `TensorStorage` has no
  device-to-device copy, and a round trip through the host would download every row.
- Compaction moves only the live rows past the live count into the holes before it. Every source row is at or past
  that count and every target before it, so the moves run in one launch with no lane reading what another writes,
  and rows already in place do not move.
- A shape names its body by row, which a kernel reads directly. The `Scene` keeps each shape's body handle on the
  host and, after the bodies compact, rewrites only the shapes whose body moved.
- Free bodies step in their own kernels, a lane per row, rather than in the articulation kernels specialized on a
  one-link tree. Those run a 32-lane workgroup per world, which would leave a pile of single bodies 31 lanes idle
  per body. The coordinates are a free joint's and the predict is the Newton-Euler form of the same equations, so a
  pool body and a one-link free articulation agree to rounding (`test_pools.py`).

## Broadphase

`broadphase.py` finds the candidate pairs of the pools every step (`architecture.md` 5).

- A shape's box covers the frame: its box at the step's pose, swept by its velocity over the frame, grown by
  `|w| T` times its radius about its center for its turn, `(|w| T)^2 / 2` times its offset from the body origin for
  the curvature of its center's path, and the speculative margin `MARGIN_SPEED * h`. The substeps reuse one build.
- Pairs are counted per shape, scanned, and written in a second pass at the scanned offsets, so their order is the
  sorted shape order on every run and backend with no output atomics and no sort of the pairs. The second pass
  repeats the search; at these sizes that costs less than sorting a capacity-sized pair buffer. The buffer keeps
  the first pairs that fit, and `counts` holds the pairs written and found, so the host grows it after a step that
  found more.
- A world of at most 128 dynamic shapes tests every later shape from each shape's lane, reading the boxes from
  global memory: a workgroup per world in workgroup storage would idle most lanes in the small worlds of a training
  batch.
- The LBVH sorts three times, since the radix sort takes 32-bit keys: by world to find each world's range and its
  centers' extent, then by 30-bit Morton code, then stably by world again. Equal codes keep the first sort's order,
  and the position breaks ties in Karras's prefix, so every key differs.
- Internal-node boxes are refit by one launch with a workgroup per world, in rounds, rather than Karras's atomic
  counter climb: in a round each lane strides over its world's internal nodes, and a node finishes once both
  children finished in earlier rounds, so every box it reads was written before a `vd.storage_barrier()`. A world's
  nodes are its own, so no fence crosses workgroups. The rounds stop once one finishes no node, at the tree's height,
  which settled scenes keep small; a fixed number of sweeps, one launch each, paid the tree's worst-case height
  (30 plus the bits of a position) every step.
- Traversal is stackless, since the DSL has no mutable local arrays. A Karras node covers a contiguous leaf range
  `[first, last]`; after skipping it the search continues at leaf `last + 1`, or at internal node `last + 1` when
  that node's range starts there, which is a subtree whose leaves are all unvisited. A shape only descends into
  nodes whose range ends after its own position, so each pair is found once.
- The static tree is built on the host per world with the surface area heuristic over sorted centers, laid out
  depth first, so a node's first child follows it and its escape link is `index + 2m - 1` for m leaves. It is
  rebuilt when a static shape is attached or despawned or the shapes compact, and in f32 its boxes round outward.
- Two shapes on the same body never pair, nor do two static shapes. Filters are a group bit set and a mask; a pair
  needs each shape's group to meet the other's mask.

## Narrowphase

`narrowphase.py` turns the candidate pairs into contact manifolds (`architecture.md` 5). It ports
`geometry::contacts` (`specs/geometry/design.md`), so both give the same normal, depth and points.

- One kernel runs over the pairs in kind order: an 8-bit radix sort over the full pair capacity on the key
  `16 * kind(A) + kind(B)`, a triangle leaf counting as `TRIANGLE`, with key `NO_PAIR = 255` past the written pairs
  so they sort last. A lane writes its pair's slots through `vd.scatter` because the sort's permutation decides
  the slot.
- The contact buffer is slot-major: each slot holds one point record (witnesses, distance and its own normal) and
  the pair it belongs to, -1 for none. Pair p's manifold takes slots `4p` to `4p + 3`; SDF pairs take further
  slots (below), and their points' normals differ. A slot left over from an earlier step names its own pair, which
  is past the written pairs whenever the slot was not rewritten, so the cones need no clearing pass.
- GJK, EPA, the supporting faces and clipping work in fixed private arrays. EPA keeps at most 128 support points
  and 264 facets, reusing dead facets' slots; the deepest probe needs 50 points in f64 and 28 in f32, so the cap
  stops nothing in practice and only bounds the arrays.
- Tolerances depend on precision (the `PRECISE` specialization), since f32 rounding is about 1e-7 of a shape's
  size. Overlap, progress, flatness and the epsilon are 1e-9, 1e-12, 1e-12 and 1e-10 in f64, and 1e-6, 1e-6, 1e-10
  and 1e-6 in f32. EPA stops at a gain of 1e-9 of the size in f64 and 1e-5 in f32. Below that, f32 rounding of the
  support decides when it stops, and each extra iteration scans every facet.
- `put_facet` updates the four facet arrays and returns them as a Tuple. That costs nothing only because the DSL
  forwards an inlined helper's Tuple elements before private-array promotion (VernonDSL
  `specs/compiler/local_value_lowering.md`); otherwise each array stays in registers and every update rebuilds all
  264 entries.

### Convex hulls

- A hull is cooked once on the host (`hulls.py`) with qhull through scipy, and its triangles join into flat facets
  as `geometry::ConvexHull` joins them (points within `1e-5` of the size of the first face's plane). The scene's
  hull table holds every added hull; a `HULL` shape names one by its `hull` column, and its size row is the half
  box about its origin that holds it, so the broadphase bounds it as a box.
- The support scans the hull's points instead of climbing its edges as `geometry::ConvexHull` does: a scan needs no adjacency in
  the table and gives the same support value, the point differing only on ties.
- A facet keeps at most `FACE` (8) corners, spread evenly along its loop when it has more, so the supporting face
  fits the fixed clipping arrays. The kept polygon is inscribed in the facet, and the manifold keeps four points
  anyway, so only the support area between them shrinks.

### Static surfaces

- A plane, triangle mesh or heightmap is one static pool row. A mesh or heightmap's triangles are cooked on the host
  in world coordinates into a surface table, rebuilt with the static tree. A triangle is never a pool kind: the
  table holds each one as a geometry row in its own frame (origin at corner 0, x along edge 0 to 1, z along the
  normal, size `(|e01|, c2.x, c2.y)`), so supports and supporting faces reuse the shape transform code.
- Static tree leaves are shape rows or triangles, a triangle t stored as `-2 - t` since `-1` marks inner nodes;
  `StaticTree.owners[t]` is its mesh's row, which the filters and the merge read. A plane's box reaches
  `PLANE_REACH = 1e30`, so it pairs with every dynamic shape of its world that passes the filters.
- A plane contact is closed form: A's support against the plane normal gives the distance, its supporting face
  toward the plane gives the points, and the normal is the plane's z.
- A triangle goes through GJK/EPA like a convex shape. Each edge has an active bit cooked as `geometry`'s
  `edgeActive`: an edge is active if it is convex (the far corner of the neighbor lies below the plane by more
  than `1e-6` of the scale) and the normals differ (cosine below 0.996). Border edges and edges of more than two
  triangles are active, and a vertex is active if either of its edges is. When the witness on the triangle lies on
  an inactive feature (within `1e-9`, or `1e-5` in f32, of the triangle's size) the normal becomes the face normal,
  measured from A's deepest point along it, so a shape sliding over a flat mesh never catches on interior edges.
- Heightmaps triangulate as `geometry::Heightmap` does, so the C++ System and the Python pools pack the same
  triangles and active edges.
- `merge_surfaces` runs after `pair_contacts`. A dynamic shape's pairs are contiguous in the broadphase order, and
  the lane at the start of each run walks it: a triangle manifold merges into the first earlier manifold of the
  same mesh whose normal agrees to a cosine of 0.9998, points are deduplicated on A's witness within
  `1e-6 * max(1, |x|)`, the union is reduced to four, and the merged slot's count becomes zero. A box resting
  across many cells gets one manifold of four points instead of one per triangle.

## Signed distance fields

`sdf.py` cooks a watertight triangle mesh into a sparse brick field, the shape SDF contacts sample and the base
hydroelastic pressure fields build on (`architecture.md` 5).

- Sparse bricks, as PhysX's SDF (a coarse grid plus subgrids near the surface), rather than one dense grid: a dense
  grid at the contact resolution costs \(O(n^3)\) memory, while bricks cost about the surface area times the band.
  A box of cell size h holds `bricks` of `BRICK = 8` cells per axis. A coarse grid holds the distance at every
  brick corner; a stored brick holds its 9³ corner samples, so a brick samples on its own and neighbors share faces.
- A brick is stored where \(|d(\text{center})| \le \text{band} + \tfrac{\sqrt3}{2} \cdot 8h\). A distance is
  1-Lipschitz, so this keeps every brick that holds a point within the band; elsewhere the coarse grid's trilinear
  sample answers, off by up to a coarse cell near a distance kink. The band defaults to 2h, wide enough for contact
  margins and shallow penetration, and the resolution to 64 cells on the mesh's longest axis.
- Distances come from Ericson's closest point on each triangle, signed by the generalized winding number
  (Jacobson et al., "Robust Inside-Outside Segmentation using Generalized Winding Numbers", 2013) from
  Van Oosterom–Strackee solid angles. The winding number degrades gracefully on slivers and near-duplicate vertices
  where pseudo-normal signs flip; its magnitude decides, so either orientation of a closed mesh cooks the same field.
- Outside the box, a sample is the clamped point's sample plus the distance to the box, with the box direction as
  its gradient, so the field stays an upper bound on the true distance and points away from the shape.
- `geometry::SparseSdf` cooks the same format in C++ for colliders, with the closest triangle from a `BoundTree`.
  The winding number sums every triangle, so a grid corner instead takes the sign of an earlier neighbor whose
  distance exceeds the grid step: no surface passes between them, and only corners near the surface pay for the sum.
  The Python cooker evaluates every sample's winding number and stays the reference.
- An SDF shape also carries points on its surface, which the other shape's distance tests: every vertex a face
  uses, so corners and sharp edges' ends are kept, then one point per cube of side `spacing` (two cells by default)
  that holds no vertex, from a sampling of the triangles at half the spacing. Ordered along a Z curve over those
  cubes, each run of `POINT_CHUNK = 32` points is a compact patch with a bounding sphere, so a contact tests a
  sphere before its points; in a random order a run spans the shape.
- `SdfTable` concatenates the fields into one sample array, each field's coarse grid then its bricks, and the brick
  index holds a brick's first sample there. A brick and the coarse grid are then one grid kind to `sdf_sample`, which
  reads one array either way instead of branching between two.

### SDF contacts

An `SDF` shape (kind 8) pairs with every other kind by sampling, as PhysX's SDF collision does, rather than by GJK:
a field is not convex, and its contact is a patch rather than one closest pair.

- A pair with an SDF shape keys as `16 * SDF` plus the other shape's kind whichever side it is on, so the SDF pairs
  sort after every other pair, and `pair_contacts` leaves their manifolds empty. `sdf_contacts` runs a 64-lane
  workgroup per SDF pair found; workgroup i takes the i-th SDF pair, found from a binary search for the first SDF
  key in the sorted keys. `sdf_grid` counts them on the device into the launch's grid, at most the SDF pair slots,
  so a world without SDF pairs launches none; on the CPU every launched workgroup costs its barriers whether or not
  it has a pair. The SDF slots are emptied first, since the slots of the workgroups not launched keep last step's.
- In the frame of the pair's field shape, the field's surface points are measured against the other shape's exact
  distance (closed forms for the primitives, the largest facet plane distance for a hull, one-sided for a
  triangle, the other field's sample for a field), and the other shape's points are measured against the field:
  a convex shape's probes (a sphere's center, points along a capsule's axis, a box's corners, edge midpoints and
  face centers, a cylinder's rims, a hull's points, a triangle's corners, edge midpoints and center), or the
  other field's surface points. Probes catch what the field's points miss where the other shape is sharper. A
  triangle leaves a point past an inactive edge or below its plane to the neighboring face.
- A chunk of 32 surface points is skipped when its bounding sphere lies farther than the speculative margin; a
  bound taken from a field widens by a brick, since the coarse grid is exact only at its corners.
- The points fall in six bins by the axis and sign of their normal's largest component, and each bin keeps four,
  so a pair has 24 slots (`SDF_SLOTS`) in a region after the manifolds'. A bin keeps them over all its points,
  not over a per-lane shortlist, in four sweeps with a workgroup reduction after each: the deepest point, the one
  farthest from it across its normal, the one farthest from that, and the two spanning the largest area on
  either side of the line between those two. The spread scores count each point by how far within the margin it
  lies, as Jolt's `PruneContactPoints` weighs by penetration, so a face's corners win over the points above them.
  The deepest is kept besides the four spread points only when it lies deeper than they by a tenth of the margin:
  a box face then keeps its four corners, a rounded contact its deepest point.
- Lanes keep their best as a score and a candidate id, and the winners are evaluated again from their ids, so
  each sweep sees the same candidates and the workgroup storage stays small in f32. Ties go to the lowest lane,
  so the points are the same on every device.
- A trilinear field rounds a sharp edge over about a cell, so a point the other field or a convex probe meets near
  a field's edge measures up to half a cell shallow, and its normal tilts; a field's own corners against a
  primitive, a plane or a mesh are exact. The error scales with the field's cell, so an asset that needs sharper
  edges cooks at a finer resolution. The fields stay trilinear, with no exact distances in the stored bricks
  (per-brick triangle lists): the hydroelastic patches below show why those would not help.
- The contact buffer has room for `sdf_capacity` SDF pairs, in a `Scene` none until it attaches an SDF shape, so
  scenes without fields pay nothing. The narrowphase counts the SDF pairs it found; pairs past the capacity get no points
  that step, and the host doubles the capacity as it does the pair buffer.

### Hydroelastic contacts

A pair whose materials both have a pressure slope (`MAT_PRESSURE_SLOPE`, the hydroelastic modulus over the layer's
thickness, `E / H`) and that holds an SDF shape gets a contact patch (Elandt et al., "A pressure field model for
fast, robust approximation of net contact force and moment between nominally rigid objects", 2019; Masterjohn et
al., "Velocity Level Approximation of Pressure Field Contact Patches", 2022) in the same 24 slots, instead of
sampled points. A pair with a mesh triangle, or with a slope of zero on either side, stays a point SDF pair.

- Each side's pressure is its slope times its depth, `p = -s d`, from the field's samples and the other shape's
  exact distance (or the other field's sample). It is not capped at the layer's thickness, so it stays linear and
  each piece's pressure is exact for its plane. When both are fields, the finer one is cut and the other sampled.
- The patch is the surface where the two pressures balance, `f = pA - pB = 0`, cut from the cut field's stored
  brick cells by marching tetrahedra: each cell splits into six Kuhn tetrahedra along its main diagonal, in which
  both pressures are linear, and a sign change gives a triangle or a quad. The architecture's octree refinement
  and marching cubes are not used: the stored bricks are already the narrow band, a tetrahedron has no ambiguous
  cases, and a linear piece has a closed-form plane, gradient and area. A brick is skipped when the other shape's
  distance at its center exceeds the margin plus its half diagonal.
- A piece is a linearized point (Masterjohn 2022): normal `n = grad f / |grad f|`, the pressures' slopes along it
  `gA` and `gB = |grad f| - gA`, combined in series `g = gA gB / |grad f|`, gap `-p / g` at the piece's centroid,
  and stiffness `area * g`. Its force at the gap is `area * p`, the pressure field's. A piece is kept when its gap
  is within the speculative margin, so a patch approaches before the shapes touch.
- Past the overlap the pressures also balance on surfaces between a face and the other shape's side. Once any
  piece of the pair is pressed (gap below `-HYDRO_PRESSED * h`, `1e-4` of a cell, which also drops the ties at
  zero that f32 and f64 split differently), only pressed pieces are kept.
- The four sweeps of the point pairs pick each bin's four anchors over its pieces. Each piece then adds its
  stiffness and its stiffness-weighted centroid, gap and normal to its nearest anchor in its bin, per lane, and the
  lanes' sums reduce in lane order through workgroup storage, so a patch is the same on every device. A slot's
  point is its pieces' mean centroid with their summed stiffness and mean gap, so the slot's force is its pieces'
  total, and four slots over a face carry its quadrants' moments, which gives torsional friction close to a uniform
  pressure's.
- The stiffness goes in the point record (`POINT_STIFFNESS`); `contact_rows` takes it in place of the materials'
  and the dissipation `MAT_HYDRO_DISSIPATION` (a Kelvin–Voigt time, the two sides' times added as the point contacts' are). Point pairs write 0.
- The fields stay trilinear. A patch is exact over the face but loses a one-cell strip under a sharp edge, where
  the field's medial kink lies inside cells (about 10% of the force at 32 cells over a 1.0 x 0.8 face,
  `reports/physics/hydro_edges.md`). The corner samples are already exact distances, so exact distances inside the
  bricks would cut the same pieces; only cells aligned with the medial axis would remove the strip. An asset that
  needs it cooks finer.
- `hydro_tet` indexes its corners only with constants. With lane-varying indices into private arrays, NVIDIA's
  Vulkan compiler spilled the whole inlined narrowphase, and the device was lost at 32 workgroups even for pairs
  that never reach the hydroelastic branch.

## Islands

`islands.py` solves the pools' contacts per island (`architecture.md` 4 and 7.1). `ContactStep` runs the broadphase
once per step, then per substep the free motion, the narrowphase at the substep's poses, the cones, the islands'
solve and the integration.

- A contact point is one cone, in its slot of the contact buffer, built as the batched engine builds its contacts:
  the normal points from B to A, A's rows carry `+1` at its witness and B's `-1` at its own, and the rows are about
  each body's origin, as is its mass block `[[I_o, [m c]x], [-[m c]x, m]]`. A pool body and a one-link free
  articulation then solve the same problem, and the pool solve matches the batched engine to `1e-8` in f64
  (`test_islands.py`).
- Labels propagate by hooking: each round copies the labels, every cone hooks the larger of its bodies' roots to
  the smaller with `atomic_min`, and the bodies then chase their hooks. A round reads only the previous round's
  labels, which are all roots, so no lane sees a half-updated tree. Every tree that touches another merges each
  round, so the trees of a component at least halve, and `bit_length(capacity) + 1` rounds suffice; the root is
  the lowest body row. `count_unmerged` counts cones whose bodies still disagree, which must stay zero.
- Bodies and cones are radix sorted by label, with inactive bodies and empty slots keyed past every row so they
  sort last. Each island's start comes from a compaction of the label changes, and `island_table` finds its cones
  by a lower bound over the sorted cone labels, so its bodies and its cones are both contiguous with no atomics.
- The live slots are a prefix of the contact buffer, the written pairs' manifolds and the SDF pairs found
  (`LiveSlots`), counted on the device. The slot kernels launch over device-written grids of that count and the slot
  and incidence sorts are counted sorts (`lib.CountedRadixSort`), so their cost follows the contacts rather than the
  tier's capacity; a slot past the count keeps whatever an earlier step left in it, and nothing reads it.
- Island members have their own widths, as Drake's SAP cliques do: a free body 6 dofs, a particle 3, an
  articulation its tree's. A pool member's dofs are its spatial columns (angular, then linear) from `6 - width`, so
  one Jacobian layout serves both kinds and a particle simply has no angular part. `island_table` gives each member
  its dof offset in the island (`local`) and the island its pool dofs. Offsets ascend in member order, so a
  workgroup lane finds its row's member by a scan over the island's members.
- Classes hold islands of at most 6 dofs, an invocation per island, then of at most 12, 18, 48 and 60 dofs, a
  workgroup of that many lanes per island. Each is specialized on its dofs (`CLASS_DOFS`), and every loop runs over
  the island's own members and dofs, so nothing pads it. Larger islands fall in the iterative class. A device-written
  grid sizes each class's launch. The five bounds are an `IslandSolve` parameter, so a test moves the same island
  between a dense and a workgroup class: the two solves match to `1e-10` in f64 until round-off flips a box manifold.
  A serial solve (the CPU tiers', below) makes every bounded class dense: it gives the same steps bit for bit.
- Only the 6-dof class is an invocation per island on the GPU: one thread factors and substitutes the island's
  system serially, so at 12 and 18 dofs it took most of a GPU landing step of the editor's body drop, while a
  workgroup factors a column per barrier (`reports/physics/step_performance.md`).
- A workgroup class gives each lane one Hessian row: the lane sums the mass block and the cones touching its member
  into its row of a packed lower triangle in workgroup storage. Each Newton norm and line-search sum is a separate
  reduction through one `partials` array, the `L D L^T` factorization takes a barrier per column, and back
  substitution overwrites the solution with the direction. Each Newton step the lanes, striding over the cones, keep
  each cone's velocity at the iterate and its change along the direction in device scratch, so the assembly and every
  line-search attempt read them rather than forming a cone's rows again, through a link's motion columns. Staging a
  cone's rows in workgroup storage instead, one cone at a time, makes every lane walk every cone of the island in
  lockstep, which costs a large island more than it saves. In f64 at 60 dofs the triangle, the iterate, the solution
  and `partials` take 16,112 bytes, inside the 16 KiB portable workgroup limit, which is why the class stops at 60
  dofs and nothing else is kept in workgroup storage.
- The packed Hessian lives in the invocation's slice of a device scratch buffer rather than in private memory. A
  functional update of a private array copies it, and at 24 dofs the D3D12 compiler keeps those copies, about
  200 KB of scratch per lane, and the device hangs; Vulkan and CUDA remove them. The island's vectors stay private,
  which is why the invocation classes stop at 18 dofs: at 24 NVIDIA's Vulkan compiler spills them to 24 KB of local
  memory per lane (144 bytes at 18), and with `pair_contacts`' local memory in the same submission the RTX 4090 loses
  the device in `pair_contacts`, while either kernel alone runs. The scratch holds, for each class,
  as many triangles as the class can have islands: each has more dofs than the class below admits, so more members
  than that bound fills with free bodies, the widest pool members.
- The `L D L^T` factorization and its substitutions are runtime loops over the island's own dofs. Unrolled over the
  class's dofs, the kernel took minutes to compile.
- The iterative class (`ITERATIVE_CLASS`) has no size bound: a workgroup of 64 lanes per island runs the same Newton
  iteration, convergence test and exact line search as the dense classes, but solves each Newton step `H d = -g` by
  preconditioned conjugate gradients, matrix-free. A lane owns the members and the sorted cones at its stride of 64,
  or of 1 in a serial solve, whose island takes a one-lane workgroup.
  `H p` is `M p` per member plus each cone's `J^T G J p`: the cones write `G J p` per slot, then each member gathers
  its cones' shares through the incidence, the entries `2 * slot + side` radix sorted by body row (a stable sort, so
  in slot order). Every sum then has a fixed order with no atomics, and a step is deterministic.
- The preconditioner is block Jacobi: each member's block of `M + J^T G J`, 6x6 or a particle's 3x3 corner of the
  same 21 packed entries, factored in place as `L D L^T`. CG starts from `d = 0` and stops when the residual falls
  to `tolerance` times the gradient's (`1e-12` in f64, `1e-1` in f32) or after the island's dofs in iterations. The
  vectors live in device scratch, since an island can exceed any workgroup storage budget; an island's pool dofs
  start at six entries per member position before it, which no earlier island's dofs pass.
- The tolerance is an inexact Newton forcing term (Dembo, Eisenstat and Steihaug 1982) and cannot break convergence:
  CG from `d = 0` with an SPD preconditioner gives a descent direction after any number of iterations, the exact line
  search then lowers the convex SAP cost, and the outer Newton test, unchanged, decides convergence. The tolerance
  only trades CG iterations against Newton iterations, and the risk is running out of Newton iterations. In f64 it
  stays tight so the iterative class follows the dense ones. In f32, stiff contacts chained through a stack leave the
  system too ill-conditioned for CG to reach tight residuals within its cap, and the capped directions cost more
  Newton iterations than ones stopped at `1e-1`. A loose constant beats Eisenstat and Walker's adaptive forcing terms
  here: those start at 0.5, and SAP's Newton loop, needing few iterations from the start, pays more for the extra
  iterations than it saves in CG. `reports/physics/cg_tolerance.md` has the measurements.
- Lanes read each other's device scratch only after `vd.storage_barrier()`, which synchronizes the workgroup and
  orders its device memory (WGSL's `storageBarrier`). One kernel per class keeps the Newton loop on the device; a
  kernel per CG phase would need a host round trip or a device-driven graph per iteration. A test moves the same
  island between the workgroup class and the iterative class: the two solves match to `1e-9` in f64.
  `STAT_ITERATIVE` counts the class's islands, `STAT_CG_ITERATIONS` is the most CG iterations in one Newton step, and
  `STAT_CG_WORK` the CG iterations of all islands over the substeps.
- Sleeping is a class (`RESTING_CLASS`) that no solver launches. A body's rest time grows by the substep while its
  center is slower than `SleepOptions.speed` and its spin below `spin`, and restarts otherwise; an island sleeps once
  its least rested body has rested `time` (0.5 s by default, as Box2D). Its bodies then have zero velocity and
  `integrate_bodies` leaves their poses alone. An island is in the resting class when every body in it sleeps, so a
  sleeping body that an awake one touches is in an awake island and wakes; the whole sleeping island it touches wakes
  with it, as in Box2D. An island holding an articulation never sleeps, so the System keeps `Rest` for free bodies
  alone, and bodies resting on a robot stay awake with it.
- The broadphase and the narrowphase still run for sleeping bodies. Dropping a pair of sleeping bodies would save
  the narrowphase, but the broadphase runs once per step, so a body woken mid-step would have lost its contacts with
  its sleeping neighbors and the ground for the rest of the step.
- A sleeping island's cones take their impulses at zero velocity, the impulses its rest takes, so the contact forces
  still carry its weight.
- The host wakes a body it writes (`set_wrench`, `wake`). Attaching or despawning a shape, or despawning a body,
  wakes the whole world (`wake_world`): the host does not know which islands the change touches.

### Particles

- A particle is a pool body with `link` set to `PARTICLE`: it keeps its rotation, its origin is its center of mass,
  and it is a 3-dof member, its linear velocity. `predict_bodies` gives it no angular velocity, `integrate_bodies`
  leaves its rotation alone, and the solves write zero angular velocity. Its pool row keeps the free body layout
  (`q` 7, `v` 6), so the broadphase, the narrowphase and the pool code are unchanged; only the solve sees 3 dofs.
- 3 dofs rather than a 6-dof body with locked rotation: the SAP solve is primal, in the mass matrix, so a locked
  axis is still a dof carried through every block, and a 6-dof particle would cost about 8 times as much to factor
  in an island of particles and fill the small classes twice as fast. PhysX and Box2D lock rotation by zeroing the
  inverse inertia because their solvers work in it. Drake gives cliques their own sizes, MuJoCo builds a 3-dof body
  from three slide joints, and PhysX and Newton keep particles as 3-dof arrays of their own.
- A cone records in its frame (`FRAME_TURNS`) which sides turn. A particle or static side does not: it has no
  angular rows, and a cone with no turning side has no spin or roll rows.
- A particle and a sphere on x, y and z slide joints with its mass on the last link pose the same SAP problem, and
  the two match to `1e-8` in f64 (`test_islands.py`). A sliding particle leaves the surface at `mu |v_t|`, as every
  sliding contact of this convex formulation does (Anitescu's relaxation), so a slide is not Coulomb's `mu g`
  deceleration while it lasts.

### Promoted solids

A cooked tet mesh promoted into the pools (`Scene.promote_solid`, architecture.md 7.4) is a particle body per vertex
and its tets as elements over their body rows (`solids.py`), solved monolithically with its contacts.

- The solid table holds, per body row, the CSR of its incident `(tet, corner)` entries and then each tet's four
  rows. So a particle's solve gathers its tets' terms itself and no row needs atomics. Promotion and compaction
  rebuild it.
- Each substep minimizes `1/2 |v - v*|^2_M + w E(q + h v)` plus the contacts' terms, `w = 1 + kd/h`. That is the
  element damping of the deformables' block descent, `(kd/h)(E(x) - dE(x_start) . x)`: its linear part is fixed
  over the substep, so it moves the target, `v* += kd dE(q) / m` per particle, and the cost stays convex in `v`
  where `E` is.
- The Hessian is Gauss-Newton, `V (mu B^T B + lambda c c^T)` with `c = cof(F) w`, dropping `lambda (J - alpha)`
  times `J`'s Hessian. That term is indefinite once a tet compresses or stretches, and without it the Hessian is PSD
  at every `F`, inverted included, with no eigenvalue clamp. Newton's exact line search evaluates the true energy,
  so the approximation slows convergence but does not change the minimizer.
- The tets join their particles into one island (`hook_elements` beside the contacts' hooking). An island holding a
  tet always takes the matrix-free class: its block preconditioner gains each vertex's own 3x3 corner blocks, and the
  CG product sums per tet. The line search's slope and curvature are summed per tet at its corner-0 owner, so each
  tet counts once.
- A solid's colliders are spheres on its surface vertices, in their own group (`SOLID_GROUP`), that touch every
  shape but each other's. Spheres of one solid are its own elements' neighbors and would fight its elasticity at
  rest. Spheres of two solids could pass between each other's vertices, and self-contact stays with block descent.
- A promoted solid's vertices may not be pinned; a pinned vertex is block descent's attachment, which the pools
  model as a static or kinematic shape.

## Articulations in islands

`Scene.add_articulation` gives a template a row of the scene's articulation rows (`tree_rows.py`): the lowest free
row of the smallest class it fits, kept until it is removed. The rows' kernels keep each robot's predict, its own rows
and its integration; the islands couple it to the pools (`articulated.py`).

- Each link has a proxy row in the body pool carrying the link's shapes, so the broadphase and the narrowphase are
  unchanged. `predict_bodies` and `integrate_bodies` skip proxies; `pose_links` writes their poses from the
  substep's predict and their twists from `state.v` through the joint columns (`Dynamics.twists` is not written
  by predict). A row has no ground of its own: the scene's shapes are its ground.
- Link shapes are in `LINK_GROUP` alone, masked out of it, so a robot's links never pair with each other: its
  cooked rows already hold them.
- In the islands an articulation is one member, the node of its first link's proxy, with its row's dofs: mass
  block `A`, target the row's `v*`, and its own rows (loops, stops, dry friction) besides its links' cones, whose
  rows go through the tree. Its preconditioner block is `A + J^T G J` over both,
  factored densely as `L D L^T`.
- A cone row on a link is linear in each dof's motion column: `J[k, e] = W_k . s_e` when dof `e` moves the link,
  else 0. `contact_rows` caches `W`, 6 entries per row and slot side (`link_side`), and the solve forms `J` from
  `Dynamics.columns`: `J p` is `W` times the link's twist at `p`, `J^T x` is `W^T x` along each column, and
  `J^T G J` is `s_i^T (W^T G W) s_j`. A cache of `J` itself takes the rows' dof cap per row, 64 in the largest
  class: about 100 MB in f64 for the 1024-body tier, almost all of it padding.
- An island holding an articulation goes to the first workgroup class whose dofs admit its pool dofs and its
  articulations' dofs (`islands` field 5), else to the iterative class. Its rows are the pool members' dofs, then
  each articulation's in member order; an articulation's row takes `A`'s row, its cooked rows and its links' cones.
  The dense classes stay specialized on 6-dof pool members. In the iterative class one lane per island assembles and
  factors the articulation's preconditioner block through device memory while the other lanes wait, most of a
  settled GPU step of the editor's body drop; CG then converges in one or two steps, since that block is exact for
  the articulation. A serial solve has no workgroup class, so there every articulated island
  is iterative. With no cone it goes to `COOKED_CLASS`, which no islands kernel launches, and the rows' own solve
  steps it as without pools, so a robot touching nothing skips the islands. Otherwise the islands write its velocity
  and row impulses and set `Rows.coupled`; the rows' solve then only integrates it. `constrain` clears the flag
  every substep.
- A cone whose normal Delassus diagonal is at most `CONE_DELASSUS_FLOOR` stays empty, in the islands and in the
  rows' own `constrain`. No dof moves its point along the normal (a hinge about the normal, or a link welded to the
  world), so its normal impulse would act on nothing and its regularization `R = s W` would vanish, which made the
  solve NaN; a hinged bar within the speculative margin of the ground lost every applied force.
- A kernel may only take the specializations it reaches, so each launch passes its own subset of the batch's.
- The iterative kernel takes `A`, `v*` and the motion columns as three views, not the whole `Dynamics` group, and
  only the fields it reads of `BodyModel` and `Topology` (`MemberBodies`, `TreeDofs`) and of `LiveSlots`. A group
  passes every field whether the kernel reads it or not, and each view costs CUDA 40 bytes of pointers and extents
  plus its offset, extents and strides in the metadata carrier; with the whole groups the kernel took 5120 bytes,
  over the 4352 a PTX module below sm_70 accepts, and it now takes 4176.
- The rigid stacks do not run on OpenGL or OpenGL ES. Each storage view is its own OpenGL buffer, and counting only
  the fields a kernel reads the cooked `predict` needs 20, `constrain` 26 and the iterative island solve 66, against
  a portable limit of 16. Fitting them means packed tables across both stacks, or VernonDSL binding one buffer per
  element type on OpenGL; the deformables, at 16 or fewer per kernel, run there.
- A robot on a pool plane follows the robot on its cooked plane through a workgroup class and through the iterative
  class, and a one-link articulation pushes a box as a pool free body does, to `1e-7` in f64 (`test_articulated.py`).

## The world's step

The engine world steps through `PhysicsSystem` (`physics_system.h`), a `Fixed` System running a `ContactStep`
cooked per capacity tier (`world_step.py`): f64 for the CPU, f32 for each GPU backend, one world, one substep.

- Tiers rather than one Program sized at run time: a Program's scratch is fixed by its capacities, and growing one
  would recook it. Tiers of 16, 32, 128, 256 and 1024 bodies (twice the shapes, four times the pairs, and 8, 8, 32,
  32 and 128 SDF pairs) take the smallest that holds the world. The 32-body tier holds one robot of up to 32 links
  and dofs (LittleDog's 13 links and 18 dofs) with all-pairs broadphase; in the 128-body tier its step sorts four
  times the slots and runs the hierarchy's eight radix passes, three times the cost on the CPU. The 256-body tier
  holds a scene of a few hundred bodies and a dozen small articulations (the editor's body drop: 200 body rows and 11
  articulations of up to 16 dofs) without the 1024-body tier's slots. A step finding more pairs or SDF pairs than its
  tier holds is redone from the host rows a tier up. Every tier has SDF pairs, so a world gaining an SDF shape keeps
  its tier.
- Every tier cooks cones of six rows, so a material with torsional or rolling friction never changes the Program.
- The f64 tiers are serial (`ContactStep`'s `serial`), shaped for the CPU, which runs a workgroup's lanes one after
  another and resumes every lane at every barrier, about 13 ns per lane and barrier. So the workgroups that only
  stride their work (an iterative island's, a world's refit) take one lane, the workgroup island classes are solved
  as dense ones (their factorization barriers once per column), and every radix sort is one invocation of 8-bit
  counting passes (`lib.RadixSort`'s `serial`) instead of three launches per pass. A row kernel skips an empty
  articulation row whole (`launch_links`). The CPU step stays on one thread: at a world of a few hundred bodies,
  waking more runners costs more than it saves.
- The entities and their components are the facts. The System keeps a host copy of every row (`WorldRows`) and
  per tier what the device holds, and uploads only the rows that differ, as one range per storage. Each step reads
  back `q`, `v`, `rest` and `asleep`, and writes a body's pose, velocity and `Rest` only when they changed.
- A user's edit is found by packing the body's components and comparing them with the packing of what the System
  last wrote: an edited body takes its components' pose and velocity and wakes, an unedited one keeps the device's
  state, so f32 never round-trips through the components. A force, or a removed `Rest`, wakes the body too; a body
  or collider coming or going wakes every body, as `Scene.wake_world` does.
- The System packs incrementally, from the world's change cursors on its body, articulation, placement, `Rest` and
  collider components. A component added or removed, or a step that did not finish, repacks every row. Otherwise it
  repacks the articulations (their `tau` is per step) and the free bodies whose components changed since it last
  wrote them, reading its own writes off the cursors after storing, and rebuilds the shape rows only when a collider
  or a placement changed or a body changed kind. Storing skips a body that was not repacked and whose stepped `q`,
  `v` and rest the device left as they were last written, so a settled scene costs the System little per step.
- The pools' conventions differ from the components': a rigid body's pool velocity is its origin's (the component's
  is the center of mass's), and a particle's pool origin is its center of mass, its shapes offset by it.
- Static shape rows come first in entity order, and the static tree, surface table and boxes are rebuilt only when
  a static collider changes. Materials are deduplicated by value, hulls and SDF shapes by their shared data; the
  tables only grow, and the System holds each cooked hull, field and surface so that none is freed while its rows
  name it.
- A collider's `geometry::SdfShape` holds its mesh, its field and its surface points, cooked as `sdf.py` cooks them,
  to the same bits from the same triangles. Its asset stores the mesh and the field's parts in f64 and recomputes the
  points on load, as they follow from the mesh and the spacing; its inertia is its mesh's polyhedron's.
- The world file's `layout` holds the constants the System's rows assume (shape kinds, material fields, settings
  indices, sentinels, the field tables' widths, brick and point chunk, the articulation rows' fields and classes);
  loading a tier checks them, so a change on either
  side fails at load rather than stepping wrong.
- An articulation takes a row of its tier's articulation rows (`tree_rows.h`, as `ArticulationRows.add`), and each
  of its links a body row as its proxy, keyed by the link's entity. Rows are assigned per tier, as each tier has its
  own classes; a tier fits the world only when every articulation finds a row of a class at least its width. A proxy's
  link column names its row in the tier being stepped, so it is rewritten before each upload.
- The rows' state is the device's, as for bodies: an articulation whose `q` or `v` differs from what the System last
  wrote, or whose root moved, is repacked and its proxies wake; `tau` is repacked every step and cleared after it.
- The model and the rows lay a joint's state out differently at ball and free joints. The rows' ball velocity is
  along the joint's rest axes (the model's along its moved frame's), and the rows' free joint hangs from the world at
  its origin with world-axis velocities (the model's floats in the root, holding a body-frame twist). So the
  System folds the root's pose and the joint's rest frame into a free joint's configuration and turns ball and free
  velocities and forces by their rotations; a floating joint below a link has no row form and fails the step.
- A collider below a link moves with that link's proxy, in the link-only collision group (`bodies.LINK_GROUP`), so
  a tree's links touch each other only through its rows. A collider on the root is static, as the base is fixed.
- A spring or actuator on a joint of other than one degree of freedom, or negative passive dynamics, fail the step;
  the rows' kernels would otherwise apply them per dof.

## Deformables

Deformables are the particle DoF kind (`particles.py`) and element kinds (`elements.py`), cooked on the CPU
(`deformable_cook.py`) and stepped by Vertex Block Descent (Chen et al., SIGGRAPH 2024; `vbd.py`), the block descent
family of architecture.md 7.2. Nothing in the rigid core changes for them.

- A particle has a position, a velocity, an inverse mass and a pinned flag. A pinned particle or one of inverse mass
  0 is an attachment: the solve never moves it and its velocity is zero.
- Every element kind gives, per corner, its energy, its gradient and a PSD 3x3 block approximating the corner's own
  Hessian block, from one function the solve and the tests share:
  - Spring: `k/2 (l - L)^2`. The exact block, with its eigenvalue `k (1 - L/l)` across the spring clamped at 0.
  - Cloth triangle: StVK membrane in the triangle's rest frame, `A (mu |G|^2 + lambda/2 tr(G)^2)` with
    `G = (F^T F - I)/2`, `F` 3x2, and plane-stress Lamé parameters from the membrane's `E t` and Poisson ratio. Its
    exact block turns indefinite under compression. It is `c I + B`, with `c` the strain term and `B` PSD of
    range within the span of `F`'s columns, so its eigenvalues are `c` across that span and `c` plus `B`'s on it;
    the projection is a 2x2 eigenproblem in closed form rather than a Jacobi `project_psd3`, and `c >= 0` skips it.
    StVK over Baraff-Witkin: one isotropic energy with a closed-form block, and it is the membrane VBD's paper
    evaluates.
  - Hinge: `k (theta - theta0)^2` over each interior edge, `k = bending 3 |e|^2 / (A0 + A1)` (Grinspun et al.
    2003), with the dihedral gradients of Bridson et al. (2003). Its block is the Gauss-Newton `2 k g g^T`: the
    angle's own Hessian is long and indefinite, and the Gauss-Newton block is exact at the rest angle.
  - Tet: stable Neo-Hookean (Smith, de Goes and Kim 2018) without the log term, `V (mu/2 (I_C - 3) + lambda/2 (J -
    alpha)^2)`, `alpha = 1 + mu/lambda`. `J`'s Hessian is a cross product between columns and vanishes on a vertex's
    own block, so the corner block `V (mu |w|^2 I + lambda c c^T)`, `c = cof(F) w`, is exact and PSD at any `F`,
    inverted included: the tet needs neither `svd3` nor a projection.
  - Rod: a position-only cable, its segments springs and a bend over each three consecutive vertices, `k (|D| -
    |D0|)^2` with `D = t1 - t0` the change of unit tangent and `k = EI / (l0 + l1)`. Its block is the Gauss-Newton
    `2 k J^T J`, exact at rest, where a straight rod's `D` is zero. A cantilever sags as an Euler-Bernoulli beam to
    a ratio `1 + 2 l / L` of segment to span, the discretization's. Twist is left out: a cable in a robot's gripper
    or over its arm hangs by bending, and a Cosserat rod's frames double the unknowns.
- Cooking builds rest matrices, interior hinges (a non-manifold edge or an inconsistent winding fails the cook),
  lumped masses, a per-kind CSR of each vertex's (element, corner) entries, and a greedy coloring of the graph
  joining two vertices of one element, largest degree first (Welsh and Powell 1967). A color's vertices share no
  element, so they step in parallel, each gathering its own sums with no atomics. Greedy rather than a
  distance-2 or balanced coloring: it is one pass over a sorted edge list, and it takes 6 colors on cloth grids and 4 to 8 on Kuhn tet
  grids, near the 4 that a hinge or a tet forces.
- A substep predicts the inertial target `y = x + h v + h^2 g` and VBD's adaptive initial guess (the guess takes
  gravity only as far as the last substep's acceleration followed it), runs a fixed number of iterations, each one
  Gauss-Seidel sweep over the colors, then sets `v = (x - x_start)/h`. A fixed count keeps one Program per world
  with no readback or convergence reduction; the step's cost and its damping are the same every frame.
- A Program is one substep (`VbdSubstep`) and the host runs the substeps. A Program unrolls its launches and its
  compile grows with them; one Program per step held hundreds of launches and took gigabytes to compile.
- The element kinds share one vertex table and one record table, and each vertex's entries of every kind one CSR
  grouped by kind; the colliding surface faces and edges follow as rows of corners. An entry repeats its row's
  vertices, so a vertex reads its neighbors' ids with its entry rather than through the vertex table. The solve
  binds 16 storage buffers, OpenGL's portable limit: another buffer must replace one.
- A vertex minimizes its local incremental potential, `m/(2 h^2) |x - y|^2` plus its elements' energies with its
  neighbors fixed plus its contacts', by one Newton step on its 3x3 system, cut to its displacement bound, then
  backtracks until the potential does not increase, at most `LINE_SEARCH_STEPS` = 8 tries, else it stays. A system
  whose determinant is below `SINGULAR` times its mean diagonal cubed is skipped. The line search is needed because
  a projected block can be far softer than the energy along the step: under compression the membrane's projected
  curvature is near zero, and the Newton step is the force over the inertia `m/h^2` alone, metres for a centimetre
  of strain (`reports/physics/vbd_cloth.md`). With it every vertex step, and so every sweep, lowers the substep's
  potential.
  - A try sums its items' energy changes in closed form (a rank-one change of `F` for triangles and tets, the
    length and angle differences for springs and hinges, the distance change for contacts) rather than comparing
    two potentials: near rest the potentials differ by less than their rounding in f32, and the comparison then
    rejects good steps or accepts uphill ones at random. A friction change drops `f0`'s constant, which cancels.
  - A rejected try shrinks the step by the minimizer of the quadratic through the slope and the change (Nocedal
    and Wright, 3.5), clamped to [0.1, 0.5], rather than halving: a vertex just outside a contact whose step
    lands deep in it, where `k` dwarfs `m/h^2`, needs a far shorter step than a few halvings give.
  - A vertex stops once `x + step` rounds to `x`, where accepting changes nothing; the tries then end as soon as no
    team of the workgroup still searches, a workgroup-uniform count through workgroup storage. A launch's time is
    its slowest workgroup's, so the gain needs every vertex to accept within a try or two, which the exact changes
    give at rest and in free fall.
- Chebyshev semi-iterative acceleration (Wang 2015, as in VBD's paper) is an option, `chebyshev` = the spectral
  radius estimate, off by default. Sweep `n` extrapolates each vertex from its position two sweeps back,
  `w_n (x - x_{n-2}) + x_{n-2}`, inside the vertex's solve and pulled back into its bound, so it adds no launch.
  It halves the error a substep's sweeps leave at `rho` 0.7 to 0.8 on hanging cloth, and diverges from 0.85.
  It is off because the unconverged extrapolation becomes velocity: at `rho` 0.7 a swinging cloth gains height
  and speed over its unaccelerated swing, and a cloth draped over a box keeps corners thrown up off its sides.
- On a GPU a team of `GPU_TEAM` = 16 lanes steps each vertex (`TEAM`, one on the CPU, whose lanes run in turn): a
  lane sums every 16th of the vertex's items (element and surface entries, then its own contacts) and the team adds
  the lanes' sums in lane order through workgroup storage, so its lanes agree on every step and try. A launch's
  time is a vertex's latency, not launch overhead (2 µs a launch): a lane walking its ~20 items in chains of
  dependent loads took 70-145 µs a color on an RTX 4090, as a color of a few hundred to a thousand vertices fills
  few lanes; a team takes about 20 µs. Teams of 8 and 32 were slower and even. Every lane runs all the tries,
  which hold the barriers.
- Element damping is Rayleigh stiffness damping, `f = -(kd/h)(dE(x) - dE(x_start))`, the potential `(kd/h)(E(x) -
  dE(x_start) . x)`, so the local solve stays a minimization and its block gains `kd/h`. VBD's paper damps with
  `(kd/h) H (x - x_start)` on the vertex's own block alone, which also resists a vertex's rigid motion with its
  neighbors fixed, slowing a falling cloth to a fraction of free fall. The linear term is fixed over the substep,
  so once per substep, when some element damps, `damp_targets` moves each inertial target by `h^2/m (kd/h)
  dE(x_start)`, which the inertia term then holds up to a constant; the solve never evaluates the start positions.
- A swing about an attachment strains nothing, so stiffness damping cannot still it; air drag `dv/dt = -drag v`,
  the mass-proportional half of Rayleigh damping, decays the velocity exactly by `exp(-drag h)` in predict.

### Contact against colliders

Deformables touch kinematic colliders and the ground by Offset Geometric Contact (Chen et al., SIGGRAPH 2025;
`deformable_contact.py`): offset energies on the pairs where contact starts, and a per-vertex displacement bound in
place of continuous collision detection.

- A collider is an outward-wound triangle mesh (a box, a convex hull, a Fibonacci-hull sphere, or any mesh whose
  edges join at most two triangles), cooked in its own frame with one SAH tree per collider from
  `build_static_tree`. The host gives each collider a pose and velocities per step and the device moves it on per
  substep, so a step makes no round trip; a detection sees it where the substep starts and where it ends.
- Contact starts where a vertex meets a face or an edge meets an edge, so the pairs are a deformable vertex
  against a collider face, edge or vertex; a deformable surface face (cloth triangles, tet faces on one tet) against
  a collider vertex; a deformable surface edge against a collider edge. Against the ground alone only the vertex
  pair exists: a face or an edge cannot reach a plane before its vertices do.
- A point near a mesh lists one feature per nearby sheet of surface: the feature whose Voronoi region holds it, a
  face from its triangle, an edge from the lower of its triangles, a vertex from its lowest triangle (each cooked as
  owned flags, with each edge's direction across into its other triangle and each vertex's neighbors). A surface
  face or edge queries with its point closest to the collider feature and lists only interior closest points; at
  its boundary one of its vertices' or edges' pairs holds the contact. Without the ownership a point near an edge
  would list the edge twice and both faces' planes.
- A pair at distance `d` within the contact radius `r` holds `k/2 (r - d)^2` down to `r/2`, and below it a log
  barrier `-k r^2/4 log(2d/r)` C1 with the quadratic, infinite at 0. Its block is the Gauss-Newton one along the
  pair's direction, scaled by the square of the solved vertex's barycentric weight in the pair. The quadratic band
  keeps resting contact soft and smooth; the barrier makes zero distance unreachable for any step the line search
  accepts. A face pair's distance is signed (the face's plane) and a face is listed only with the vertex outside it.
- Friction is IPC's smoothed `mu lambda f0(|u|)` on the contact point's tangential displacement relative to the
  collider over the substep, `f0` quadratic-cubic below `friction_speed h`, with `lambda`, the direction and the
  weights lagged at the vertex's iterate. Each collider record keeps the collider's mean velocity at the contact,
  so a moving platform carries what rests on it.
- Detection runs once per substep, after predict, at the substep's start positions with each collider where the
  substep starts, and writes the records where it ends, where the solve's positions are. A primitive's distance to
  the nearest collider feature of its pair, within the query radius, names its carrier (that feature's collider,
  none for the ground). A vertex takes the least of its own and its faces' and edges' distances `d` and that
  carrier, and moves at most `BOUND_SHARE d - m` (`BOUND_SHARE = 0.4`) from its start carried by the carrier's
  motion, where `m` is how far any other collider within the query radius (and the static ground) moves relative
  to the carrier at the vertex. A point of a face or edge moves by a blend of its vertices' motion, so relative to
  every collider no primitive closes more than `BOUND_SHARE` of its gap, and nothing passes through. Below 1/2 so
  that self-contact, where both sides move, keeps the same share. Without the carrier a pushing collider closes the
  gap by its own motion each substep while the pushed vertex may move only a share of it, and the gap passes zero
  between detections.
- The bound limits speed where anything collides to `BOUND_SHARE contact_query / h` (12 m/s at the defaults and 600
  substeps per second), and a vertex in contact moves at most `0.4 d` per substep, also tangentially; faster scenes
  take more substeps. A collider must move less than the query radius per substep relative to its neighbors.
- The solve cuts the Newton step at the bound's sphere before halving: the ball is convex and holds the iterate, so
  each halving stays in it and the line search still decreases the potential. Detection also pulls predict's
  initial guess into the ball.
- A primitive lists the features within the radius's reach `r / (1 - BOUND_SHARE)`, not within `r`: it closes at
  most `BOUND_SHARE` of a distance over the substep, so only those can enter `r`, and a pair entering `r` unlisted
  has no energy for the rest of the substep. A vertex resting just inside `r` that ends a substep a hair outside it
  otherwise falls `g h^2` freely through the next, lands far below its rest distance and is thrown back out, a cycle
  that keeps a resting cloth's edge vertices bouncing at centimetres per second.
- Each primitive lists at most `VERTEX_CONTACTS` features; past that the bound still holds, so an overflow costs
  resistance, not penetration.
- With `VbdOptions.reactions` each collider sums its impulse from the deformables over a step: per substep, its
  records' offset and friction forces where the sweeps stop, as a torque about the collider's origin where the
  substep ends and a force. A record names its collider. A workgroup per collider sums its rows in a fixed lane
  order and a fixed tree, so the sum is deterministic, with no float atomics. The forces at the last iterate
  overstate the momentum the solve delivered by the sweeps' residual, about twice over in a cloth's impact at 10
  iterations, and a body handed them gains energy. So the sum is scaled by the delivered share
  `alpha = clamp(D.R / |R|^2, 0, 1)`, where `R` sums the contact forces and `D` the momentum the solve delivered:
  `m (x - y) / h^2` over free vertices and every force on fixed ones. One factor for the whole solve keeps each
  collider's direction and torque and makes the total match the deformables' change of momentum; a factor per
  vertex mixes each vertex's element forces into its share and matches it no better.
- Coupling with the pools' bodies (`coupling.py`) steps the rigid side first, then the deformables with each
  coupled shape a collider moving from its pose at the step's start toward where the rigid step took it. A free
  body responds within the deformables' step, substep by substep (`deformable_contact.respond_colliders`): its colliders' impulses
  change their velocities for the next substep, and the body takes the pose its first collider ends at and the
  change of velocity. A response a step late fails on a cloth stiff against the body's mass: with the hammock's
  stiffness `K` near a 0.2 kg box `K dt^2 / m` is about 2.4 at 60 Hz, and each bounce rises higher, while at the
  substep it is about 0.024. A link proxy holds to its motion and its link takes the reactions as its wrench over
  the next step, since its joints share them. A proxy holds its link's pose where the last substep started, so the
  coupling senses the articulations' link poses (`kernels.sense`) before and after the rigid step and moves a link's
  colliders between those; a cooked model's links (`ModelCoupling`) move between the poses its steps sense. On the
  same arm sweeping a curtain the two stacks agree to the last digit. A body resting on a deformable ends each step moving up at about
  `g dt (N - 1) / (2 N)` for `N` substeps, and the next rigid step's gravity takes it back: gravity enters at the
  step's start and the deformables' push over the step.
- Each family keeps its own solver and they meet in this coupling layer (colliders, contact records, reactions,
  attachments), rather than one solver taking every kind. Rigid bodies as 6-dof blocks in block descent (AVBD,
  Giles et al. 2025) were set aside: their joints are per-body constraints in world coordinates, which gives up
  the reduced-coordinate articulations' exact joints and stability at high mass ratios, and MPM would still
  couple from outside it. A stiff pair gets a tighter exchange instead: a grasped soft solid is promoted into
  Newton-SAP's island (architecture.md 7.4).
- An attachment holds a vertex at a point in a collider's frame by a spring `k/2 |x - target|^2`, the target where
  the collider is at the substep's end. It is a record in the vertex's contact row, written after the detections,
  so the solve takes it as one more own item and binds no table of its own: the solve already binds 16 storage
  buffers, OpenGL's portable limit. It replaces the row's last contact when the row is full, and a vertex has at
  most one attachment, so each row has one writer. Its reaction is in its collider's. The displacement bound still
  holds an attached vertex, so a collider dragging it away from its carrier is followed only as fast as the bound
  allows.

### Self-contact

With `VbdOptions.self_contact` the deformable surfaces collide with themselves and each other by the same
Offset Geometric Contact (`self_contact.py`): the energies, friction and bounds of collider contact with a moving
deformable primitive on the other side. It is an option because its bound caps every surface vertex's speed, not
only those near a collider.

- The pairs are a vertex against a face, an edge or a vertex, and an edge against an edge, of surface primitives
  sharing no vertex. A self record names the other side's vertices, not positions, and the solve reads where they
  are, so each sweep sees the other side's latest iterate and a pair pushes both sides apart.
- Both rows a pair touches list it (the vertex's and the face's, both edges'), so both sides feel it. Each lists by
  a predicate of the substep's start positions that reads the same from either side, so the two rows agree: a
  vertex and a face pair where the vertex's closest point is interior (outside a one-sided tet face); a vertex and
  an edge where the closest point is interior and in the edge's wedge, off both its faces' sides (through the
  faces' third vertices); two vertices that are not neighbors where either lies in the other's cone, no nearer any
  of its neighbors; two edges where both closest points are interior and each lies in the other's wedge, with the
  lower edge first so both rows compute the same closest points. Where a closest point reaches a boundary, a
  lower-dimensional pair takes over, as against colliders.
- A row holds half of each self pair's energy, so the rows' energies sum to the contacts' energy, and the gradient
  a vertex's solve takes is the whole pair's by that vertex.
- The candidates come from one SAH tree over all surface faces (`build_static_tree`), refit at the substep's start
  one depth at a time, deepest first, a launch per depth, so each launch finds its nodes' children done. A face
  lists the edges and vertices whose lowest face it is, so a tree walk meets each primitive once.
- The bound adds the self distances: a vertex's to the nearest face without it, a face's to the nearest vertex not
  on it and an edge's to the nearest edge sharing no vertex, within the query radius. These are the pairs whose
  distance reaching zero is a crossing. Both sides move, so each may close at most `BOUND_SHARE` < 1/2 of the gap,
  and the gap stays open. A vertex moves at most `BOUND_SHARE d_self - max(m, |c|)` from its carried start, where
  `c` is the carrier's motion it was carried by, since that motion is not shared by the other side.
- On a flat grid a vertex's nearest face without it is a cell's diagonal half away, `cell / sqrt(2)`, so
  self-contact caps a surface vertex's speed at about `BOUND_SHARE cell / (sqrt(2) h)` (2.6 m/s on a 1.6 cm cell
  at 600 substeps per second).
- The coloring separates element neighbors only, so both sides of a self pair may move in one color, each against
  the other's start. Their joint move can raise the potential by the order of the pair's cross term. A sweep still
  lowers it until the sweeps converge.

### In the engine

- Each deformable mesh asset cooks its own substep Program (`deformable_assets.py`), not rows in a shared pool:
  the coloring, the element adjacency, the surface tree's order and the contact rows' sizes are all cook-time
  shapes of one mesh. `plan_deformables` derives them from host data alone, so an asset cooks with no VernonDSL
  session. The world file carries the storages the substep binds and a layout (`capacity`, `settings`,
  `triangle`, `pose` and `body` fields), which `DeformableStep` checks against its own constants on load.
- A deformable asset is a `*.deformable.json` manifest under `assets/builtin/physics/deformables`
  (`deformable_sources.py`): a kind (cloth, solid or rod), a source (a grid sheet or a triangle OBJ for cloth, a
  box or a closed OBJ for a solid, a line for a rod), pins as boxes and the `VbdOptions`. CMake cooks every
  manifest into its Program and world file, so adding a deformable is adding a manifest. The layout also carries
  the simulation mesh (`mesh`: tets or strands) and the render embedding (`render`).
- A closed mesh becomes a solid by a BCC lattice (Molino et al. 2003, "A crystalline, red green strategy for
  meshing highly deformable objects"): a grid over the mesh's box padded by one cell, plus the cell centers, and
  4 tets around each face between two face-adjacent centers, all congruent, so no sliver needs repair. A tet
  stays when its centroid or any corner is inside the mesh (generalized winding number above one half, Jacobson
  et al. 2013, which tolerates holes and self-intersections) or when it holds a render point: carving by
  centroid alone left about half the bunny's points outside the cage. A box is a Kuhn grid instead, which
  matches its faces exactly.
- The render mesh is cooked with each vertex's embedding: four particle corners and weights, a rest offset and
  a rest axis. A cloth vertex is its own particle; a solid's vertex blends its tet's corners by barycentric
  weights; a rod's tube vertex sits at the ring offset from its particle, turned by the least rotation from the
  rest tangent (between the previous and next particle) to the current one. One evaluation thus serves the
  three kinds, and the render mesh keeps uvs and detail the simulation mesh lacks.
- Colliders are run-time data, not cook-time: the substep specializes on a `ColliderCapacity` (colliders,
  vertices, triangles, bodies; tree nodes and neighbor entries follow from the triangles), and every collider
  table is padded to it. A slot past the live colliders has an empty tree root, which the kernels already skip,
  so a world with spare capacity steps bitwise as a fitted one (test_deformable_contact.py). The engine's assets
  hold 16 colliders, 2048 vertices, 4096 triangles and 8 bodies. Baking colliders instead would mean one Program
  per scene and a collider entity list kept in step with the asset by hand.
- `deformable_colliders.h` builds the contact meshes in C++ from `ColliderShape`, so the cooker needs no hull
  code (its Python has no SciPy): a box's 12 triangles, a sphere, capsule or cylinder as the hull of surface
  points whose faces sag at most 2% of the radius inside it (a subdivided icosahedron, rings of
  `ceil(pi / acos(0.98))` points), a hull's facets fanned, a mesh's or heightmap's triangles near the deformable.
  `colliderTables` mirrors `deformable_contact.collider_tables` and `validate()` its invariants.
- Each step the System picks a deformable's colliders (`selectColliders`): every shape row whose box, grown by its
  body's sweep over the step, meets the particles' last box grown by the contact query and their fastest speed
  times the step. The nearest by center take the capacity; one that does not fit is left out. Shapes on one
  body form one responding body. Planes are not meshes: the plane nearest the box's lowest point along its normal
  becomes the substep's ground through `settings`. A surface's mesh holds the triangles within the grown box
  grown again by its half size, and is rebuilt only when the particles leave that region, so the tables change
  only when the picked shapes or their meshes do. SDF shapes are not met.
- The System steps a deformable after the rigid tiers, as `coupling.py` does: the colliders move from their
  bodies' poses at the step's start to those at its end, a free body responds within the substeps (its row's
  velocities and pose change and it wakes when pushed), and a link's reactions become its tree's `control.wrench`
  over the next step, about its center of mass. Link poses come from the tree's kinematics, since the proxy rows
  hold where the last substep started. The step rewrites `settings` when the step's `dt` changes, since the
  substep `h` and the drag's decay `exp(-drag h)` are cooked into them.
- A step runs the fewest substeps none longer than the cooked one (1/600 s), whose stiffness and iterations the
  cook holds stable, so the editor's 8 ms steps run five. While a body with mass responds within the step none is
  longer than 0.5 ms either (`DeformableStep::longest_coupled_substep`): its response lags a substep
  (`respond_colliders`), and at 1 ms substeps a 0.2 kg box landing at 2 m/s on the hammock gains energy until the
  cloth explodes. A link is held to its motion and takes its reactions as the next step's wrench, so a robot walking
  through cloth keeps the cooked substep. A substep costs about 2.5 ms for a 300-particle cloth on the CPU, most of
  it in the ten sweeps: each colour's launch is one thread there, as a colour of a few dozen vertices is far below
  the CPU device's invocations per runner, and waking workers costs more than it saves at that size.
- The render mesh draws on the GPU as the `DeformedMesh` geometry kind (geometry/design.md): `drawDeformable`
  spawns its record once from the asset's render mesh and embedding, and `DeformablePoses` writes the particles
  in the entity's frame into its `Deformation` when `DeformableState` changes. `drawDeformable` takes the `World`,
  since a System cannot create the record's entity, so a structural System (the editor's) calls it once a
  deformable has a state.

## Continuum

Explicit MLS-MPM (Hu et al., SIGGRAPH 2018) with APIC transfers on a sparse block grid, `continuum.py`; contact
on its points, `continuum_contact.py`; the step and its storage, `mpm.py`; materials and sampling,
`continuum_cook.py`. Ownership against the mesh deformables and the coupling plan are architecture.md 7.3 and 7.4.

- **Grid build, every substep.** Each point's key is its quadratic B-spline base node's block (10 bits per axis,
  shifted by `NODE_SHIFT` so keys are nonnegative) and that node's cell in the block (6 bits). The points are radix
  sorted by cell, then stably by block, so a block's points lie together ordered by cell. A compaction gives the
  occupied blocks. Their 8 upper neighbors (a point's 27 nodes reach at most one block up per axis), sorted and
  deduplicated, are the active blocks. Each active block has the 8 occupied blocks that gather into it
  (`sources`), and each occupied block has the 8 active blocks its points reach (`targets`). Nothing persists
  between substeps, so material can go anywhere within the key range (about plus or minus 1000 blocks per axis).
- **Gather, not scatter.** A workgroup per active block and a lane per node sums the mass and APIC momentum of the
  points in the 27 cells whose kernels reach the node, walking `cells` ranges in sorted order. There are no
  atomics, so a substep is bit-identical across runs and backends. Neighbor `t` of a node's source cell is
  `(bx - cx/4) + 2 (by - cy/4) + 4 (bz - cz/4)`, using the cell's block, not the node's.
- **Capacities.** The active block capacity is fixed per world, by default 4 times what the cooked points occupy.
  Blocks past it are dropped with their points, which keep their state for the substep. A point outside the key
  range is lost the same way. Both are counted (`stats()`) so the host can move to a larger tier, as the rigid
  world's capacities do.
- **Materials**, one row of 7 per material:
  - Fixed corotated elastic.
  - Tait liquid (`F` reset to `J^(1/3) I`, viscosity on the strain rate from `C`).
  - Cohesionless Mohr-Coulomb sand on Hencky strain, returned in principal strains onto the main plane or an
    edge in closed form, with Tresca flow (no dilatancy). Drucker-Prager's cone (Klar et al. 2016) meets
    Mohr-Coulomb only at triaxial compression: in plane strain its 30° cone acted as about 44° sand, and a footing
    met 3 to 6 times the bearing capacity of 30° (Validation). Mohr-Coulomb's angle is the one a shear or
    triaxial test measures in every stress state.
  - Snow (Stomakhin et al. 2013). Its hardening is capped at `hardest`, because hardening raises the wave speed
    and so would shorten a static substep without bound.
  - Von Mises clay on Hencky strain.

  The substep is the fewest per step that keep `h (wave + speed) <= cfl dx`. `speed` is the fastest the material
  is expected to move, so the count is fixed per step size and the Program stays static.
- **Contact solve.** Yu, Du, Zong, Castro, Jiang and Han (IROS 2025) is used as published:
  - Each point within half a spacing of a surface is a SAP cone on its G2P velocity, relative to the surface.
  - A liquid point's cone is frictionless. Its tangential resistance is its viscosity, already in its stress.
    With Coulomb friction a liquid acts like sand at the walls: at friction 0.5 a box half as dense as the liquid
    rested on its surface with no draft.
  - The regularizations come from the point's Delassus estimate `sum w^2 / m`: near-rigid normal, `1e-3`
    friction.
  - The nodes' velocities minimize momentum plus the cones' costs, from the free velocities. A start from the
    impulses each contact point gave the material at the last substep's solution left the pressed strip footing
    (Validation) short of the tolerance at 64 iterations as from rest, and at 16 a solve ending near its start
    kept giving the last impulse after the contact changed: the bed under the footing burst at 2 cm.
  - The direction is preconditioned conjugate gradients iterations (1 by default) on the Newton system from a zero
    start,
    followed by an exact line search. The Hessian product gathers `J^T G J p` through the same transfers as the
    gradient, and the preconditioner is below (Bodies in the solve). It stops at relative tolerance `5e-2` of the
    momentum scale (Castro et al. 2022's criterion) or 16 iterations.

  Nonsmooth friction still bounds the convergence. On an elastic cube landing, frictionless exact Newton converges
  in 2 iterations, but with friction even exact directions (200 conjugate gradients iterations) stall at 4 to 30%
  relative residual: the cones change between sliding and sticking along the direction and the steps collapse.
  Points share nodes, so the solve is overdetermined, and the paper reports the dynamics insensitive to the
  tolerance from `1e-1` to `1e-5`. An unconverged solve leaves lateral drift near 1e-3 m/s on a symmetric
  landing. More conjugate gradients iterations straighten frictionless directions: on the light box the
  line search steps rise from near 0.2 at 1 iteration to near 1 at 4. Under friction they do not converge
  LittleDog's stance either. At 1, 2 and 4 iterations every stance substep takes all 16 Newton iterations at
  steps of 0.02 to 0.4, and the stance reactions rise from 1.3 to 2.0 and 2.2 times its weight. A last
  re-solve of each system's own block, with the nodes held, left them at 2.1. Those reactions were the cones'
  alone (Reactions). The default is 1: it compiles fastest, and under the footing (Validation) the iteration
  counts change the forces less than the material model does.
- **Program size.** A Program's loops unroll, and both the native compile and the DSL's graph typing grow with
  its kernel launches, superlinearly. The substep at 16 Newton iterations of 4 conjugate gradients iterations
  compiles in about 6 minutes on the CPU, 2 of 2 in 40 seconds. So the line search is one single-workgroup kernel whose lanes stride the
  contact points through all its iterations, rather than two launches per iteration, and each conjugate
  gradients step and conjugate update ride in the next kernel that touches the same unknowns. That halved the
  compile; the search's cone evaluations are a small share of the solve.
- **Validation.** A rough strip footing 6 cm wide is pushed at 5 cm/s into a plane-strain sand bed: frictionless
  walls 2 cells apart, 0.6 m long and 0.3 m deep. Its stress `q` gives `k = q / (rho g z)` at depth `z`, compared
  with Terzaghi-Vesic bearing capacity `N_q + N_gamma B / 2z`:
  - Drucker-Prager's 30° cone gave `k` about 160 at 3 and 1.5 cm spacing alike, against 27 to 55: in
    non-associated plane strain the cone meets Mohr-Coulomb at `alpha = sin(phi) / 3`, where the 30° cone acts as
    about 44°.
  - Mohr-Coulomb at 30° gave `k` 53 to 74 from 3 to 8 cm at 16 Newton iterations and 64 to 85 at 64, about twice
    the theory's 27 to 36. A ten times stiffer bed resisted more, 72 to 98, so the soft bed's compaction does not
    explain the excess.
  - Sand and clay flow without changing volume, and 8 points per cell sharing 27 nodes over-constrain that, so
    each point takes its nodes' mass-weighted mean volume change over the substep (F-bar, de Souza Neto et al.
    1996). That lowers `k` by 10 to 15%, to 49 to 64 from 3 to 8 cm at 3 cm spacing and 42 to 58 at 1.5 cm.
    Averaging each point's total volume every substep instead diffused the compression away from the footing:
    `k` fell to 5 at 3 cm spacing and 2 at 1 cm.
  - The footing presses the nodes its contact points reach, so in MPM it loads a strip about a spacing wider.
    On that width the theory gives 32 to 44 at 3 cm spacing and 30 to 39 at 1.5 cm, against the measured 33 to 43
    and 33 to 46: within 5% and 17%.
  - The solve does not converge under the footing at 16 or 64 iterations; within that range the forces change by
    15%. In a 0.3 m box with the floor 7 cm under a square plate the settings mattered more: `k` was 300 at 16
    iterations, 200 at 64 and 405 at 16 of 4 conjugate gradients iterations.
- **Bodies in the solve.** The responding bodies are unknowns of the same solve as the nodes, as the paper's rigid
  bodies are, rather than a response a substep behind it:
  - A system is one unknown block: a free body's change of velocity (6 dofs, spin then push of its center), a
    particle's push (3), or an articulation's `dq/dt` change (its tree's dofs). Frames are the colliders' bodies
    and links, and a frame's velocity change is `J` times its system's.
  - An articulation's inertia `A` and motion columns are the rigid step's last substep's (`kernels.Dynamics`):
    `A` holds the armature and the joints' implicit damping and stiffness, so the sand meets the tree as its own
    step would. A frame's Jacobian column is the dof's angular column and its linear column moved to the frame's
    center, for the dofs that move the link. A free body's `A` is its world inertia and mass.
  - The preconditioner is the exact block `L D L^T` of a model of nodes and systems, positive definite, so the
    conjugate gradients' direction descends under the shared exact line search after any number of iterations. A
    node held by a frame (its first contact point's) is tied to it by the spring `K = sum w G` its block `H`
    already holds. Eliminating that tie gives the frame the Schur Hessian `sum A^T (K - K H^-1 K) A` over its
    nodes. Applying it to a residual `r` is `z0 = H^-1 r` per node, each system's `S^-1` of its residual plus its
    nodes' pull `sum J^T A^T K z0`, then each held node following its frame by `H^-1 K`. Each system factors
    `S = A + sum J^T S_f J` once per Newton iteration with a dense `L D L^T`, one lane per system. A stiffly held
    node moves with its frame, and the frame meets its mass once.
  - Two simpler preconditioners fail as directions:
    - Block-diagonal directions stop a light frame against nodes held still, and the reverse. A dog's legs took
      ten times its weight per step and kicked the sand out.
    - A Schur complement per contact point, `G (I + W G)^-1`, counts a node once per point that shares it, so a
      frame on many points overshoots.
  - A node's block is the row sum of the Hessian over its points, `m + sum w G`, not the diagonal
    `m + sum w^2 G`. With the weights summing to one, `diag(w) - w w^T` is positive semidefinite, so the block
    bounds the Hessian. On the diagonal each of a stiff point's 27 nodes moves it by the whole correction. The
    point then overshoots about twentyfold, the shared step shrinks to 0.05, and a box resting on sand reported
    twice its weight at 64 iterations. With the row sum its reactions match its momentum to a few percent at 16.
  - The line search takes 12 iterations. At 6, stiff cones end it short: LittleDog's stance reactions averaged
    1.8 times its weight, against 1.26 at 12 and 1.23 at 24.
  - The convergence test holds over nodes and systems together and over each system alone, since a light
    system's residual is lost in a bed's momentum scale.
  - Static friction under four planted feet still converges slowest. At the defaults the cones' reactions
    during LittleDog's stance average 1.3 times its weight while its momentum takes one; trotting, they
    average 1.07.
  - Over the step each system sums its changes (`taken`) and the displacement they moved its frames by (`moved`,
    `h` times the running sum per substep). The tree's velocities add `taken`, and its configuration integrates
    `moved` with the rigid solve's joint integration (additive for revolute and prismatic dofs, the quaternion
    product for ball and free joints). Without the configuration the feet start the next step where the rigid
    step put them, inside the sand the solve pushed them out of. The links are sensed again for the next step's
    start.
  - The coupling is still staggered between steps: the rigid step runs PD, damping and gravity without the
    sand's support, and the sand's solve corrects it a step later. At a 0.01 s coupling step LittleDog standing
    on sand pitches over within 0.7 s; at 0.005 s it stands at its weight and trots. Its 1 cm feet are below the
    resolution of a 3 cm bed and sink through it, so the test enlarges them to 3 cm.
  - The mesh deformables keep links as wrenches over the next step (above): block descent has no global solve to
    put a tree's dofs into, and the cloth's reaction on a robot is small.
- **Reactions.** A collider's impulse over a substep sums its contacts' cones in sorted contact order: a workgroup
  per collider, lanes striding the contacts, and a fixed tree. Each point's cones also take its share of its
  nodes' residual `m (v - v*) - sum w gamma`, split by kernel weight over the contact points reaching a node and
  by impulse norm over a point's cones, so the colliders' impulses sum to the momentum the material took. The
  cones alone sum to it only at convergence: unconverged, a pressed plate's and its floor's summed impulses swung by
  up to the bed's weight either way while the bed's momentum showed only its weight. The contact record keeps the
  nearest triangle and its barycentric weights, which a collider moving per vertex (a mesh deformable,
  architecture.md 7.4) uses to blend velocities and split impulses.
- **Coupling.** The coupling layer takes either family, `MeshDeformables` or `Continuum`, and builds the family's
  world from the coupled shapes' meshes, their materials' friction and the responding bodies. Both share the
  collider tables, body rows and response in `deformable_contact.py`, so neither family's solver depends on the
  other. A collider's friction is its shape material's, so a wall and a box can grip differently.
- **Buoyancy is resolved by the grid.** The quadratic kernel spreads a collider's contact impulses over the nodes
  its contact points reach, so a body presses material as if it were about a spacing wider, as the footing does
  (Validation). A 12 cm box half as dense as the liquid, which should float 6 cm deep, floats 2 cm deep at 1 s at
  dx 0.04 over a bed six cells deep and settles to 3.4 cm by 2.5 s, the draft of a 16 cm box. The same
  happens at 4 conjugate gradients iterations. A body should therefore span several cells.
- **Material under a body must be thicker than the kernel.** Inside one solve the material is inertia alone; its
  stiffness acts through the stress between substeps. When a body's contact points share nodes with a floor's,
  the solve stacks the body on the floor's near-rigid cones through those nodes. Over a bed three cells deep the
  light box floats 0.7 cm deep, and the solve converged at 32 iterations (23 to 29 per substep) gives the same as
  16. The staggered coupling this replaced floated it 3.2 cm deep there only because its response lagged.

## Identification

The hardware benchmarks of architecture.md 11 and the fits of their parameters live in `identification.py`. A
benchmark is a rig's scene at fixed solver settings, the ones training steps at, and simulates what the rig records
for named parameters: a fabric strip's cantilever bending test (ASTM D1388, markers on its free edge), a box
released onto a hammock (its height) and a finger pressing a soft cube against a wall (its slider's force sensor).

- A fit is `scipy.optimize.least_squares` over the parameters' logarithms, with finite differences: the parameters
  are positive and span decades, and a ratio is the step that means the same for a stiffness and a damping time.
  Each observation is weighed by the benchmark's typical error and NaN marks one the rig missed.
- The steps are deterministic in `f64`, so a finite difference sees the simulation's own slope. A fit from a
  recording made at known parameters recovers them exactly without noise. With noise, the residual it stops at is
  the noise.
- A benchmark must be smooth in its parameters, which rules out a body that leaves contact. A box dropped 6 cm onto
  the hammock bounces off it, and when it lands again turns on the parameters' last digits: a 2% change of stretch
  changed the trajectory by 19 mm RMS. Released 2 mm above the cloth, it rides the cloth.
- A benchmark's observations may fix a combination better than its parts. The ride fixes stretch over mass to 0.2%
  at 0.5 mm of noise and each to 5%, so the rig weighs the box. The cantilever's clamp holds a whole cell, since one
  pinned column of vertices is a hinge line about which the first cell turns freely.
- The squeeze's servo is ten times stiffer than the cube, so its force follows the cube's stiffness rather than the
  servo's. Its finger weighs 1 kg so that the explicit servo stays stable at the substep (`h sqrt(kp / m)` 0.6).
