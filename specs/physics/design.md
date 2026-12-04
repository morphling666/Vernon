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

Bones are numbered depth-first with each bone's children in the order their joints were added, and a forest's roots
in the order their links were added, so a model's bone and coordinate order follows its source document (an MJCF's
legs FL, FR, RL, RR) on every platform. The graph stores bones and joints in vectors in the order they were added
and every traversal walks those; its name maps only find entries. Hash map iteration order differs between standard
libraries (libc++ walks a small map in reverse insertion order, MSVC in insertion order), which once gave Go2 a
different joint order on macOS than on Windows and MuJoCo. The first joint into a bone is its tree joint; a later one
is a loop-closing chord, numbered after every tree joint in the order the chords were added. `finalize()` fails
rather than numbering a graph with a duplicate name, a joint naming an unknown bone, a joint moving the base, or a
bone not joined to the base.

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
- A near-rigid contact carrying a steady load `F` sinks by `F h^2 (1 + 1/pi) W / (4 pi^2)`, `W` its own normal
  Delassus diagonal: 33 um for a 1 kg box at 10 ms, and a tower's levels sink by the weight above them
  (`test_stress.py` checks both to 5-10%). The diagonal is the contact's alone, so a heavy body on a light one sinks
  `1 + ratio` times deeper and rings `sqrt(ratio)` times slower than the step, damping out over seconds; MuJoCo's
  diagonal impedance has the same weakness, and the full Delassus it would take costs a dense solve per island.
  Articulation contacts are unaffected, since their diagonal runs through the whole tree.
- A compliant contact (`contact_stiffness > 0`) uses `R = 1 / (h k (h + tau))` when that is softer than near-rigid,
  resting at `m g / k`. Two materials' stiffnesses combine in series, a rigid one adding nothing, and their
  dissipation times `damping / stiffness` add, as in Drake.
- A material's soft constraint (`SoftConstraint`, from an MJCF geom's `solref`/`solimp`) makes the normal row
  MuJoCo's own rather than a spring fitted to it: at the depth r the impedance d from `solimp`'s spline,
  `R = (1 - d) / d W` with W the side's reference weight (below), and the target `v + h aref`, `aref = -B v - K d r` at the
  substep's starting velocity, B and K from `solref` (timeconst raised to `2 h` as MuJoCo's `refsafe` does).
  `J v' + R p = v + h aref` is MuJoCo's `a + R f = aref` over a step. A fitted mass-relative frequency was tried
  first and abandoned: Menagerie's Go2 foot impedance rises from 0.015 to 1 over 22 mm, so its stiffness grows
  with depth and with the load the leg's servo presses, and a constant fitted at the weight alone sank the standing
  Go2 34 mm below MuJoCo's; the row stands it within a millimeter, and a dropped ball tracks MuJoCo's to 0.1 mm.
  A soft slot short of touching stays empty, as MuJoCo makes no constraint there, rather than speculative. Two
  soft sides mix as MuJoCo's equal `solmix` does (or the higher priority's wins); a side's stiffness, or a
  hydroelastic point, takes precedence over a soft constraint. Unauthored geoms stay near-rigid, not MuJoCo's
  default softness.
- A soft constraint's friction rows are MuJoCo's elliptic cone's too: sliding rows regularized by `R / impratio`
  (MJCF `<option impratio>`, Menagerie's Go2 100), torsional and rolling rows by that times `(mu / mu_k)^2`, each
  row's target its starting speed times `1 - h B` (`aref = -B v`, no position term). With the near-rigid friction
  regularization and zero targets instead, SAP's convex cone lifted a slipping, spinning ball by `mu |v|` (13 cm/s
  against MuJoCo's 3); the rows track MuJoCo's condim-6 ball to 0.1% over a second. The price is MuJoCo's: a held
  tangential load creeps at the speed `R` sets (Go2's braced feet about 1.5 mm/s in both engines), so a material
  that must hold hard is authored by stiffness, not by a soft constraint.
- A soft row's W is MuJoCo's `invweight0`, not the current Delassus diagonal: per link the mean of `J A^-1 J^T`'s
  translational (rotational) diagonal at its center of mass at the reference configuration (coordinates 0, the
  armature on A; `reference.ReferenceWeights`), a contact's the two sides' translational sum, a connect's too, a
  weld's position rows the same and its rotation rows the rotational sum, a coupling `c A0^-1 c^T` over its sides, a
  tendon `c A0^-1 c^T`. A constant W keeps a soft constraint's softness from following the configuration; the exact
  diagonal made Go2's feet about 10% softer than MuJoCo's and a weld's rows several times so. The hosts compute
  the weights at upload as MuJoCo's `mj_setConst` does, rather than a device pass at the reference configuration,
  which would need a per-row trigger in the one cooked step. Near-rigid rows keep the exact diagonal, which their
  `R = s W` needs.
- MuJoCo's equality rows: a joint or tendon coupling `first q - poly(second q) = 0` (references at coordinate 0,
  MuJoCo's qpos0), a connect's three position rows and a weld's three more on the relative rotation's quaternion,
  about half its angle (a soft loop's rotation rows are scaled by 1/2, since R takes the unscaled weight). A
  connect's or weld's impedance is one, at the norm of all its rows' errors, as MuJoCo's. A weld acts at body2's
  frame as body1 sees it, so an offset weld couples rotation and translation as MuJoCo's does. Couplings, connects
  and tendons track MuJoCo to 1e-9 (1e-5 the connect, 5e-5 the weld, whose quaternion error differs at second order).
- MuJoCo solves its constraints on M alone and integrates on `M + h D` (implicitfast's damping and actuator
  derivatives); Vernon solves them on the matrix it integrates on, so a constraint's impulse already accounts for the
  damping it acts against. They differ by about `h D / M` of the constraint force (1.5% for a 0.5 N m s damped
  tendon at its limit); solving on M would let a stiff servo and a contact disagree within a step.
- The equalities reach the rows as `ArticulationConstraints` on the articulation's root, from the skeleton asset
  (MJCF `<equality>` and fixed `<tendon>`, a URDF `<mimic>` as a near-rigid joint coupling, as MuJoCo's URDF import
  makes it). The importer resolves MuJoCo's frames at qpos0 as its compiler does: a connect's second point is its
  anchor seen from body2, a weld's body1 frame is body2's anchor frame unless `relpose` gives it (used as is, the
  anchor not applied), and sites replace both. A body welded to the world through jointless bodies is the base side,
  since it is no link. A row takes 4 loops, 6 couplings and 2 tendons in the built-in tiers: the 64-lane solve's
  dense rows (about 300 bytes of workgroup storage each) must fit Vulkan's 32 KiB, and mimics outnumber tendons.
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
- Contacts are speculative: the narrowphase keeps pairs within a margin, the distance their surfaces can close in a
  step, and a point's target velocity `-distance / (h + tau)` lets its gap close in exactly the step. A pair's margin
  is `h max(MARGIN_SPEED, s_a + s_b)`, a shape's surface speed `s` being `|v + w x c| + |w| r` for its center `c` and
  reach `r` (0 for static shapes), since the broadphase box already sweeps the shape's travel. This is continuous
  collision detection as speculative contacts (Catto, GDC 2013): a 50 m/s ball stops at a 2 cm wall at 10 ms. Without
  a margin a fast body sank a step's travel into the ground before any contact existed and was pushed back out
  bouncing; a fixed 10 m/s margin let a ball past 20 m/s tunnel.
- A rigid body's linear velocity is its center of mass's, and contact rows map it to the point through the lever arm.
  A manifold gives up to four points, each linearized from the witnesses found at the step's start, so the solver
  never collides shapes again; carrying the witnesses along as body points made a rolling ball's contact lag behind
  it by `r * omega * h` and spun it up. Friction is the colliders' dynamic friction, combined by the later of their
  `friction_combine` modes (Average < Min < Max < Multiply), which also combine the rolling and torsional frictions.
  A material of higher `priority` gives its frictions and restitution outright, as MuJoCo's geom priority does, so an
  MJCF foot of priority 1 keeps its own friction on any floor; combining Max would let a grippier floor win.

## Composition and assets

Physics is composed as OpenUSD Physics composes it (`UsdPhysics` with the OmniPhysics deformable schema; `world.md`
2 to 4): geometry assets carry no physics role, and a prefab's entries at a node or bone say what the geometry there
does and what kind of body it belongs to. Unity, Unreal, MuJoCo and Drake split the same concerns (geometry, the
collision role, mass, material, the body kind) differently, but USD is the one designed for rigid and deformable
bodies together, and Isaac's batched training is built on it.

- `bodies[]` stays the rigid entry; `deformables[]` and `continua[]` sit beside it rather than generalizing it. A
  rigid body's degrees of freedom need no geometry, so its colliders and mass are separate facets; a deformable's
  live on its simulation mesh, which is at once its matter, its contact surface and its mass, so one entry holds it.
- A deformable's model is its simulation mesh's kind (tet mesh: solid, triangle mesh: shell, polyline: rod), as
  USD's volume and surface simulation APIs and MuJoCo's flex `dim`. A separate model field could contradict the mesh.
- Density belongs to the material, not to `.cooked.vbody`, as USD's `MassAPI` overrides a material's density; one material
  with optional sections (contact, elastic, shell, granular, plastic, fluid) serves every kind, as a USD physics
  material carries several material APIs. A prefab body without a `.cooked.vbody` fills its colliders, each with its
  material's density; `.cooked.vbody` holds only explicit inertia.
- A deformable's material is physical: density in kg/m^3 and an elastic Young's modulus and Poisson ratio, with a
  `shell` section (thickness) or a `rod` section (radius) giving the section. A cloth's stretch is `E t` and its
  areal density `rho t`; a rod's axial stiffness is `E pi r^2` and its linear density `rho pi r^2`. Bending is given in
  both sections rather than derived from `E`: a cloth's bending owes more to its weave and a cable's to its strands
  than to a solid section of their modulus, and the cable demo's bending is 64 times below its section's `E pi r^4 / 4`.
- A deformable attached to a body or link does not collide with it; nothing else in a prefab is filtered. A cable
  pinned inside the link holding it would otherwise press against it from its first step.
- The C++ cook (generators, tetrahedralizer, derivation) reproduces the Python cook exactly, element tables,
  coloring and adjacency included, before the Python cook is removed, so every solver test keeps its meaning.
  The generators, their render surfaces and the tetrahedralizer are `geometry/algorithm/simulation_generators.h`
  and `tetrahedralize.h`; the material-free derivation and the embeddings are `physics/deformable_derivation.h`, which Python
  reaches as `libvcore.deformables`. Element order, hinge order (ascending edge), the coloring's stable degree
  order and each render mesh's vertex order are part of the contract, since a pooled deformable's tables are
  these arrays.
- Until W3 moves the coupling onto the device, deformables step in capacity tiers of their own (particles,
  elements, colors), beside the rigid tiers, rather than multiplying the rigid tiers by deformable capacities.
- Generators (grid, box of cells, line) expand at cook time, as MuJoCo's `flexcomp` expands into a `flex`, so the
  engine and training load the same resolved meshes.
- The derivation and the embeddings of a prefab's renderers are cooked beside its meshes as `<id>/derived/<name>`
  (`.cooked.vderived`, versioned by `deformable_derivation_version`), so spawning reads them rather than deriving at load.
  Spawning rejects derived data over another particle count than the mesh's, or embedding another number of
  renderers than the node has, and asks for a recook.
- A `*.prefab.json` gives each geometry by asset id or by generator. A deformable's simulation mesh is a grid, box,
  line or tetrahedralized mesh; renderers and colliders may be box, sphere and capsule primitives, cooked into the
  prefab's `meshes/` and `colliders/`. Inline primitives keep a hand-authored prefab self-contained, as USD's `Cube`,
  `Sphere` and `Capsule` gprims and MJCF's geoms give shapes inline. A primitive capsule runs along z both as a mesh and
  as a collider, so a renderer and a collider of one shape coincide. The cook loads meshes named by id through the
  `AssetService`: they must already be served, and the cook's content hash does not see their edits.
- A deformable's node without renderers gets a generated renderer named `surface` (the sheet two-sided, the solid's
  boundary, or a tube of `surface.radius`) drawn with `surface.materials`; a node with renderers embeds each of them
  instead, so a deformable is drawn by whatever the prefab places at its node.
- The spawned entry is `physics::Deformable` with `physics::DeformableAttachments`. A component may not have a member
  named `derived`, which `world/type.h` reads as the derived-component flag, so the derivation's id is `derivation`.
- The built-in demos convert their manifests exactly, with cloth 1 mm thick and the cable 8 mm in radius: canvas
  `E` 5 MPa and 200 kg/m^3 (the old 5000 N/m and 0.2 kg/m^2), strip 3 MPa and 300 kg/m^3, jelly 20 kPa and
  1000 kg/m^3, cable `E` 9.947 MPa and 397.9 kg/m^3 (2000 N and 0.08 kg/m). Pins become attachments to the world of
  stiffness 0. The hammock's box and ball take their masses from their colliders' densities (wood 200 kg/m^3, cork
  373.0 kg/m^3), giving 0.2 kg and 0.1 kg up to the f32 extents.
- An instance may override a part's physics parameters but never its state, which spawns again at rest, as an
  articulation's does.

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
- The step is MuJoCo's semi-implicit Euler (`implicitfast`): `v' = v + h A^-1 (tau - c(q, v))` with damping and
  drive stiffness implicit in `A`, then `q' = q + h v'`. The velocity product `c` stays explicit, which gains energy
  when a long chain whips; a free 20-link chain at 5 ms blows up at the same step in both engines and matches
  MuJoCo's `qpos` to 1e-8 before (`test_stress.py`). MuJoCo's `implicit` linearizes `c` too, but its matrix is not
  symmetric, and SAP's Newton solve needs a symmetric positive definite Hessian, so the limit is the step size: 1 ms
  for such chains, and legged robots at 5 ms are far from it.
- An articulation's links collide with each other only under `SelfCollision`, and never with their parent link
  (`Collision filtering and contact reports`).
- A skeleton whose bodies are all welded by fixed joints to a root no body moves (a URDF ground welded to `world`)
  spawns static colliders and no articulation. As an articulation without coordinates it would cost a tree row and
  bodies per world in a batch, and its contacts would be dynamic pairs searched every step.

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
- Springs (`stiffness` toward `springref`) are explicit forces at the step's start.
- A servo is linearized about the step's end, as MuJoCo's `implicitfast` does. A position servo's error is taken at
  `q + h v`, and the diagonal gains `h gear^2 (h kp + kv)` (`h gear^2 kv` for a velocity servo). Its force is then
  clamped (control range, effort limit, DC saturation) as before. A servo at a limit has no stiffness and adds
  nothing to the diagonal, so the clamp still holds exactly. Explicit, `kv` reverses a light joint's velocity once
  `h gear^2 kv` passes twice the joint's effective inertia. LittleDog's lower legs (4e-5 kg m^2 about the knee,
  `kv` 0.5, 2.5 ms substeps) chattered at +-7 rad/s, bounded only by their 3 N m effort limit. Their joint
  velocities then disagreed with their positions, and a coupled solve such as the sand's took the chatter for foot
  motion. Only revolute and prismatic joints have springs, as MuJoCo's ball joints need a quaternion spring that
  does not exist yet, and only they have actuators.
- `frictionloss` is an interval constraint `|lambda| <= h * frictionloss` on the joint's velocity, in the same SAP
  solve as the contacts and regularized like friction. A viscous or smoothed stand-in would creep without bound under
  a holding load and chatter when stiff; the constraint creeps only at its regularization. An articulation with dry
  friction is therefore solved even without contacts. The constraint sees the damped diagonal, so a joint it holds
  stays held. MuJoCo instead solves its friction loss against the undamped mass matrix and then integrates damping
  implicitly, so a joint at its stick limit still drifts; this is the one place a contact-free Go2 parts from MuJoCo's
  Euler step (under 3 mrad over 0.5 s of flailing; exact to rounding with either damping or friction loss removed,
  `test_go2_mujoco.py`). Matching it would make the stick decision disagree with the velocity the step integrates.
- A DC motor's torque-speed curve bounds its force to `saturation (+-1 - gear v / velocity_limit)` within the effort
  limit, Isaac Lab's `DCMotor`, at the substep's start speed. Go2's motors are motor assets its robot asset attaches
  to its joints (`go2.robot.json`): 23.7 N m and 30.1 rad/s for hips and thighs, 45.43 N m and 15.7 rad/s for the
  calves, Unitree's URDF limits, the saturation torque taken as the stall torque. The MJCF has no such curve, so the
  data belongs to the robot asset, not the import.
- The servo runs every substep (200 Hz at Go2's 5 ms), not at the real motor drivers' kHz rate: the implicit
  linearization above keeps a stiff servo stable at the substep, which is what a faster explicit loop buys.
- A command's latency (`Control.previous`, `Control.delay`) is the engine's, not the trainer's: each substep acts on
  the previous command while the row's remaining delay exceeds half a substep, then takes a substep off it. A CUDA
  training tier runs its substeps inside one Program, so a trainer switching commands between substeps would have to
  step a substep at a time; in the engine, the CPU's one advance per substep and CUDA's substeps in one Program
  agree to 6e-8 rad. Latency rounds to a substep and is at most a control step, since the next command replaces the
  previous one.

A revolute or prismatic joint's range (`JointLimit` lower and upper) is a one-sided constraint at each finite end,
near-rigid and speculative like a contact: every step carries it, and its target velocity lets the joint run freely
until the gap to the stop would close within the step. MuJoCo's soft limit lets a fast joint pass its stop and pushes
it back over the following steps, so the two part where a joint reaches its stop.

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
- A Step is cooked per capacity tier and scalar type, because its capacities are static specializations
  (`world_step.py`). Its storages' extents are dynamic, and nothing is cooked beside the Program: the engine
  allocates each storage the Step's parameters name at the extents the tier's capacities give (`tierStorages`) and
  binds it by that name (`BatchPhysics::create`), refusing a storage of another type or size and naming any the Step
  reads and is not given. The kernels index up to the cooked capacities, which the parameters do not carry, so the
  sizing by name is the one place a storage's extent is decided.
- The training environment (`legged_lab/vernon`) is an rsl_rl `VecEnv` over one batch. On CUDA, torch reads and
  writes the batch's state, command and contact-force storages through DLPack views, so a step copies nothing. The
  ordering relies on torch using the legacy default stream, which serializes with the Step's launches; a torch stream
  of its own would need an explicit event between them. On the CPU the views are copies that the env uploads before
  and downloads after each Step.
- Physics never names a memory home. A GPU batch's storages take `backend::hostReachableMemory`: unified memory
  where the device has it (Apple silicon, an integrated Vulkan or D3D12 GPU), which there is the device's own memory
  at full speed, and device memory elsewhere. A flag on the physics options or the batch header was rejected: the
  home is a fact of the device, not of the caller, and on a device with unified memory choosing device memory only
  loses host access. The batch only submits and finishes, one step in flight, and has no view API: a buffer says
  where its bytes are with the HAL's two capabilities, `DeviceBuffer::hostAddress` (the unified mapping or a CPU
  buffer's address) and `deviceAddress` (an address kernels take, such as CUDA's), and only the DLPack bridge maps
  them to a framework's device type, so no backend enum restates which device a pointer belongs to.
- The wait for a host view lives in the DLPack bridge (`Worlds` in `py_physics.cpp`), the one place that hands a
  raw host pointer to a framework with no queue to order its reads after the step: once it gave a host view, its
  `step` finishes the step before returning. A CUDA view needs no wait, since torch's kernels run on the stream the
  step shares, so CUDA training keeps its step in flight. Per-storage view leases tracked by the batch were
  rejected: a trainer holds its views for the whole run, so tracking only rediscovered the bridge's own fact while
  coupling physics to its consumers. Asynchrony on a unified-memory GPU would need torch to take the buffers as
  device tensors ordered by a shared queue or event, which torch's DLPack import does not offer for Metal.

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
- The index (`ShapeIndex`: sort, ranges, boxes, LBVH) is built by its own Module (`ShapeIndexing`), apart from the
  pair search (`PairFinding`), so the scene queries and the height scan traverse the same index the pairs came from.
  A query index is unswept, since a query asks about the poses as they stand.

## Scene queries

`queries.py` answers batches of rays, shape casts and overlaps (`SceneQueries`, a Program per tier beside the step,
`physics/world/tier<N>_queries_<real>`), as PhysX's and Jolt's scene queries do, for terrain sensing, foot
placement and spawning.

- A query is a ray, or a sphere, capsule or box moved along a direction by up to a distance; a zero distance is an
  overlap test at the pose. It reports the nearest shape it meets, the triangle for a mesh, the distance, the point
  and the normal. A query starting inside a shape meets it at distance 0 with normal `-direction`, as PhysX's
  initial-overlap hits do.
- Rays are closed forms per kind in the shape's frame: sphere and capsule by the stable quadratic root
  `c / (-b + sqrt(disc))`, box and cylinder by slabs, plane, triangle, hull by Cyrus-Beck clipping against its
  facets, and an SDF by sphere tracing from where the ray enters its grown box (Hart 1996), stepping by the field's
  value until it falls under `SDF_HIT`.
- A sphere cast against a sphere or capsule is a ray against the target grown by its radius, in closed form; any
  other cast against a convex shape is conservative advancement (Mirtich 1996) on GJK distances: each step moves by the gap over the
  approach speed along the separating direction, which never passes the first contact, until the gap falls under a
  tolerance (1e-9 in f64, 1e-5 in f32) or the cast's distance runs out. Planes are cast by the support point of the
  query against the plane, an SDF by tracing the query's bounding sphere. Shapes cast against mesh triangles as
  convex triangles.
- Traversal walks the world's static tree, then its dynamic shapes through the LBVH (or every shape of a small world),
  keeping the nearest hit; equal distances keep the first row, so the result is the same on every backend.
- A query sees the shapes whose collision group meets its mask, and passes one body's shapes and one articulation's
  (its row, `model.link`), which a robot's own sensing needs.
- In C++, `PhysicsSystem::query` maps entities to rows and back, grows the queries' storages by powers of two, and
  runs the queries Program on the batch the last step left, so it reads the step's state without a copy. Its
  triangle is the collider's own surface triangle, counted before the packing drops degenerate ones.

## Collision filtering and contact reports

- A shape's filter is its groups, its mask and, on a link, its parent link (`ShapeRows.filter`). Two shapes pair
  when each one's groups meet the other's mask (Bullet's, PhysX's and Jolt's group and mask filter), they are on
  different bodies, and, on one articulation, it collides with itself and neither is the other's parent. MuJoCo's
  `contype`/`conaffinity` map onto groups and mask, and its parent exclusion is the same rule. The parent is a link
  index, not a body row, so the filter survives pool compaction; `APART = -2` stands for an articulation whose links
  never meet. This replaced one link-only group that kept every robot's links away from every other robot's.
- A shape that reports (`ShapeRows.report`) has its touching points written each step by
  `sensing.report_contacts`: per live slot pressed by its normal impulse or at no gap, an atomic counter takes a row
  of the pair's shapes, the point, the normal pushing A from B, and the cone's force on A over the last substep
  (`link_contact_forces`' force). The rows are unordered; the host groups them per collider pair, so the order does
  not matter, and the capacity is the slot count, which no step exceeds. A pull from the device of only the
  reported points replaces a full contact buffer readback, and nothing is read when no collider reports.
- In C++ a `ContactReport` on a collider is written as the step is stored: per other collider the points' mean, their
  mean normal and summed force, and `began`; and the colliders whose touch `ended`. The diff is against the
  component's previous touches, so the System keeps no history of its own. A held batch writes none: training reads
  per-foot contact from `sensors.contact_forces` on the device.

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
- Triangles are one-sided: a surface is solid behind them. A soft contact (a material stiffness, as Menagerie's
  Go2 feet) lets a shape sink deeper than its margin, so its core passes below a face's plane, and GJK then finds
  the face from behind with a normal pointing down that pulls the shape further in; a Go2 trained on stiffer feet
  stalled on rough terrain at 0.07 of 0.5 m/s this way. When GJK's normal opposes the face normal, the contact
  takes the face normal and A's depth along it, as across an inactive edge; when A's deepest point is not over
  the face (`over_face`), the pair is dropped and the neighboring face whose region holds it answers. This is the
  SDF path's rule, which already leaves a point below a triangle's plane or past an inactive edge to the
  neighboring face. A closed mesh or heightmap loses nothing by it; an open mesh is solid on its normal's back side
  only, and a shape reaching it from behind is pushed out through its front.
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

A tet deformable promoted into the pools (`Scene.promote_solid`, architecture.md 7.4) is a particle body per vertex
and its tets as elements over their body rows (`solids.py`), solved monolithically with its contacts. Promotion
takes a deformable spawned into a deformable pool (Deformables, "Pools") and moves it: its tets, rest records,
lumped masses, positions and velocities become the bodies' and the solid table's, and it leaves the pool. So the
rest records have one implementation, the spawn kernels, and a solid promoted while it moves keeps its motion.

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
- A promoted solid's vertices may not be held (pinned, carried or attached); a hold is block descent's, which the
  pools model as a joint or a static or kinematic shape.

## Articulations in islands

`Scene.add_articulation` gives a template a row of the scene's articulation rows (`tree_rows.py`): the lowest free
row of the smallest class it fits, kept until it is removed. The rows' kernels keep each robot's predict, its own rows
and its integration; the islands couple it to the pools (`articulated.py`).

- Each link has a proxy row in the body pool carrying the link's shapes, so the broadphase and the narrowphase are
  unchanged. `predict_bodies` and `integrate_bodies` skip proxies; `pose_links` writes their poses from the
  substep's predict and their twists from `state.v` through the joint columns (`Dynamics.twists` is not written
  by predict). A row has no ground of its own: the scene's shapes are its ground.
- A robot's links pair with each other only with self-collision on, and never a link with its parent link
  (Collision filtering below); its joints and limits already hold neighbors apart.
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
  is iterative. With no cone it goes to `ROW_CLASS`, which no islands kernel launches, and the rows' own solve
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

## Sensors

A row's sensors are given when it is added (`SensorOptions`) and read once per step, after the substeps.

- `kernels.sense` writes the link poses, the link velocities and the IMUs from the row's own kinematics; it is the
  same kernel in a batch and in a scene. Its `SensorLayout` is per topology row, so IMUs and rays are counts per row
  under the layout's capacities, not specializations: rows with different sensors share one launch per class.
- A link's contact force in a scene sums its proxy's cones (`sensing.link_contact_forces`) through the islands' cone
  incidence sorted by body, which `IslandSolve` already builds for its iterative class: per link a binary search and
  its own cones, with no atomics, so the sum is deterministic. It is the force of the last substep: normal and
  tangent impulses over the substep. Torsional and rolling rows are moments and are left out.
- A height ray is a scene query ray (Scene queries below) cast straight down from an offset turned by its link's
  heading (`sensing.cast_rays`), so it sees every shape kind, static and dynamic, as a robot standing on a box or a
  stair sees its top. It passes its own articulation's shapes, which would otherwise read the robot's own feet. The
  step casts after its substeps over the substep-0 index refit at the end poses (`IndexRefit`): the sort stays valid
  since no shape changes world or activity within a step, and the swept boxes are not read after the pair search. A
  workgroup per row strides its lanes over the row's rays, so the launch does not grow with the ray capacity. A miss
  reads `sensing.MISS`. The C++ System takes a scan from a `HeightScan` on an articulation's root, and widens the
  rays' storage axis to the widest scan.

## The world's step

The engine world steps through `PhysicsSystem` (`physics_system.h`), a `Fixed` System running a `ContactStep`
cooked per capacity tier (`world_step.py`): f64 for the CPU, f32 for each GPU backend, one substep.

- The tiers are data, `assets/builtin/physics/world_tiers.json`: each tier's bodies, shapes, pairs, SDF pairs,
  worlds and articulation classes, the substeps and cone every tier shares, and the solver tolerances per real. The
  cook (`world_step.py`), CMake's tier targets and `WorldTiers::load` read the one file, so a tier is added in one
  place; `test_world_tiers.py` holds its solver settings to `SolverOptions.for_real`. The tolerances stay build
  configuration rather than scene settings, since they are tuned per real against the kernels.
- Tiers rather than one Program sized at run time: a Program's scratch is fixed by its capacities, and growing one
  would recook it. Tiers of 16, 32, 128, 256 and 1024 bodies (twice the shapes, four times the pairs, 8, 8, 32,
  32 and 128 SDF pairs, and 1, 2, 8, 16 and 64 worlds) take the smallest that holds the world's rows and its world
  count. The 32-body tier holds one robot of up to 32 links
  and dofs (LittleDog's 13 links and 18 dofs) with all-pairs broadphase; in the 128-body tier its step sorts four
  times the slots and runs the hierarchy's eight radix passes, three times the cost on the CPU. The 256-body tier
  holds a scene of a few hundred bodies and a dozen small articulations (the editor's body drop: 200 body rows and 11
  articulations of up to 16 dofs) without the 1024-body tier's slots. A step finding more pairs or SDF pairs than its
  tier holds is redone from the host rows a tier up. Every tier has SDF pairs, so a world gaining an SDF shape keeps
  its tier.
- Every engine tier cooks cones of six rows, so a material with torsional or rolling friction never changes the
  Program. A training tier, cooked for one batch, cooks the cone the batch's materials make: each cone row is a row
  of every island's Newton work, so six rows double the islands' solve of a batch with plain friction. A tier file
  names its cone, loading refuses a Program cooked for another, and a step refuses materials making a larger cone,
  whose frictions it would drop.
- Worlds are a tier's capacity, not a Program per count. An entity's world is the `PhysicsWorld` of it or its
  nearest ancestor, else world 0; a body row and its articulation row carry it, and a dynamic shape is in its
  body's. A static shape with no `PhysicsWorld` is in every world: its rows are stored once, in a shared static
  tree, and each world with statics of its own gets a tree over its own and the shared leaves, so a broadphase query
  walks one tree per world (`tree.roots`). Free-body gravity is per world. A deformable or continuum takes its
  entity's world and collides only with that world's shapes.
- Material rows are per world: equal materials share a row only within one world (a shared static's row is the
  every-world one). A batch of 4096 robots then holds 4096 rows of the robot's material instead of one, a few hundred
  KiB, and training randomizes a world's friction by writing its rows in place, with no per-world indirection in the
  contact kernels.
- The step's settings are the scene's `PhysicsSettings` (gravity, the still speed, spin and rest time that put a
  body to sleep, and the deformable and continuum steps), saved with the scene; at most one entity holds it, and
  without it the defaults apply. The step devices are the application's (`PhysicsOptions`), not the scene's. From
  Python, `libvcore.physics.Worlds(app, scene, worlds, device)` steps on the device of `app` that `device` names:
  cpu or cuda, or a graphics API, which must be the application's graphics device. A cooked tier's Programs mount
  into the application's assets (`libvcore.physics.mount(app, root)`).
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
- The storages' extents are checked against the Step's parameters at load, and a row the System syncs against its
  storage's row width. The constants within a row (shape kinds, material fields, settings indices, sentinels, brick
  and point chunk, the articulation rows' fields) are written on both sides and not checked.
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
- A collider below a link moves with that link's proxy. Its links meet each other only under `SelfCollision`, and
  other articulations' links as any collider (Collision filtering). A collider on the root is static, as the base
  is fixed.
- A spring or actuator on a joint of other than one degree of freedom, or negative passive dynamics, fail the step;
  the rows' kernels would otherwise apply them per dof.

## Deformables

Deformables are the particle DoF kind (`particles.py`) and element kinds (`elements.py`), derived from their
simulation meshes on the CPU (`physics::DeformableDerivation`, world.md 3), spawned into pools on the device
(`deformable_pool.py`, "Pools" below) and stepped by Vertex Block Descent (Chen et al., SIGGRAPH 2024; `vbd.py`), the
block descent family of architecture.md 7.2. Nothing in the rigid core changes for them.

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
- The derivation builds interior hinges (a non-manifold edge or an inconsistent winding fails the cook), a per-kind
  CSR of each vertex's (element, corner) entries, and a greedy coloring of the graph
  joining two vertices of one element, largest degree first (Welsh and Powell 1967). A color's vertices share no
  element, so they step in parallel, each gathering its own sums with no atomics. Greedy rather than a
  distance-2 or balanced coloring: it is one pass over a sorted edge list, and it takes 6 colors on cloth grids and 4 to 8 on Kuhn tet
  grids, near the 4 that a hinge or a tet forces. The rest matrices and the lumped masses depend on the material, so
  the spawn computes them.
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
- Stiffness damping's ratio grows with frequency, `kd w / 2`, so it is weak at a loaded sheet's low modes. The
  hammock demo's 0.2 kg box on the canvas (`kd = 2e-3` s) bounces at about 6 Hz with a ratio near 4% and comes to
  rest about 2 s after landing. Raising `kd` damps it but slows the sweeps (the block gains `kd/h`), so the demo
  keeps the material's value and its test checks the bodies once they hold still.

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
- A fixed vertex (pinned, or carried by a collider) keeps its place or its carrier's motion: the bound never moves
  it. So a face or an edge with a fixed corner cannot give way to a collider pushed into it, and a kinematic collider
  driven into such a face may close the gap faster than the bound's share, which the bound does not guarantee
  against. A collider pressed into pinned cloth must respond (a body), and the tests of a pinned sheet piercing a
  collider's edge or tip let the sheet settle onto a static collider.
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
  iterations. So the reported sum is scaled by the delivered share
  `alpha = clamp(D.R / |R|^2, 0, 1)`, where `R` sums the contact forces and `D` the momentum the solve delivered:
  `m (x - y) / h^2` over free vertices and every force on fixed ones. One factor for the whole solve keeps each
  collider's direction and torque and makes the total match the deformables' change of momentum; a factor per
  vertex mixes each vertex's element forces into its share and matches it no better.
- The share scales only the slots without a responding frame. A responding system steps on those forces inside
  the sweeps, so its change of momentum is their sum unscaled; scaled, a hinged arm through a curtain reported
  16% less than it lost at 10 sweeps, and unscaled the two agree within 0.2% at every sweep count. A held or
  lagged collider still takes the scaled sum, so it gains no momentum the cloth did not deliver.
- A hard hold to a collider makes its vertices kinematic: inverse mass 0, moved with the collider (`Carriers`). The
  force such a vertex's elements and contacts put on it is the collider's reaction in full and sums unscaled, since
  no solve iterate delivers it. A soft hold (stiffness > 0) is an attachment record and is always to a collider; a
  hold to the world is a pin.
- Coupling with the pools' bodies (`coupling.py`) steps the rigid side first, then the deformables with each
  coupled shape a collider moving from its pose at the step's start toward where the rigid step took it. A
  responding system, a free body or an articulation, is an unknown of the deformables' solve, a block of the sweeps
  (`vbd.BodyPass`, `vbd.solve_systems`): a free body's 6 dofs as AVBD's rigid block (Giles et al. 2025), an
  articulation's joint dofs with the rigid step's mass matrix, drives and damping in `A`, so its joints hold
  exactly. After each sweep's colours each slot sums its records' and carried particles' gradient and Gauss-Newton
  Hessian about its frame's pivot, and each system takes one Newton step on its dofs' displacement `u`, on `A u /
  h^2 + sum_f J_f^T g_f` and `A / h^2 + sum_f J_f^T H_f J_f` (`J_f` a frame's Jacobian to its spin and push). Its
  frames' colliders, records and carried particles move with the step, so the next sweep's vertices see it. After
  the sweeps the displacement becomes the system's change of velocity (`take_systems`). A body solved before or
  after the sweeps, as a response a substep late, fails where the cloth is stiff against its mass: the demo's
  tilted 0.2 kg box leaves the hammock at 1 ms substeps and carries 2.5% over its weight at 0.5 ms, while in the
  sweeps it settles at 1.67, 0.98 and 0.49 ms within 0.2% of its weight.
- Joint coordinates rather than AVBD's per-body joint constraints: those are world-space penalties, which give up
  the reduced-coordinate articulations' exact joints and stability at high mass ratios, and every link of a tree
  then responds with its own inertia instead of its tree's.
- Each frame's colliders' points move at most its room over a substep, `BOUND_SHARE` of the nearest contact's gap
  at the substep's start, the spin's share taken at the farthest point of its trees' root boxes (its reach); the
  contacts' vertices move at most `BOUND_SHARE` of the same gaps, so the two cannot close one. A step back toward
  the frame's given motion is not held to the room: a body pressed into cloth must be able to leave it.
- A system starts each substep from the last one's displacement as far as its rooms allow (`warm_systems`, after
  the detection, which the rooms need), so its contacts persist with the change they made. The block's step is the
  same from any start on its linearized terms; the warm start is for the vertices, which see it before their first
  sweep.
- The body pass runs once per sweep, after all colours, not after each colour: 4 launches per sweep instead of 64.
- The sweeps stop short of converging, and what they leave is dissipative and grows with the impact's speed. A
  0.2 kg box hitting a free 0.4 m sheet, with no gravity, pins or ground, loses 2.3%, 9.5% and 25% of the total
  momentum at 0.3, 0.75 and 1.5 m/s over 10 substeps of 10 iterations, the box stopping harder and the sheet taking
  less than the converged solve. The loss falls to 0.27% at 640 iterations, so the body step is consistent; at a
  fixed number of sweeps, more substeps of fewer iterations gain little (16% at 100 of 1), and 34 of 10 lose 2.8%.
  It is the sweeps' Gauss-Seidel convergence, of the cloth alone and of its exchange with the body, not the contact
  stiffness: from 1e3 to 3e4 N/m the loss stays 25-29%. A hinged arm swept through a curtain loses 14%, 5.9% and
  5.5% of its angular momentum at 10, 40 and 160 sweeps, against 4.6% converged (40 substeps of 40). The
  cloth's damping slows the sweeps rather than the motion: an element's energy is weighted by `1 + kd/h`, so a
  vertex's own system stiffens as the substep shrinks while its neighbours' pull does not reach it within the
  sweeps. Without damping, 100 substeps of 1 sweep lose 4.4%, the converged loss; with the curtain's
  `kd = 2e-3` s they lose 7.8%, while converged the damping changes the loss by under 2%. Condensing the
  contacted vertices into the body's block (their Schur complement, each vertex's system and residual kept from
  its sweep) changed the arm's loss by under 1%: at 1e4 N/m a contact is a third of a vertex's system, so the
  wall the body sees is not what holds it back. Chebyshev acceleration (`VbdOptions.chebyshev`) diverges
  with a body in contact (at 0.85 it reverses the arm), and a coarse correction of patch translations after each sweep, prototyped on the host,
  lowers the loss but stays a correction of the sweeps. A global Newton solve conserves momentum but misses real
  time on the GPU, so the sweeps stay the solver ("Global Newton solve, not adopted").
- Measured against 640 sweeps per substep, over 1 s at 10 substeps in f64 (`scratch/fidelity.py`), with a gate of the
  body's exchanged impulse within 5% and its pose within 1 cm:
  - Quasi-static load converges fast. A box dropped into a hammock passes at 40 sweeps (0.45%, 3.4 mm), and its
    impulse is within 3.4% even at 10.
  - Slow impact converges at about 80 sweeps. A box hitting a free sheet at 0.3 m/s is off by 12%, 8.7% and
    3.4% at 10, 40 and 80 sweeps.
  - Fast exchange does not converge at any real-time count. At 1.5 m/s the impact is off by 175%, 29%, 25% and 10%
    at 10, 40, 80 and 160 sweeps. The hinged arm through the curtain is off by 138% and 3.8% at 10 and 40 sweeps,
    but its reference is itself unsettled (320 and 640 sweeps differ by 20%), because where the cloth slides off
    the bar changes the trajectory.
  - The cloth alone (the drape, one substep from converged references) is off by 2.2e-2, 1.5e-2 and 7.5e-3 of
    the substep's motion at 10, 20 and 40 sweeps, so the slow mode is the body's exchange with the cloth.
  - A frame on CUDA in f32 for one world takes about 20, 32 and 50 ms at 10, 20 and 40 sweeps, whatever the
    particle count, so the execution overhead alone misses 16 ms.
- The coupling senses the articulations' link poses (`kernels.sense`) before and after the rigid step and moves a
  link's colliders between those. A body resting on a deformable ends each step moving up at about
  `g dt (N - 1) / (2 N)` for `N` substeps, and the next rigid step's gravity takes it back: gravity enters at the
  step's start and the deformables' push over the step.
- Each family keeps its own solver and they meet in this coupling layer (colliders, contact records, reactions,
  attachments), rather than one solver taking every kind: the deformables' solve takes the responding systems as
  blocks in their own coordinates, and MPM would still couple from outside it. A stiff pair gets a tighter exchange
  instead: a grasped soft solid is promoted into Newton-SAP's island (architecture.md 7.4).
- An attachment holds a vertex at a point in a collider's frame by a spring `k/2 |x - target|^2`, the target where
  the collider is at the substep's end. It is a record in the vertex's contact row, written after the detections,
  so the solve takes it as one more own item and binds no table of its own: the solve already binds 16 storage
  buffers, OpenGL's portable limit. It replaces the row's last contact when the row is full, and a vertex has at
  most one attachment, so each row has one writer. Its reaction is in its collider's. The displacement bound still
  holds an attached vertex, so a collider dragging it away from its carrier is followed only as fast as the bound
  allows. `DeformablePool.release` lets a deformable's attachments go; their rows stay its own until it despawns.

### Self-contact

A deformable spawned with `self_contact` collides its surface with itself, its disjoint parts included, by the same
Offset Geometric Contact (`self_contact.py`): the energies, friction and bounds of collider contact with a moving
deformable primitive on the other side. It is a flag of the spawn because its bound caps every surface vertex's
speed, not only those near a collider; a tier holds self-contact tables only when one of its spawns asks for them.

- Self-contact pairs a world's self-colliding deformables with each other as well as with themselves. The tables
  (the faces' and edges' neighbors, the tree) stay each deformable's, from its derivation, which builds them only
  for a manifold surface; a spawn writes its tree's node range at its deformable slot (`SurfaceRows.trees`), and
  each primitive walks every slot's tree of its world, the root box culling a tree it does not reach. Two levels
  rather than one tree over every spawned surface: the cooked trees only refit, a spawn writes one row, and a world
  holds at most `blocks` deformables (16 in the larger tier), so the scan of the root boxes is short. Across
  deformables no primitive shares a vertex, so the pairs' predicates and bounds are the self pairs' unchanged, and
  two parts spawned apart step as one derivation of both does (two jelly cubes agree to 1e-4 m after 1.5 s). A deformable without `self_contact` meets no
  deformable, since the bound caps every surface vertex's speed.
- Two 20 kPa jelly cubes of 0.2 m stacked on the ground topple: each resists tilting with about 13 N m/rad, in series
  6.7, while the upper's weight 0.3 m up tips it with about 23.5 N m/rad. Without a floor their contact keeps the
  pair's horizontal momentum, so the engine's test drops a free canvas sheet onto the hammock's instead.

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
- The candidates come from a deformable's SAH tree over its surface faces, built by the C++ derivation and stored
  in `.cooked.vderived`, so its order is cook-time data. At the substep's start every tree of every world refits one
  height at a time, leaves first, a launch per height over the nodes the spawn sorted by height, so each launch
  finds its nodes' children done. A face lists the edges and vertices whose lowest face it is, so a tree walk meets
  each primitive once.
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

### Global Newton solve, not adopted

The deformables are solved by the sweeps, not by a global Newton solve of the same incremental potential. A Newton
solve was built and measured (its code is in `scratch/removed_w2c3/`) because the sweeps' residual is dissipative
and more sweeps barely shrink it ("Contact against colliders"), while MuJoCo, Drake and IPC solve every coupled
unknown in one Newton solve. It was more accurate, but it missed the real-time gate on the GPU by 30 to 55 times,
so it was dropped.

- The solve was preconditioned conjugate gradients on exact Hessian products: each element's Gauss-Newton or
  projected Hessian, and each contact's `K (x) c c^T` on the relative move of its two contact points, gathered per
  vertex with no float atomics. It was preconditioned by block Jacobi plus a coarse level of up to 21 patch
  translations per world. Its line search was on the slope, within the displacement bounds, and each Newton
  iteration was followed by one sweep, which handles the barrier's and friction's nonlinearity.
- Accuracy was measured as one substep from a converged reference's own state, as a share of the substep's motion
  (`scratch/d1_local.py`), at 10 substeps in f64. A trajectory over many frames is a poor measure: a kicked
  cloth's wrinkles amplify small differences.
  - 40 sweeps miss a free sheet by 2.9e-3, a pinned curtain by 7.2e-3 and a sheet draped on a box by 7.5e-3, and
    change the free sheet's momentum by 5.2e-4 per substep.
  - Two Newton iterations with 16 patches, each followed by a sweep, miss them by 9.6e-5, 3.9e-4 and 1.4e-4, and
    change the momentum by 8e-6.
  - On a resting stack the sweeps settle to 1.2e-9 m/s, the Newton solve to 7.0e-5 m/s.
  - At equal position error the sweeps break momentum about two hundred times more, because Gauss-Seidel's error
    is local and unbalanced.
- The gate was a frame (10 substeps, f32, CUDA) of at most 5 ms for a 17 x 17 sheet draped on a box and 16 ms for a
  49 x 49 one, at the accuracy above. The sweeps, as one Program, take 11.8 and 14.8 ms. Newton missed every way
  it was run:
  - Driven from the host, a Newton iteration's phases were separate launches. The substep is launch-bound (an
    empty launch costs 1.3 us inside a Program and 11 us from the host), so a frame took 182 and 919 ms.
  - Fused into one launch per world (a 64-lane workgroup with storage barriers between phases and sums in
    workgroup storage), a frame took 174 and 888 ms, and still 86 and 588 ms without the coarse level.
  - A world's solve is serial over a single workgroup: a few hundred conjugate gradients iterations per frame,
    each a chain of barriers, on one multiprocessor. A single world cannot fill the GPU this way, and splitting it
    across workgroups brings the launches back.
- The sweeps' dissipative exchange with coupled bodies stays open. It is handled where it matters by taking the
  bodies into the sweeps as blocks ("Contact against colliders").

### Pools

The deformables of every world live in one set of pools (`deformable_pool.py`, world.md 5), stepped by one substep
Program per capacity tier (`vbd.DeformableTier`), whatever meshes are spawned.

- Every pool is world-major slabs: world `w` holds rows `[w n, (w + 1) n)` of a pool of `n` rows per world, and the
  host gives a deformable rows from its world's free lists, first fit. Slabs rather than one free list over the
  batch: a world's rows stay contiguous whatever the other worlds spawn, so its result does not depend on the batch
  and a reset rewrites only its slab, at the price of a capacity per world.
- The element table holds every world's solve rows, then the surface faces, then the edges; the contact table the
  particles, then the faces, then the edges, so a surface element row and its contact row differ by one constant
  (`DeformableTier.shift`). An empty row has corner -1, which every kernel skips.
- A spawn (`DeformableSpawn`: a derivation, its rest positions, a material, a pose, drag, holds and the self-contact
  flag) uploads the derivation's arrays as they are into staging storages at one world's capacities. The spawn
  kernels write the particles, each element's corners and rest record, the masses gathered over each vertex's
  elements, the surface rows and self tables offset into the pool, and the holds. A despawn empties the rows. Only
  the deformable's rows change, so the rest of the batch steps on unchanged.
- The material is a row of the spawn, read only by the spawn kernels: the records hold the Lamé parameters,
  stiffnesses and damping it gives, so the solve binds no material table and a material edit respawns.
- The spawn and clear kernels write the tables the substep only reads (`ElementRows`, `VertexElements`,
  `ColorRows`, `SurfaceRows`, `Carriers`), so those params declare every field read_write and every kernel takes
  them whole. A params field's access is part of its type, so a read-only view for the substep would take a
  second params type per table. Read-only views bought nothing measurable: on CUDA in f32, a tier-1 step of a
  32x32 self-contacting cloth takes 1.96 ms either way, within the 0.012 ms between runs. Vulkan's `NonWritable`
  decoration is unmeasured.
- After each spawn or despawn a counting sort on the device orders the particles by color, and the tree nodes by
  height, so a color's launch covers that color in every deformable of every world. A tier holds a color count (8
  by default, `fitting_tier` takes its spawns' largest), and a derivation with more fails its spawn. Sorting at
  spawn rather than per step: the order changes only with the topology.
- The settings are split: one global row (`settings`: the substep, contact stiffness and radius, query radius,
  friction and Chebyshev's estimate), one row per world (`WORLD_*`: gravity and the ground plane), and drag per
  particle. Worlds of one Program differ in gravity and ground and deformables in drag, with no re-cook.
- Detection runs every substep in every world. A world without a ground skips the plane, and its vertices are
  bounded by their colliders and self distances alone.
- Each world has a tier's collider slots and responding bodies. The collider tables of every world's slots pack
  into one table, world-major (`collider_tables` over `pooled_colliders`), which the host rewrites when a world's
  colliders change, so the kernels bind the same tables as for one world.
- The device computes the rest records: a triangle's inverse in closed form, a tet's by cofactors. Each tet field
  is within 2 ulp of the exact rational value over every row of the demos, and every record within 4 ulp of the
  Python cook's but the tet volume, which the cook had 7 to 11 ulp from exact. Given the cook's records the pooled
  step is bit-exact with the per-asset step; as spawned the demos agree to 1e-9 over 60 steps (the jelly cube to
  1.1e-9), contact amplifying the records' differences.
- The pools' users take deformables from spawns. `coupling.MeshDeformables` holds spawns, and its coupling's
  solver is a one-world pool fitted to them and to its shapes, the colliders posed where the shapes are before the
  spawn. `Scene.promote_solid` takes a spawned tet deformable from its pool ("Promoted solids"), so the records
  have one implementation.

### In the engine

- The engine steps the pools' tier Programs (`deformable_tiers.py`, from `assets/builtin/physics/deformable_tiers.json`,
  f64 for the host and f32 for a GPU), not a Program per asset. `DeformablePools` binds a tier's substep, spawn,
  clear and reactions Programs to one set of storages (`BatchPhysics`) and reads every row field it writes from the
  world file's layout by name, failing on a missing one, so the layout is data rather than constants duplicated in
  C++. A deformable is a prefab's entry (world.md 2), cooked into a `.cooked.vderived` whose `rest` points the spawn places.
- The pools start on the smallest tier. A spawn that does not fit moves every deformable to the smallest tier that
  holds them all (`DeformablePools::rebind`) with their positions and velocities; each keeps its id, and its ignore
  bits move with its block. Moving on overflow rather than failing, or keeping a pool per tier: only a spawn pays
  for it, a step binds one set of Programs, and the tiers stay a cooked list. Only the larger tier (2048 particles
  a world) has self-contact tables, so a deformable whose prefab entry sets `self_contact` (false by default) moves
  the pools to it.
- Attachments hold the vertices in their boxes at rest (`pointsInBoxes`). The rest points are the stored f32 mesh's,
  so a box drawn on the mesh's own coordinates may miss them by a rounding: each box grows around a point by 1e-6
  times the larger of 1 and the point's largest coordinate, above f32's 6e-8 relative step and below any mesh
  spacing. A hold that takes no vertex fails the spawn. A hard hold to a body is to the slot of its
  lowest shape row, which the System pins to its world's first slots ahead of the nearest colliders; a body without a
  collider cannot hold a deformable. The deformable does not meet the colliders it is held to.
- The System places a deformable when it comes and again when its `Deformable` or `DeformableAttachments` change;
  it does not follow its entity's pose after that, as the spawn places the rest mesh and nothing after.
- A closed mesh becomes a solid by a BCC lattice (Molino et al. 2003, "A crystalline, red green strategy for
  meshing highly deformable objects"): a grid over the mesh's box padded by one cell, plus the cell centers, and
  4 tets around each face between two face-adjacent centers, all congruent, so no sliver needs repair. A tet
  stays when its centroid or any corner is inside the mesh (generalized winding number above one half, Jacobson
  et al. 2013, which tolerates holes and self-intersections) or when it holds a render point: carving by
  centroid alone left about half the bunny's points outside the cage. A box is a Kuhn grid instead, which
  matches its faces exactly.
- The carve sums every triangle's solid angle at every lattice point and centroid, in parallel, rather than the
  fast winding number's dipole tree (Barill et al. 2018): the tree's approximation moves points near the surface
  across one half, which changes the carved mesh, and a cook-time cost of queries times triangles is acceptable
  at simulation resolutions.
- A point's tet is the one whose least barycentric weight is greatest, the lowest index among equal ones
  (`TetMesh::enclosing`), both for the carve's anchors and for the embedding. On a face two tets share, the
  weights rather than the tet order decide, as in the reference.
- A render mesh is any surface at the deformable's node, embedded by one rule per simulation mesh kind
  (`embedOnSheet`, `embedInSolid`, `embedOnRod`) into four particle corners and weights, a rest offset and a rest
  axis. A vertex within 1e-6 of the particles' extent from a particle is that particle. Otherwise a cloth vertex
  takes its nearest triangle's barycentric weights and the gap as its offset; a solid's blends its enclosing tet's
  corners; a rod's keeps its offset from the nearer particle of its nearest segment (by that particle's normal
  plane), turned by the least rotation from the rest tangent (between the previous and next particle) to the
  current one. The generators' render surfaces (a two-sided sheet, a box's boundary, an 8-sided tube) are plain
  surfaces through the same rule, so a generated and a modelled render mesh take one path, and the render mesh
  keeps uvs and detail the simulation mesh lacks.
- Colliders are run-time data, not cook-time: the substep specializes on a `ColliderCapacity` (colliders,
  vertices, triangles, bodies; tree nodes and neighbor entries follow from the triangles), and every collider
  table is padded to it. A slot past the live colliders has an empty tree root, which the kernels already skip,
  so a world with spare capacity steps bitwise as a fitted one (test_deformable_contact.py). The engine's assets
  hold 16 colliders, 2048 vertices, 4096 triangles and 8 bodies. Baking colliders instead would mean one Program
  per scene and a collider entity list kept in step with the asset by hand.
- `deformable_colliders.h` builds the contact meshes in C++ from `ColliderShape`, so the cooker needs no hull
  code (its Python has no SciPy): a box's 12 triangles, a sphere, capsule or cylinder as the hull of surface
  points whose faces sag at most 2% of the radius inside it (a subdivided icosahedron, rings of
  `ceil(pi / acos(0.98))` points), a hull's facets fanned, a mesh's, heightmap's or signed distance shape's
  triangles near the deformable. A signed distance shape meets them as the closed mesh its field was cooked from,
  so every collider kind but the plane (the ground) reaches the deformables and the continua through the one
  nearest-triangle query, and the continua need no field sampling of their own.
  `colliderTables` mirrors `deformable_contact.collider_tables` and `validate()` its invariants.
- The deformables step at their own rate. They step once per coupling interval (`PhysicsOptions::deformable_step`,
  1/60 s by default), over the rigid steps that make it up, and they may run on another device than the rigid
  world (`deformable_device`).
  - Why: the editor steps the rigid world at 1 ms. Stepping each deformable with it cost a call per millisecond,
    and on a GPU a call costs about 2 ms whatever the deformable's size. In the demos the rigid world took about
    0.2 ms of each millisecond and the deformables the rest.
  - Measured with the rigid world on the CPU at 1 ms, in wall time per simulated time, excluding warm-up: the
    strip curtain 0.9 on Vulkan and 1.9 on the CPU (3.1 before), the cable 0.58 and 0.19 (1.1 before), the jelly
    cube 1.0 on both (1.6 before), and the hammock 3.8 and 6.9 (6.9 before). The hammock is bound by its coupled
    substep (below).
  - Small deformables run faster on the CPU than the GPU: the cable is 0.19 on the CPU against 0.58 on Vulkan. The
    editor takes the GPU whenever its graphics backend has the cooked deformables.
  - The cost of a longer interval: a body that rests on a deformable moves without its support within the
    interval, and the deformable corrects it at the end. A free body falls about 1.4 mm in 1/60 s.
  - An interval selects its colliders and records each one's entity, body pose and geometry when it opens, so
    rows that are repacked within it do not move its colliders. A collider that goes within an interval stays where
    it was, with no body to take its reactions. A deformable that comes waits for the next interval.
- When an interval opens, the System picks a deformable's colliders (`selectColliders`): every shape row whose
  box, grown by its body's sweep over the interval, meets the particles' last box grown by the contact query and
  their fastest speed times the interval. The nearest by center take the capacity; one that does not fit is left out. Shapes on one
  body form one responding body. Planes are not meshes: the plane nearest the box's lowest point along its normal
  becomes the substep's ground through `settings`. A surface's mesh holds the triangles within the grown box
  grown again by its half size, and is rebuilt only when the particles leave that region, so the tables change
  only when the picked shapes or their meshes do. SDF shapes are not met.
- The System steps a deformable after the rigid tiers that close an interval, as `coupling.py` does after each
  step. The colliders move from their bodies' poses when the interval opened to those at its end. A free body
  responds within the substeps: its row's velocities and pose change, and it wakes when pushed. An articulation's
  links respond within the substeps too, as one block of the sweeps over the tree's dofs: `CloseColliders` builds
  each world's systems on the device (`assemble_systems`, which the continua share) from the rigid step's tree
  tables, and `respond` adds the `taken` velocities to the tree's `v` and integrates `moved` into its `q`
  (`take_articulations`). Link poses come from the sensed `link_poses`, since the proxy rows hold where the last
  substep started.
  - `respond` senses the links of each tree it moved again (`sense_articulations`, `sense`'s kinematics over the
    tree's joints and frames), so the next interval's colliders start where the response left them. Why: the take
    moves `q` after the rigid step sensed it; with a foot resting on sand the stale poses are about 0.1 mm off per
    5 ms interval, and a held opening has no host kinematics to correct them. The System tracks which tier and row
    hold a tree's current link poses (`Tree::sensed`), and stages host poses only for trees the components moved
    or that changed row.
- **The pools view the rigid step's storages.** `rigid_views` (`pool_tables.h`) names, for each rigid or tree
  storage a pool's Programs read, the rigid batch's storage it is (`state.q`, `model.link`, `shapes.geometry`,
  `topology.*`, `dynamics.*`, `tree_state.*`, `sensors.link_poses`, ...) and whether `respond` writes it. A pool on
  the rigid step's device binds those storages themselves (`BatchPhysics::share`), so nothing passes through the
  host: the rigid step's rows are the colliders' poses and the responses land in its state. A pool on another
  device mirrors them, copied in before `open` and `close` and the written ones copied back after `respond`,
  converting the real type. Why: host copies of rigid rows, tree tables and responses (`setRigid`, `setTrees`,
  `readResponses`, `takeArticulations`) each read the device per interval and duplicated the rigid layout in C++;
  the views keep one layout, the cook's, and reduce a held world's coupling to Program runs.
  - `share` checks every storage's dtype, rank, memory kind and shape before binding any, and rebinds only when a
    storage's memory or shape changed, so a step that shares the same rows again costs nothing.
  - An opening reads the rigid storages before the interval's first rigid step has run, so as coupled items exist
    and an interval opens (or there are no bodies, and so no rigid step) the System stages the rows into the fitting
    rigid tier first, `link_poses` from the articulations' state where no step sensed them. The System reads the
    rigid rows back after the interval closes, as `respond` changed them.
  - Two batches do not order their Programs after each other's submitted work, so the rigid step finishes before a
    pool runs (`BatchPhysics::run` waits). Ordering across batches on the device would be a VernonDSL change.
- **The device's extents are the only source of an opening's regions.** `respond` bounds each world's particles
  (`bound_worlds`) and the continua's points (`bound_points`) where the interval ends, with their fastest speed, into
  `coupling.extents`; an opening reads them (`readExtents`, a negative speed for a world with none) and unions the
  host bounds of only the items arriving in it. A deformable's region reaches the query distance plus its speed over
  the interval, a continuum's its spacing plus that, and a bed's a spacing more across, for the shift it may make.
  Why: the host's copy of the particles is stale while held, and one source keeps the held and unheld selections
  the same. A rebind reruns an opening, which reads the extents again.
- **Held worlds step their coupled items on the device.** `hold` packs and stages, then runs the due openings with
  the components, which spawn what the components give; `advance` opens an interval that is not open from the
  device's extents and poses (`heldPoses`, which reads the rows only when a world left the region its library
  holds), submits the rigid step, and on a closing step finishes it and steps the pools; `release` reads back and
  stores the rigid rows, then the selections and the pools' state. Each family's interval is explicit state
  (`Interval`: open, elapsed, repacked) rather than counters spread over `run`, so both modes open and close by one
  rule. While held, an opening takes no new items from the components: they are the caller's to change on release.
  - The components' forces (`RigidMotion::force`, `Articulation::tau`) act for one step, so `hold` gives them to
    the first held step and then zeroes `model.wrench` and `control.force`, which hold what callers write after it.
    Keeping them on the device instead would push every held step: a foot pushed once at hold ploughed 9.6 cm held
    against 0.25 cm unheld.
- **The response dofs are the System's.** A body row's response moves 6 dofs for a free body with mass, its tree's
  dofs for a link of a tree with mass, and none otherwise (`setResponseDofs`); `DeformablePools::respondsWithin`
  takes the shorter coupled substep when any selected row moves between 1 and the tier's width of dofs, so the
  decision needs no tree table on the host.
  - Links replaced a wrench over the next interval: the lagged wrench let a link sweep through cloth a whole
    interval before the cloth pushed back, and its angular impulse book failed by the last interval's share. Within
    the step the hinged arm's book closes to the impulses the cloth took.
  - A system whose first frame's body is another than at the last build drops its warm start (`SystemOwners.body`),
    since its dofs then mean another body's motion; the systems keep their rows while the selection does. The step rewrites `settings` when the step's `dt` changes, since the
  substep `h` and the drag's decay `exp(-drag h)` are cooked into them.
- A step runs the fewest substeps none longer than the cooked one (1/600 s), whose stiffness and iterations the
  cook holds stable, so the editor's 17 ms intervals of 1 ms steps run eleven. While a system with dofs responds
  within the step (a free body with mass, or a link of a tree with tables) none is longer than 0.5 ms either
  (`DeformablePools::longest_coupled_substep`): its response lags a substep (`respond_colliders`), and at 1 ms
  substeps a 0.2 kg box landing at 2 m/s on the hammock gains energy until the cloth explodes. A robot touching
  cloth therefore steps it at 0.5 ms substeps. A substep costs about 2.5 ms for a 300-particle cloth on the CPU, most of
  it in the ten sweeps: each colour's launch is one thread there, as a colour of a few dozen vertices is far below
  the CPU device's invocations per runner, and waking workers costs more than it saves at that size.
- A deformable draws through the renderers at its prefab node, each as the `DeformedMesh` geometry kind
  (geometry/design.md). `spawnResources` builds a renderer's record from its mesh and the `.cooked.vderived` embedding of
  that renderer, keyed by node and renderer, so the prefab's instances share it as they share static meshes. `spawn`
  gives each renderer's entity the rest particles as its `Deformation`, so it draws before the first step, and
  `DeformedBy` the node, a relation whose reverse index lets `DeformablePoses` find a changed `DeformableState`'s
  renderers and write the particles into each one's `Deformation`, in its own frame. The renderers are entities of
  their own because a node may have several, each embedded on its own.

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
    momentum scale (Castro et al. 2022's criterion) or 16 iterations. At 4 the footing (Validation) met twice the
    resistance, though the substep took half the time.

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
- **Precision.** A world without an explicit precision takes f64 on the CPU and f32 on a GPU, as the cooked
  Programs do; on CUDA the substep runs about 3 times faster in f32. Two parts of the solve depend on f32 holding:
  - A face contact's normal is the face's. Points rest tens of microns from a face, where the gap from the nearest
    surface point spans a few f32 spacings of the positions and points anywhere: normals turned up to 90° made the
    footing meet 15% more resistance at 3 cm spacing and 50% more at 1.5 cm than in f64. Near an edge or corner the
    gap is the normal only beyond 1% of the margin, and the feature's pseudo-normal within it.
  - The node blocks are inverted at unit mean diagonal. A node at the material's edge weighs down to 1e-13 kg, and
    its block's determinant, near the cube of that, flushed to zero in f32 and turned the solve NaN.

  With both, f32 meets the footing within 4% of f64 at 3 and 1.5 cm. Rounding the f64 state to f32 between steps
  changes nothing, and the material update in f32 is within 1 Pa of f64.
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
  - The agreement holds at `cfl` 0.5 only: `k` from 3 to 5 cm rises from 41 at `cfl` 1 to 55 at 0.0625
    (reports/physics/continuum.md, Substep convergence). Two causes are known, neither fixed. A contact gap runs
    from a point's center, so a body leaves half a point spacing at every surface it rests against. Sand, which
    carries no tension, spreads into those gaps: the two-cell slab slumps by about a quarter of its height before
    the footing arrives, by an amount that depends on the substep. Gaps from the point's surface (half the cube root
    of its volume) stop the slump but break the liquid tests' floating and sinking. The second cause is that each
    unconverged solve adds resistance, so smaller substeps meet more of it. With the slump gone, 64 iterations
    still leave a 17% spread between `cfl` 0.5 and 0.125.
- **Bodies in the solve.** The responding bodies are unknowns of the same solve as the nodes, as the paper's rigid
  bodies are, rather than a response a substep behind it:
  - A system is one unknown block: a free body's change of velocity (6 dofs, spin then push of its center), a
    particle's push (3), or an articulation's `dq/dt` change (its tree's dofs). Frames are the colliders' bodies
    and links, and a frame's velocity change is `J` times its system's.
  - An articulation's inertia `A` and motion columns are the rigid step's last substep's (`kernels.Dynamics`):
    `A` holds the armature, the joints' implicit damping and the servos' stiffness, so the sand meets the tree as its own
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

### Continua in the engine

- A continuum is a `Continuum` component on a placed entity: a region (a box, sphere or capsule, centered on the
  entity) and a material asset. A prefab names it in `continua[]`. Its kind comes from the material's sections:
  `granular` (a friction angle) makes sand on the `elastic` section's Young's modulus and Poisson ratio, and
  `density` gives the points' mass. All continua of a world share `PhysicsSettings`' grid (`continuum_spacing` and
  `continuum_per_axis`), since one grid holds them, and so they meet through it: a sand heap dropped on a bed of
  the same world lands on its top points. Mixed MPM models sand alone, so continua of a world differ only in their
  sand's parameters; the elastic, liquid, snow and clay kinds stay in the explicit NumPy step.
- `continuum_tiers.py` cooks, per precision, Mixed MPM capacity tiers (`continuum_tiers.json`): worlds, points,
  blocks, regions, the lattice a spawn samples, and the coupling's colliders, vertices, triangles, bodies, dofs per
  tree and library entries. No Program is cooked per asset or per bed. `ContinuumPools` binds them as
  `DeformablePools` binds the deformable tiers, and rebinds to a larger tier when a spawn does not fit, carrying the
  points' state.
- **Regions are sampled on the device.** The host stages a region's kind, pose, velocity, cell counts and material
  row; the `spawn` kernel places `per_axis` points per cell over the region's lattice and keeps those inside it. A
  round region's inside test is integer: a lattice offset `2i + 1 - n` is inside when its squared length is at most
  `(2r / step)^2`, so the CPU and the GPUs keep the same points. A box takes `max(round(2h / step), 1)` cells per
  axis (half to even, as numpy rounds).
- **Rows are per world.** A world's points, regions and blocks are contiguous rows, its grid keys carry its world
  bits, and its world row holds its gravity, ground plane, ground friction and least node mass (`1e-6` of its
  heaviest region's point). A library plane sets the ground on `open`; the host rewrites every world row (gravity
  and least mass) before each `open`, so a world without a plane keeps no stale ground.
- **A world steps as it would alone.** Each world takes its own Anderson weights: within a color the sorted cells
  and cones are in world order (the block keys are world-major and the color sorts stable), so a table of each
  world's first cell and cone per color lets `DOT_GROUPS` workgroups per world sum its normal equations over its
  own entries, in an order its entries alone fix. With one world that order is the old global one. A bed steps bit
  for bit alike beside a box of sand or a denser sphere. A pool-wide mix, or a least mass from the heaviest point
  of any world, let one world's contents change another's step.
- **A world stops on its own residual.** Each world's residual is normalized by its own mass, and it stops below
  `tolerance` after `least_iterations` sweeps, or at `iterations`. Every sweep kernel skips a stopped world's
  entries, so a world takes the sweeps it would take alone. The sweep launches are indirect, sized on the device
  from the live counts (a color's corner and run grids take the largest color), and are emptied once no world
  sweeps. An emptied chunk still costs its launches (1.15 ms for 12 sweeps on CUDA), so with a tolerance the host
  reads the worlds' grid back after each chunk and stops once it is empty. The read waits for the queued work
  (about 0.5 ms), so a step without a tolerance never reads.
- **The solve is three Programs.** `step` assembles and opens the solve, `sweeps` runs `chunk` sweeps (12 by
  default, whole rings of `anderson + 1`), and `results` writes back. The host runs `sweeps` `ceil(iterations /
  chunk)` times. Unrolled into one Program, 100 sweeps were about 3400 launches, a 558 MB manifest and a 24.7 GB
  cook. `Mix.done` counts the sweeps before the running chunk, so the residual history, the ring's fill and the
  sweeps after a mix line up across chunks; the assembly storages the results read (`SolveRows`) outlive the
  opening Program.
- Rejected: one workgroup per world sweeping in a loop, a storage barrier after each color. On the 1,600 live cells
  of a 0.6 by 0.6 by 0.12 m bed, 12 sweeps of the cells took 6.3 ms in one 256-lane workgroup and 10.6 ms in a
  1024-lane one, against 1.7 ms as 96 launches on CUDA: a color's pass is bound by the latency of its loads, which
  only more workgroups hide.
- **Selection.** `open` selects each world's colliders on the device from its library entries: shapes whose box,
  grown by their sweep over the interval, meets the points' box grown by the contact reach
  (`CONTACT_REACH` spacings, the reach at which a point takes a cone) and the fastest point's travel. A collider
  further away than that cannot touch the material in the interval, so a body falling onto a bed becomes a
  collider only on its last approach.
- **Bodies in the solve.** Free bodies and articulation trees are unknowns, as in Python. A free body's system is
  built on the device from its rigid row. An articulation's is built on the device from the rigid step's packed
  inertia, inverse, motion columns, dof links `(first, end)` and tree sizes, which the pool views as the
  deformables do (`rigid_views`); a tree with more dofs than the tier's width gets no dofs, a held system the solve
  cannot move. A rigid row's `link` is `(tree row, link)`, and `link_poses` is per tree per link. After the step
  `respond` gives a free body its response, and a tree its `taken` velocities and integrates `moved` (additive for
  revolute and prismatic dofs, the quaternion product for ball and free joints), in the rigid step's own state.
  The deformables build and take the same systems with the same device functions
  (`deformable_coupling.assemble_systems`, `take_articulations`).
- **One collider table writer.** `pool_tables` writes both families' libraries and slot rows: shapes and their
  meshes at the capacity the tier's storages give, the angle-weighted pseudonormals of
  their edges and corners (continua only, for signed distances), and `shape_friction` per shape from its material
  (continua only; a deformable's friction is per slot). Both families' capacities derive from the storages'
  leading extents, so no capacity is written twice.
- **Storages resize along dynamic axes.** `BatchPhysics::resize` changes any axis that every Program reading the
  storage declares dynamic, and refuses a fixed one before releasing the old memory. A tier fixes the per-tree link
  count no more than the tree count, so a robot with more links than the cook's placeholder binds without a
  re-cook.
- Continua step at `PhysicsOptions::continuum_step` (5 ms by default) on `continuum_device`. At 10 ms LittleDog's
  feet keep sinking, 43 mm over its second second standing, though its tree is an unknown of the Mixed MPM solve
  and Gate 3 passes at 10 ms: there the robot steps once per interval, while the engine's ten 1 ms rigid steps run
  PD and gravity without the sand's support until the interval closes. A longer interval needs those rigid steps to
  carry the sand's support, with the solve's systems starting from minus that support's velocity so the sand still
  delivers exactly its cones' impulses.
- In the engine a 1 kg box dropped on the 1.08 by 0.6 by 0.12 m sand bed, and a slider foot pressed into it,
  settle about 2 cm deep, and the sand bears their weight within 3% on the CPU, Vulkan, DirectX and CUDA (9.807 N
  of 9.81 N on Vulkan). On a
  0.8 by 0.3 m bed the sand flows out sideways around the 12 cm box, which still sinks 4 mm per 0.1 s at 0.3 s and is
  borne 3% short of its weight.
- **A robot-local bed follows its robot by whole lattice cells.** A `Continuum` that is a `bed` (an upright box, one
  per world; a prefab's `"bed": true`) follows `follow`, a body or a link. As an interval opens, the device shifts its
  window one cell along each of its axes where the followed origin lies more than a cell from the window's center
  (hysteresis of a cell); the points the window leaves behind empty their rows, and the cells it enters take the
  bed's free rows in order (per world, by a lower bound in the globally compacted free list), placed at rest on the
  spawn lattice. Shifting by whole cells keeps the lattice, so a bed at rest stays at rest; a fractional shift would
  resample it. The bed's rows hold `2 (nx + ny) nz` more than its cells, an along and an across column at most per
  shift. The device decides (`shift_beds`, in the `follow` Program each opening runs while a world has a bed) from
  the rigid rows the pool views, a link from `link_poses` since its row lags a substep; the host writes only the
  bed's rows, material, cells and followed body (`BED_FOLLOW`), and the device owns the window (offset, shift, the
  free rows and the shortfall). Why: a host decision needed the followed pose on the host each interval, a read in a
  held world; worlds that do not shift skip the row moves, so the cost is the Program's launches. A robot at 0.2 m/s
  shifts every 75 ms on 1.5 cm cells. The window's box plus a spacing bounds the bed's collider selection, and the
  host reads the window back (`bedWindow`) only when a rebind carries the bed to another tier.
- **Frictionless walls stand for the sand beyond the bed.** Four vertical walls in the world row, through the
  window's outer points (half a pitch inside its box), take a contact slot each (collider `-3 - k`, friction 0) and
  bound the end-of-step projection. Points settle until their centers touch a boundary, so walls at the box's faces
  let the edges spread half a pitch and a shifted strip collapse at up to 0.4 m/s; through the outer points they hold
  a bed whose bottom points' centers lie on its ground at rest, so a bed is placed so (its box half a pitch below
  the ground). A point leaves only
  past the box, half a pitch beyond the walls, so rounding never empties one the walls hold. Without walls a 0.18 m
  bed's edges slump more than a pitch in 0.3 s. The number of points is not conserved once feet churn the sand: the
  cells entering and leaving are counted independently, as the bed stands for an unbounded field.
- **A bed is a window over the sand, not a child of its body.** A transform parent would carry the material with the
  trunk, put the MPM grid in an accelerating, rotating frame (inertial forces, gravity turning with the trunk) and
  resample the points every step; the window moves over material that stays in the world, by whole cells. The bed
  is the training special case (memory bounded per world, footprints forgotten past the window). Persistent terrain
  generalizes it to world-anchored tiles that activator entities wake and that sleep with their state, the
  neighbouring tiles replacing the walls; `follow` then becomes an activator component rather than a `Continuum`
  field.

### Deformables meeting continua

Architecture.md 7.4. A cloth on a sand bed of the same world (`mixed_step.DeformableSurfaces`,
`deformable_coupling.OpenSurfaces`).

- **Continuum first, then the deformables, once per continuum step.** While a System holds both, the deformables'
  interval is `continuum_step` and they close whenever the continua do. The surfaces meet only over a step both close
  with equal elapsed time; otherwise the continuum unbinds the deformables (`bindDeformables(nullptr)`) and its points
  meet no surface. Why continuum first: the deformable step then holds the sand's response over its whole step, as a
  push (below), and the gap closes where the deformable step ends.
- **The surface opens over the step to come.** `open_surfaces` sets each vertex's end to
  `x + h v e^(-drag h) + g h (h + h_s) / 2` (fixed vertices stay at `x`), with `h` the coupling interval
  (`CPL_ELAPSED`) and `h_s` the substep. The surface tree's boxes cover start and end. Every deformable whose
  derivation has the tables holds its tree, whether or not it self-collides; the tree's self column alone admits it
  to the self-contact walk. A tier must hold the tallest tree (both cooked tiers have height 24).
- **Points are balls of half a pitch against the faces, swept and speculative.** A point meets a face it can reach
  over the step from start to end. The boundary velocity is the barycentric blend of `(end - start) / h`. A point
  holds at most one face per deformable (`CONTACT_SLOTS = 2`), so a cloth drapes slightly into the balls (about
  1.9 mm over ball tops at rest). More slots per point is the fix if a finer drape matters.
- **Touched vertices are unknowns of the Mixed solve.** A vertex's inverse mass in the solve is `κ / m` with
  `κ = (h + h_s) / (2h)`: the response is not an impulse but an acceleration held over the deformable step's
  substeps, and a push held from the first substep moves the vertex by `κ` times what the same impulse would. So the
  solve sees the displacement the push will cause, and momentum books exactly (Python: within 2% of the thrown
  cloth's momentum, the cloth's own convergence).
- **The response is a push, not a velocity or position take.** `surface_take` writes `pushed = 2u / (h + h_s)`;
  `predict_particles` adds it to gravity in the inertial target and the guess; the next `open_surfaces` zeroes it. A
  deformable step not preceded by an opening clears stale pushes. Why: velocity or position takes kinked the stiff
  cloth, which block descent resolved in one substep and exploded. With the push, block descent balances contact
  against the elastic forces in every substep, so the cloth truly rests (|v| < 0.003 m/s on sand).
- **Surface cones keep the signed gap.** A surface cone's approach is `depth / h` signed; collider cones keep
  `max(depth, 0) / h`. An unsigned gap let the cloth ratchet down a little each step; the signed one with a velocity
  take made vertices fight the solve every step. Signed with the push, a gap left open stays open.
- **The continuum reads the deformable pool's storages** (`pool_tables.surface_views`, `StorageSource`), shared on
  one device and mirrored across two. A surface row is 24 bits of a contact's key (`surface_row_bits`), so a pool
  holds fewer than 2^24 particles. Unbound, the continuum's own one-row placeholders are restored with a layout of
  no worlds.

### Mixed MPM

Sand, snow and clay move from the explicit step above to Mixed MPM (architecture.md 7.3). Why:

- The explicit step runs 24 to 44 times slower than real time on CUDA and about 80 times on the CPU in C++. The cost
  is fixed per substep (128 points cost 84% of what 3200 do), and stiff sand needs 6 to 11 substeps per 4 ms.
- Its forces depend on the substep: the footing's `k` differs by 47% between `cfl` 0.5 and 0.125 at 16 Newton
  iterations, because every unconverged contact solve adds resistance; stance reactions read 1.3 times the weight.
- In the engine, LittleDog stands for 0.5 s, then sinks to the floor of the 12 cm bed and tips over at 1.3 s.

The method:

- Daviet and Bertails-Descoubes, "A Semi-Implicit Material Point Method for the Continuum Simulation of Granular
  Materials" (SIGGRAPH 2016), extended by Daviet et al., "Mixed Material Point Methods for Stiff Elastoplasticity"
  (ACM TOG 2026). Newton's `SolverImplicitMPM` implements both on the GPU.
- The solid regime is rigid, not elastic, so no wave speed limits the step.
- The stress lives on its own basis. Each stress node holds `(lambda_N; lambda_T)` in R x R^5 through the
  orthonormal map `chi` from R^6 to symmetric tensors. Drucker-Prager with the volume-fraction constraint
  `0 <= gamma_N  perp  lambda_N >= 0` is then a Coulomb-Signorini law in 6D, with `mu = sqrt(2/3) mu_hat`.
- With lumped mass and negligible Newtonian viscosity, the step is a discrete Coulomb friction problem with a
  sparse, diagonal-weighted Delassus operator `B M^-1 B^T`.
- The colliders add their own cones, `DP(mu_RB)` on `gamma_RB = (v n^T + n v^T) / 2`, in the same problem.
- Daviet solves it by Gauss-Seidel on the modified Fischer-Burmeister function, warm-started from the last step's
  stress.

The discretization (`mixed_mpm.py`, the NumPy reference):

- Velocity is trilinear (Q1) on the grid's nodes and stress is constant (P0) per cell. A cell holds `lambda = -sigma`
  in an orthonormal basis of symmetric tensors in the Frobenius product: `lambda_N = tr / sqrt(3)` and 5 deviatoric
  components. Drucker-Prager `sqrt(J2) <= mu_hat p` is then `|lambda_T| <= sqrt(2/3) mu_hat lambda_N`, with the
  cone matching Mohr-Coulomb in plane strain without dilation, `mu_hat = sin(phi)`, so a heap stands at `phi` and
  a footing meets the bearing capacity of `phi`. The cone through the triaxial compression corner
  (`mu_hat = 2 sqrt(3) sin(phi) / (3 - sin(phi))`, Daviet 2016 and Klar 2016) is about 12° stronger in plane strain
  at 37°: a 20 kg, 6 cm plate on 3 cm cells sank 34.7 mm against Terzaghi-Vesic's 75.2 mm, and 65.6 mm with this one.
- A cell's strain rate is `gamma_c = B_c u + k_c`, `B_c = sum_p V_p E_r grad w_ip` over the points in the cell, and
  `k_c = max(0, packing (V_cell - V_colliders) - sum_p V_p) / (sqrt(3) h)` on its normal component: material below
  the fraction `packing` of the cell outside the colliders compresses freely (Newton's `critical_fraction`). The
  default `packing` is 0, Newton's default: no cell compresses, and the points' loss of volume where they bunch
  is not restored. Its stress acts as the impulse
  `h B^T lambda`, so `u = u* + h M^-1 B^T lambda` with the lumped mass, and the Delassus block is
  `W_cc = h B_c M^-1 B_c^T`.
- Colliders and the ground are 3D Coulomb cones at the material points within 0.25 spacings of a surface (Newton's
  `pic` collider basis), on each point's interpolated velocity, with the gap from the point's center, so the sand's
  surfaces are its outermost point centers and scenes place floors and walls there. Gaps from each point's cube of
  volume let points half a point spacing beyond a plate's rim hold it: the plate's force-weighted support radius was
  37 mm for a 30 mm plate on a 3 cm grid, against 30.2 mm from the centers. A point takes a cone for every shape in
  reach. A cone admits approach at `gap / h`, so material reaches
  the surface in one step and not past it. Daviet's `DP(mu_RB)` cone on `(v n^T + n v^T) / 2` is the same law in 6
  components. Cones at the cells' corners and edge midpoints (Newton's default S2 basis) hold node velocities with
  the nodes' gaps. Under a 6 cm plate on a 3 cm grid, the support passed from node layer to node layer, and the plate
  sank a cell at a time to 3.5 times Terzaghi's depth without settling; with no cell compressing it sank 2.76,
  1.42 and 1.37 times on 3, 2 and 1.5 cm cells, against 1.24, 0.79 and 1.00 at the points. Bilateral shapes (symmetry planes) hold the
  normal velocity of the nodes on them instead: at the material points, their redundant constraints built opposing
  impulses of 700 N, and the solve diverged.
- Gauss-Seidel runs over the 8 cell colors of the grid's parity, whose cells share no node, then over the cones in
  node-disjoint batches. Each block (a cell's 6D law with its full `W_cc`, or a cone) takes one projected De Saxcé
  step, `lambda <- proj_K(lambda - rho (gamma + mu |gamma_T| e_N))` with `rho = 1 / max_row sum |W|`, rather than an
  exact local solve. Exact local Coulomb solves (cases of separating, sticking and sliding, which is equivalent to
  Daviet's local Fischer-Burmeister Newton) cycle in plastic flow. Under a plate pushed into the bed at 5 cm/s, the
  residual stayed between 0.5 and 1 and the push swung between 4 and 65 N, and under-relaxation did not help. The
  projected step converges to 1e-5 in 500-750 warm-started sweeps at a steady 80-96 N. The stress warm-starts
  from the points, each taking its cell's stress after the solve (Newton's particle warm start, since the cells
  change as the points move).
- Each sweep is mixed with the 5 before it by Anderson acceleration (type II) over a world's impulses, each block then
  projected back onto its cone and the velocities rebuilt from the impulses. Convergence is the plain sweep's own
  velocity change, before the mix, since a mix can land next to the last iterate anywhere. A plate loading 3 cm
  cells converges to `1e-7` in 626 sweeps against 3006; depth 10 took 2475. Under a plate breaking into 1.5 cm
  cells neither converges in 5000 sweeps. Rejected, measured on the 3 cm step:
  - Newton on velocities with a regularized cone cost (SAP's form) and the De Saxce shift in its linearization
    oscillated between residuals of `1e-6` and 1. Lagged by one Newton iteration, the shift stalled at `1e-3`.
  - An outer fixed point on the shift with each convex subproblem solved by Newton (Cadoux) converges, but in 39
    to 106 shift updates and 170 to 240 linear solves a step, more work than the sweeps.
  - Aggregates of 2 to 8 cells a side, each moving its cells' stresses by one projected increment, converged to a
    different solution (28 against 47 N): a sliding cell's shifted rate lies in its own cone's normal cone, and the
    aggregate's sum of them does not, so the solution is no fixed point. Truncated nonsmooth Newton multigrid
    (Graser and Kornhuber 2009) corrects only cells inside their cones, but needs a convex energy, so the outer
    fixed point above.

The device step (`mixed_step.py` assembles, `mixed_device.py` sweeps; `MixedContinuumWorld`):

- The assembly runs on the device over the explicit continuum's block grid, keyed by the cell holding each point
  (`BuildGrid` with `trilinear`), so a block's lanes are its cells and an active block's lanes its nodes. The live
  cells are compacted and radix-sorted by parity. A point takes a cone per contact slot (`point_slots`, the same
  nearest-triangle query the explicit continuum uses, so every collider kind but the plane meets it as a mesh). The
  cones are stably sorted by their cell's parity, which keeps a cell's cones together in point order, the reference's
  order: plain sweeps match NumPy to `1e-16` in f64 over warm-started steps, and a box collider on a 1-dof system
  matches the reference's analytic box to `1e-12`.
- A system's unknown is its change of velocity relative to its colliders' given motion, as in the explicit contact
  solve, so its velocity and its free velocity in the sweeps start at zero. The step hands the change back as the
  explicit continuum does (`respond_bodies`, `system_take`), and the colliders' reactions take the cones' impulses.
- One step per coupling interval, with no CFL substeps: the implicit solve is stable at the coupled step. All sweeps
  unroll into one program, whose compile time grows with the sweep count; record/replay is the planned fix. Bilateral
  shapes and compressing cells (`packing` > 0) stay in the NumPy reference.

- The cones are grouped by the parity color of their point's cell, then one group per bilateral shape. Within a
  group, they are batched by rank, and the systems (bodies, robots) take the group's impulses once after its last
  batch. The step size bounds a system's share by its cone count in the group. The NumPy reference uses the same
  order, so the two agree to `1e-14` in f64 and `3e-7` in f32 on CUDA for plain sweeps.
- A cell is 8 lanes, one per corner, reducing with shuffle-xor butterflies. All loads come before the first
  shuffle: the CPU backend runs each stretch between collectives lane by lane, so corner 0's impulse store was read
  as the old impulse by corners 1 to 7.
- A cone run is the cones of one cell in one group, swept serially by one lane. Each bilateral cone is its own run.
  A system's update is one workgroup reducing over its cones in a fixed tree order, so the result is deterministic.
- Anderson's weights solve the damped normal equations (damping `1e-10` times the largest diagonal) by a one-lane
  Cholesky, in place of a least-squares solve. With 70 accelerated sweeps the device and NumPy drift apart by `1e-6`
  to `5e-4`, from the dot products' different summation order amplified through the mixes, not from a bug: plain
  sweeps match, and 20 accelerated sweeps match to `3e-8`.

Settings a validated Newton study found (Aryan 2026, Go2 on sand and snow):

- Piecewise-constant (P0) stress per cell, trilinear (Q1) velocity, S2 colliders, Gauss-Seidel.
- 3 cm voxels with 2 particles per voxel along each axis (1.5 cm spacing), and a 10 ms coupled step.
- Convergence sets the speed:
  - 500 iterations at tolerance `1e-6`; 1000 iterations still change sinkage by 2 to 20%.
  - At 50 iterations a plate sank 1.7 times too deep, and refining the grid to 2 cm made it two to three times too
    deep. An unconverged solve acts as softer sand.
- Validation at 500 iterations:
  - plate sinkage within 5 mm of Terzaghi-Vesic for mid-range loads (79 against 77 mm, 126 against 130 mm);
  - settled snow within a log-rms of 0.14 to 0.16 of Wong's Bekker data;
  - the bed's walls changed sinkage more than iterations did: a 0.4 m bed sank 80 mm against 100 mm for 0.8 m.
- Cost on an RTX 5070 Ti:
  - 0.97 times real time with 790k particles at 50 iterations;
  - about 0.08 times real time with 853k particles on a 2 by 4.5 m bed at 500 iterations, launch-bound.

What the engine does differently:

- Bodies and articulations are unknowns of the problem, as in the explicit solve (Bodies in the solve), rather
  than Newton's proxies lagged by one step, so the coupling interval is not bound by the lag.
- An articulation's inertia in the solve carries its drives' implicit linearization, `gear^2 (h kv + h^2 kp)` on a
  position drive's dof (`drive_inertia`), on top of armature and `h` times joint damping. This is the rigid step's
  own linearization (Joint dynamics and actuators), except that it counts a drive at its effort limit too. Without
  it the sand meets limp joints and each step's drive pushes back what the sand moved. LittleDog standing on 3 cm cells, without a drop, sank 77 mm and kept sinking with the load swinging
  between 0.78 and 1.19 of its weight; with it, 31 mm at its weight. Locked joints sank 41 mm and a single 6.8 N
  foot (3 cm sphere) 21.5 mm.
- Beds end on cell faces. A 3 cm sphere foot under a sudden 6.8 N on a bed ending mid-cell (7.5 cells of 2 cm)
  sank 41.3 mm, against 20.1 mm on 8 cells, 21.5 mm at 3 cm and 18.1 mm at 1.5 cm.
- Round footings are validated against the modified Archimedes' law of Kang et al. 2018 ("Archimedes' law explains
  penetration of solids into granular media", Nat. Commun. 9, 1101), measured on 15 to 50 mm spheres.
  - The quasi-static resistance is `K_phi rho g V`, with `V` the displaced volume (a spherical cap here). `K_phi`
    is 13.4 at 22 degrees and 60 at 32; 35 to 50 brackets 30.
  - A 3 cm sphere under 6.8 N at 30 degrees and 1600 kg/m^3, at `packing` 0:
    - Ramped over 1 s on 1.5 cm cells, it sank 13.0 mm, against 10.2 to 12.3 mm.
    - Loaded suddenly from contact, it sank 19.0 mm on 3 cm cells and 18.1 mm on 1.5 cm cells. The same law gives
      18.0 to 21.9 mm, where the sand's work equals the load times the depth, since sand does not rebound.
  - A sudden load is not a static test: it sinks about 1.8 times the static depth.
  - Sinkage advances in steps as grid nodes come into contact with the sphere (6 to 14 cones on a quarter
    sphere).
- No cell compresses by default. With `packing` 1 and no collider volume, the clamp gave way under footings:
  loaded over 1 s on 1.5 cm cells, a 3 cm sphere sank 5.9 mm at 5 N (Kang et al.: 8.6 to 10.5 mm). Then one
  point crossing a cell face under it freed its old cell to compress by that point's volume in a step, the
  support fell from 5.2 to   1.1 N, and the sphere ended at 15.6 mm. At `packing` 0 the dip is 5.2 to 4.5 N and it
  ends at 13.3 mm. The 20 kg, 6 cm plate at 37° with its axis on a node sinks 91.5, 59.2 and 78.5 mm on 3, 2 and
  1.5 cm cells against Terzaghi-Vesic's 75.2, where with the clamp it sank 65.6 mm on 3 cm and 38.6 mm on 1.5 cm,
  then gave way to 75.6 mm. Rejected: filling cells by the overlap of the points' cubes of volume, with overfull cells expanding by
  half their excess a step. Every downward motion of the points then leaves room above them, and the sphere sank
  11.7 mm at 1.7 N and 21.3 mm at 6.8 N, still sinking.
- The iteration count is chosen by measured convergence of sinkage, never by cost. Cost is reduced by:
  - a bed local to the robot, rather than the study's 2 by 4.5 m;
  - iteration loops that pay no per-launch overhead (a VernonDSL change, planned before it is made);
  - Anderson-accelerated sweeps, at 3 cm cells with 2 points per axis (the study's resolution): finer cells need
    many more sweeps where the bed fails, and no solver tried converges those faster.

Gates, in order:

1. Plate sinkage against Terzaghi-Vesic within 20%, swept over iteration counts and grid spacings; refining the
   grid must not move it away from the reference by more than the alignment noise. Passed.
   - A plate's bearing depends on where its axis sits among the nodes: on 3 cm cells it sinks 42.9 to 91.5 mm.
     The Q1 velocity cannot hold the rim's discontinuity inside a cell, and the cones hold nodes up to 1.5 cells
     outside the rim, an O(dx/D) error in the footing's width.
   - So sinkage is the mean over six axis offsets in cell units, weighted by how many of the cell's alignments
     each stands for: (0, 0) 1, (1/4, 0) 4, (1/2, 0) 2, (1/4, 1/4) 4, (1/2, 1/4) 4, (1/2, 1/2) 1.
   - It is 63.6, 60.4 and 66.8 mm on 3, 2 and 1.5 cm cells (0.85, 0.80, 0.89 of 75.2), each with a 2.5 to
     4.5 mm standard error of its mean. The finest is closest, approached from below: wider cells widen the
     footing. The gate first read "a finer grid must not sink more", which assumed coarse grids over-sink.
   - A robot's foot is a few cells wide on a 3 cm grid, so the alignment spread is the foot's error there; the
     robot-local bed (W6) takes cells a fraction of the foot.
2. The iterations for 5% convergence of sinkage, and the cost per step at that count on a robot-sized bed,
   projected to real time.
   - At `packing` 0 on 3 cm cells, the plate (20 kg, 6 cm, 37 degrees) settles at 93.0 to 94.1 mm for 100 to
     1000 sweeps, so 100 sweeps are within 1.2% of 1000.
   - Stopping on the residual instead: against 92.9 mm at tolerance `1e-5` (102 sweeps a step on average), the
     plate settles at 93.5 mm at `1e-4` (38 sweeps), 94.5 mm at `3e-4` (20) and still sinks past 131.9 mm at
     `1e-3` (10). The tiers take `1e-4` under a cap of 100: closer than a fixed 100 sweeps (94.2 mm), at 0.4 of
     their sweeps, and a factor of 3 from the loosest tolerance that converged. At `packing` 1, 200 sweeps were 15% short of a
     converged reference.
   - Once compiled, a step on CUDA (f32) with the assembly on the host cost 86 ms at 100 sweeps and 468 ms at
     1000: 0.42 ms a sweep, plus about 44 ms for the host's assembly, upload and launches, of which the NumPy
     assembly (`MixedWorld.step`) took about 30 ms, mostly contacts.
   - With the assembly on the device and every Program replayed as a CUDA graph, a sweep is 33 dependent launches
     (8 cell colors, 8 cone groups each with its systems' update, the residual, Anderson's 5 and the closing
     update) and costs 0.26 ms on the 12,800-point bed. Nsight Compute times its kernels at 2 to 3 us each, about
     a launch's ramp and drain, since each holds a few microseconds of arithmetic; a chunk of 12 sweeps after every
     world stopped still costs 1.15 ms, 2.9 us per dependent node. The opening is 189 kernels of 0.73 ms in all
     against 2.3 ms of wall time, and removing 27 of its zero fills, which depend on nothing, changed nothing. So
     the solve is bound by its dependent launches, not by arithmetic or by the launch count alone: it needs its
     phases inside one launch with device-wide barriers between them, which VernonDSL cannot yet express.
3. LittleDog standing and walking with its tree as unknowns, at 5 and 10 ms steps, without reaching the floor.
   - The trot carries roll and pitch feedback (`test_continuum.balance`): the low side's legs extend.
   - Open loop, the trot walks 32 cm upright on rigid ground. On sand, each stance loads a foot suddenly, the lower
     side sinks more, and the dog rolled over.
   - With the feedback, on 3 cm cells over a 1 s trot after a 0.5 s stand:

     | Step | Stand clearance | Least clearance walking | Largest roll, pitch | Advance |
     |---|---|---|---|---|
     | 5 ms | 76 mm | 40 mm | 4.7, 5.9 degrees | 6.3 cm |
     | 10 ms | 73 mm | 43 mm | 3.3, 3.7 degrees | 2.2 cm |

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
  servo's. Its finger weighs 1 kg (`h sqrt(kp / m)` 0.6), so the servo's linearization holds over a substep.
