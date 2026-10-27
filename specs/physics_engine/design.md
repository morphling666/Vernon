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
next to its meshes; a collider with no body above it is static. Contacts come from `detectContacts`, which rebuilds
its `BoundTree` over the colliders' world bounds each call because bodies move between calls (specs/geometry,
"Bound tree").

A collider's shapes are local shapes, each with a pose in the collider's frame: sphere, box, capsule, cylinder,
convex hull, plane, triangle mesh and heightmap (`ColliderShape`). Plane, triangle mesh and heightmap are concave or
unbounded, so they bear no density and may not sit on a body: `detectContacts` and `fillInertia` report them there.
URDF cylinders stay cylinders, and a URDF mesh collision becomes convex pieces (specs/robotics, "Mesh collisions
become convex pieces"). The collider artifact is version 2, which tags all eight shape kinds.

The kinds are traits (`physics_traits.h`). `Body` is any entity with a `RigidMotion`, `PointMotion` or `Articulation`
and accepts every one, so an entity with two of them is still visited and fails as `FreeBody` (a rigid body or
particle) or `ArticulationRoot`, whose `accepts` hold every check the step makes before it solves. A trait that
rejected it would hide a mistake the step must report; `PlacedCollider` likewise accepts a collider placed by a
non-rigid transform and reports it from `worldFromCollider`. Rigid bodies and particles are one trait because every
check is shared. `colliderBody` walks with `Body::Access::hasAny` rather than `Body::cast`, which builds a rejection
message at every ancestor of every collider each step.

`simulate` solves each step with SAP, the convex formulation of compliant contact of Castro, Permenter and Han, "An
Unconstrained Convex Formulation of Compliant Contact" (IEEE TRO 2022), as Drake does. It replaced a port of Macklin et
al., "Non-Smooth Newton Methods for Deformable Multi-Body Dynamics" (TOG 2019), whose Fischer-Burmeister rows scaled
the contact forces apart from the momentum balance, whose fixed 0.25 step and update-size test stopped short of a
solution, and which had no joint limits: an articulated robot under load never came to rest, and LittleDog kept
hopping after a gait's impacts. SAP's step is the unique minimum of a strictly convex cost, so Newton with an exact line
search always converges, and its constraints are the regularized ones MuJoCo also uses, which is what sim-to-real
transfer is tuned against. Bodies joined by contacts, and articulations with joint stops or dry friction, form clusters
solved together; the rest step by semi-implicit Euler.

- Clusters sleep, as in Box2D: a cluster resting on contacts whose every body has been still (under 0.01 m/s and
  0.035 rad/s, an articulation each coordinate under 0.01) for 0.5 s, kept in `Rest`, is not solved and its bodies are
  written nothing, so neither the transform hierarchy nor the renderer sees them change. A moving body joining the
  cluster, a force, torque, `tau` or actuator, a velocity written from outside or losing every contact wakes it.
  Settled scenes were otherwise paying the fixed per-cluster cost (gather, dense LDLT, the constraints) for 180
  clusters a step. The schedule's `fixed_budget` complements it for scenes that stay awake: an editor frame stops
  taking fixed steps once they used its budget and drops the rest, rather than owe more time each late frame.
- Awake clusters (eight or more) are solved on the task graph's workers, costliest first from a shared counter rather
  than `parallelFor`'s equal static chunks, since one pile can cost as much as a hundred lone particles. Clusters
  share no body and write disjoint slices of the step's state, so results match the serial solve exactly. Loading
  bodies, building contacts and storing stay serial: they read and write the world.
- A constraint keeps its rows only on the one or two bodies it acts on, so `J^T G J` adds a few body-sized blocks to
  the cluster's dense Hessian instead of a full product, and the Delassus operator uses each body's inverse mass
  block, the mass matrix being block diagonal by body. The Hessian is still factored whole: the coupling between the
  bodies of a pile is exact.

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
- Contacts are speculative: `detectContacts` reports pairs within a margin, `contactMargin(h)` being the distance a
  10 m/s approach covers in a step, and a point's target velocity `-distance / (h + tau)` lets its gap close in exactly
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
- An articulation's links are one body to the contact detector and never collide with each other.

## Joint dynamics and actuators

Each step adds every joint's passive dynamics and actuator to the articulation's equations, following MuJoCo's Euler
integrator rather than a split explicit pass, so they stay consistent with contacts:

- `armature` adds to the mass matrix's diagonal for each of the joint's velocity coordinates.
- `damping` is implicit: the diagonal also gains `h * damping` and the force `-damping * v`, which is damping of the
  velocity at the step's end. An explicit step reverses the velocity once `h * damping` exceeds the mass and grows it
  past twice the mass; implicit damping only slows it, however stiff. Because the augmented matrix is the one the contact solver uses, the
  contact impulses see the damped joint too.
- Springs (`stiffness` toward `springref`) and actuators are explicit forces at the step's start. An actuator's force
  is clamped (control range, effort limit, DC saturation), which an implicit servo could not honor; a stiff servo needs
  a small enough step, as Isaac Lab's explicit actuators do. Only revolute and prismatic joints have springs, as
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
