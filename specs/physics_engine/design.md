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

`simulate` ports the non-smooth Newton solver of Macklin et al., "Non-Smooth Newton Methods for Deformable
Multi-Body Dynamics" (TOG 2019), keeping its Fischer-Burmeister contact rows, step length 0.25, regularization 1e-6,
convergence at 1e-2 and 200-iteration cap. Bodies joined by contacts form a cluster solved together; the rest step
by semi-implicit Euler. It fixes what the old solver got wrong:

- A rigid body's linear velocity is its center of mass's, along world axes, and contact rows map it to the contact
  point through the lever arm; the old rows treated it as the velocity at the world origin.
- Each contact pair gives a manifold of up to four points, and every point is a constraint. A point's rows are
  linearized from the witnesses found at the start of the step, and its gap after the step is
  `distance + h * normal_row * v`, so the solver never collides shapes again. Carrying the witnesses along as points
  of the bodies was wrong: on a rolling sphere or cylinder the touching point slides over the body, a carried point
  lags behind it by `r * omega * h`, and the normal force on that lever spun a sliding ball up past rolling.
- A contact that can bear no friction force, because its friction coefficient or normal impulse is zero, has its
  friction impulse held at zero; the old solver made such a contact stick.
- Particles fall under gravity, and friction comes from the colliders' `ContactMaterial`: the dynamic friction
  combined by the later of the two `friction_combine` modes (Average < Min < Max < Multiply), not a fixed 0.5.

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
- `frictionloss` is a box constraint `|lambda| <= frictionloss` on the joint's velocity, solved with the contacts by
  the same non-smooth Newton iterations through a one-dimensional Fischer-Burmeister friction block. A viscous or
  smoothed stand-in would creep under a holding load and chatter when stiff; the constraint sticks exactly. A
  cluster with dry friction therefore takes the Newton path even without contacts.

Joint limits (`JointLimit`) are not enforced yet.

A collider entity is named after its prefab collision when it has one shape and `<collision>_<i>` when it has
several, so a URDF collision keeps its name. `spawnSimulated` spawns a prefab with its physics and, when the physics
fails, despawns the prefab and its resources, so a rejected robot leaves nothing in the world.

The URDF split puts each link's frame on its joint and rotates the URDF inertia, given along the inertial origin's
`rpy` axes, into the link's axes as `R I R^T`. The old loader used the inertial frame as the link's frame instead.
Capsule and cylinder colliders lie along their shape's z axis as URDF specifies; the old loader turned them a further
quarter turn about x, laying them along y. Cylinders still collide as capsules.

