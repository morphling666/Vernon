# Robotics design

## Robot assets

A robot is a prefab, as in Unreal, where meshes, the skeleton, colliders and
bodies are separate assets the prefab places. Nothing in the asset model is
robot-specific; the same structure serves a ragdoll and a plain crate.

- **The skeleton is the kinematic tree: bones and the joints moving them.**
  A bone is a frame (a URDF link: name, parent bone, rest pose); skins and
  bodies name bones. A joint is the constraint moving one bone relative to its
  parent: its own name, type, axis, range and passive dynamics (`damping`,
  `frictionloss`, `stiffness` with `springref`, as in MuJoCo). Every bone has
  exactly one joint, so the tree stays a tree; a root's joint attaches it to
  what the skeleton is attached to, so its type is the base (fixed or free),
  and the prefab needs no separate base type. Joints live with the bones
  rather than with the bodies because they define how the tree may move,
  which animation, retargeting and IK need too.
- **A skin skeleton is the same structure with affine joints.** A glTF joint
  node is a bone plus a joint whose state is its whole local transform
  (translation, rotation and scale, freer than a free joint), so animations
  key joints, never bones. An affine joint's origin is identity and its rest
  state the bone's rest pose; the other types sit at their origin, the bone's
  rest pose (a URDF joint origin), with zero motion at rest.
- **Colliders and bodies are assets the prefab places, not parts of the
  skeleton**, as renderers place meshes. A collider (`.vcollider`) is shapes,
  each with a pose and an optional physics material id; a body is an
  explicit inertia (`.vbody`) or, without one, its colliders filled with
  their materials' densities, so a crate needs no hand-computed inertia. The prefab lists collisions, bodies
  and actuators, each at a place: a node or a bone (skeleton index and bone
  name, bound strictly at spawn as skinned meshes are). A body means dynamic;
  colliders with no body at or above them are static; kinematic bodies wait
  for the simulation to support them. Splitting them keeps a mesh, a collider
  and a body independently reusable and lets a static prop have only a
  collider.
- **Density fills shapes in closed form**: a sphere is `2/5 m r^2`, a box
  `m/12 (b^2 + c^2)` per axis of its full extents turned by its orientation, a
  capsule a cylinder plus two hemispheres whose centers of mass sit `3r/8`
  beyond the segment's ends; the parts combine about their joint center of
  mass by the parallel-axis theorem. Overlapping shapes count twice.
- **Shared parameters are referenced assets**, authored as JSON documents
  (`*.physics_material.json`, `*.motor.json`) because they come from data
  sheets and are tuned by hand; colliders and bodies are cooked. A physics
  material holds the contact response colliders bind and the density,
  elastic, shell and rod sections the solvers read. A motor holds the
  control mode (torque, position with `kp` and `kv`, velocity with `kv`), an
  effort limit, an optional DC torque-speed saturation (Isaac Lab's
  `DCMotor`: saturation effort and velocity limit), and the rotor inertia.
  Every motor quantity is on the motor side of the gear, as MuJoCo's
  actuators: the motor's length is gear times the joint position and the
  joint feels gear times its force, so its armature is gear squared times the
  rotor inertia. `kv` is the servo's damping gain, distinct from the
  constraint's passive damping, which acts with no motor at all.
- **One actuator per joint.** The actuator is a component on the joint
  entity, beside the `physics::Joint`, which holds the passive dynamics and
  the armature for every joint type alike (they used to sit on the revolute
  and prismatic parameters, each keeping only one of them).
- **The prefab holds only ids; physics spawns them.** After `vernon::spawn`,
  `physics::spawnPhysics` makes the bodies on a skeleton's bones the links of
  one articulation rooted at what the skeleton is attached to, gives their
  joint entities `physics::Joint` and `Actuator`, and spawns each collider
  shape as an entity at its place, so scene stays independent of physics.
  It gathers and checks everything first (bones, assets, rigid joint origins,
  one attachment, bodies hanging from bodies), so a failure changes nothing
  and the articulation it builds cannot be rejected.
- **A node's body detaches into world space**, keeping its world pose and its
  owner. The simulation integrates free bodies' world poses and world-axis
  twists directly, which is what makes contacts between bodies of different
  prefabs one problem; a dynamic body under a moving parent would need the
  parent's motion in its equations. An articulation's state is joint-local
  because its links are constrained to their parents. The pose must be rigid,
  so a scaled node cannot be a free body.
- **Joints spawn as entities between bones**, as the articulation expects:
  the joint entity sits in the parent bone at its origin, and the bone hangs
  in it, moved by the joint's state. The kinematic skeleton composes the
  spaces between a bone and its parent bone, so it drives the bone entities
  through the joint origins.
- **Authoring:** `*.robot.json` names the URDF, the base, and actuator groups
  that match joints by regular expression (IsaacLab's `joint_names_expr`)
  and give a motor and a gear. A URDF transmission alone makes a torque
  actuator whose gear is its `mechanicalReduction`. URDF has no gains, so
  gains come only from the manifest. The cook writes the skeleton, a collider
  and a body per link, mesh assets (deduplicated by content), materials and
  the prefab placing them. `collision_from_visuals` (IsaacLab's option of
  that name, off by default) gives a link with visuals and no collision its
  visuals' geometry as collisions; off, URDF's own meaning holds, where a
  link without collisions is out of contact (LittleDog collides by its
  lower legs, and by the box its body was given so a fall lands on it).
- **Mesh collisions become convex pieces**, on moving and static links alike,
  since a moving triangle mesh has no contacts against another concave shape
  and costs a test per triangle. `convexDecompose` (specs/geometry, "Convex
  decomposition") gives a nearly convex mesh its single hull, as Drake and
  MuJoCo do, and splits a concave one into one collider of several shapes,
  computed once when the robot is cooked. A flat mesh is thickened to 1 mm
  or 1% of its largest extent, whichever is more, with a warning: V-HACD
  cannot split a volume a sheet does not enclose.
- **Actuator groups are strict.** A group's expression must match whole joint
  names (`std::regex_match`, ECMAScript); a group matching nothing and a
  joint matched by two groups are errors, as a typo would otherwise leave a
  joint unpowered or doubly driven. A group's gear defaults to the joint's
  transmission reduction, then 1. A transmission with no group makes a torque
  motor `<id>/motors/<joint>` whose effort limit is the URDF joint effort
  divided by the reduction, since motor quantities are on the motor side. A
  transmission driving several joints or with several actuators is an error
  (no coupled actuators yet); one on a fixed joint is a warning.
- **`UrdfModel` is read whole before any asset is made**, in document order,
  with every number checked (`strtod` with nothing glued after it) and every
  error naming the element and its line. It checks the names (unique links
  and joints, joint ends exist, one parent per child) so the split can index
  freely. `world` is an implicit link: a joint from it attaches the root to
  what the skeleton is attached to. `package://` paths are an error rather
  than resolved, as there is no package search path. Materials resolve by
  name, the top-level definition first. The old loader read the misspelled
  `dampling` and dropped friction; damping and friction are on every joint.
- **The split** names the root node after the robot and attaches the
  skeleton to it; bones are the links but `world`. A root with no joint gets
  `world_to_<link>` of the manifest's base. Primitive visuals become meshes
  deduplicated by their parameters; mesh visuals are imported once per
  content hash and flattened into the prefab under a node carrying the URDF
  scale, so the robot is one prefab. A URDF material overrides every section
  of the visual. Unnamed collisions are `<link>_collision_<i>`.
- **Transient imports** (`importRobot`, Python and tests loading a URDF by
  path) split into `transient/robot/<hash of path and base>` and insert the
  assets into the providers, returning the prefab already there when loaded
  twice. `spawnRobot` makes the root own the meshes and materials it spawned,
  so despawning it frees them.

## Quadruped locomotion

`Locomotion` ports MIT Cheetah-Software's `ConvexMPCLocomotion` with its convex MPC (Di Carlo et al., "Dynamic
Locomotion in the MIT Cheetah 3 Through Convex Model-Predictive Control", IROS 2018) and its gaits by their names. The
body is one rigid body pushed at the feet, its rotation linearized about the current yaw, so the horizon's states are
affine in the forces; the QP is condensed onto the forces alone, each in its friction pyramid, and solved by OSQP. A
standing leg applies `J^T f` of its planned force, a swinging leg tracks its swing by Cartesian stiffness, and
footholds are Raibert's with MIT's capture-point and yaw-rate terms. There is no whole-body controller, MIT's optional
layer over the MPC. The controller runs at the simulation's 1 ms step and replans each segment; the editor sub-steps a
frame into steps of at most 1 ms, since the actuators are explicit torques and the passive dog diverges at 20 ms steps.

LittleDog's tuning, against MIT's Mini Cheetah (9 kg on 0.4 m legs, LittleDog 2.9 kg on 0.17 m ones):

- Its motors are torque motors with a 3 N m effort limit and a 0.0005 kg m^2 rotor inertia, giving each joint
  armature. The URDF has neither; both are estimates for a small geared servo.
- It stands with the front knees at -1.3 rad and the back at 1.3, the knees pointing the way the URDF's ranges
  extend, with the hips at half of that opposite so each foot is under its hip. Bent the other way, the stops at
  1.0 rad leave a swing no room to lift its foot (Pronk failed); bent less, a leg reaching down a slope straightens
  and flips its knee through the singularity.
- The MPC's x and y position weights are 4: the back right hip sits 3 mm off symmetric, and at 2 the stance crept
  1.3 cm toward it in 2 s, while at 8 and above the trot over hills rolls over.
- 20 ms segments, `max_force` 40 N, `force_weight` 1e-4, swing height 3 cm, swing stiffness (300, 300, 150) N/m with
  damping 3 N s/m, stance joint damping 0.02 N m s, and MIT's clamps on the planned position's lead (5 cm) and the
  foothold's velocity terms (10 cm) scaled down from its 10 cm and 30 cm.

A quadruped spawns with its feet on the ground under it (`GroundHeight`), so it stands on uneven ground without
dropping, and on a planet it walks on a ground patch (specs/physics, "Ground patches").
