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
  skeleton**, as renderers place meshes. A collider (`.cooked.vcollider`) is shapes,
  each with a pose and an optional physics material id; a body is an
  explicit inertia (`.cooked.vbody`) or, without one, its colliders filled with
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
- **Offline import & cooking boundary:** Runtime raw `.urdf`/`.xml` loading
  (`importRobot` / `spawnRobot`) has been removed (`specs/assets/design.md`,
  "Three-layer asset model"). Checked-in authored robots (Layer 2) live as
  `*.robot.json` + URDF/MJCF referencing only C++-native `.glb`/`.gltf`/`.obj`
  meshes (offline Python import converts `.stl`/`.dae`/`.fbx` link meshes into
  sibling `.glb` files without needing `libvcore`). `UrdfModel`, `MjcfModel`,
  `RobotBuild`, `splitRobot`, and `robotCookKind()` stay in C++ as the
  build-time cooker (`VernonModelCooker`) producing gitignored Layer 3
  `.cooked.vprefab` + part artifacts, while the Editor and runtime load cooked
  `.cooked.vprefab` assets by `AssetId`. `tinyxml2` stays in the C++ dependency set
  as a general-purpose XML utility for game development alongside
  `nlohmann_json`.
- **One builder, two readers.** `RobotBuild` makes what both descriptions
  emit (bodies, deduplicated materials, physics materials and primitive
  meshes, model files imported once per content, collisions, motors, the
  actuator-group matching); the URDF and MJCF splitters only map their own
  semantics onto it. A manifest's `source` is either, by extension.

## MJCF import

`MjcfModel` reads MuJoCo's XML as MuJoCo's compiler resolves it, so the split
never sees defaults or shortcuts. Menagerie's `unitree_go2` is vendored under
`assets/builtin/robotics/mjcf/unitree_go2` (mujoco_menagerie `eea4c743`), its
OBJ files stripped of `mtllib`/`usemtl` lines naming material files that
Menagerie does not ship and MuJoCo never reads.

- **Defaults are typed specs.** An element starts from its `class`, else the
  nearest `childclass`, and its attributes override, a partial list (size,
  friction, gear, gainprm) setting only its leading entries, as MuJoCo does.
  Actuator shortcuts expand into MuJoCo's general form: motor gain 1, bias 0;
  position gain `kp`, bias `(0, -kp, -kv)`; velocity gain `kv`, bias
  `(0, 0, -kv)`. Angles honor `compiler/angle`; `euler` composes about moving
  axes for lowercase `eulerseq` letters and fixed ones for uppercase;
  `fromto` places a capsule, cylinder or box between its points; includes
  expand before anything is read. A body without `<inertial>` sums its geoms'
  inertias (`inertiafromgeom` auto), a geom's `mass` setting its density.
- **What the engine does not simulate is an error, not dropped:** tendons,
  equality constraints, contact pairs and excludes, actuator dynamics
  (`timeconst`, `dyntype`), non-joint transmissions, ellipsoid, height-field
  and SDF geoms, ball-joint cone limits and plugins. Tendons and equality
  constraints are deferred: the batched solver already has loop-closure rows
  (filled from Python templates), but no C++ component spawns them from a
  prefab yet. A geom's `solref`/`solimp` become its material's soft
  constraint (specs/physics/design.md); `margin` is ignored, joint limits are
  the engine's near-rigid ones, and `<option>` is the scene's, not
  the robot's (a sim-to-sim check matches gravity and step explicitly).
- **Contact filtering is exact.** A collider's groups are
  `contype | conaffinity << 16` and its mask `conaffinity | contype << 16`, so
  the engine's two-sided test holds exactly when MuJoCo's either-way test
  does; bits above 16 are an error. A geom with neither collides with
  nothing, and a geom draws only in groups 0 to 2 (MuJoCo's visible default),
  so Menagerie's group-3 collision geoms are not drawn. The skeleton has
  `SelfCollision`, as MuJoCo collides every body pair but parent and child.
- **Contact materials follow `condim`:** sliding friction unless condim 1,
  torsional from condim 4, rolling from condim 6, combined by max as MuJoCo
  does at equal priority, and `priority` carried into the physics material.
  MuJoCo takes the larger condim of the pair; per-geom zeroing is that
  except where a condim-3 geom meets a condim-6 one with the 6's frictions.
  A mesh geom collides by the convex hull of its vertices (`QuickHull`), as
  MuJoCo's.
- **Joints of one body chain massless bones.** MuJoCo turns a body by each of
  its joints in order about the joint's own anchor, with axes fixed in the
  body; each joint becomes a bone at its anchor, the last named after the
  body and holding its content offset by that anchor, the earlier ones
  zero-mass links. Known gap: parent-link contact exclusion then sees the
  intermediate bone as the parent; Go2 has one joint per body. A body with no
  joint is welded by a fixed joint named after it.
- **A free joint's q is MuJoCo's qpos.** Its bone rests at identity, so the
  free body's `pos` and `quat` are only MuJoCo's initial qpos; the robot
  starts where it is placed, and engine and MuJoCo states map one to one
  (quaternion and position swapped, angular velocity along world rather than
  body axes).
- **Actuators map onto motor controls.** Bias 0 is a torque motor, the gain
  folded into the gear and the force range divided by it into the effort
  limit. A torque motor's symmetric control range also becomes its effort
  limit rather than a command range: under torque control the two are the
  same, and a trainer that drives the joint by position (Menagerie's Go2
  bounds its torques only by `ctrlrange`) keeps the torque bound. Gain `kp`
  with bias `(0, -kp, -kv)` is a position servo; gain `kv` with bias
  `(0, 0, -kv)` a velocity servo; any other affine actuator, an asymmetric
  force range or two actuators on one joint are errors. An
  actuator group replaces the document's actuator on the joints it matches
  and drives the others, its gear defaulting to the document's.
- **Checked against MuJoCo** (`test_go2_mujoco.py`): contact-free and from a
  perturbed stance under open-loop torques at 2 ms, Go2's joint state agrees
  with MuJoCo's Euler step to rounding until a knee reaches its stop, and
  the link poses to the single-precision sensor; with friction loss and
  damping together they part by under 3 mrad over 0.5 s
  (specs/physics, "Joint dynamics and actuators").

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

## Learned locomotion: Go2 over terrain and its MuJoCo twin

`legged_lab.vernon` trains with rsl_rl's PPO over a Vernon scene batch (specs/physics/world.md §8). Go2's task
(`go2.py`) is legged_gym's rough-terrain task (Rudin et al., "Learning to Walk in Minutes Using Massively Parallel
Deep RL", CoRL 2021) on Menagerie's `unitree_go2`:

- Terrain (`terrain.py`) is legged_gym's grid of tiles, one heightmap of 0.1 m cells all worlds share: columns of
  kinds (slope, pit, rough, stairs up and down, obstacles) and rows of rising difficulty. The curriculum is
  legged_gym's: a robot that walked past its tile's half moves up a level, one that walked less than half its
  commanded distance down, one past the last to a random level. A robot reaching the grid's edge times out unfailed,
  since a fall off the grid is not the policy's failure.
- Stairs are static boxes over the heightmap (`stair_boxes`, added by `Worlds.add_boxes`), not heights in it. A
  heightmap riser is a ramp one cell wide, 39 degrees for 8 cm steps on 10 cm cells, and treads snap to the cells,
  so a policy trained there meets neither a vertical riser nor a sharp nose; a box has both, at the step's exact
  width. A pyramid is 8 stacked slabs on a flat tile and a pit 8 rings of four boxes over its floor, whose heightmap
  edge stays at its neighbors' height under the outer ring (a step is wider than a cell). The 60 stairs tiles of
  the training grid hold 1200 boxes, stored once in the shared static tree; collection slows from 1.5 to 2.2 s per
  iteration at 4096 worlds. The height lookup the rewards use (`HeightLookup`) takes the higher of the heightmap
  and the tops of the boxes on the point's own tile, a tile's boxes padded to the most any tile has.
- A step's total reward is clipped at zero and a fall is not penalized, legged_gym's `only_positive_rewards`. With a
  termination penalty of 10, more than a standing episode earns, the policy never learned to walk: velocity tracking
  stayed at the 0.2 that standing scores under ±1 m/s commands for 465 iterations. Clipped, it tracks to 0.94 on flat
  tiles in 135.
- The policy observes the base's linear velocity, as legged_gym, Isaac Lab and MuJoCo Playground policies do (a
  state estimator gives it on hardware). The height scan is the critic's only, so the policy deploys without a height
  map.
- The policy observes what the robot's sensors read (`sensors.py`), not the state with uniform noise as legged_gym
  adds: a gyro with a bias drawn per episode that walks randomly, an attitude estimate off by a per-episode error
  (the gravity it observes), encoders quantized to 15 bits a turn, foot force sensors thresholded at 10 N that miss
  2% of readings, and readings up to 10 ms late, interpolated between the last two. Its base velocity is a per-axis
  Kalman filter's, as the Go2's onboard estimator and MIT Cheetah's (Bledt et al., "MIT Cheetah 3", IROS 2018) fuse
  the IMU with leg kinematics. The filter predicts by the accelerometer's specific force, turned by the attitude
  estimate, and corrects by the stance feet's odometry, the base's velocity less the foot sphere's center's. So a
  slipping foot or a missed contact biases the estimate as it does on hardware, and white noise alone does not
  model that.
  - The sensors model at the policy's rate from the state the simulator gives: the link velocities `kernels.sense`
    writes and the base's velocity differenced over the step. The batch has no IMU rows, so the twin and the batch
    sense through the same torch module, and MuJoCo's twin reads its geoms' velocities and contact forces for it.
  - The critic observes the state as it is.
- Servo kp 35, kv 0.5, action scale 0.5, MuJoCo Playground's for this model. Menagerie gives each joint 2 N m s/rad
  of damping, which lags a 20 N m/rad servo by 0.125 s, too slow a leg to trot.
- A torque motor's symmetric `ctrlrange` becomes its effort limit (see "MJCF import"), so the servo's torque stays
  bounded by the motor's when the trainer drives it by position.
- Each world's foot spheres take a contact stiffness drawn log-uniformly from 3 kN/m (Menagerie's soft feet stand
  between 3 and 5 kN/m here) to 1 MN/m, near-rigid, damped critically under a quarter of the robot's weight. Trained
  on near-rigid feet alone, the policy folded into a 0.19 m crouch on MuJoCo's soft ones.
- After 2000 iterations (55 min at 4096 worlds on one GPU), with the sensors, the 0-10 ms command latency and the DC
  motor curves, the blind policy tracks to 0.86 and the curriculum holds at level 3.1 of 10: a height map in the
  policy, more iterations, or a gait reward would carry it further.
- That gait missed a Go2's trot (`gait.py`, the same in Vernon and MuJoCo): 1.3 footfalls a second per foot at
  0.5 m/s where a Go2 trots at 2 to 2.5 Hz, and 14 to 17 cm swings. legged_gym's air-time reward, uncapped past a
  0.5 s threshold, pays for long slow swings.
- Isaac Lab's quadruped terms (`rewards.py`, from `legged_lab.mdp.rewards` and its ANYmal-D and Spot configurations)
  now shape the gait, reimplemented on the batch's tensors:
  - Feet: sliding in contact, stumbling (a horizontal force above 5 times the vertical), and Spot's swing
    clearance, a foot's squared error from 8 cm weighed by tanh(2 x its horizontal speed). A planted foot is not
    held to the height, and a swinging one is held most at mid-swing.
  - Gait: Spot's trot synchrony over the diagonals' air and contact times, while commanded to move, and the
    variance of the feet's last swing and stance times. The air-time reward keeps legged_gym's form with a 0.15 s
    threshold and a 0.25 s cap, Spot's capped mode time, so it pays for swings up to a 2 Hz trot and no longer ones.
  - Cadence: each foot's current swing or stance past 0.25 s (`longest_phase`), while commanded to move. The capped
    air-time reward stops paying for a long phase but does not price one, and a policy trained without this term
    trotted at 1.2 to 1.4 Hz at 0.5 m/s; with it every walking command trots at 2.0 to 2.2 Hz. The term bounds the
    phase in progress rather than the last one ended, so a foot held up or down is priced while it is held.
  - Posture: the base's height over the mean ground under its feet (0.30 m), the base's tilt, the hips' L1
    deviation from their stance, and contacts of the hips, thighs and calves. A foot's link is the sphere plus
    the shin, and the batch senses force per link, not per shape, so a calf counts as touching above its sphere
    when the link is in contact while its sphere clears the ground by 2 cm. A sphere meeting a riser counts too,
    which is also a contact to avoid.
  - Effort: the joints' mechanical power at ANYmal-D's weight, and the joints' L1 distance from their stance under
    a zero command, which a tenth of the resampled commands are.
  - The feet's centers and radii come from their spheres' shape rows, so no robot config repeats them.
  - Only weighted terms are computed and logged. Every step logs every key, empty when no episode ended, because
    rsl_rl logs an iteration's keys from its first step. `Gait/*` logs the duty factor and the swings, stances
    and apexes that ended each step.

`mujoco_go2.py` is the sim-to-sim twin: MuJoCo on the same MJCF with the engine's settings, rigid terrain only.

- The step is `dt / substeps` with `implicitfast`, the integrator nearest the engine's servo, which is implicit in
  its velocity term and also evaluates its position error at `q + h v`; in the air the servos agree to a few
  milliradians over a second.
- Flat terrain is a plane. Other terrain is a static flex of the engine's own triangles (`_add_terrain`), split as
  `geometry::Heightmap` splits a cell, not an `hfield`. MuJoCo collides a height field as a union of triangular
  prisms: a foot near a cell's edge or diagonal touches a neighbor's side wall and its normal tilts, and
  Menagerie's soft feet, sinking up to about 22 mm, wedge between two prisms' walls and hold there. That stalled the
  twin on rough terrain and stairs, which an earlier reading blamed on Vernon's contact model.
  - A flex triangle collides as itself thickened by its radius, `TERRAIN_RADIUS = 0.03`. The radius exceeds the
    deepest a foot sinks, since a foot past the triangle's midplane is pushed out through its underside. The
    vertices are lowered by the radius, so the thickened triangles' tops lie on the terrain; its convex edges round
    by 3 cm.
  - The terrain's boxes are world box geoms, sharp as Vernon's. On heightmap stairs the twin's flex rounded each
    ramp's nose by 3 cm where Vernon's is a crease, and up 8 cm stairs at 1 m/s on Menagerie's contacts the twin
    climbed at 0.75 m/s where Vernon climbed at 0.86, over five perturbed starts. On box stairs the same policy
    climbs at 0.89 and 0.88, so the gap was the twin's terrain, not the contacts.
  - `mj_ray` does not hit flexes, so the twin's tests check the ground flex's vertices against the terrain rather
    than casting rays, and the contact helpers find ground contacts by the world body or a flex's side (geom -1).
- A geom's `solref`/`solimp` reach the engine as its material's soft constraint (specs/physics/design.md), so both
  stand alike on Menagerie's soft feet: 0.270 m in Vernon and 0.272 m in MuJoCo walking at 0.5 m/s on flat ground.
- Matched contacts (`matched_contacts`) give the feet MuJoCo's default impedance and `impratio` 1. Menagerie's
  `impratio` 100 makes friction stiff enough to hold a braced stance, one leg's servo saturated against the others'
  planted feet, which Vernon's friction lets creep: put in Vernon, the same stance and targets move off.
- Both twins keep the feet's `condim` 6. The MJCF import gives Vernon its torsional (0.02 m) and rolling (0.01 m)
  friction, and every tier's cone has their rows. An earlier matched twin dropped them (condim 3) and turned a
  1 rad/s command at 1.15 rad/s where Vernon and Menagerie's contacts turn at 0.97 and 0.98; condim 4 alone, the
  torsional row, brings it to 0.97.
- `sim2sim.py` runs a policy closed-loop in both from one state per terrain and command, and replays the engine's
  actions open-loop in MuJoCo, comparing fall time, velocity tracking, height, duty factor, footfall rate and power,
  with MuJoCo's contacts as Menagerie authors them and matched.
- The gate (`sim2sim.gate`, the run exits 1 on a failure) asks two questions apart, and tags each failure with the
  one it answers. A policy that tracks poorly in both simulators fails the first, not the second.
  - Policy: on Vernon, no fall over 6 s, the mean tracked velocity within 0.25 of the command on each axis
    (`GATE_VELOCITY`) and its RMS error under 0.35 (`GATE_TRACKING`).
  - Transfer: on each twin, no fall where Vernon stands, the mean velocity within 0.15 of Vernon's on each axis
    (`GATE_TRANSFER_VELOCITY`), and the RMS error at most 0.1 over Vernon's (`GATE_TRANSFER_TRACKING`); open loop on
    flat ground, the twin's base within 2 cm of Vernon's 0.25 s in (`GATE_REPLAY`). A quarter second is under one
    trot cycle, so the open-loop bound checks the dynamics before two contact models part a gait.
- Findings for the Go2 policy trained with the terms above (2000 iterations, 53 min; `model_1999_sim2sim.json` and
  `model_1999_gait.json` beside it), with the flex terrain and the engine's one-sided triangles
  (specs/physics/design.md, "Static surfaces"), on flat, slope, rough and stairs both ways:
  - The policy passes everywhere: no fall, forward and sideways at 0.36 to 0.43 of 0.5 m/s and 0.80 to 0.86 of
    1 m/s, turning at 0.97 of 1 rad/s. Training ended tracking to 0.82 (linear) and 0.83 (angular) at curriculum
    level 2.15.
  - Its gait meets every `gait.py` target in Vernon and MuJoCo alike: 2.0 to 2.2 footfalls a second per foot, duty
    0.44 to 0.46, swings clearing 7 to 10 cm, the diagonals in step 93 to 99% of the time, the base 0.29 to 0.30 m
    high with under 0.04 rad of pitch.
  - Its joints take 170 to 280 W, a cost of transport of 2.2 to 3.1, and 83 to 86% of that is the MJCF's joint
    damping (2 N m s/rad) and friction loss at the joints' speeds (`passive_w`), which the actuators make up.
    Power has no gait target: a real Go2's cost of transport near 1 bounds lossless joints, not this model.
  - On the stairs leading up, all four runs reach the top, 0.64 m up and 3.7 m out (15 s, 0.5 and 1 m/s, Vernon
    and Menagerie's contacts), so the height map stays out of the policy.
  - On heightmap stairs the transfer failed once, up the stairs at 1 m/s on Menagerie's contacts, the flex's
    round noses (`mujoco_go2.py` above). On box stairs the transfer passes everywhere, and the policy, trained on
    ramps, fails one command: sideways up the stairs Vernon's tracking RMS is 0.39 (MuJoCo's 0.21).
- Retrained on box stairs, the same rewards and 2000 iterations (67 min; `2026-11-26_11-24-57`), the policy passes
  the whole gate, policy and transfer: on every stairs command the twins' velocities are within 0.05 of Vernon's,
  sideways up the stairs 0.36 m/s in all three. Training ended tracking to 0.83 and 0.83 at curriculum level 2.22.
  Its gait meets every target in Vernon (2.1 to 2.4 footfalls a second, duty 0.43 to 0.46, swings clearing 8 to
  9 cm, the diagonals in step 92 to 100% of the time), standing a little higher, 0.31 to 0.33 m. All four 15 s
  climbs reach the top 0.64 m up, blind.
  - Vernon had stalled on the rough terrain at Menagerie's soft feet (0.07 of 0.5 m/s) while walking at every
    stiffness of the training range. A foot sunk past a triangle's plane got a contact normal pointing down, which
    held it in the ground. Triangles are now one-sided, and Vernon walks 0.42 m/s there.

`play.py` plays a policy under keyboard commands in Vernon, the MuJoCo twin, or both from one start, and records MP4s.

- The physics stays the training environment's single CPU world, and a render world mirrors it. The render world
  imports the same MJCF, and each frame sets every link's transform in its parent's space from the batch's link
  poses.
- The window opens before the physics worlds: its asset service is a superset of the one the worlds would start
  without a renderer, and a process has one service.
- Each key press steps the velocity command, rather than a held key setting it, because MuJoCo's passive viewer
  reports presses only, and both windows steer alike. The viewer's own shortcuts for the same letters toggle its
  render flags, so it restores them every frame.
