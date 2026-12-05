# VBD cloth: local line search and damping

Measured on the CPU backend, f64 unless noted, with `frontend/python/engine/physics/vbd.py`.

## Undamped Newton steps under compression

A 0.4 m sheet of 8 x 8 cells (5 cm edges), `ClothMaterial()` (`E t` 1000 N/m, density 0.2 kg/m^2), pinned along
one edge, its other vertices scattered by 1 cm (normal noise, seed 7), one predict at h = 1/60 s, then sweeps.

| Local step | Bending | Potential before | After sweep 1 | Largest vertex move |
| --- | --- | --- | --- | --- |
| Newton, no line search | 1e-4 | 18.2 J | 4846 J | |
| Newton, no line search | 0 | 18.2 J | 1.3e7 J | 3.16 m |
| Newton, halving line search | 1e-4 | 18.2 J | 1.67 J | |

With the line search the potential after sweeps 1 to 12 is 1.67, 0.31, 0.094, 0.050, 0.036, 0.029, 0.025, 0.023,
0.022, 0.021, 0.020 and 0.019 J, the same to five digits in f32. With 2 mm noise the plain Newton step already
decreases it (0.595 to 0.048 J after one sweep).

## Damping a falling cloth

The two-corner drape (0.5 m sheet, 10 x 10 cells, `E t` 2000 N/m, 10 substeps of 10 iterations per 1/60 s step):

- Damping on the vertex's own block, VBD's `(kd/h) H_ii (x - x_start)` with kd = 2e-3 s, scaled each substep's
  velocity by about 0.375: after 4 s the free corners had fallen only to z = 0.846 from 1.0, and a free cloth
  dropped from 0.2 m was still 9 to 14 cm above the ground after 1.5 s.
- Undamped, the free corners fall to the hanging length and swing between z = 0.51 and 0.73 for the whole 4 s, at
  up to 3.6 m/s.
- Gradient-difference stiffness damping (kd = 2e-3 s) with air drag 3/s: the drape settles below 0.02 m/s by 4 s,
  no edge stretched past 3%, in f64 and f32.

## Compiling the step

The soft cube (64 vertices, 4 colors, 10 substeps of 10 iterations), CPU backend, stage cache off, peak working set
from the process counters:

| Program | Launches | Compile | Peak working set |
| --- | --- | --- | --- |
| One sweep (`VbdIterations`, 1 iteration) | 4 | 4.1 s | 154 MB |
| The whole step in one Program | 420 | 24.3 s | 3675 MB |
| One substep (`VbdSubstep`), the host running 10 | 42 | 2.2 s | 474 MB |

The `solve_color` kernel itself is cheap to compile; a Program's compile grows with its launches, about 8.6 MB of
peak memory per launch, as a Program unrolls them. The step runs in 4 to 5 ms either way. `test_deformables.py`
went from 225 s to 62 s.

Before the split, after such a peak the CPU JIT's separately mapped sections landed more than 4 GB apart and the next
Program's load aborted (`IMAGE_REL_AMD64_ADDR32NB relocation requires an ordered section layout`), which VernonDSL's
contiguous COFF memory manager fixes.

## GPU backends

`f32`, 10 substeps of 10 iterations per 1/60 s step, wall time per step after warm-up (RTX 4090, Windows), with
Offset Geometric Contact for the ground and the box (`deformable_contact.py`). The box drape reads the positions back
and measures them every step; the others do not.

| Backend | Drape, 121 vertices, 6 colors | Soft cube on the ground, 64 vertices | Cloth on the ground, 4225 vertices | Cloth over a box, 1089 vertices |
| --- | --- | --- | --- | --- |
| CUDA | 8.3 ms | 4.7 ms | 10.8 ms | 13.3 ms |
| Vulkan | 14.3 ms | 11.7 ms | 18.1 ms | 17.6 ms |
| D3D12 | 14.0 ms | 12.0 ms | 15.7 ms | 17.1 ms |
| OpenGL | 14.3 ms | 12.0 ms | 13.9 ms | 19.2 ms |
| OpenGL ES | 13.9 ms | 11.6 ms | 15.2 ms | 18.3 ms |

Every backend ends the drape with its free corners at z = 0.4996, its pins exact and no edge stretched past 0.34%,
the cube resting at a center height of 0.1019 m with no tet below 0.97 of its rest volume, and the box drape at
least 4.97 mm off the box.

With one lane per vertex the same columns took 49.8 / 19.4 / 59.7 / 92.3 ms on CUDA, 38.2 / 22.2 / 40.4 / 103.4 ms
on Vulkan, 33.1 / 17.0 / 34.7 / 75.6 ms on D3D12 and 51.1 / 30.8 / 64.3 / 124.8 ms on OpenGL and OpenGL ES. That
time was not launch overhead: a CUDA Program of 62 trivial launches takes 0.12 ms, 2 us a launch, and a substep's
call blocks only because the CUDA backend keeps 4 records in flight, so the host waits on the device. Device time
per launch was the latency of one vertex: on the 4225-vertex cloth a color took 70 to 145 us whether it held 545 or
994 vertices, and the 25-vertex cloth took as long as the 4225-vertex one. A lane walked its ~20 elements and
contacts in chains of dependent loads (color, offsets, entries, corners, positions), twice or more per launch for
the line search, and a few hundred lanes cannot hide that. A team of 16 lanes per vertex takes the color to about
20 us (teams of 8 and 32 within 15%), and folding damping into the inertial targets drops the solve's pass over the
start positions. The 1.5 s of warm-up matters on this GPU: between compiles it drops to 210 MHz, and timings
taken while it ramps were off by up to 3x.

A CUDA substep on the cloths resting on the ground, pipelined with no readback:

| Solve | 4225 vertices | 25 vertices |
| --- | --- | --- |
| Potentials compared, 8 halvings for every lane | 1.28 ms | 1.19 ms |
| Exact energy changes, quadratic backtracking, a vertex stops once its step rounds away | 1.05 ms | 0.81 ms |
| Membrane block projected in closed form | 0.94 ms | 0.73 ms |
| Corner ids in the adjacency entries | 0.93 ms | 0.72 ms |
| Contacts listed within the radius's reach | 0.72 ms | 0.70 ms |

A color launch held its workgroups through all 8 tries, at about 3 us each, because a try's barriers need every
lane, and the launch takes its slowest workgroup's time. Stopping a workgroup once none of its vertices searches
gained nothing until nearly every vertex accepted at once: comparing two potentials that differ below their f32
rounding sent resting vertices through all their tries, and so did the edge vertices that a contact listed only
within the radius let bounce off the ground. With both fixed the large cloth costs what the 25-vertex one does, so
the substep is now the latency of its `iterations x colors` = 60 dependent launches, about 12 us each.

Chebyshev acceleration (`VbdOptions.chebyshev`) halves the error the sweeps leave in a substep of a hanging cloth
at `rho` 0.7 to 0.8, so half the iterations would do, but it is off: its extrapolation becomes velocity, a swinging
cloth's corner reached 0.88 m rather than 0.83 m at `rho` 0.7, and the drape over the box kept corners thrown up its
sides. Before the tables were shared across element kinds, `solve_color` bound 25 storage buffers and OpenGL and
OpenGL ES rejected it (portable limit 16).

## Contact against colliders

`test_deformable_contact.py`, CPU `f64` unless noted.

- Points within the contact radius of a box turned and moved off the origin each list exactly one feature (500
  points, faces, edges and corners all hit), its distance equal to the box's signed distance to 1e-12.
- A 2 x 2 sheet pinned at its corners, pushed by a collider rising at 0.5 m/s, keeps this least clearance over the
  collider's tip or top edge:

  | Collider | With surface face and edge pairs | Vertex pairs only |
  | --- | --- | --- |
  | Pyramid, tip into a face interior | 0.07 mm | -187 mm (through) |
  | Rod turned 45 degrees, top edge across the sheet | 0.31 mm | -125 mm (through) |

  The same pyramid run gives 0.07 mm in `f32` on CPU, CUDA, Vulkan, D3D12, OpenGL and OpenGL ES.
- Before the bound followed the carrier, both pushes went through even with the surface pairs: the collider closed
  each gap by 0.83 mm per substep while the pushed vertices could move only 0.4 of it.
- A 1089-vertex cloth draped over a 0.2 m box (`f32`, 90 steps) stays at least 4.7 to 4.9 mm from it on every
  backend, for a contact radius of 5 mm.
- A sheet dropped at 10 m/s onto a 4 mm plate stops on it: at 600 substeps per second a vertex crosses the plate in
  a fraction of a substep, and the bound alone keeps it out.
- Friction carries a sheet resting on a platform moving at 0.2 m/s to the platform's speed within 0.01 m/s in 1 s.

## Stiff solids

A 0.4 x 0.04 x 0.04 m tet cantilever (20 x 2 x 2 cells, 189 vertices) pinned at one end, CPU `f64`, 600 substeps
per second. One substep is frozen with the initial guess at the full fall, and the error is
max |x - x*| / max |x0 - x*| against x*, the minimizer from Newton with a finite-difference Hessian. Chebyshev
and Anderson run on the host around whole sweeps; Anderson keeps its iterate only below the plain sweep's
potential, which never rejected one here.

| Material | Sweeps | Plain | Chebyshev, rho 0.9 | Anderson, 5 iterates |
| --- | --- | --- | --- | --- |
| E 1e6, 1000 kg/m^3 | 10 | 0.17 | 0.028 | 0.018 |
| E 1e6, 1000 kg/m^3 | 20 | 0.059 | 0.0025 | 0.00016 |
| E 1e8, 1000 kg/m^3 | 10 | 0.78 | 0.69 | 0.65 |
| E 1e8, 1000 kg/m^3 | 100 | 0.46 | 0.31 | 0.012 |
| E 2e11, 7800 kg/m^3 | 100 | 1.0 | 0.99 | 1.2 |

- At the 10 to 20 sweeps a substep affords, neither acceleration makes stiff solids converge: a sweep carries
  information one vertex ring further, and the slow modes are the whole beam's bending.
- Under-convergence makes a stiff solid soft. At E 1e8 the beam's tip swings to 8 cm below its rest height in its
  first second at 10 iterations, where its static sag is 2.35 mm.
- JGS2 (Lan et al. 2025) targets exactly this, with a per-vertex basis precomputed from the rest Hessian
  (`M / h^2` included), co-rotated per vertex and sampled by cubature. It is not evaluated yet. Stiff solids are
  first needed by the vehicles' metal panels, and phase 3's targets are soft.

`test_self_contact.py`, CPU `f64`, with `self_contact` on. Each dynamic scene counts, at every step's end, the
surface edges passing through a face they share no vertex with:

| Scene | Steps | Crossings, self-contact on | Crossings, off |
| --- | --- | --- | --- |
| A 16 x 8 strip with its far half lifted 130 degrees over its near half, falling onto it | 90 | 0 | 207 |
| An 8 x 8 cloth dropped onto another resting on the ground | 60 | 0 | 236 |
| A 2 x 2 x 2 tet cube dropped onto another | 60 | 0 | |

- The folded strip's free edge ends over the near half, between its height and four contact radii above it; the
  upper cloth rests over the lower within three contact radii and does not reach the ground; the upper cube
  rests within three contact radii above the lower one.
- Each self-contact gradient a vertex row reports equals the finite difference of twice the row's energy (the
  row holds half the pair) to 1e-5, on two jittered sheets 4 mm apart.
- On two scattered sheets within the radius, the sweeps lower the potential from 13.0 to 7.33. Once they have
  converged it moves by 1e-9 either way: both vertices of a self pair can share a color.
- With self-contact on, a CUDA `f32` substep on the 1089-vertex cloth draped over the box costs 2.1 ms, against
  1.2 ms without, though that drape lists no self pairs. The extra is the refit's launch per tree depth, the two
  self detections and the surface rows that every vertex's solve sums. The 4225-vertex cloth on the ground takes
  17.2 ms a step, against 11.7 ms without. A tree walk shrinks its box to the nearest primitive found so far or the
  contact reach, which took that cloth from 26.8 ms.
- In `f32`, the fold scene and a self-contact drape of the 1089-vertex cloth over the box run with 0 crossings
  on CUDA, Vulkan, D3D12, OpenGL and OpenGL ES. The drape stays 5.00 mm from the box throughout.

## Coupling with rigid bodies

CPU `f64`, a 0.6 m hammock of 16 x 16 cells pinned along its border (stretch 5e3, damping 2e-3 s, drag 1/s), 10
substeps of 10 iterations at 60 Hz.

- The contact forces where the sweeps stop overstate the impulse the solve delivers: at a box's impact the
  summed reaction is 2.83 times the box's weight per step against the cloth's momentum change, and a per-vertex
  delivered share moves it only to 2.78. The global delivered share brings the sum to the momentum change: 1.3618
  against 1.3579 weights at impact, 1.0003 against 1.0007 at rest.
- A 0.2 kg box handed the step's reaction as a change of velocity after the step bounces higher each time and
  leaves the hammock by step 33 even with matched reactions: the cloth's stiffness against the box makes
  `K dt^2 / m` about 2.4. Responding substep by substep, the box lands, bounces lower each time and settles at
  z = 0.031 m, about 6 mm clear of the cloth, with no vertex inside it at any step.
- Settled, the cloth's push on the box averages its weight to 0.25% over 50 steps, and the box ends each step
  moving up at about 0.07 m/s while its height holds, `g dt (N - 1) / (2 N)` for N = 10: the rigid step adds
  the step's gravity at its start and the cloth's push builds over the substeps.

On the GPU backends in `f32`, with the box on the hammock for 200 steps and a 0.3 m arm swinging through a
12 x 9 curtain at 2 rad/s for 40 steps:

| Backend | Box on the hammock | Arm, pools | Arm, cooked model | Box with the deformables alone |
| --- | --- | --- | --- | --- |
| CPU | z 0.0309, push 1.0025 mg | 1.5398 rad/s | 1.5398 rad/s | z 0.0309, push 1.0025 mg |
| Vulkan | z 0.0309, push 1.0025 mg | 1.5383 rad/s | 1.5383 rad/s | — |
| DirectX | z 0.0309, push 1.0025 mg | 1.3676 rad/s | 1.3699 rad/s | — |
| CUDA | z 0.0309, push 1.0025 mg | 1.5269 rad/s | 1.5269 rad/s | z 0.0309, push 1.0025 mg |
| OpenGL, OpenGL ES | fails to compile | fails to compile | fails to compile | z 0.0309, push 1.0025 mg |

- No vertex enters the box or the arm on any backend, and every arm run loses exactly the angular impulse the
  reactions carry about the hinge.
- The arm's end speed is chaotic in `f32`: on the CPU, starting at 1.999 or 2.001 rad/s instead of 2 ends it at
  1.47 rad/s, and DirectX parts from the CPU by step 20 and loses 0.08 rad/s in one step when the curtain snags
  at step 35.
- On OpenGL both rigid stacks fail to compile: the pools `find_pairs` binds 23 storage buffers and the cooked
  model's `predict` binds 30, over the portable 16. The deformable world with a responding body, its colliders
  moved by hand, runs on all five.

The same two scenes run in the C++ physics System (`physics_system_test.cpp`), with the hammock and the curtain
cooked as mesh assets, the box a free body and the arm a one-link tree on a hinge. They pass on CPU `f64` and on
Vulkan and DirectX in `f32`:

- The box comes to rest on the hammock within 200 steps: no vertex is inside it, its height varies under 3 mm over
  the last steps, and the cloth's push averages its weight to 2% on the CPU and 5% on the GPUs. The render mesh
  has the asset's 1536 surface triangles.
- The arm sweeping the curtain at 2 rad/s ends under 1.9 rad/s, with the curtain's mean height still above 0.27 m.
  Its loss of angular momentum matches the reactions' angular impulse about the hinge to 3% on the CPU and 5% on the
  GPUs.
- Wall times, including load and cook-time device setup: the hammock's 200 steps take 8.9 s on the CPU, 25 s on
  Vulkan and 22 s on DirectX; the curtain's 40 steps take 2.3 s, 24 s and 19 s. The GPU times are not yet profiled.

## Rods

A 0.5 m cable of 10 segments (density 0.05 kg/m, EI 0.75 N m^2), clamped by its first two vertices, settles under
10 substeps of 20 iterations with drag 5/s. Its tip sags within 1% of the Euler-Bernoulli `w L^4 / (8 EI)` times
`1 + 2 l / L`. The clamp's bend spans a whole segment of which half lies on the beam. A cable draped over a ridge
needs 240 steps, not 120, to still under 0.02 m/s: at 120 it still swings at 0.062 m/s.

## Promoted soft solids

CPU `f64`, a 0.1 m cube of 2 x 2 x 2 Kuhn cells (1e3 kg/m^3) promoted into the pools with 5 mm spheres on its
surface vertices:

- Falling freely, it stays one island and keeps its shape to 1e-12.
- Squeezed by 1 N against a static wall (E 1e4 Pa, Poisson 0.05), its shortening is within 2% of `F L / (E A)`.
  Two plates pushed by world-fixed forces are not a test of this: a tilt `theta` adds a torque of about
  `0.15 F theta`, and the pair rolls over. The default sleep speed of 0.05 m/s also freezes a slow squeeze at 3%
  short, so the scenes disable sleep.
- Resting on the ground (E 1e5 Pa), the top layer's drop relative to the bottom one matches linear FE on the same
  mesh with a frictionless floor to 1%, and the contacts carry the weight to 1e-4. Compared to the cube's origin,
  the sag also holds the contacts' compliance; at E 1e4 Pa it is 5% off from the nonlinearity.
- Stable Neo-Hookean without its log term has a rest energy `V mu^2 / (2 lambda)`, 0.769 J for that cube, which the
  derivative checks must not take for zero.

In `f32` CUDA, Vulkan and DirectX agree. The fall drifts 2.6e-5 m from its shape, the squeeze reaches 0.982 of
`F / (E A)`, the ground sag 0.996 of linear FE, and the contacts carry 1.0000 of the weight.

## Done criteria

- **Cloth on a moving robot.** A 0.36 m sheet of 12 x 12 cells with self-contact falls over a two-link arm whose
  yaw joints, under position control, swing through 0.6 and 0.7 rad over 2 s. At every step's end no vertex is
  inside either bar, at least 5 mm clear, and no edge crosses a face. The joints reach their commanded peaks to
  0.03 rad. Without armature the arm diverges on the sheet's first touch, from reactions of 1e-5 N s. A servo's
  `kv` is an explicit force, and the forearm's `h kv` is 8.7 times its effective inertia. 0.05 kg m^2 of armature,
  as a geared joint has, keeps it stable.
- **A gripper squeezes a soft object.** A 6 cm promoted cube (E 5e4 Pa, 500 kg/m^3, friction 1) rests on the
  ground. Two fingers on position-controlled sliders close 5 mm past its sides and squeeze it about 0.48 mm narrower.
  Then the carriage rises 8 cm over 1 s. Friction from the squeeze carries the cube with it to 5 mm, with no tet
  inverted and Newton under its iteration cap. Fingers shorter than the cube touch only its middle layer, which
  leaves the cube's outer width unchanged.

In `f32` CUDA, Vulkan and DirectX agree to the digits printed:

| Scene | CUDA, Vulkan, DirectX |
| --- | --- |
| Drape | 5.00 mm from the bars at the nearest, 0 crossings, joint peaks ±0.609 and ±0.695 rad |
| Grasp | squeezed 0.479 mm, the carriage rises 79.8 mm and the cube 79.6 mm, its lowest particle at 83.3 mm |

OpenGL and OpenGL ES do not run either scene, since neither runs the rigid step (section "Coupling with rigid
bodies").

## Identification on synthetic recordings

Each fit starts well off the known parameters and stops at the recording's noise:

| Benchmark | Noise | Fitted | Known |
| --- | --- | --- | --- |
| Cantilever, middle marker hidden for 0.5 s | 0.5 mm | bending within 3%, damping within 15% | 3e-3 N m, 1e-3 s |
| Squeeze against a force sensor | 0.02 N | Young's modulus within 2% | 5e4 Pa |
| Box on the hammock | 0.5 mm | mass 0.189 kg, stretch 4717 N/m, their ratio 0.2% off | 0.2 kg, 5e3 N/m |

Without noise the box's fit recovers both to 1e-9 in 42 evaluations. With noise the ride's valley along a constant
stretch over mass lets each drift by 5%, so the rig weighs the box.
