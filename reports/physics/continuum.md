# Physics phase 4, milestones 1 to 4: the continuum in Python

This report measures milestones M1 to M4 of phase 4 of `specs/physics/architecture.md` (section 7.3): explicit
MLS-MPM on a sparse block grid (`continuum.py`, `mpm.py`, `continuum_cook.py`) with the convex contact and coupling
of Yu et al. (IROS 2025) (`continuum_contact.py`, `coupling.py`) in `frontend/python/engine/physics`. The design and
its rejected alternatives are in `specs/physics/design.md`, Continuum. M5, the C++ engine, is ported: its results
are under Cost and in `specs/physics/design.md`, Continua in the engine.

## Provenance

- Source revision: Vernon `9f428bf5` with uncommitted work; VernonDSL `8ce1e82` with uncommitted work.
- Platform: Windows 11 (10.0.26300), AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090, driver 610.88.
- Python 3.11.9, numpy 1.26.4.
- Tests run on the VernonDSL CPU backend in f64. Benchmarks run on CUDA, in f64 unless stated; worlds now default
  to f32 on a GPU (Precision below).
- Solver settings unless stated: 16 Newton iterations, 1 conjugate gradients iteration per direction, 12
  line-search iterations, relative tolerance `5e-2`, 8 points per cell.

## Summary

| Milestone | Planned check | Result |
|---|---|---|
| M1 MPM core, elastic and liquid | momentum in free fall | Met: ballistic motion exact to `1e-10`; a spinning cube keeps its momentum to `1e-12` and its angular momentum to `2e-3` |
| | an elastic cube lands and keeps its shape | Met |
| | deterministic reruns | Met: bit-identical (no atomics) |
| | a dam break settles level with its volume kept | Partly: the liquid column spreads; neither its level nor its volume is checked |
| | f32 matches f64 | Met on the footing benchmark within 4% (Precision); not a test |
| M2 sand and clay | a sand column collapses to the angle its friction implies | Partly: 45° sand piles at least a spacing higher than 15° sand. The strip footing benchmark below matches Vesic at the default substep, but not at others (Substep convergence) |
| | clay stays deformed | Met; snow compacts on landing |
| M3 convex coupling with rigid bodies | a box rests on sand carrying its weight | Met for a free body and an articulated one |
| | a light body floats on liquid | Met, at a draft set by the grid (below) |
| M4 LittleDog walks on sand, two-way | | Met in `test_continuum.py`, not `test_scenes.py`: it stands at its weight and trots 1.1 cm/s open loop |
| M5 the C++ engine | a box and a foot rest on sand on every backend; the editor demo | Met: both bear their weight within 1% on the CPU, Vulkan and DirectX. LittleDog stands for 0.5 s, then sinks to the floor and tips over at 1.3 s. About 80 times slower than real time on the CPU |

Phase 4's done criterion also asks that cloth lie on sand (mesh deformables as MPM colliders, section 7.4). That is
not built.

All 15 `test_continuum.py` tests pass (1063 s on the CPU, most of it compiling), as do the other physics suites
(`test_coupling`, `test_scenes`, `test_identification`, `test_deformable_contact`, `test_deformable_assets`,
`test_deformables` and `test_contacts`, 52 tests).

## Strength of sand: strip footing

A rough strip footing 6 cm wide is pushed at 5 cm/s into a plane-strain bed of 30° sand, 0.6 m long and 0.3 m deep,
between frictionless walls 2 cells apart. Its stress `q` gives `k = q / (rho g z)` at depth `z` below the settled
surface, against Terzaghi-Vesic `N_q + N_gamma B / 2z` (`N_q` 18.4, `N_gamma` 22.4). The probe settles the bed for
0.3 s and then reads the footing's reaction every 0.004 s step.

| Model | Spacing | `k`, 1 to 3 cm | 3 to 5 cm | 5 to 7 cm | 7 to 8 cm |
|---|---|---|---|---|---|
| Vesic, footing width 6 cm | | 55.5 | 35.6 | 29.7 | 27.4 |
| Drucker-Prager cone (Klar et al. 2016) | 3 cm | about 160 throughout | | | |
| Mohr-Coulomb | 3 cm | 103 | 74 | 62 | 53 |
| Mohr-Coulomb with F-bar | 3 cm | 87 | 64 | 56 | 49 |
| Mohr-Coulomb with F-bar | 1.5 cm | 88 | 58 | 45 | 42 |

In MPM a footing loads a strip about a spacing wider than itself, because its contact points reach the nodes around
it. On that width:

| Spacing | Loaded width | Vesic, 3 to 5 cm | 5 to 7 cm | 7 to 8 cm | Measured | Error |
|---|---|---|---|---|---|---|
| 3 cm | 9 cm | 44 | 35 | 32 | 43, 37, 33 | within 5% |
| 1.5 cm | 7.5 cm | 39 | 32 | 30 | 46, 36, 33 | 10 to 17% high |

These agreements hold at the default substep only. The bed slumps a quarter of its height before the footing
arrives, and both the slump and the resistance change with the substep (Substep convergence below).

What the benchmark settled:

- **Mohr-Coulomb, not Drucker-Prager.** In non-associated plane strain the Drucker-Prager cone meets Mohr-Coulomb at
  `alpha = sin(phi) / 3`, so its 30° cone acted as about 44° sand. The Mohr-Coulomb return works in principal
  Hencky strains in closed form, onto the main plane or either edge.
- **F-bar on the substep's volume change.** Sand and clay flow without changing volume, and 8 points per cell over
  27 nodes over-constrain that. Averaging each substep's volume change over the nodes removes 10 to 15% of the
  resistance. Averaging each point's total volume instead diffused the compression away from the footing: `k` fell
  to 5 at 3 cm and 2 at 1 cm.
- **Settings matter less than the model.** At 64 Newton iterations Mohr-Coulomb gave 64 to 85; the solve does not
  converge under the footing at either count.
- **Bed stiffness:** a ten times stiffer bed resisted more (72 to 98), not less.

## Coupling

- **Bodies in the solve.** Free bodies' twists and articulations' joint velocities are unknowns of the contact
  solve, through the rigid step's mass matrix and link Jacobians, preconditioned by an exact block `L D L^T` of
  nodes and systems. Simpler preconditioners failed: with block-diagonal directions LittleDog's legs took ten times
  its weight per step and kicked the sand out.
- **Momentum-consistent reactions.** Each contact point also takes its share of its nodes' residual, so the
  colliders' impulses sum to the momentum the material took even when the solve stops short. Unconverged cones
  alone swung a pressed plate's and its floor's impulses by up to the bed's weight.
- **LittleDog** on a 0.12 m bed at 3 cm spacing, with kp 20 and kv 0.5 position servos and a 0.005 s coupling step:
  - It stands upright, with its base above the sand by more than 5 cm.
  - The cones' reactions average 1.3 times its weight in stance, while its momentum takes one.
  - Trotting at a 0.4 s period, the reactions average 1.07 times its weight and it gains 1.1 cm in 1 s.
  - It needs feet enlarged from 1 to 3 cm, since 1 cm feet are below the grid's resolution and sink through. The
    coupling is still staggered between steps: at a 0.01 s step it pitches over within 0.7 s.
- **Floating.** A 12 cm box half as dense as the liquid (should float 6 cm deep) floats 3.4 cm deep after 2.5 s at
  4 cm spacing, the draft of a 16 cm box, and takes over a second to settle. A dense box comes within a cell of the
  floor, with liquid still squeezing out from under it at about 1 cm/s after 1 s.

## Precision

Worlds without an explicit precision now take f64 on the CPU and f32 on a GPU, as the cooked Programs do. f32 first
failed in two ways, both fixed (design.md, Continuum, Precision):

- **NaN.** At about 5 cm depth the footing's force turned NaN. A node at the material's edge weighs down to 1e-13 kg,
  and its 3x3 block's determinant flushed to zero in f32. The block is now inverted at unit mean diagonal.
- **Contact normals.** f32 met 15% more resistance than f64 at 3 cm and 22 to 52% more at 1.5 cm. Points rest about
  40 µm from the footing's face, and a contact's normal was the gap from the nearest surface point, which in f32
  spans a few spacings of the positions: 1306 of 2120 contact normals differed from f64, some by 90°. A face contact
  now takes the face's normal.

How it was found: rounding the f64 state to f32 between steps changed nothing, and the material update in f32 is
within 1 Pa of f64, so the arithmetic within a substep was at fault. From one f64 state, one f32 substep matched the
grid, the free velocities (1e-5 m/s) and the contact depths, and parted at the normals.

| `k` at depth | 3 to 5 cm | 5 to 7 cm | 7 to 8 cm |
|---|---|---|---|
| f64, 3 cm | 64 | 56 | 49 |
| f32, 3 cm | 67 | 58 | 50 |
| f64, 1.5 cm | 58 | 45 | 42 |
| f32, 1.5 cm | 58 | 46 | 41 |

## Substep convergence

The strip footing at the substep the default `cfl` 0.5 gives and at others (`ContinuumOptions.cfl` scales the
substep), f32, 16 Newton iterations unless stated. `k` is on the loaded width, against Vesic's 44 at 3 to 5 cm.

| `cfl` | Substeps per 0.004 s | Settled surface | `k`, 3 to 5 cm | Gaps from the point's surface: settled | `k`, 3 to 5 cm |
|---|---|---|---|---|---|
| 1.0 | 3 | 0.2205 m | 40.8 | 0.2895 m | 36.9 |
| 0.5 | 6 | 0.2210 m | 44.7; 46.0 at 64 iterations | 0.2899 m | 39.7; 42.0 at 64 iterations |
| 0.25 | 11 | 0.2225 m | 46.2 | 0.2902 m | 43.0 |
| 0.125 | 21 | 0.2286 m | 50.3; 51.2 at 64 iterations | 0.2907 m | 58.5; 49.3 at 64 iterations |
| 0.0625 | 41 | 0.2412 m | 55.3 | | |

The bed is poured 0.3 m deep. f64 gave the same trend (42.8 at 0.5, 50.7 at 0.125), so it is not precision.

- **Contact at point centers.** A point's gaps run from its center, so a body has a quarter cell (half a point
  spacing) to spread into at every surface it rests against. In the two-cell slab between frictionless walls the
  points spread until their outermost centers touched the walls, 4.5 cm wide to 6 cm, and the sand slumped 26% of
  its height while its points kept their volume, packing pairs of point layers below the grid's resolution. How
  far it slumped depended on the substep, and the footing's resistance followed. In a slab 8 cells thick the
  settled surface no longer depended on the substep (0.2741 m at `cfl` 0.5, 0.2746 m at 0.125), but the footing still did:
  `k` 37 at 0.5 and 63 at 0.125.
- **Ruled out:** the 3x3 SVD, which rebuilds near-identity strains to `1e-11` in f64, and the Mohr-Coulomb and
  von Mises returns, which keep the trace and leave uniaxial strain elastic in 30° sand.
- **How the gap shows.** The slab, poured with the `F` that carries its weight, holds still for one substep. Then it
  spreads across its width by about `1e-3` strain per substep, its compression relaxes to `J = 1` within four
  substeps, and, carrying no stress past the tension cutoff, it falls at nearly `g`. A 0.6 m wide bed starts
  sinking too (2.4 m/s² by the sixth substep), as its bottom layer falls into the floor's gap. An elastic slab,
  which carries tension, widens 0.7 mm rather than 15 mm and does not slump.
- **Gaps from the point's surface** (half the cube root of its volume) stop the slump: the bed settled 9 to 10 mm
  at every substep. The change was reverted because it broke two liquid tests. A dense box stayed 8 cm above
  the liquid's floor after 2 s, against a bound of one cell. A light box was still moving at 0.19 m/s, mostly
  sideways.
- **The contact solve.** With the slump gone, the footing still met more resistance at smaller substeps. At 64
  iterations the spread between `cfl` 0.5 and 0.125 fell from 47% to 17%, and the solves still stopped at the cap:
  the error each unconverged solve leaves accumulates with the substeps (Unconverged friction, below).
- **LittleDog on sand,** open loop: its base height 0.5 s in converged from `cfl` 0.25 (0.171 m at 0.25 and at
  0.125, 0.164 m at 0.5, 0.154 m at 1.0). It fell over within 2 s at every substep, so its walk measures nothing.

## Cost

| Precision, bed | Points | Substeps per 0.004 s | Substep | Slower than real time |
|---|---|---|---|---|
| f64, 3 cm | 3200 | 6 | 52 ms | 77× |
| f32, 3 cm | 3200 | 6 | 19 ms | 29× |
| f32, 1.5 cm | 12800 | 11 | 16 ms | 44× |
| f32, 3 cm, 0.12 x 0.06 m bed | 128 | 6 | 16 ms | 24× |

CUDA, 16 Newton iterations, synchronized wall time over 25 steps of the pressed footing, without readbacks.

- **The substep is overhead-bound.** 128 points cost 84% of what 3200 do, and 12800 no more than 3200. At one
  Newton iteration a substep takes 8.3 ms on 3200 points and 7.7 ms on 128.
- **Where the overhead is.** A substep is one Program call of about 40 dispatches plus about 18 per Newton
  iteration, each over a few hundred workgroups at most. Profiling the host shows about a third to a half of a call in
  Python binding its 94 tensor views and the rest in the native schedule call, which waits for the device. The GPU
  is mostly idle.
- **Newton iterations are not the lever.** At 4 iterations a substep takes 8.9 ms, but the footing meets twice the
  resistance (`k` 113 to 170).

**In the C++ engine** (`PhysicsSystem`, the cooked sand bed: 8480 points at 1.5 cm, 5 ms coupling intervals, rigid
world at 1 ms):

- The CPU takes 74 ms per millisecond simulated with the bed alone (0.37 s per interval), and 81 to 85 ms with
  LittleDog standing on it. That is about 80 times slower than real time.
- The editor's sand demo on Vulkan ran at 155 ms a frame over 300 frames. How much simulated time a frame covers was
  not measured.
- Results agree across backends: the dropped box and the slider foot each sink about 2.1 cm, with the sand bearing
  their weight within 1%, on the CPU, Vulkan and DirectX.

Compiling the substep on CUDA takes 50 to 60 s at 16 Newton iterations of 1 conjugate gradients iteration and about
400 s at 64, because the Program's loops unroll. Nothing is cached across processes. On the CPU, 16 of 4 takes
about 6 minutes.

## Known artifacts and open work

- **Speed.** In f32 the solver is 24 to 44 times slower than real time, and the time is fixed per substep call, not
  per point. The C++ engine (M5) binds a schedule once rather than Python per call, yet stays about 80 times slower
  than real time on the CPU. With the substep dependence below, this moves sand, snow and clay to Mixed MPM: one
  implicit step per coupling interval, gated on convergence before cost (architecture.md 7.3; design.md,
  Continuum, Mixed MPM).
- **Unconverged friction.** Frictional cones on points sharing nodes stop Newton at 4 to 30% relative residual
  even with exact directions. Starting from the last substep's impulses made it worse and was removed.
- **Substep dependence.** Results change with the substep: contact at point centers lets a bed slump by an
  amount that depends on it, and each unconverged contact solve adds resistance (Substep convergence). Neither the
  footing's agreement with Vesic nor any result identified against hardware carries over to another substep until
  both are fixed.
- **Grid width.** A body loads about a spacing more than its own width, so bodies should span several cells. This
  also shapes sim-to-real: a foot's sinkage and traction at a given spacing must be identified against hardware, as
  the cloth parameters are (section 11).
- **Staggered coupling.** The rigid step runs without the sand's support, so the coupling step must stay at
  0.005 s or less.
- **Missing checks.** f32 against f64 as a test (the footing benchmark compares them), the dam break's level and volume, the angle of repose against the friction
  angle, and cloth lying on sand.
- **Gait.** The trot is open loop and slips on 30° sand. A policy trained on sand is the meaningful walking test.
