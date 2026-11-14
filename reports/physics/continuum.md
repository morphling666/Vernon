# Physics phase 4, milestones 1 to 4: the continuum in Python

This report measures milestones M1 to M4 of phase 4 of `specs/physics/architecture.md` (section 7.3): explicit
MLS-MPM on a sparse block grid (`continuum.py`, `mpm.py`, `continuum_cook.py`) with the convex contact and coupling
of Yu et al. (IROS 2025) (`continuum_contact.py`, `coupling.py`) in `frontend/python/engine/physics`. The design and
its rejected alternatives are in `specs/physics/design.md`, Continuum. M5, the C++ engine, is not started.

## Provenance

- Source revision: Vernon `9f428bf5` with uncommitted work; VernonDSL `8ce1e82` with uncommitted work.
- Platform: Windows 11 (10.0.26300), AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090, driver 610.88.
- Python 3.11.9, numpy 1.26.4.
- Tests run on the VernonDSL CPU backend in f64. Benchmarks run on CUDA in f64.
- Solver settings unless stated: 16 Newton iterations, 1 conjugate gradients iteration per direction, 12
  line-search iterations, relative tolerance `5e-2`, 8 points per cell.

## Summary

| Milestone | Planned check | Result |
|---|---|---|
| M1 MPM core, elastic and liquid | momentum in free fall | Met: ballistic motion exact to `1e-10`; a spinning cube keeps its momentum to `1e-12` and its angular momentum to `2e-3` |
| | an elastic cube lands and keeps its shape | Met |
| | deterministic reruns | Met: bit-identical (no atomics) |
| | a dam break settles level with its volume kept | Partly: the liquid column spreads; neither its level nor its volume is checked |
| | f32 matches f64 | Not tested |
| M2 sand and clay | a sand column collapses to the angle its friction implies | Partly: 45° sand piles at least a spacing higher than 15° sand. The strip footing benchmark below validates the strength quantitatively |
| | clay stays deformed | Met; snow compacts on landing |
| M3 convex coupling with rigid bodies | a box rests on sand carrying its weight | Met for a free body and an articulated one |
| | a light body floats on liquid | Met, at a draft set by the grid (below) |
| M4 LittleDog walks on sand, two-way | | Met in `test_continuum.py`, not `test_scenes.py`: it stands at its weight and trots 1.1 cm/s open loop |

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

## Cost

| Bed | Points | Substeps per 0.004 s | Substep | Slower than real time |
|---|---|---|---|---|
| 3 cm | 3200 | 6 | 56 ms | 84× |
| 1.5 cm | 12800 | 11 | 142 ms | 390× |

CUDA, f64, strip footing, including a reaction readback every step. This is not profiled. Each substep runs the grid
build, the transfers and 16 Newton iterations of several launches each over small grids.

Compiling the substep on CUDA takes 50 to 60 s at 16 Newton iterations of 1 conjugate gradients iteration and about
400 s at 64, because the Program's loops unroll. Nothing is cached across processes. On the CPU, 16 of 4 takes
about 6 minutes.

## Known artifacts and open work

- **Speed.** The solver is 2 to 3 orders of magnitude from real time, the largest gap for robot learning on sand.
  Profiling comes first. After it the candidates are f32, fewer Newton iterations (the forces moved 15% between 16
  and 64), fusing the Newton iteration's launches, and Mixed MPM (Daviet et al.), whose implicit steps avoid the
  wave-speed substep for stiff sand (architecture.md 7.3).
- **Unconverged friction.** Frictional cones on points sharing nodes stop Newton at 4 to 30% relative residual
  even with exact directions. Starting from the last substep's impulses made it worse and was removed.
- **Grid width.** A body loads about a spacing more than its own width, so bodies should span several cells. This
  also shapes sim-to-real: a foot's sinkage and traction at a given spacing must be identified against hardware, as
  the cloth parameters are (section 11).
- **Staggered coupling.** The rigid step runs without the sand's support, so the coupling step must stay at
  0.005 s or less.
- **Missing checks.** f32 against f64, the dam break's level and volume, the angle of repose against the friction
  angle, and cloth lying on sand.
- **Gait.** The trot is open loop and slips on 30° sand. A policy trained on sand is the meaningful walking test.
