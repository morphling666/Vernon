# World step performance: LittleDog at 1 kHz

Measured 2026-11-10 on the Windows workstation (Release, `windows_build`), with `LocomotionTest.StandsStillAtItsHeight`
standing LittleDog (13 bodies, 10 shapes, 9 pairs, 18 dofs) for 2 s of 1 ms steps through `PhysicsSystem`. Step time
is the System's run, averaged over the stand; control is `Quadruped::update`. Per-kernel times came from the
schedule's scope timings (`ProgramSchedule::setTimings`), summed per node over 1000 steps.

| Change | Tier | Device | Step ms | Kernels ms |
| --- | --- | --- | --- | --- |
| Start | tier128_f64 | CPU | 7.10 | 6.90 |
| `sdf_contacts` grid from the SDF pairs found; CPU workgroups exclusive, state reused | tier128_f64 | CPU | 3.62 | 3.49 |
| 32-body tier | tier32_f64 | CPU | 1.14 | 1.07 |
| Lane scans of two barriers in `block_scan` and `digit_scatter` | tier32_f64 | CPU | 0.60 | 0.54 |
| Same | tier32_f32 | Vulkan | 2.74 | 1.16 (device) |

Control takes 0.04 ms per step in every row. Pack, upload, readback and store take 0.03 ms together on the CPU.

## Findings

- At the start, `sdf_contacts` launched one workgroup per SDF pair slot (32 in tier128) with no SDF pair in the
  world: 2.36 ms. A barrier kernel's workgroup costs its barriers on the CPU whether or not it has work.
- CPU barrier cost, from a 128-lane kernel with 1 and 15 barriers over 1 and 33 workgroups (one runner):

  | | Per workgroup | Per barrier |
  | --- | --- | --- |
  | Before | 9.0 us | 1.77 us (14 ns per lane) |
  | Exclusive workgroups, reused state | 3.4 us | 0.96 us (7.5 ns per lane) |

  The per-workgroup cost was a 128 KiB arena allocated and zeroed per group; the per-lane cost was a mutex and a
  site search in every coroutine-handle lookup.
- In tier128 the islands sort every contact slot (2816) and incidence entry (5632), live or not, and the broadphase
  takes the hierarchy (256 shapes), whose code sort is eight radix passes. Those were 2.4 ms of the 3.5 ms.
- A Hillis-Steele lane scan takes 15 barriers. A single-workgroup `digit_scatter` went from 31 to 8 us and a
  `block_scan` from 18.5 to 6 us with the two-barrier lane scan.
- At 0.54 ms the largest kernels are `solve_island_iterations` (87 us), `predict.1` (47 us) and the islands'
  incidence sort (`by_body`, 2 x 25 us scatter and 2 x 18 us counts).
- On Vulkan the device takes 1.16 ms, 0.72 ms of it in `solve_island_iterations` (an island with an articulation is
  always in the iterative class); recording, submission and waiting take another 0.9 ms, and the readback 0.42 ms.
  The first run after a recook spends about 45 s creating pipelines.

# World step performance: the editor's body drop at 1 kHz

Measured 2026-11-11 on the same workstation, with `BodyDrop*` in `RobotSimulatorTests` dropping the editor's body
drop scene (200 body rows, 5 articulations that never sleep, about 360 pairs once settled) for 6 s of 1 ms steps
through `PhysicsSystem` on tier256_f64 (CPU, one thread). Step time is the System's run, averaged per 0.25 s;
landing is the worst average (about 1.0 to 1.25 s), settled the last (6 s). Group times are the schedule's scope
timings per step. The old CPU engine took 1.5 ms at landing and 0.56 ms settled.

| Change | Settled ms | Landing ms |
| --- | --- | --- |
| One-lane iterative islands; workgroup classes at their own dofs | 1.48 | 2.67 |
| Incremental host packing (change cursors, store skip) | 1.31 | — |
| One-launch refit, a workgroup per world | 1.21 | 2.47 |
| Serial sorts on the f64 tiers | 0.91 | 2.21 |
| Workgroup classes solved as dense ones on the f64 tiers | 0.89 | 1.65 |
| Barrier phases past the first only resume each lane's coroutine (VernonDSL) | 0.85 | 1.60 |

## Findings

- Before the resume-only phases, every lane at every barrier recopied the packed argument record, rewrote its
  builtins and found its coroutine handle through `vernonCpuLaneAddress`. A 64-lane kernel looping over two
  barriers (16 workgroups, 801 barriers) went from 7.5 to 3.1 ns per lane per barrier with 2 views and from 13.1 to
  3.5 ns with 24 views. In the body drop, settled, the articulations' `predict` went from 81 to 52 us, `solve` from
  33 to 26 us and `constrain` from 26 to 18 us; the step's kernels take 0.71 ms. Landing is unchanged within noise:
  its largest kernels, `pair_contacts` and the iterative islands, have no barriers on the f64 tiers.

- Host packing took 266 us per step at the start, repacking every body; with the change cursors it takes about 90 us.
- The sorts (`by_body`, `slots_by_island`, `by_code`, `by_kind`) took about 300 us settled as parallel radix sorts,
  three launches and two barrier-heavy workgroup passes per 8-bit digit. As one serial invocation each they take
  under 20 us together.
- At landing `solve_island_groups` took 320 us: a workgroup class barriers once per factorization column and twice
  per back-substitution step, each resuming every lane. Solved as dense islands, the bounded classes take 188 us.
- Settled, the step's kernels take about 0.77 ms: `pair_contacts` 225 us (about 0.6 us per pair), the articulations'
  `predict` 81 us, `contact_rows` 59 us, the articulation island's conjugate gradients 57 us, `find_pairs` 55 us,
  the articulations' `solve` 33 us and `constrain` 26 us. At landing the dense islands (188 us) and the iterative
  islands (185 us) add the most.
- The articulation kernels give a link or dof per lane and barrier once per factorization column, so most of
  `predict`'s time is lanes resumed at barriers.
- More CPU runners (`VERNON_CPU_INVOCATIONS_PER_RUNNER`) make the step slower: waking threads costs more than the
  kernels of a few hundred bodies save.

## On Vulkan

The same test on tier256_f32 through Vulkan (RTX 4090). Step time is the System's run as above; the device span is
the step's kernels from the first scope's start to the last one's end, at the last block (settled) and at landing.

| Change | Settled ms | Landing ms | Settled device ms | Landing device ms |
| --- | --- | --- | --- | --- |
| Classes 6, 12, 18 dense; articulated islands iterative | 4.55 | 7.78 | 2.79 | 4.76 |
| Class 6 dense, 12 to 60 workgroups; articulated islands in workgroup classes | 3.88 | 4.75 | 1.82 | 2.26 |
| Cone velocities and changes kept per Newton step | 3.65 | 4.39 | 1.48 | 1.87 |

- Before, `solve_island_iterations` took 2.06 ms settled and 2.10 ms at landing: each robot's island had one lane
  assembling and factoring its preconditioner block through device memory, and CG took one or two steps after it.
  The 12- and 18-dof dense classes took 1.47 ms at landing, one thread factoring each island.
- With the articulations in workgroup classes, those classes take 1.10 ms settled and 1.34 ms at landing; keeping
  each cone's velocity and change per Newton step brings them to 0.76 ms and 0.95 ms. The 12-dof class, holding the
  chains and tables (10 and 11 dofs, 4 to 8 Newton steps), is still the largest kernel at about 450 us.
- Staging each cone's rows in workgroup storage, every lane walking the island's cones in lockstep, gave 1.71 ms
  settled but 2.74 ms at landing: a 40-dof pile took 579 us against 421 us.
- Outside the device span, recording, submission, waiting and the readback take about 2.2 ms of the 3.65 ms.
- The CPU tiers have no workgroup classes and are unchanged: 0.90 ms settled and 1.57 ms at landing.
