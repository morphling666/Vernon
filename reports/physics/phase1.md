# Physics phase 1: parity, step time and LittleDog training

This report measures phase 1 of `specs/physics/architecture.md`: the cooked physics Step in
`frontend/python/engine/physics`, the `BatchPhysics` facade in `Vernon/physics`, and the rsl_rl environment in
`frontend/python/legged_lab/vernon`. It checks the four done criteria of phase 1.

## Provenance

- Source revision: VernonDSL `44c80d5` with uncommitted work (`-dirty`); Vernon `71080c63` with uncommitted work.
- Platform: Windows 11 (10.0.26300), AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090, driver 610.88 (WDDM).
- Python 3.11.9, torch 2.7.0+cu128, rsl-rl-lib 5.0.1, numpy 1.26.4.
- Workload: LittleDog (`assets/builtin/robotics/urdf/littledog`), 4096 worlds, f32, flat ground, `dt` 0.02 s,
  4 substeps. The actuators are position servos with kp 20 and kv 0.5 unless stated otherwise. The f32 solver
  settings are 20 Newton iterations, relative tolerance `1e-4`, and 30 line-search iterations at `1e-4`.
- Method: wall time over 200 to 300 steps, synchronized at both ends. The policy-driven CUDA figure uses CUDA events
  around each Step call. GPU runs go through `scripts/run_on_desktop.ps1`.

## Summary

| Criterion | Result |
|---|---|
| LittleDog trains with 4096 worlds | Met: 1500 PPO iterations in 411 s, reward −11.4 to 19.4, no falls |
| Four-substep step under 2 ms on CUDA | Not met under actions: 1.15 ms settled, 4.7 to 5.1 ms under the trained policy |
| Vulkan and D3D12 within 1.5× of CUDA | Met: under the policy they take 2.41 and 2.51 ms, faster than CUDA |
| Four-bar and delta match analytic solutions | Met (`test_loops.py`) |
| design.md scenarios match the CPU engine in f64 | Met (`batch_physics_test.cpp`) |

## Parity with the CPU engine (f64, CPU backend)

`Vernon/physics/tests/batch_physics_test.cpp` loads the cooked Step through `BatchPhysics` and steps it beside the
CPU engine (`WorldPhysics`) on the design.md scenarios.

- **No contact** (pendulum, joint stop): the two agree to `1e-9` per step. The pendulum also matches its analytic
  period.
- **Contact** (resting ball, fast landing, sliding to rolling, compliant sink, bounces at two speeds): positions
  agree within `1e-7` and velocities within `1e-6`. The measured deviations are 2e-9 to 1e-7, set by the Newton
  tolerance rather than by any model difference.
- **LittleDog stand** (2 worlds): it settles at a base height of 0.15565 m within 1e-4, the two worlds are bitwise
  equal, and the contact lift equals the weight within 1%.

In `test_loops.py`:

- the four-bar coasts through a full crank revolution along its analytic coupler curve, with errors under `5e-4`
  and energy held within 2%;
- the analytic crank torque holds it still within `1e-3` rad;
- the delta's effector matches its forward kinematics within `1e-4` m, with closure under `1e-4`.

The suites are 125 C++ physics tests, 33 Python physics and environment tests, 822 VernonDSL ctest, and 1819
VernonDSL pytest. All pass, apart from the known `test_bindgen.py::test_committed_outputs_are_current`.

## Step time at 4096 worlds

| Backend | Settled (kp 5) | Random actions (±0.5 rad, kp 5) | Trained policy (kp 20, replay) |
|---|---|---|---|
| CUDA | 1.15–1.18 ms | 2.86–2.99 ms | 4.69 ms |
| Vulkan | 1.76 ms | 1.82 ms | 2.41 ms |
| D3D12 | 1.74 ms | 1.81 ms | 2.51 ms |

- **Replay method.** The trained-policy column replays one recorded 200-step sequence of policy commands from the
  same initial state on every backend. Commands are uploaded each step, at about 10 µs per upload. Measured live
  with CUDA events inside the training environment, the CUDA Step takes 5.07 ms on average (median 5.06, p95 5.24).
- **Results agree.** All three backends end the replay with no NaN worlds, at nearly the same mean base height
  (0.1185 to 0.1190 m).

### Where the time goes

The Step's cost is set by the Newton iterations of the worst world in each workgroup. Under the trained policy the
solve averages 6.8 iterations (p99 13, maximum 20). A standing robot with kp 20 servos averages 8.2; with kp 5 it
averages 1.0.

The iterations are genuine, not an f32 stall. The same kp 20 setup in f64, with a `1e-6` tolerance, takes 8.9
iterations settled and 6.9 acting, about the same as f32. Loosening the f32 relative tolerance to `1e-2` only lowers
the mean from 6.5 to 5.6. Shortening the line search changes nothing.

Capping the Newton iterations trades accuracy for time on CUDA (kp 20, random actions, including 10 readbacks):

| Cap | Step | Mean iterations | Standing height |
|---|---|---|---|
| 20 | 4.37 ms | 6.5 | 0.1572 m |
| 10 | 3.91 ms | 6.4 | 0.1573 m |
| 6 | 3.10 ms | 5.3 | 0.1569 m |
| 4 | 2.27–2.49 ms | 3.8 | 0.1581 m |

Each Newton iteration costs about 0.3 ms per frame on CUDA (four substeps, 4096 worlds). Vulkan and D3D12 pay much
less per iteration on the same GPU. Under the policy, Vulkan's extra cost over settled is 0.65 ms; CUDA's is
3.5 ms.

The CUDA solve kernel's PTX shows:

- no `.local` memory, so the DSL's per-thread arrays are not spilled;
- `.maxntid 32, 1, 1` on every kernel, so register limits are not the cause;
- 79 `div.rn.f32` and 18 `sqrt.rn.f32` in the solve kernel; the driver's SPIR-V path is free to use approximate
  division and square root.

The PTX targets `sm_50`, and the driver compiles it for `sm_89` when it loads. The rounded division and square root
are one suspect, but not a demonstrated cause, and the CUDA per-iteration gap is still unexplained.

## LittleDog training

- **Command:** `python -m legged_lab.vernon.train --num_envs 4096 --iterations 1500` (rsl_rl PPO, actor and critic
  MLPs of [256, 128, 64] ELU units, 24 steps per environment per iteration).
- **Task:** legged_gym-style flat-terrain velocity tracking, with a 45-dimensional policy observation and a critic
  that also sees the base linear velocity. Commands are drawn from x ±0.6 m/s, y ±0.4 m/s and yaw ±1 rad/s, and
  resampled every 10 s within 20 s episodes.
- **Environment:** zero-copy on CUDA. Torch reads q, v and contact forces, and writes commands, through DLPack views
  of the Step's storages.

| Iteration | Mean reward | Episode length (steps of 1000) | Linear tracking (of 1.0) | Yaw tracking (of 0.5) | Terminated |
|---|---|---|---|---|---|
| 0 | −11.4 | 24 | 0.02 | 0.00 | 51% |
| 50 | −43.2 | 842 | 0.54 | 0.10 | 13% |
| 100 | −11.0 | 1000 | 0.60 | 0.12 | 0% |
| 200 | 8.6 | 1000 | 0.81 | 0.16 | 0% |
| 500 | 16.3 | 994 | — | — | — |
| 1000 | 19.2 | 998 | — | — | — |
| 1499 | 19.4 | 987 | 0.87 | 0.35 | 0% |

- **Throughput:** about 373,000 environment steps per second. Collecting 24 steps takes 0.18 to 0.20 s, about
  7.7 ms per step including the policy, the rewards and the resets. The PPO update takes 0.07 s per iteration.
  After the first iteration, which includes compiling the kernels, the whole run takes 411 s.
- **Trained policy:** run with a new seed, it tracks the commanded planar velocity (mean 0.39 m/s) with a mean error
  of 0.17 m/s, and no world falls.

## Known artifacts

- **SAP gliding.** The cone projection lifts a sliding contact by `mu |v_t|` (Castro et al.). The CPU engine
  shares it and both keep it for parity; a sliding box hops slightly.
- **CUDA cost under actions.** CUDA is about twice as slow as Vulkan and D3D12 once the solve iterates, as
  described above.
