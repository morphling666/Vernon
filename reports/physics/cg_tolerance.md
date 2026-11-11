# Iterative island class: f32 CG tolerance

Measured 2026-11-09 on Windows, CPU and one NVIDIA GPU through Vulkan, D3D12 and CUDA, with
`frontend/python/engine/physics/islands.py` at the change that set the f32 tolerance from `1e-5` to `1e-1`.

## Method

Paired steps: before each step every device storage of the scene and the step is saved, the step runs once per
tolerance from that same state, and the reference tolerance's result continues the run. Every tolerance therefore
solves the same contact problems; unpaired runs drift apart through contact events and their counts are not
comparable. Newton iterations are the per-step maximum over islands (one island here), CG iterations the
`STAT_CG_WORK` total, and time the wall clock of a step including the stats readback. The Newton limit is 20 in f32.

Scenes, f32, `dt = 0.01` (tumbling stack `0.005`):

- pile: twenty boxes in two 3x3 layers with two on top, one island, 30 steps;
- stack: sixteen boxes, one island, 40 steps;
- tumbling: six boxes of increasing mass with the top one moving, forced into the iterative class, 40 steps.

## Results

Pile, 30 steps:

| backend | tolerance | Newton sum / max | CG iterations | time (s) |
|---|---|---|---|---|
| Vulkan | 1e-5 | 163 / 9 | 11614 | 0.715 |
| Vulkan | 1e-3 | 159 / 9 | 7834 | 0.523 |
| Vulkan | 1e-1 | 172 / 12 | 3095 | 0.361 |
| D3D12 | 1e-5 | 131 / 8 | 8788 | 0.377 |
| D3D12 | 1e-3 | 131 / 8 | 6107 | 0.292 |
| D3D12 | 1e-1 | 143 / 11 | 2697 | 0.201 |
| CUDA | 1e-5 | 168 / 9 | 12489 | 0.348 |
| CUDA | 1e-3 | 166 / 8 | 8386 | 0.263 |
| CUDA | 1e-1 | 198 / 12 | 3623 | 0.232 |

Stack, 40 steps. All the hard work is the first step, when the contacts start from zero impulse:

| backend | tolerance | Newton sum / max | steps at the Newton limit | time (s) |
|---|---|---|---|---|
| Vulkan | 1e-5 | 53 / 14 | 0 | 0.260 |
| Vulkan | 3e-3 | 60 / 20 | 1 | 0.240 |
| Vulkan | 1e-1 | 135 / 10 | 0 | 0.277 |
| D3D12 | 1e-5 | 56 / 17 | 0 | 0.232 |
| D3D12 | 1e-3 | 60 / 20 | 1 | 0.221 |
| D3D12 | 1e-1 | 135 / 10 | 0 | 0.248 |
| CUDA | 1e-5 | 54 / 15 | 0 | 0.109 |
| CUDA | 1e-1 | 135 / 10 | 0 | 0.126 |

Tumbling stack, 40 steps: at `1e-1` the Newton sum rises from 106 to 186 on Vulkan and D3D12 and from 123 to 201 on
CUDA, and the time is unchanged (0.26 s Vulkan, 0.26 s D3D12, 0.20 s CUDA).

A CG stopped too early does run out of Newton iterations: on the CPU at `0.9`, 26 of 30 pile steps and 32 of 40 stack
steps hit the limit.

Eisenstat and Walker's choice 2 forcing term (`eta_0 = 0.5`, `gamma = 0.9`, `alpha = 2`), CPU f64 against the fixed
`1e-12`: the tumbling stack took 207 Newton iterations against 104 and 2043 CG iterations against 2347; a pile and
eleven-box stack, 232 against 100 Newton iterations and 3894 against 8144 CG iterations.

## Why CG runs to its cap

On the sixteen-box stack's first step, CUDA in f64 needs 22 Newton iterations and 96 CG iterations (the cap), the CPU
in f64 7 and 16, from identical contacts and to identical solutions (1e-15). Instrumenting the kernel showed `p` and
`H p` agree between the backends until one contact's G differs at the boundary of its active set, where rounding
decides. `p^T H p` equals `p^T M p` plus the cones' `(J p)^T G (J p)` exactly on both, and every G is symmetric. The
GPU's Newton path then passes iterates where the contact term is 99.95% of the curvature, and CG cannot reach tight
residuals there within `6 * count` iterations.
