# Physics phase 2: narrowphase

This report measures the narrowphase in `frontend/python/engine/physics/narrowphase.py` (design in
`specs/physics/design.md`, "Narrowphase"). The compiler change it depends on, forwarding Tuple elements before
private-array promotion, is measured in VernonDSL `reports/benchmarks/tuple_forwarding_promotion.md`.

## Provenance

- Source revision: VernonDSL `44c80d5` with uncommitted work; Vernon with uncommitted work.
- Platform: Windows 11 (10.0.26300), AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090.
- Workload: `test_narrowphase.py`'s random pairs (seed 7), one pair per world of two random shapes (sphere, capsule,
  box, cylinder) at random poses, near touching or overlapping; f32 on the GPUs, f64 on the CPU; frame step 0.01 s in
  2 substeps.
- Method: Python-mode `NarrowPhase` calls (kind sort and contact kernel), mean over 10 calls after one warm-up,
  synchronized by a readback of the contact counts.
- Accuracy: each manifold against support-function certificates. "Optimal" is how much shallower the reported normal's
  gap is than the least gap over all directions (Nelder-Mead from the best of 4000 sampled directions); "deepest" is
  the deepest point's gap against the gap along the normal.

## Results

Time per call (ms):

| Backend | 8 pairs | 400 pairs | 4000 pairs |
|---|---|---|---|
| CUDA | 0.41 | 1.20 | 1.73 |
| DirectX 12 | 3.19 | 11.2 | 17.0 |
| Vulkan | 2.16 | 8.39 | 9.65 |

Accuracy at 400 pairs: 335 manifolds and no missed touching pair on each backend.

| Backend | Optimal | Deepest | Witness relation |
|---|---|---|---|
| CUDA | 1.0e-5 | 1.0e-5 | 5.9e-6 |
| DirectX 12 | 9.3e-6 | 9.3e-6 | 7.5e-6 |
| Vulkan | 2.0e-5 | 2.0e-5 | 4.3e-6 |
| CPU (f64, 8 seeds of 200 pairs) | 4.3e-7 | 4.3e-7 | |

EPA used at most 28 support points in f32 and 50 in f64 on this workload, against a cap of 128.

On the SPIR-V backends the time barely grows from 400 to 4000 pairs, so it is per-lane latency rather than
throughput; the CUDA path runs the same lane about seven times faster.
