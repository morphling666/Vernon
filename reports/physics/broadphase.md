# Physics phase 2: broadphase tiers

This report compares the two dynamic tiers of the broadphase in `frontend/python/engine/physics/broadphase.py`
(design in `specs/physics/design.md`, "Broadphase"): the LBVH and testing every pair of a world.

## Provenance

- Source revision: VernonDSL `44c80d5` with uncommitted work; Vernon with uncommitted work.
- Platform: Windows 11 (10.0.26300), AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090.
- Workload: one world of spheres of radius 0.15 at uniform random positions, density held so that each shape has
  about one neighbour; f32, frame step 0.01 s in 2 substeps, shapes at rest.
- Method: Python-mode `BroadPhase` calls (one Program per call, launches not fused), mean over 5 calls after one
  warm-up, synchronized by a readback of the pair counts. The figure includes Python dispatch of about 60 launches
  with the LBVH (31 + log2(capacity) refit sweeps among them) and 8 without.

## Results

| Backend | Shapes | Pairs | LBVH (ms) | Every pair (ms) |
|---|---|---|---|---|
| CUDA | 2048 | 905 | 2.50 | 7.17 |
| CUDA | 16384 | 7643 | 3.14 | 34.77 |
| Vulkan | 2048 | 905 | 2.93 | 7.16 |
| Vulkan | 16384 | 7643 | 3.85 | 49.34 |

Both tiers find the same pairs. The LBVH's cost barely grows from 2k to 16k shapes, so at these sizes it is bounded by
launches rather than work; testing every pair grows with the square of the count. The crossover lies below 2048
shapes, consistent with switching at `ALL_PAIRS_LIMIT` = 128, which these runs do not measure directly.
