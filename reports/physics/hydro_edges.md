# Hydroelastic patches: edge rounding of trilinear fields

Measured 2026-11-10 on Windows (CPU, f64) with the numpy reference of `frontend/python/engine/physics/tests/test_hydro.py`
(`_pieces`), which matches `sdf_contacts`' hydroelastic sums to `1e-9` in f64.

## Method

A box field of half extents `(0.5, 0.4, 0.1)` (a 1.0 x 0.8 face) is pressed 4 mm into a plane, both with the same
pressure slope `E / H = 1e8`. The closed form is a patch of the face's area at half the depth's pressure: stiffness
`A s / 2`, mean gap `-depth`, force `A s depth / 2`. Each row is the field's patch over that closed form; the tilt is
the stiffness-weighted normal's angle from the plane's, and the center offset the patch center in cells.

## Results

| cells on the long axis | h (m) | stiffness | mean gap | force | tilt (deg) | center (cells) |
|---|---|---|---|---|---|---|
| 16 | 0.0625 | 0.799 | 0.961 | 0.768 | 0.020 | (-0.28, -0.25) |
| 32 | 0.03125 | 0.943 | 0.960 | 0.905 | 0.040 | (-0.02, 0.01) |
| 64 | 0.015625 | 0.993 | 0.970 | 0.964 | 0.060 | (0.03, 0.00) |

## Findings

- The deficit lies in the one-cell strip under the face's rim: there the field's medial kink (where the face's
  distance meets the side's) passes through cells, the trilinear field rounds it, and the pressure balance surface
  bends up before the edge. Interior cells are exact, as the field and the plane are linear there.
- The field's corner samples are already exact distances, so exact distances inside the stored bricks
  (per-brick triangle lists) would not change the samples the patches are cut from; only cells aligned with the
  medial axis, as Drake's box pressure meshes are, would remove the strip. Finer fields shrink it.
- The center offset at 16 cells is the Kuhn split's diagonal: the six tetrahedra of a cell are not mirror symmetric,
  so a rim cut through cells is uneven on opposite sides.
