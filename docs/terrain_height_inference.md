# Terrain Height and Layer Inference Plan

## Goal

Render unobserved terrain cells with plausible heights and layer weights instead
of leaving them at zero/empty, while keeping their confidence at zero so future
camera observations can overwrite them normally.

## Current Problem

Sparse vision observations produce chunks where most cells have:

- `height_map = 0`
- `confidence = 0`
- empty `layer_weight`

This creates collapsed terrain around observed samples. The visual surface
should stay connected and use plausible material weights even where the current
frame has no direct observation.

## Desired Semantics

Observed cells:

- Store measured height.
- Store measured layer weights.
- Store measured confidence.
- Continue using confidence as the overwrite/lock signal.

Inferred cells:

- Store inferred render height.
- Store inferred layer weights.
- Keep `confidence = 0`.
- Remain fully updateable by future observed data.

Confidence remains the source of truth for whether a cell is measured or only
render-filled. Inferred layer weights are visual hints only; they must not make
the cell look observed.

## Implementation Location

Primary file:

- `Vernon/procedual_generator/landscape.h`

Main function:

- `LandscapeFace::fromTerrainCells(...)`

Add inference after applying real terrain and mesh updates, before writing the
touched chunk ids for flush.

## Important Existing Code

New chunks currently initialize unknown terrain to zero:

```cpp
chunk.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
chunk.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
```

Mesh-only cells currently use nonzero confidence:

```cpp
chunk.height_map(u_internal_idx, v_internal_idx) = meshBottomHeight(dst.back());
chunk.confidence(u_internal_idx, v_internal_idx) = k_mesh_only_terrain_confidence;
```

For the new policy, mesh-only height can still seed inference, but mesh-only
confidence should not make a cell look observed unless that is explicitly
intended.

## Proposed Algorithm

1. Track chunks touched by current updates.
2. For each touched chunk, collect seed cells:
   - Cells with `confidence > 0`.
   - Optionally mesh-bottom cells as height seeds, but with confidence still
     kept at zero if no terrain was observed.
3. Fill `height_map` and `layer_weight` for zero-confidence cells from nearby
   seeds using an `O(N)` propagation algorithm.
4. Do not modify `confidence` for inferred cells.

Initial fill strategy:

- Use nearest valid observed height and layer weights within the same chunk, but
  do not implement this as a per-cell search over all seeds.
- Recommended first implementation: multi-source BFS/flood fill from all seed
  cells.
- If there are too few seeds, use chunk-level median observed height.
- For layer weights with too few seeds, use the dominant observed layer in the
  chunk as a one-hot fallback.
- If there are no seeds, leave the chunk unchanged.

Performance requirement:

- Target `O(N)` per dirty chunk, where `N = resolution * resolution`.
- For the current `resolution_power = 8`, each chunk has `256 * 256 = 65,536`
  cells.
- A three-chunk replay should therefore touch about `196,608` cells for
  inference.
- Avoid `O(N * seed_count)` nearest-neighbor search. With several thousand
  observed seeds, that becomes hundreds of millions of distance checks per
  chunk.
- The inference pass should be cheap compared with model inference and chunk
  serialization.

Multi-source BFS outline:

1. Push all seed cells into a queue.
2. Pop a cell and visit its 4-neighbors or 8-neighbors.
3. If a neighbor has `confidence == 0` and has not been inferred yet:
   - Copy the source height into `height_map`.
   - Copy the source layer-weight column into `layer_weight`.
   - Push the neighbor.
4. Never change `confidence` for inferred cells.

Later improvement:

- Replace nearest-fill with smooth interpolation or distance transform based
  fill once correctness is validated.

## Data Flow

```mermaid
flowchart TD
    observedCells["Observed terrain cells"] --> writeMeasured["Write height and confidence"]
    observedCells --> writeLayer["Write layer weights"]
    meshCells["Mesh-only cells"] --> seedMeshHeight["Optional mesh-bottom height seed"]
    writeMeasured --> seedSet["Height seed set"]
    writeLayer --> layerSeedSet["Layer seed set"]
    seedMeshHeight --> seedSet
    seedSet --> inferUnknown["Infer zero-confidence cells"]
    layerSeedSet --> inferUnknown
    inferUnknown --> heightMap["Renderable height_map"]
    inferUnknown --> layerWeight["Renderable layer_weight"]
    writeMeasured --> confidenceMap["confidence keeps measured values"]
    inferUnknown --> confidenceZero["Inferred cells keep confidence zero"]
```

## API Shape

Add a helper near `fromTerrainCells()`:

```cpp
void inferUnobservedTerrain(TerrainChunk &chunk);
```

Possible expanded helper:

```cpp
void inferUnobservedTerrain(
    TerrainChunk &chunk,
    const std::vector<Eigen::Vector3u> &mesh_seed_cells);
```

Keep it local/private at first unless tests need direct access.

## Testing

Add tests in:

- `Vernon/procedual_generator/tests/landscape_generation_test.cpp`

Suggested cases:

1. Sparse observed terrain cell fills neighboring unknown heights and layer
   weights.
2. Inferred cells keep `confidence == 0`.
3. A future observed update overwrites an inferred cell.
4. Mesh-only seed may set height but does not set terrain confidence, unless the
   current mesh-only confidence behavior is deliberately preserved.
5. Inferred layer weights are copied from nearest observed layer seeds and do
   not affect confidence.

## Verification

Build and test:

```powershell
cmake --build windows_build --target ProcedualGeneratorUnitTests --config Release -- /m
.\windows_build\Vernon\procedual_generator\tests\Release\ProcedualGeneratorUnitTests.exe
```

Then run the replay and C++ render path:

```powershell
cd frontend\python\examples\robot
..\..\..\..\.venv\Scripts\python.exe vision.py --replay=vision_debug\packet_1778656686699.json
```

Expected result:

- Terrain no longer visually collapses to zero height in unobserved areas.
- Terrain no longer renders with empty/default material in inferred areas that
  are near observed layer seeds.
- `*.conf.bin` still has zero confidence for inferred-only cells.
- Later observations can update those cells because confidence remains zero.
