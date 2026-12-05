# PCG design records

Full design: `docs/pcg_service_sites_design.md`. Entries here record
parameters and non-obvious choices that the code does not show on its own.

## Urbanity field (context/fields.py)

- Grid: 25 m cells in chart meters, origin snapped to multiples of the cell
  size; extent = partition bbox + 300 m (covers 3 sigma of smoothing).
- `building_density` / `green_fraction`: union coverage from 2x2
  supersampled cell centers (point-in-polygon), so overlapping polygons never
  count twice.
- `road_density`: km/km^2 via 5 m polyline samples weighted by covered
  length and `histogram2d`; exact total length, no rasterization bias.
- `urbanity = clip(0.6 * min(B / 0.30, 1) + 0.4 * min(R / 15, 1)) *
  (1 - 0.5 * G)` with B, R, G Gaussian-smoothed (sigma 100 m, `nearest`
  edges). 30% building cover and 15 km/km^2 roads are a dense city block;
  green damping keeps parks inside cities from reading as core.

## Access mask (context/access.py)

- First matching rule names a feature's category; query results report the
  first blocking category in policy order, so reason codes are stable.
- Buffers are exact: segments are grouped per distinct buffer value, because
  a nearest-segment test would miss a farther segment with a larger buffer.
- `access=private|no` applies to areas and POIs only; on roads it is a
  walkability flag, otherwise gated-compound roads mask whole districts.

## Segment queries (geometry.SegmentSet)

- Segments are indexed as <= 10 m pieces (midpoint kd-tree). The candidate
  radius is `radius + 5 m` regardless of input segment length; without this a
  single long motorway segment made every query point scan thousands of
  candidates (54 s -> 1 s for one inspector render).
- `BufferedSegments` keeps one `SegmentSet` for all radii, searched out to
  the largest, and tests each candidate against its own radius. One set per
  distinct radius cost ~0.5 ms each to build, ~18 per access-mask context.

## Road graph (context/road_graph.py)

- Every distinct canonical vertex is a node, so ways sharing an interior
  vertex connect without a split pass. Parallel edges keep the minimum
  length and OR the walk/drive flags.
- Without the WALKABILITY capability access tags are untrusted: only
  motorway-class carriageways are unwalkable.

## Sites graph (graphs/sites.py, graphs/site_cells.py)

- Owner evaluation: density cells are clamped to `lod >= partition_lod` so
  each lies in one partition; only that partition's context runs round 1.
  This makes results bake-order independent without a global pass.
- Refill checks candidates against all round-1 winners of other cells, not
  against round-2 survivors. It is slightly conservative, and it is what
  bounds the dependency radius at `2 s + cell_diag + 2 anchor_offset` per
  kind (see `reach_m`); survivor-based refill grows by `s` per hop.
- Pair decisions use exact `domain.pair_distance`. Chart kd-trees only
  prefilter, at `radius * (1 + 1e-3) + 1 m`.
- Area POIs anchor at a centroid computed and quantized in a "home chart"
  (the partition of the feature's first vertex), so every context agrees on
  `q` bit for bit. `face_q` (the frontage point) is stored canonical, and
  yaw is derived in the emitter's chart.
- Spec order is footprint priority between kinds.
- POI-backed candidates skip building clearance (the site is the existing
  shop, realized as an NPC and a sign at its frontage). Synthetic candidates
  keep it, since they stand for new structures. Access-mask and carriageway
  checks apply to both.
- Overrides apply after selection: aliases, then remove, then move
  (<= `max_move_m`). `forbid` is the only override visible to round 1 and
  is part of each owner's memo key. Override hashes cover content, not file
  bytes.
- Candidate keys: POI `stable_hash64(seed, source_id)`; synthetic
  `hash_rows(seed ^ 0x5157, sub-cell key)` with jitter from the
  `jittered_grid` scheme on the same sub-cells. The site key is per cell
  (  `stable_hash64(world_id, "sites", kind, cell, 0)`), so a site keeps its
  key when a better candidate wins its cell.
- Round 1 is the bulk of a cold bake: the densest lod13 partition gathers
  67 owners, and each one builds its own context over a 300 m margin
  (~45 ms) and evaluates (~30 ms), 4.1 s in all. A partition next to a
  baked one finds most owners in the memo and evaluates the new ring of
  them, 0.3-0.75 s, so owners run serially in the baking process; worker
  processes (an `OwnerPool`) were dropped with the leaf workers.
  - Contexts are not shared between owners. Each is built in its owner's
    chart, so an owner's round 1 is a function of its memo key's inputs
    alone; a context shared across a region would make it depend on which
    region built it. The OSM tiles behind them are shared (OsmTileSource
    caches converted tiles by digest).

## Ring containment (geometry.RingSet, rasterize_rings)

- `RingSet`: ring bbox-center kd-trees per power-of-two size class (tiny
  buildings and city-sized parks both prefilter tightly), plus a per-ring
  y-bucket edge index (~4 edges per bucket). A point tests only edges whose
  y-range overlaps its bucket, so huge water rings no longer scan thousands
  of edges per point.
- `rasterize_rings`: an exact scanline fill that uses the same float formula
  and half-open rule as `points_in_ring`, with `searchsorted` on the
  center arrays. It equals sampling each center, which tests check.
- Per-feature caches shared by overlapping contexts: `Feature.space_boxes`
  (bbox per space), `AccessPolicy.classify_feature` (a WeakKeyDictionary
  per policy), and area-POI anchors keyed by `(domain_id, partition_lod)`,
  which identifies the home-chart scheme.
- `terrain_osm_tiles.features_md5` is a stored generated column,
  `md5(features_json::text)`. It equals the on-the-fly digest, so
  `inputs_hash` values did not change, and no writer has to maintain it.

## Modules (module.py, content.py, memo.py)

- The programming model is eager torch-style modules, chosen over a graph
  builder (`g.node(...)`) and over VernonDSL host programs. There is no IR,
  tracing or compile step. `forward` runs when called, so data-dependent
  Python control flow just works. Composition is attribute assignment, and
  apps customize by swapping a submodule, subclassing, or `configure` by
  dotted path. VernonDSL stays the kernel layer under the modules: its host
  language has no defaults, keyword arguments or recursion, which authoring
  graphs needs.
- A module's attribute path from its root is its identity. It names
  timings, derives seeds (`pcg.seed()` hashes the cook seed, the cook scope,
  the path and a salt), keys memo entries, and addresses overrides. So a
  module has exactly one parent; sharing one instance under two paths
  raises.
- Purity: results depend only on parameters, inputs, and the cook's seed and
  scope. Setting an attribute on a module during its own call raises.
  Memoization is opt-in per class (`memoize = True`). Keys fingerprint
  class, version, path, parameters, inputs and scope by content, never by
  `id`. Fingerprints cover float arrays and dataclasses, unlike
  `keys.stable_hash64`, which stays the seed and identity hash.
- `CellsMemo` is the generic `Memo` (LRU over an optional pickle directory).
- Grid modules (window.py): a module with `grid` set takes its cells
  (`Cell`: key and bounds) first and runs once over all of them, so native
  kernels still batch. Before `forward`, `Cook.run` cuts every `Windowed`
  input per cell to the cell's bounds grown by `halo_of(...)`, so each cell
  gets a list of windows. The halo is a module parameter, but `halo_of` may
  raise it from the inputs (the leaf ground takes the farthest its rules
  reach). This replaced hand-set margins at call sites.
- Halo invariance is the contract: a grid module's output must not change
  when its halo grows. A window keeps every item whose covered bounds
  (buffers included) meet the window, and an output may only read what is
  within its declared reach. Anything wider, such as choosing a base ground
  from every kind in the window, is an explicit parameter (`context_m`).
  Tests check it by baking the same leaves with a larger halo.
- Digests: `Cook(digest=True | paths)` fingerprints each call's output into
  `digests[path]`. The fingerprint is content-based, and types opt in
  through `__fingerprint__()`. A golden test pins every stage, and
  `tools.stages.diverged` names the earliest one that moved (children
  return before their parents). Digests are opt-in: fingerprinting every
  stage of a lod13 partition costs about 1 s.
- Capture: `Cook(capture=paths)` keeps each call as a `Call(args, kwargs,
  out)`. The args are kept as passed, so a grid call's cells come with its
  outputs, which carry no keys of their own. `tools.stages` formats a cook's
  timings, digests and output shapes for review.

## Bake (bake.py, scene/tile_sink.py)

- Realizers run once on owned sites (meshes and reservations) and once on
  halo sites (reservations only). Children belong to their site's owner even
  when they land across the border, so each is emitted exactly once, and
  neighbors reserve the same discs because realizers depend only on rows.
- Only placed structures reserve. A POI-backed site's footprint overlaps the
  real building, so reserving it would delete that building's dressing.
- The manifest's `sites` record hashes the owned site rows, not the realized
  meshes: recompute checks the graph without running app code.
  `inputs_hash` is the source digest over every owner's context cells.
- `TileSink` commits into any `TileWorld` (`Planet` or `FlatWorld`); the
  world supplies the domain check, the canonical-to-local map and the yaw
  between the chart's and the tile frame's east axes.
  - `Planet` maps canonical points straight into `local_frame(tile)`
    (directions, no lat/lon round trip). That frame and the pcg chart are
    both tangent planes at the partition center on the same sphere, so
    positions agree to < 1 cm (canonical quantization of the center) and
    yaw needs only the constant angle between the two east axes. It
    rejects a domain whose radius differs from its own.
  - `FlatWorld` takes landscape meters off the tile center; the axes are
    the same, so yaw is 0. It rejects a `FlatDomain` of another length.
- The bake marker is the manifest at `pcg_manifests/face{f}/lod..json`, not
  `Planet`'s footprint-cache `.commit` file: `Planet` rewrites that file
  (empty) whenever it evicts the tile's region map.
- Every tile carries a confidence map, including the fallback `loadTile`
  generates on a miss (all zero). The LRU writes fallbacks to storage, and
  an ancestor bake reads every child's confidence, so a zero map makes the
  flood fill replace the fallback's noise.
