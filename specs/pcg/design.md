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
  (`stable_hash64(world_id, "sites", kind, cell, 0)`), so a site keeps its
  key when a better candidate wins its cell.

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

## Bake (bake.py, scene/planet_sink.py)

- Realizers run once on owned sites (meshes and reservations) and once on
  halo sites (reservations only). Children belong to their site's owner even
  when they land across the border, so each is emitted exactly once, and
  neighbors reserve the same discs because realizers depend only on rows.
- Only placed structures reserve. A POI-backed site's footprint overlaps the
  real building, so reserving it would delete that building's dressing.
- The manifest's `sites` record hashes the owned site rows, not the realized
  meshes: recompute checks the graph without running app code.
  `inputs_hash` is the source digest over every owner's context cells.
- `PlanetSink` maps canonical points straight into `Planet.local_frame(tile)`
  (directions, no lat/lon round trip). That frame and the pcg chart are both
  tangent planes at the partition center on the same sphere, so positions
  agree to < 1 cm (canonical quantization of the center) and yaw needs only
  the constant angle between the two east axes. The sink rejects a domain
  whose radius differs from the planet's.
- The bake marker is the manifest at `pcg_manifests/face{f}/lod..json`, not
  `Planet`'s footprint-cache `.commit` file: `Planet` rewrites that file
  (empty) whenever it evicts the tile's region map.
