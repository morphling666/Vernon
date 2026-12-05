# Vernon PCG Architecture and Long-Term Plan

Status: design, ready for implementation starting at M0. Supersedes the earlier
"POI layer + grid sites" draft.

## 1. Purpose

Generate playable worlds:

- service hubs (healing centers, marts);
- landmarks;
- chapter content;
- spawn areas;
- dressing.

There are two kinds of world:

- **Earth:** the AR game. A cube-sphere planet fed by real OSM data.
- **Flat maps:** non-AR modes such as arenas and indoor maps. A single
  landscape fed by authored or procedural data.

Both ship. The system is the foundation of a shipped game, not a demo.

### Product requirements

| # | Requirement | Measured by |
|---|-------------|-------------|
| R1 | Deterministic: same inputs give the same world regardless of bake order or parallelism | output hash across shuffled / reordered / parallel bakes |
| R2 | Stable: places players know do not move unless we decide to move them | site-key diff report on every rebake |
| R3 | Safe: never sends players into sensitive or private places (real-world worlds) | sensitive-violation count = 0 over the whole world |
| R4 | Good coverage: hubs reachable by walking, density follows urbanity | p95 walking distance to the nearest hub per urbanity class |
| R5 | Believable: prefer real places, fall back to synthetic ones gracefully | real-POI rate, inspector review |
| R6 | Authorable: content changes are data edits | new site kind = YAML + at most one realizer |
| R7 | Debuggable: any result can be explained | per-point rejection reasons in `pcg explain` |
| R8 | Cheap: fits the bake budget | section 19 |
| R9 | Maintainable storage: DB holds raw OSM only; world data stays tiles + spawn fields | no new DB tables |

### Non-goals

- A visual node editor. Python composition is the graph.
- Client-side structure generation. Structure is baked; only spawn
  realization runs on the client.
- Per-player worlds. Worlds are shared. Per-player meaning lives in L4
  progression state.
- Bit-identical floats across machines. R1 is guaranteed per bake. Recompute
  on another machine is verified, not trusted (C7).

## 2. Glossary

| Term | Meaning |
|------|---------|
| World | One playable world: domain + feature source + seed + app content (section 5). `earth`, `arena_01`, ... |
| Domain | Topology and projection of a world's surface: planet (6 cube faces) or flat (1 face) |
| CellKey | `(space, lod, u, v)`; the same `(lod, u, v)` as C++ `utils::QuadNodeIndex`; `space` = face |
| Partition | The bake unit: one CellKey at the world's `partition_lod` (earth: LOD13, about 0.6–1.2 km) |
| Cell | A graph's evaluation unit, sized in meters and resolved to a LOD per partition |
| Tile | C++ storage leaf. Partitions are baked into tiles; tiles are the persisted truth |
| Chart | A flat metric patch around one partition, used for all geometry of that partition's evaluation |
| Feature | A source-neutral map object: canonical geometry + raw OSM-vocabulary tags |
| Graph | A registered PCG program composed of operators, with an id and a version |
| Site | A gameplay-relevant structure result (hub, landmark), identified by `site_key` |

## 3. Contracts (hard rules)

Every module must keep these. They are what lets the system grow without
rewrites.

**C0. Domain and data are pluggable.**
- `engine/pcg` never imports `Planet`, `GISFeature`, OSM, pyosmium or Postgres
  code.
- It runs on a `Domain` and a `FeatureSource` only. The same graphs and app
  YAML run on earth and on flat maps.

**C1. Raw data in, game meaning at read time.**
- Sources return features with original tags. The OSM importer may filter
  which objects to keep, using OSM primary keys, but never renames or
  interprets tags.
- OSM tag vocabulary is the interchange format for every source. Game
  mappings ("`amenity=pharmacy` is a healing-center candidate") live in app
  YAML.

**C2. Engine is generic, the app owns content.**
- `frontend/python/engine/` contains no game nouns, except in test fixtures.
- `applications/robot/` owns worlds, site kinds, tag queries, weights,
  assets, payloads, realizers and overrides.

**C3. One data model.**
- All procedural intermediate data is a `PointSet` flowing through pure
  operators (section 8).

**C4. Determinism by construction.**
- Randomness comes only from the counter-based RNG in `pcg/keys.py`, seeded
  from `(world_seed, graph_id, CellKey, purpose, index)`.
- It never uses Python `hash()` (salted per process), OSM ids, iteration
  order, `np.random.Generator` (whose streams are not stable across numpy
  versions), or wall time.
- Every ranking breaks ties by the total order `(score_q, key)`. `score_q` is
  the score quantized to an int64 at 1e-6.

**C5. Canonical integer grid.**
- Every position is `(space, i, j)` with `i, j ∈ [0, 2^30)` on a grid aligned
  to the quadtree.
  - Planet: face coordinates `(a, b) ∈ [-1, 1]²` map linearly to the grid.
    That is about 1.2 cm at face center, finer toward the edges.
    Quantization rounds to nearest, so round trips stay within 1 cm.
  - Flat: the landscape extent maps to the grid.
- Cell membership is exact integer math, with no floats and no domain call:
  `u = i >> (30 - lod)`, `v = j >> (30 - lod)`.
- Pair distances for cross-cell decisions are an exact function of the
  integers:
  - planet: chord length between the gnomonic unit vectors, which needs only
    `+ × sqrt`, so it is IEEE-exact per platform;
  - flat: Euclidean distance.

  Every partition computes the same value for the same pair.

**C6. Locality and cell ownership.**
- A partition's output depends only on source data within its halo
  (section 10). It never reads another partition's baked output.
- **Cell-owned evaluation:** every per-cell result is computed in the chart
  and context of the partition that owns the cell. This covers density level,
  candidates, filters, scores and round-1 winners. A partition that needs a
  neighbor's cell result computes it exactly as the neighbor would, or reads
  the memo.
- Together with C5, this makes bakes independent of order and parallelism.

**C7. Tiles are the truth; bakes are versioned and verified.**
- Generated objects persist only in baked tiles (meshes with payloads) and
  spawn fields.
- Each partition bake writes a manifest with input, graph and output hashes
  (section 13).
- A recompute, for example by the L4 solver, is used only if it reproduces
  the manifest's output hash. Otherwise the baked tiles are read.

**C8. Safe by default.**
- Worlds with `real_world: true` apply the engine's default access policy to
  every player-facing graph (section 12).
- Apps may add exclusions. Removing a default requires an explicit, reviewed
  flag.
- Flat worlds are not physically walked and may disable it.

**C9. Observable.**
- Every graph runs on one partition without baking and produces a debug
  artifact.
- Every rejected point carries a reason code.

## 4. Layer Model

```text
L0 Sources       FeatureSource impls (OSM Postgres, OSM file, procedural, empty)   engine.location / engine.pcg.sources
L1 Context       RegionMap, PoiIndex, RoadGraph, AccessMask, scalar fields         engine.pcg.context
L2 Structure     sites (hubs), landmarks: sparse, gameplay-critical                engine.pcg.graphs + app specs
L3 Dressing      existing rules/policies; later migrated to PointSet ops           engine.location.placement
L4 Progression   per-player chapter graph embedded onto L2 site keys               engine solver + app content
L5 Runtime spawn spawn-field recipes realized deterministically on the client      existing spawn fields
```

- Only L0 knows OSM, lat/lon or Postgres. L1 and above see `Domain`, `Chart`
  and `Feature`.
- A layer reads only layers below it. L2 runs before L3, and L2 footprints,
  including those of halo sites, are reservations L3 must respect.
- L4 references `site_key`s only. It never reads features.

## 5. Worlds

A world is app data, one file per world:

```yaml
# applications/robot/assets/pcg/worlds/earth.yaml
world_id: earth
seed: 1
real_world: true
domain: {type: planet, radius_m: <from C++ Planet>, lod_num: 17}
partition_lod: 13
source: {type: osm_postgres}
graphs: [sites]                  # later: landmarks, spawn graphs
overrides: overrides/earth.yaml
aliases: aliases/earth.yaml

# applications/robot/assets/pcg/worlds/arena_01.yaml
world_id: arena_01
seed: 7
real_world: false
domain: {type: flat, length_m: 2048, lod_num: 12}
partition_lod: 3                 # 256 m partitions
source: {type: osm_file, path: maps/arena_01.osm, origin: {lat: 0.0, lon: 0.0}}
graphs: [sites]
```

- Domain parameters must equal the C++ surface's. `World.load` checks this
  against the bound engine instance and fails loudly on mismatch.
- `world_id` is part of every manifest and every tool invocation.

## 6. Domain, Canonical Grid and Charts

**Every PCG algorithm is a flat 2D algorithm.**
- At partition-plus-halo scale (a few km), curvature is irrelevant. A tangent
  plane deviates about 0.45 m over 2.4 km.
- The only planet/flat differences are topology and projection. The domain
  owns both and hands each partition a `Chart`.

```python
@dataclass(frozen=True, order=True)
class CellKey:
    space: int      # planet: cube face 0..5; flat: 0
    lod: int
    u: int
    v: int


class Domain(Protocol):
    domain_id: str
    lod_num: int

    def cell_size_m(self, key: CellKey) -> float: ...                 # varies across a cube face
    def lod_for_size(self, size_m: float, partition: CellKey) -> int: ...
    def neighbors(self, key: CellKey, ring: int) -> list[CellKey]: ...  # crosses faces / clips at edge
    def chart(self, partition: CellKey) -> Chart: ...                # valid over partition + halo
    def pair_distance(self, q_a: np.ndarray, q_b: np.ndarray) -> np.ndarray: ...  # exact, C5


class Chart(Protocol):
    """Flat metric patch around one partition (+ margin). All operator geometry lives here."""
    owner: CellKey
    def to_local(self, q: np.ndarray) -> np.ndarray: ...     # (N,3) int64 -> (N,2) float64 meters
    def quantize(self, en: np.ndarray) -> np.ndarray: ...    # (N,2) meters -> (N,3) int64
    def cell_polygon(self, key: CellKey) -> np.ndarray: ...  # meters, this chart
```

`CellKey` and the generic integer helpers live in `pcg/grid.py`, the same
for every domain: `cell_uv(q, lod)`, `cells_of(q, lod)`, `CellKey.parent`,
`CellKey.children`, `CellKey.contains`.

| | `PlanetDomain` | `FlatDomain` |
|---|---|---|
| Faces | 6 cube faces, exact gnomonic (matches C++ `Planet::mapToTile`) | 1 |
| Chart | ENU tangent plane at the partition center | landscape plane shifted to the partition center |
| Neighbors | crosses cube edges with face-to-face remapping | none outside the extent |
| `pair_distance` | radius × chord of the unit vectors | Euclidean |

Rules:

- **Sizes in meters, not LODs.**
  - Cube cells shrink up to about 2× in edge length toward face edges. So
    graphs and YAML give cell sizes in meters, and
    `lod_for_size(size, partition)` resolves them.
  - The result depends on the partition key only. Neighbors may resolve
    different LODs; selection compares positions, never LODs.
- **Seams are ordinary neighbors.** `neighbors()` hides cube-face
  remapping, so nothing above the domain special-cases seams.
- **All coordinate math lives in domain, chart or `grid.py`.**
  `tile_local_polygon` and `Planet.map_to_tile` move behind `PlanetDomain`,
  keeping their tests.

## 7. Features and Sources

```python
@dataclass(frozen=True)
class Feature:
    source_id: str              # stable within its source: "osm:way/123", "file:arena_01:way/-12"
    kind: str                   # road / water / building / landuse / poi
    geom_type: str              # point / line / polygon / multipolygon
    q: np.ndarray               # (N,3) canonical vertices; polygons store rings flattened + offsets
    ring_offsets: np.ndarray | None
    tags: Mapping[str, str]     # raw, OSM vocabulary


class Capability(StrEnum):
    POIS = "pois"
    WALKABILITY = "walkability"
    LANDUSE = "landuse"
    BUILDINGS = "buildings"


class FeatureSource(Protocol):
    source_id: str
    capabilities: frozenset[Capability]
    def features(self, cells: Sequence[CellKey]) -> list[Feature]: ...   # sorted by source_id
    def inputs_hash(self, cells: Sequence[CellKey]) -> str: ...
```

| Source | Package | World | Notes |
|---|---|---|---|
| `OsmPostgresSource` | `engine/location` | earth | reads `terrain_osm_tiles` (LOD13 keys = earth partitions); lat/lon → canonical |
| `OsmFileSource` | `engine/location` | flat (or planet overlays) | authored `.osm` edited in JOSM; pyosmium reader; flat projection through `origin` |
| `ProceduralSource` | `engine/pcg/sources` | flat | generated towns emitting OSM-style tags (M6) |
| `EmptySource` | `engine/pcg/sources` | any | synthetic-only worlds |
| `LayeredSource` | `engine/pcg/sources` | any | priority merge, e.g. earth OSM + authored event overlay |

- **Authoring uses `.osm` files.** Designers get JOSM and real tag presets,
  and the project keeps one parser and one vocabulary. The flat `origin`
  exists only to project authored lat/lon to meters. Nothing is placed on the
  real Earth.
- **Capabilities make degradation explicit.**
  - Graphs declare `requires` and a fallback per capability. For example:
    sites without `POIS` run synthetic-only, and walk scoring without
    `WALKABILITY` treats every non-motorway road as walkable.
  - A missing capability without a fallback fails the bake.
  - Active fallbacks are reported by the inspector and `pcg stats`.
- **Sources return features sorted by `source_id`**, and operators must not
  depend on order anyway. The determinism tests shuffle order to prove it.
- **Node POIs.** Today the OSM importer reads only ways and areas. M4 adds
  `poi` point features for nodes carrying OSM primary keys (`amenity`, `shop`,
  `healthcare`, `tourism`, `historic`, `leisure`, `office`, `craft`), with tags
  unchanged. It is an additive `--feature-kinds poi` pass;
  `flush_pending` merges and deduplicates. Until then, POIs come from the
  4,489 tagged building/landuse areas already stored.

## 8. Core: PointSet, Operators, Keys, Graphs

### PointSet

```python
@dataclass
class PointSet:
    q: np.ndarray                 # (N,3) int64 canonical, C5
    en: np.ndarray                # (N,2) float64 meters in the evaluating chart
    key: np.ndarray               # (N,) uint64 stable identity
    attrs: dict[str, np.ndarray]  # columnar: score, yaw, scale, cell_u, cell_v, cell_lod, tag_strength, ...

    def take(self, idx: np.ndarray) -> "PointSet": ...
    def with_attr(self, name: str, values: np.ndarray) -> "PointSet": ...
    def validate(self) -> None: ...  # equal lengths, unique keys, finite values, en == to_local(q) within 1 cm
```

- Operators are vectorized numpy functions `(PointSet, OpContext, params) ->
  PointSet` that never mutate their input.
- Filters record rejected subsets with reason codes when a `DebugRecorder` is
  active.

### Operator catalog (initial)

| Group | Operators |
|-------|-----------|
| Sources | `from_pois(query)`, `jittered_grid(cell_m)`, `feature_centroids(kind)`, `polyline_samples(kind, step)`, `ring_samples(kind, step)` |
| Attributes | `tag_strength(query)`, `sample_field(name)`, `dist_to(kind)`, `walk_dist_to(points)`, `attr_expr(...)` |
| Filters | `keep_where(expr, reason)`, `inside_cells(core_fraction)`, `access_mask(policy)`, `footprint_free(label)` |
| Selection | `top_k_per_cell(k)`, `priority_suppress()`, `refill()`, `rank_global(k)` |
| Transforms | `snap_to_frontage()`, `orient_to_road()`, `apply_overrides(table)` |
| Sinks | `realize(realizer)` produces a `PlacementContribution`; `reserve_footprints()` |

New behavior is a new operator or a new composition, never a new subsystem.

### Keys and RNG (`pcg/keys.py`)

- `stable_hash64(*fields)`: blake2b, 8-byte digest, over a fixed
  little-endian encoding of ints and UTF-8 strings.
- `rng_u64(seed, counter)`: vectorized splitmix64 in numpy `uint64`.
  `uniform(seed, n) = (rng_u64 >> 11) * 2^-53`. It is counter-based, so
  results do not depend on draw order and stay stable across numpy
  versions.
- Point keys: `stable_hash64(graph_id, source_id or "synthetic", q)`.
- Site keys: section 14.

### Graphs

```python
@pcg_graph(
    graph_id="sites",
    version=1,
    stage=GraphStage.STRUCTURE,   # STRUCTURE -> DRESSING -> SPAWN
    partition="world",            # world partition_lod; or a coarser size in meters (section 10)
    requires={Capability.POIS: Fallback.SYNTHETIC_ONLY,
              Capability.WALKABILITY: Fallback.ALL_WALKABLE},
)
def sites_graph(ctx: PcgContext, spec: SiteSpec) -> GraphOutput: ...
```

- **Fallbacks:** a capability mapped to `None` has no fallback; a source
  lacking it fails the bake (`MissingCapabilityError`).
- **Graph hash:** `v{version}:` plus a hash of `graph_id`, stage, partition,
  `requires`, the resolved spec parameters, and the overrides and aliases file
  hashes.
- **Version bumps are enforced.** Any code change that alters golden
  output fails the golden tests until `version` is bumped and the goldens are
  regenerated through `pcg diff`.
- **Specs are bound per world.** Apps bind specs to engine graphs, one
  `SiteSpec` per kind from YAML, and may register their own graphs built from
  engine operators.

## 9. Context (L1, `engine/pcg/context/`)

Built per partition from `Feature`s in that partition's chart, with a
`context_margin_m`, by default 60 m, for footprints and road access near the
border. It contains no domain-specific code.

- **`RegionMap`**:
  - Semantic regions and footprint exclusion.
  - Gains a `Feature` + `Chart` constructor. The current `GISFeature` +
    `GlobalPosition` constructor becomes an adapter, and is removed after L3
    migrates.
- **`PoiIndex`**:
  - POIs from `poi` points and from tagged polygons of any kind. Area POIs
    keep their ring.
  - Uses `scipy.spatial.cKDTree`.
- **`RoadGraph`**:
  - Ways are split at every vertex whose canonical coordinate is shared by
    two or more ways, not only at endpoints, because OSM ways also cross at
    interior nodes.
  - Each edge carries walkable / drivable flags from raw tags.
    `highway=motorway|trunk|*_link`, `foot=no` and `access=no|private` are not
    walkable.
  - Shortest paths use `scipy.sparse.csgraph.dijkstra`.
- **`AccessMask`**: exclusion polygons and buffered points from the access
  policy (section 12).
- **Scalar fields**: `building_density`, `road_density`, `green_fraction` →
  `urbanity`, on a 25 m grid in the chart.

All layers are built from one batched projection of the loaded features
(`project_features`). `build_context` loads the partition plus enough
neighbor rings to cover `max(margin_m, field_margin_m = 300 m)`; the field
margin covers the 100 m smoothing kernel at the border. Sources without
`WALKABILITY` get every non-motorway road walkable (access tags untrusted).

Contexts are memoized per `(world_id, partition, inputs_hash, config hash)`
in an in-process LRU (`ContextCache`). Per-cell round-1 results (section 10) are also memoized in a
disposable on-disk cache, next to the existing footprint caches. Both are
derived data and safe to delete.

## 10. Partitioned Evaluation

### Reach and owners

- A density cell is clamped to `lod ≥ partition_lod`, so it lies in exactly
  one partition, its owner. Only the owner's context computes the cell's
  round 1 (C6), and the result is memoized per owner.
- A candidate's anchor can leave its cell by the anchor offset
  `a = max_snap_m + 20 (max half-width) + r + gap_m`. With
  `E_k = cell_diag_k + 2a`, kind k's sites depend on owners within
  `R_k = max(2 s_max + E_k, r_k + r_j + R_j for earlier kinds j)`:
  suppression reaches `s`, refill checks the cell's own winner (`E`) and
  that winner's suppressors (`s`), and a refill's competitors reach a
  further `s`.
- Bake P gathers every partition whose polygon is within
  `max_k R_k + r_max + max_move_m + a` of P. It scans up to 8 rings, and
  widens the gather if the gathered cells turn out larger than first assumed
  (planet partitions shrink near cube corners).
- With the robot spec (1200 m cells, 500 m spacing) the reach is about 3.1
  km, which is 67 owners per LOD-13 partition.

### Selection (three bounded rounds per kind)

1. **Cell winners (per cell, owner-evaluated).** Density level, candidates,
   filters and scores are computed, and the best candidate is picked by
   `(score_q, key)`.
2. **Priority suppression (simultaneous, not greedy).** A winner is
   suppressed if another winner within the pair threshold outranks it.
   - Distances use `domain.pair_distance` on canonical coordinates (C5).
   - The pair threshold is `min(min_spacing_a, min_spacing_b)`, so the
     denser area's rule wins at urban/rural borders.
3. **Refill.** A suppressed cell takes its best remaining candidate (up to
   `refill_depth`) that keeps the threshold to every round-1 winner of
   other cells. Refill conflicts are resolved by the same priority, and
   losers stay empty.
   - Checking against round-1 winners, not round-2 survivors, is slightly
     conservative. It bounds the dependency chain at `2s + E`; checking
     survivors would add another `s` per hop.
4. **Kinds.** Kinds run in spec order. A later kind's site whose footprint
   overlaps an earlier kind's site is dropped (`footprint_conflict:<kind>`).

Guarantees:

- No two surviving sites violate the pair threshold.
- Real POIs near cell borders compete on score, with no hard edge rule.
- The result is identical for any bake order.
- Empty cells are reported with a cause.

`inside_cells(core_fraction)` stays available as an optional cheap filter.

### Emission and cross-partition reservation

- Partition P emits only sites whose canonical position lies in P. Each site
  is emitted exactly once world-wide.
- P also returns the halo sites: neighbors' sites whose footprint reaches
  within `r` of P. They are bit-identical to the neighbors' own results. P
  reserves their footprints in the occupancy its placement starts from, so
  L3 dressing never overlaps a neighbor's site across the border.
- Overrides apply last, in a fixed order: aliases (published key), then
  remove, then move (≤ `max_move_m`). Emission uses the final position.

### Coarser-partition graphs

- A graph may declare `partition` larger than the world partition, for
  example landmarks at about 2.4 km.
- Its coarse partitions are evaluated from source data with the same rules.
  Each bake partition emits the results whose positions lie inside it.
- Coarse results are memoized in the disposable cache.

## 11. Density-Aware Structure

- Density levels are cell sizes in meters, resolved per partition.
- A cell starts at the coarsest level and subdivides while its mean `urbanity`
  exceeds the next level's threshold.
- Cells below `min_urbanity` opt out.
- The decision is per cell and owner-evaluated, so it is deterministic.

```yaml
density:
  field: urbanity
  levels:
    - {cell_m: 1200, min_spacing_m: 500}                   # rural / suburban
    - {cell_m: 600, threshold: 0.45, min_spacing_m: 280}   # town
    - {cell_m: 300, threshold: 0.75, min_spacing_m: 150}   # dense city
  min_urbanity: 0.05
```

## 12. Safety, Access and Moderation

**Default `AccessPolicy`** (engine, raw tags, with buffers). It is
mandatory for `real_world` worlds:

| Category | Tags |
|----------|------|
| Healthcare and emergency | `amenity=hospital\|clinic\|doctors\|dentist\|nursing_home\|police\|fire_station`, `healthcare=*`, `emergency=*` |
| Education / child care | `amenity=school\|kindergarten\|childcare` |
| Worship and memorial | `amenity=place_of_worship\|grave_yard`, `landuse=cemetery\|religious` |
| Restricted | `landuse=military`, `military=*`, `amenity=prison`; `access=private\|no` on areas and POIs only (private roads are `RoadGraph` walkability) |
| Private dwellings | interiors of `building=house\|residential\|apartments\|detached` |
| Hazards | `highway=motorway\|trunk\|*_link` (+ carriageway buffer), `railway=*`, water |

**Public anchoring:**
- Site anchors lie in walkable public space: a sidewalk zone along a walkable
  edge, a plaza, park or pedestrian area.
- `snap_to_frontage` moves a POI candidate from inside a building to its
  public frontage.
- Sensitive POIs are never candidates or anchors.

**Overrides** (per world, app-owned, reviewed in git):

```yaml
# applications/robot/assets/pcg/overrides/earth.yaml
- {site_key: "0x9f3a...", action: remove, reason: "landowner request 2026-11-02"}
- {site_key: "0x41c2...", action: move, at: {lat: 31.2304, lon: 121.4737}, reason: "unsafe crossing"}
- {cell: "s2_l14_u1203_v877", action: forbid, reason: "construction site"}
```

- `at` is parsed by the world's domain: `{lat, lon}` on earth, `{x, y}` meters
  on flat maps.
- `apply_overrides` is the last structure operator.
- Override and alias files are graph inputs (section 8). Editing them marks
  the affected partitions stale for the next reviewed rebake.

## 13. Bake Pipeline, Sinks and Manifest

```text
bake_partition(world, partition):
  context      = build_context(world.source.features(partition + margin), world.domain.chart(...))
  STRUCTURE    for each structure graph: cell results (owner-evaluated, memoized) -> 3 rounds
               -> emit owned sites; reserve owned + halo footprints
  DRESSING     L3 rules/policies via scatter_region on the same context (adapter until M6)
  LAYERS       terrain layer weights (build_tile_data) through the chart
  SPAWN        spawn-field graphs
  sink.commit(partition, manifest)        # manifest written last, as today's marker
```

Ordering constraint: structure reservations must be in the occupancy
placement starts from, before any L3 rule runs. Otherwise dressing can occupy the only valid site
spot.

**Sinks:**

```python
class BakeSink(Protocol):
    def add_mesh(self, mesh: MeshInstance) -> None: ...
    def add_spawn_field(self, spawn_field: SpawnFieldInstance) -> None: ...
    def assign_layer_weights(self, tile: CellKey, weights: np.ndarray, height: np.ndarray | None) -> None: ...
    def commit(self, partition: CellKey, manifest: BakeManifest) -> list[CellKey]: ...
```

- Records are pcg-native: canonical `q` positions, yaw counter-clockwise from
  chart east, and JSON-data payloads. Sinks convert them to engine
  coordinates, so `engine.pcg` never imports scene types.
- `outputs_hash` over the records is order-independent; it is the manifest's
  per-graph `outputs_hash`.

| Sink | When |
|------|------|
| `MemorySink` | tests, inspector, recompute verification |
| `PlanetSink` | M3: wraps today's `Planet` calls (`addMeshWithPayload`, `addSpawnField`, `assignTileData`, `commitTile`) |
| `SurfaceSink` | M3b: one sink for earth and flat maps over the unified C++ surface |

**Unified C++ surface (M3b):**
- C++ `Landscape` has no mesh-payload or spawn-field storage today
  (`recordChunkFieldIds` is a no-op).
- Instead of copying `Planet`'s APIs into it, merge both into one N-face
  surface. They already share `LandscapeNode<T>` and `QuadNodeIndex`.
- Tile storage, payloads, spawn fields, field ids, flush and ancestor
  baking are written once. Face topology and projection stay per type,
  mirroring the Python `Domain`.

**Manifest:**
- It replaces the empty `.commit` bake marker, in its own file
  (`pcg_manifests/`), because `Planet` owns and rewrites `.commit`.
- It is tile-side metadata, not a DB row.

```json
{
  "world_id": "earth",
  "world_seed": 1,
  "domain_id": "planet:r<radius>:lod17",
  "partition": "s2_l13_u1203_v877",
  "source_id": "osm_postgres",
  "inputs_hash": "<FeatureSource.inputs_hash(partition + halo partitions)>",
  "graphs": {"sites": {"hash": "v1:3be9...", "outputs_hash": "9c04..."}},
  "engine_build": "<git sha>",
  "baked_at": "2026-10-09T21:00:00+08:00"
}
```

- **Recompute (C7):** a recompute is valid only if the input and graph hashes
  match and the recomputed `outputs_hash` equals the manifest. On mismatch,
  the caller reads site payloads from tiles and logs the mismatch. Mismatch
  on the same `engine_build` is a determinism bug and fails CI.

## 14. Identity, Versioning and Stability

- `site_key = stable_hash64(world_id, graph_id, kind, cell_key, slot)`.
  It does not depend on position, so a site that shifts keeps its key.
- **Key breaks are handled by aliases.** Keys change when a cell's density
  level changes after a data or spec update.
  - The rebake tool matches removed and added sites of the same kind within
    `alias_radius_m`.
  - It writes `aliases/<world>.yaml` (`new_key → old_key`), which is reviewed
    and committed.
  - `apply_overrides` applies aliases, so the old identity survives
    deterministically.
- **Rebake is reviewed, never automatic:**
  1. `pcg rebake --world earth --graph sites --partitions <set> --dry-run`
     reports moved (more than X m), removed, added and aliased sites, plus
     safety and coverage deltas.
  2. After review, the rebake writes tiles and manifests.
  3. Removed keys that are not aliased are published to L4, which re-embeds
     the affected chapter nodes.

## 15. Runtime Contract

- Site meshes use archetype `site.<kind>`. Payloads are versioned:
  `{payload_version, site_key, kind, service, ...app fields}`.
  - The UE client routes by archetype and rejects unknown payload versions
    loudly.
  - This holds for earth and flat maps alike.
- Child actors of a site (an NPC at a mart) get
  `actor_key = stable_hash64(site_key, role, index)`.
- Mutable state (stock, dialogue, cooldowns) lives in `actor_states`, keyed by
  actor key. Baked payloads are initial templates only.
- Clients discover sites from loaded tiles. Per-player references (last
  healed center, visited sites) live in player save state.

## 16. Quality Metrics (release gate)

Computed by `pcg stats` over a world region:

- **Safety:** sites inside the access mask must be 0, for real-world worlds.
- **Coverage:** walking distance from each walkable edge to the nearest hub
  of each kind. p50 / p95 per urbanity class against YAML targets, for
  example marts p95 ≤ 600 m in "town".
- **Realism:** real-POI rate per kind and urbanity class.
- **Spacing:** nearest-neighbor histogram; no pair below its threshold.
- **Gaps:** empty cells with causes.
- **Capabilities:** active fallbacks.
- **Cost:** ms per partition per stage, cold and warm.

M5 adds an optional `coverage_repair` operator. It places synthetic sites at
the largest walking-distance holes, follows the same ownership and priority
rules, and is a separate graph stage after selection.

## 17. Tooling

All tools take `--world <world_id>`. That supplies the domain, source,
seed, overrides and aliases. The tools run directly on the source, with no
server and no bake.

| Tool | Purpose |
|------|---------|
| `pcg inspect --partition s2_l13_u.. --graph sites --out x.png` | roads, buildings, access mask, cells, candidates by score, rejections with reasons, winners, suppressed and halo sites |
| `pcg explain --partition .. --near <lat,lon \| x,y>` | per-candidate trace through every operator ("node/123 rejected `access_mask:healthcare`") |
| `pcg stats --world earth --region <bbox \| partition list>` | section 16 metrics, parallel over partitions |
| `pcg diff --from <manifests> --to working` | site-level diff for review and golden updates |
| `pcg rebake --dry-run` | section 14 |

Rendering uses Pillow.

## 18. Testing

- **Flat-first:** most engine tests use `FlatDomain` + `OsmFileSource` on small
  `.osm` fixtures. They are fast and need no Postgres or C++.
- **Domain conformance suite**, parametrized over both domains:
  - `quantize` / `to_local` round-trip within 1 cm;
  - `cell_of` agreeing with C++ (`Planet::mapToTile`) on sampled points;
  - neighbor symmetry;
  - overlapping charts agreeing within 1 cm;
  - `pair_distance` within 1 mm of local metric distance inside a partition.

  Planet adds seam and corner cases.
- **Determinism:**
  - shuffled feature order gives an identical output hash;
  - any bake order of a 3×3 block of partitions gives identical results;
  - parallel processes give identical results;
  - owner-evaluated neighbor results equal the neighbor's own;
  - pairs placed at the threshold ± 1 ulp across borders produce the same
    decision in both partitions.
- **Cross-partition reservation:** no L3 mesh overlaps any site footprint,
  including across partition borders.
- **Capability fallbacks:** every graph runs on `EmptySource` and on sources
  missing each capability.
- **Invariants:** `PointSet.validate()` after every operator in tests. Each
  graph's `validate()` checks thresholds, the access mask, unique keys,
  per-cell slot counts, and that every site is inside its owner partition.
- **Golden partitions:**
  - about 10 earth partitions exported from Postgres (CBD, old town, suburb,
    park, riverside, farmland, a cube-face seam);
  - about 3 flat maps.

  Expected site keys and positions are checked in. Changes go through
  `pcg diff` and a version bump.
- **Property tests:** seeded random features and specs; assert invariants
  (pytest).
- **App tests:**
  - world and spec YAML validate against their schemas;
  - every `footprint_label` exists in the robot's
    `assets/placement/assets.yaml`;
  - residential polygons yield no shopkeepers;
  - payloads round-trip through serialization.

## 19. Performance Budget

- **Warm** (neighbor cell results memoized, the normal case because the server
  bakes ahead around players): structure stage ≤ 60 ms per partition. The
  current full bake is about 250 ms.
- **Cold** (first partition in an unbaked area, neighbors' round 1 computed
  too): structure stage ≤ 400 ms per partition.
- All operators are vectorized. `cKDTree` handles spatial queries and
  `csgraph` handles paths. There are no Python loops over points or features
  in hot paths.
- `pcg stats` tracks regressions. Golden partitions carry coarse timing
  assertions.

## 20. Code Layout

```text
frontend/python/engine/
  pcg/                          generic core; imports nothing from location/ or scene/
    grid.py                     CellKey, canonical grid helpers
    keys.py                     stable hashes, counter RNG, score quantization
    domain.py, domains/         Domain/Chart protocols; PlanetDomain, FlatDomain
    feature.py                  Feature, Capability, FeatureSource protocol
    tags.py                     TagQuery (raw-tag OR/glob queries), POI_PRIMARY_KEYS
    geometry.py                 vectorized rings/segments in chart meters
    sources/                    EmptySource, MemorySource, LayeredSource, ProceduralSource (M6)
    world.py                    World config loading + engine parameter check
    pointset.py, ops/, graph.py, debug.py, validate.py
    context/                    projection.py, poi_index.py, road_graph.py, access.py, fields.py,
                                partition.py (PartitionContext, build_context, ContextCache),
                                region_adapter.py (M3b)
    graphs/                     sites.py (SiteSpec + sites_graph), landmarks.py (M5)
    bake.py                     bake_partition driver, memo caches
    manifest.py                 BakeManifest, recompute check (C7)
    sink.py                     pcg-native output records, BakeSink protocol, MemorySink
    tools/                      inspector.py, cli.py (inspect; explain, stats, diff, rebake later)
    tests/
  location/                     OSM-specific
    osm_gis.py, pbf_gis.py      importer (+ `poi` nodes/areas and `railway` lines)
    region_cache.py             raw feature access (unchanged schema)
    osm_source.py               OsmTileSource over Postgres/fixture TileStores, osm_file source
    scripts/pcg.py              `pcg` CLI with OSM sources registered
    scripts/export_pcg_fixture.py  golden tile export from Postgres
    placement/, rules/          L3 dressing (existing; domain adapter M3b; migration M6)
  scene/
    planet.py                   PlanetSink (M3); place_osm_region becomes a thin caller
    surface.py                  SurfaceSink (M3b)

applications/robot/
  pcg/
    __init__.py                 register_all(): load worlds + specs, register realizers
    realizers.py                ServiceNpcRealizer (M3), LandmarkRealizer (M5)
    payloads.py                 versioned payloads (moved from game_runtime.py)
  assets/pcg/
    worlds/                     earth.yaml, arena_*.yaml
    sites.yaml                  site kinds (shared by all worlds unless a world overrides)
    access.yaml                 app-specific extra exclusions
    overrides/, aliases/        per-world moderation and identity carry-over
    shop_stock.yaml
  game_runtime.py               calls pcg.register_all(); per-residential NPC policy deleted
```

App spec example. Kind order is footprint priority. Parsing is strict: unknown
keys are errors, and `min_spacing_m ≥ 2 × footprint_radius_m` on every level.
`footprint_radius_m` covers the kind's mesh bounding circle (half its plan
diagonal), because a synthetic site may face any road. POI-backed sites use the
same disc although they add no structure. That is deliberate: one radius per
kind keeps conflicts and halos simple, at the cost of fewer real shops where
they stand closer to a higher-priority site than the sum of the two radii.

```yaml
max_move_m: 100            # largest allowed moderation move (default 100)
sites:
  cubit_center:
    footprint_label: cubit_center
    footprint_radius_m: 10.5   # 16 x 13 m lot
    realizer: service_npc
    density:
      levels: [{cell_m: 1200, min_spacing_m: 500}, {cell_m: 600, threshold: 0.6, min_spacing_m: 300}]
      min_urbanity: 0.1
    candidates:
      - poi: {amenity: [pharmacy, community_centre], shop: [chemist]}
        strength: 1.0
      - synthetic: {samples_per_side: 4}   # power of two; anchored to frontage
    scorers: {tag_strength: 1.0, walk_access: 0.6, cell_center: 0.3, clearance: 0.3}
    synthetic_penalty: 0.5
    clearance_m: 4           # free space beyond the footprint (buildings, roads)
    frontage: {gap_m: 1.5, max_snap_m: 60}
    params: {service: heal, npc: nurse_default}

  mart:
    footprint_label: mart
    footprint_radius_m: 8      # 12 x 10.5 m lot
    realizer: service_npc
    density:
      levels: [{cell_m: 600, min_spacing_m: 300}, {cell_m: 300, threshold: 0.75, min_spacing_m: 150}]
      min_urbanity: 0.15
    candidates:
      - poi: {shop: [convenience, supermarket, general, kiosk, variety_store]}
      - synthetic: {samples_per_side: 4}
    scorers: {tag_strength: 1.0, walk_access: 0.8, cell_center: 0.2}
    clearance_m: 3
    params: {service: shop, npc: shopkeeper_mika, stock: mart_basic}
```

Other per-kind keys are `walk_radius_m` (default 150) and `refill_depth`
(default 16).

`amenity=hospital` and `clinic` are deliberately not candidates. The default
access policy excludes them.

## 21. Relationship to the Existing System

- **L3 unchanged at first.** `rules/` and `placement/policies.py` keep
  working as the L3 stage. The bake driver calls `scatter_region` through an
  adapter after injecting structure reservations.
- **Flat maps need L3 and layer weights on the domain (M3b).**
  `RegionMap`, `scatter_region` and `build_tile_data` currently take
  cube-face parameters (`fid`, `cube_face_basis`, `radius`). They move to
  `Chart` and `Domain`. Leaf tile cell centers come from the domain.
- **`NpcPlacementPolicy`** (a shopkeeper per residential polygon) is deleted
  in M3.
- **`MonsterSpawnPolicy`** becomes a spawn-stage graph with biome tables in
  M6.
- **Existing dressing seeds use `osm_id`.** That is acceptable for scenery
  only. C4 applies to every gameplay-relevant result.
- **Prior docs:** this design follows the persistence model of
  `server_authoritative_spawn_persistence_design.md` and the incremental
  approach of `placement_policy_architecture_plan.md`.

## 22. Roadmap

Each milestone has an exit gate. Later milestones do not start on a failed
gate.

**M0: Core foundations**
- `grid.py` (canonical grid, `CellKey`); `keys.py` (`stable_hash64`,
  counter RNG).
- `FlatDomain`, `PlanetDomain` (math moved from `planet.py`, checked against
  C++), charts, `pair_distance`.
- `Feature`, `Capability`, `FeatureSource`, `EmptySource`, `World` loading,
  `MemorySink`.
- `PointSet`, graph registry and hashing, `DebugRecorder`, base operators.
- Declare `scipy` and `pillow` in `pyproject.toml` (transitive today), then
  `uv sync`.
- Gate: domain conformance suite, `PointSet.validate()`, keys/RNG stability
  tests, operator unit tests.

**M1: Context + inspector**
- `OsmPostgresSource`, `OsmFileSource`.
- `RegionMap` `Feature` constructor, `PoiIndex`, `RoadGraph`, `AccessPolicy`,
  scalar fields.
- Golden fixtures: earth partitions plus flat maps. `pcg inspect` for
  context layers.
- Gate: reviewed inspector output for every golden partition. Road graph
  connectivity is sane, and the access mask covers known hospitals and
  schools.
- Status / deviations:
  - The `RegionMap` `Feature` constructor moves to M3b with the rest of the
    L3 domain adapter; nothing in M1/M2 consumes `RegionMap`.
  - Sources: one `OsmTileSource` reads LOD-13 tiles through a `TileStore`
    (`PostgresTileStore`, or `FixtureTileStore` over exported `*.json.gz`).
    `inputs_hash` covers the digests of every tile read. YAML types:
    `osm_postgres`, `osm_fixture`, `osm_file`; `capabilities` is declared
    per world.
  - `osm_file` maps lat/lon onto a flat landscape equirectangularly, with
    `center` at the landscape center; data outside the landscape is an error.
  - The importer now emits `poi` (nodes and otherwise-unclassified areas with
    a POI key) and `railway` lines, pulled forward from M4 because the
    access mask needs them. The DB was re-imported from
    `applications/robot/osm_data/shanghai-latest.osm.pbf` (45.5k POIs, 35.8k
    railway features), and the golden fixtures were re-exported with the
    sites context margin (`export_pcg_fixture --margin-m 240.5`) and declare
    `pois`.
  - Golden fixtures: `engine/location/tests/assets/pcg/` (five Shanghai
    partitions: Qingpu suburb, Bund, old town, Lujiazui, Century Park, and
    the authored `flat_town.osm`).

**M2: Sites graph**
- Density levels, owner-evaluated cell results with memo, three rounds,
  emission and reservation rules, frontage snapping, orientation.
- Overrides and aliases application, `validate()`, `pcg explain`,
  `pcg stats`.
- Gate:
  - over Shanghai: 0 safety violations, thresholds hold, metrics reported,
    and the warm/cold budgets met;
  - all determinism tests pass;
  - the same specs produce valid results on the flat fixtures.
- Status / deviations:
  - Code: `pcg/graphs/` holds `sites_spec.py` (strict YAML spec),
    `site_cells.py` (round 1), and `sites.py` (`SitesRunner`, rounds 2–3,
    overrides, emission, `validate()`, `sites_graph`).
    `pcg/overrides.py` holds moderation and aliases, and
    `pcg/tools/site_tools.py` holds `explain` and `stats`. CLI:
    `pcg inspect --sites`, `pcg explain --near`, `pcg stats [--ring N]`.
  - Reach and refill are as described in section 10. The earlier
    `halo_m = 2 × spacing` bound ignored anchor offsets and refill chains.
  - The round-1 memo is keyed by the owner's input hash, the context config,
    the spec hash, fallbacks, and the owner's own `forbid` cells.
    Remove/move/alias edits keep the memo. `CellsMemo` is an in-memory LRU
    with an optional on-disk cache.
  - POI-backed candidates skip the building-clearance filter. The site is
    the existing shop (its realizer adds an NPC and a sign at the frontage),
    so adjoining façades are expected. Roads and the access mask still
    apply. Synthetic sites keep the full check. Without this, dense streets
    rejected about 80% of real shops (`footprint_building`).
  - The gate was measured over Postgres (the Shanghai re-import with POIs
    and railways), with `pcg stats` on the five golden partitions plus one
    ring (36 partitions):
    - 0 safety violations; minimum spacing ratio 1.02.
    - Warm: 26 ms mean, 28 ms max. Tile digests come from the stored
      `features_md5` column; hashing JSONB per bake cost about 100 ms.
    - Real-POI rate: mart 24% overall (33% city); cubit_center 9% (14% city,
      limited by sparse `pharmacy`/`community_centre` tags in China).
    - Coverage (p50 / p95 walk in the city class): cubit_center 411 / 839 m,
      mart 231 / 540 m.
    - Cold: about 100–150 ms per owner in the city centre, and 67 owners
      within the 3.1 km reach. An isolated unbaked partition takes about
      10 s; one that adds a single new owner takes 75–90 ms.
  - Release worlds are always pre-baked offline, so the runtime only sees
    the warm path. The cold budget applies to development runs and to
    offline bake throughput, not to the game server.

**M3: Earth bake integration + first content**
- `bake_partition` + `PlanetSink` + manifest. `place_osm_region` becomes a
  thin caller.
- Robot `worlds/earth.yaml`, `sites.yaml` (cubit_center, mart),
  `ServiceNpcRealizer`, versioned payloads.
- Mart asset in Blender. UE client handling of `site.*`.
- Delete the per-residential shopkeeper.
- Gate: in game on Windows and iOS, sites match `pcg inspect`, and recompute
  verification passes on the baked partitions.
- Status (server, UE client and mart asset done; gate passed on Windows,
  iOS check pending):
  - `pcg/bake.py`: `bake_partition` (sites, then realizers, then sink, then
    manifest), `FootprintRealizer`, and `verify_recompute`.
    `BakeSink.reserve` carries structure footprints. `scatter_region(...,
    reserved=)` registers them before any L3 rule runs.
  - `scene/tile_sink.py`: `TileSink` converts records into the tile's
    `local_frame` of a `TileWorld` (`Planet` or `FlatWorld`) and commits through `place_osm_region(structures=,
    reserved=)`. The manifest JSON is the bake marker, stored under
    `terrain_data/pcg_manifests/`.
  - One projection: `location/local_frame.py` (sphere tangent plane, 6371 km)
    replaced the WGS84 equirectangular helper, and every OSM bake uses the
    tile center as its frame origin. See `specs/location/design.md`.
  - Robot content: `applications/robot/pcg/` holds `ServiceNpcRealizer`, the
    versioned payloads, and `load_sites`/`check_content`. Content lives in
    `assets/pcg/{worlds/earth.yaml, sites.yaml}`. `server_app.bake_osm_tile`
    bakes each LOD-13 tile as a partition with one long-lived runner (warm
    memo, plus an on-disk memo under `terrain_data/pcg_memo`). Bake demand
    comes from GPS frames and from the partitions under every client's
    `/get_tiles` visible set, so Direct-mode clients (no frames) also get
    baked partitions. Pending partitions drain one per engine tick.
  - Realization:
    - Synthetic sites get a `site.<kind>` structure (`SitePayload`) whose
      label is the kind's own mesh (`cubit_center`, `mart`). The meshes are
      built by headless Blender scripts in VirtualPlanet
      `assets/props/meshes/blender/` and imported by `ue_import_mesh.py`,
      which reparents the glTF material instances onto `/Game/Materials`.
      The Interchange plugin's `M_Default` lacks the Nanite and
      instanced-mesh usage flags, so a `-game` run would draw it with the
      default material.
    - Every site gets a `site_npc` NPC (`ServiceNpcPayload` with
      `actor_key = stable_hash64(site_key, "npc", 0)`). It stands in the
      frontage strip between the footprint and the road.
    - POI sites are the real shop, so they get only the NPC.
  - The per-residential `NpcPlacementPolicy` is deleted.
  - UE client (VirtualPlanet `ARApp/Source/ARApp/Sites/`):
    - `RouteSitePlacements` runs in the placement coordinator after the
      parent/child chunk collapse. `site_npc` placements leave the
      instanced-mesh stream for `UPlanetSiteNpcLayerComponent`. `site.*`
      structures stay instanced meshes (mesh by label). Placements whose
      payload fails a strict decode (unknown `payload_version`, framing,
      trailing bytes) are dropped and logged once per placement key.
    - Site NPCs are `ANpcCharacter` actors keyed by `actor_key`, so an LOD
      rebind keeps one actor. They are grounded like runtime monsters and
      add placement footprints that monsters avoid. A tap opens the
      payload's `dialogue_id` (`Content/Data/Dialogue/Services.json`); the
      NPC is pinned for the conversation so streaming cannot destroy it.
    - Golden wire bytes are asserted on both sides
      (`tests/test_site_payload_wire.py`, `Tests/SitePayloadTests.cpp`).
    - Services themselves (healing, shop stock) are dialogue only so far.
  - Windows Direct mode (2026-10-10): sites render with the right
    meshes and materials over freshly baked partitions.
  - Remaining for the gate: the same check on iOS (mobile renderer, no
    Nanite, so the LOD chain is what renders).

**M3b: Flat maps ship**
- Unified C++ N-face surface, its bindings, and `SurfaceSink`.
- L3 dressing and layer weights on `Domain`/`Chart`.
- First authored arena `.osm`.
- Gate:
  - earth golden partitions and planet terrain tests unchanged;
  - the arena bakes with sites and dressing;
  - the UE client loads flat tiles through the same tile API.

**M4: Data completeness + operations**
- Node POI import pass, `pcg diff`, `pcg rebake` with aliasing and removed-key
  publication.
- Gate: a reviewed rebake of the golden partitions. The real-POI rate
  improves, safety stays at 0, and every moved site keeps its identity.

**M5: Landmarks + coverage repair**
- Coarse-partition landmark graph (`wikidata` > `tourism`/`historic` >
  `name`), `coverage_repair`.
- Gate: per-class coverage targets met.

**M6: Progression, spawn, migration**
- L4 chapter embedding onto site keys by walking distance.
- Spawn-stage graphs with biome tables, `ProceduralSource`.
- L3 policies migrated to operators behind the goldens.

Decisions are recorded in `specs/pcg/design.md` (core) and
`specs/location/design.md` (OSM sources) as each milestone lands.

## 23. Open Questions

- **Walkability in China.** Many sidewalks are unmapped. Is the default
  "every non-motorway road is walkable" (the fallback in section 7) also right
  for earth, with the carriageway buffer as the safety margin?
- **Moderation UX.** When a chapter-bound site is removed: silent re-embed,
  or an in-game notice?
- **Healing away from hubs.** Should healing exist outside hubs (an item or a
  field-medic NPC) so rural players aren't locked out? This changes
  `min_urbanity`.
- **Flat map conventions.** Do flat maps take the landscape extent and origin
  from C++ `Landscape`, or does the world file define them and C++ follow?
  M3b decides this with the C++ surface merge.
