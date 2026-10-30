# Location / OSM placement design notes

## Local frame (local_frame.py)

- One projection for everything: `LocalFrame(origin, radius_m)` is the ENU
  tangent plane `(dir * R - up * R) @ [east, north]` on a sphere. OSM
  features (`RegionMap`), terrain tile cells and clip polygons
  (`layer_weights`), pcg charts and native `Planet` (`anchor_ecef +
  enu @ local`, then direction only) all use it, so they agree to float
  precision.
- Placement APIs (`RegionMap`, `scatter_region`, `build_tile_data`,
  `tile_local_polygon`, ...) take a `LocalFrame`, never an anchor plus a
  radius, and nothing defaults the radius: the radius must be the one the
  meters are consumed on, and a silent default is how the drift below arose.
- The planet is a sphere of `EARTH_RADIUS_M = 6371000`; lat/lon are treated
  as spherical coordinates, as `Planet` does. The old equirectangular helper
  used the WGS84 equatorial radius (6378137 m), so features drifted ~1.1 m per
  km from the anchor relative to tile cells and native placement. Tests that
  passed `radius=6378137` hid this.
- Frame origin of an OSM bake is `Planet.tile_origin(tile)` (tile center,
  altitude 0), never the GPS fix that triggered the bake. Bake output,
  footprint caches and cached region maps are then deterministic and share
  one frame; runtime code converts the user's lat/lon into that frame.

## Frames and tiles (local_frame.py, placement/tiles.py)

Dressing runs on planets and on flat terrain through two small interfaces,
so no placement code branches on the world.
- A `Frame` is what placement asks of a projection: `to_local` /
  `to_latlon` for OSM features, `noise_coords(en)` for the relief and
  vegetation noise, and `site_plane(anchor)` for road chunk vertices.
  `LocalFrame` is the sphere's; `FlatFrame` is the flat world's.
  - `noise_coords` returns `(space, x, y)`: the cube face and face meters on
    a planet, chart 0 and landscape meters when flat. Noise keyed to them is
    continuous across partitions in both worlds. On a planet it is computed
    per face exactly as `base_relief` did, so planet tiles stayed bit for
    bit.
  - A road site on a planet is the tangent plane at its anchor
    (road_mesh.cpp's basis); flat, it is the ground plane with z up.
  - A site plane's `anchor` is what the payload sends and the native
    `TerrainSurface` keys the plane by: the unit direction on a planet,
    the point in the centered native `Landscape`'s meters (z 0) flat. A
    flat anchor sent as (0, 0, 1) put every road at the landscape center.
- Flat landscape meters run from the landscape's min corner, as pcg's
  `FlatDomain` does; the native `Landscape` is centered, so `FlatWorld`
  shifts by L/2 at the native boundary only.
- A `FlatFrame` may carry a `LocalFrame` projection at a reference point so
  OSM features load onto flat terrain. It is a tangent plane, so it holds
  only near that point; without one, flat dressing runs on synthetic
  features.
- pcg's flat sources project lat/lon through the same tangent plane
  (`FlatGeoReference`, `FlatOsm`), not an equirectangular map: the two
  differ by ~0.4 m 2 km out at Shanghai's latitude, which would shift sites
  off the roads the dressing lays. `FlatOsm` (flat_osm.py) lays real OSM
  on a landscape from the planet tile store: it reads every lod-13 tile
  under the landscape once, drops records reaching past it, and gives pcg
  its features and each partition its records and neighbours' highways,
  as the planet's tile cache does.
- A `Tile` (`PlanetTile`, `FlatTile`) is a tile's grid: its ring, generic
  region, leaves, leaf rings, leaf cell centers and leaf noise coordinates.
  Subclasses give only `grid_to_local` and the grid's span in meters, so
  rings and cells are built by the same code in both worlds.

## Dressing modules (placement/dressing.py)

- L3 dressing is a composition of pcg modules (specs/pcg/design.md):
  - `Semantics` builds the `RegionMap`.
  - `Placement` runs the rule passes (scatter.py).
  - `Surface` builds the water and road fields.
  - `Network` builds the road network.
  - `LeafTiles` bakes the leaves.
- `Dressing` is the planet partition bake. It hands `LeafRoads` to the
  leaves, so each leaf builds its own road areas.
- `Scatter` (and `scatter_region`, which wraps it) dresses a region in one
  piece, with road areas over the whole network. This replaced
  `scatter_region`'s `defer_roads` and `context` flags. Neighbour highways
  are a `Dressing` input.
- The leaves reuse the partition's `RegionMap` instead of rebuilding it
  from the features.
- Occupancy is data, not region state:
  - `RegionMap` is semantics only.
  - `Placement` is a chain of stage modules (`buildings`, `lots`,
    `regions`, `boundaries`, `fill`). Each takes the `Occupancy` the one
    before returns and returns its own, starting from the `reserved`
    footprints, so what a stage keeps clear of is its input and the
    priority order reads off `Placement.forward`.
  - A stage writes through `Claims` (`occupancy.open(budget)`), which
    `PlacementContext` carries. `open` hands the native index over rather
    than copying it, so the occupancy it was called on is spent and raises
    when read; `copy` branches. A memoized stage must not return one, as a
    second memo hit would hand out a spent value.
  - `TileWorld` caches each tile as a `TileRegion(region, occupancy)`.
    Runtime spawns open that occupancy and store back what they close.
  - Eviction saves the occupancy to the same `.npz` format as before, so
    existing footprint caches still load.
- Budgets are enforced when a mesh claims its footprint, not by slicing
  lists after a stage: `Claims.place` refuses once the stage's budget is
  spent, and policies stop at `claims.full`. Slicing kept the claims of
  the meshes it dropped, invisible meshes that blocked later stages and
  runtime spawns (59 and 193 region meshes in two lod13 partitions). A
  mesh counts when it claims; one a policy returns without claiming is
  not budgeted. Area shares are their own module (`regions.budgets`).
- Road attachment is copy-on-write (`SurfaceFields.with_roads`). This is
  equivalent to the old in-place attach because `base_relief` reads only the
  water field.
- Verified against a copy of the pre-module pipeline: identical
  `tile_identity` reports on three lod13 partitions (same tiles, same
  diffs), and the same 4.0 s of dressing on the densest partition.
- The leaves are leaf-grid modules (placement/leaves.py: `ground`, `roads`,
  `fields`, `vegetation`, `paint`, `relief` under `LeafTiles`). A `Leaf` is a
  `Cell` bounded by its soft sample centers. `RegionMap` and `MeshInfluences`
  are `Windowed`, so the ground gets each leaf's regions and meshes cut by
  the runtime instead of a hand-set margin.
  - The ground's halo is `max(halo, context_m, cfg.rules.reach_m(cfg))`.
    Each rule declares `reach_m`, its farthest band: the building apron, a
    boundary's band, bank or shoulder, or the park-road transition radius.
  - A leaf's base ground is chosen from the region kinds within `context_m`
    (24 m) of it, an explicit parameter, so it does not depend on the halo.
  - The park-road transition buffers each road by its own width. It used to
    take the widest road near the leaf, which depended on what the window
    held. That change moved the weights of a few leaves: 8x8 sample blocks,
    max delta 49/255, heights unchanged.
- Placement operators: policies yield `Proposal(mesh, owner, inside,
  clear)`, and `claim(ctx, proposals, limit)` is the one place that checks a
  proposal is inside its region and clear, then claims its footprint
  against the stage budget. The policies (anchor cluster, open gap, field
  scatter, the residential, water and road bands) and the robot's NPC spawn
  only propose.
- Inspection: `applications/robot/inspect_dressing.py` bakes one planet or
  flat partition into a scratch directory with digests and capture on. It
  writes each stage's timing, digest and output shape, and a mosaic per leaf
  stage (leaf_images.py). The flat golden test
  (`tests/goldens/flat_dressing_stages.<platform>.json`) pins each stage's
  digest per platform, since native float results are only reproducible
  where they were pinned.

## App placement policies

- App policies (robot monster spawn fields) live on the `PlacementConfig`
  passed to `scatter_region` (`add_region_policy` / `add_boundary_policy`),
  not in a module-level registry. The old global decorator registry leaked
  them into every later scatter in the process, so engine results depended on
  which app code had run (it broke engine tests run after robot tests). They
  are code, not YAML: `PlacementConfig.load` rejects them as globals.
- The robot builds one config (`game_runtime.placement_config()`) and passes
  it to every bake's `TileSink`.

## Placement content lives in the app

- The engine ships placement code and tuning globals (`placement.yaml`), but
  no content:
  - A bare `PlacementConfig()` has an empty theme library.
  - The robot's kit assets and theme recipes are in
    `applications/robot/assets/placement/{assets,themes}.yaml`, loaded by
    `placement_content.load_placement_content()`.
  - `PlacementConfig.load(asset_path=, theme_path=)` takes a path or a list of
    paths, layered in order. Later files override earlier entries, so a game
    can extend a base kit.
- The rule tables (region, boundary and transition rules) are a frozen
  `RuleSet` field on the config, not module-level registries. Swapping a rule
  is `cfg.rules = cfg.rules.with_region(kind, rule)`, which affects that
  config only. The built-in tables are explicit dicts in each rule module
  (`build_*_rules`), not decorator registrations, so the table reads in one
  place.
- OSM tag mapping is `cfg.osm_kinds` (`OsmKinds`: tag to layer, tag value
  to semantic kind), with the engine's `OSM_KINDS` as the default. An app
  maps its own tags with `with_area(tag, value, kind)`. Footprint shapes per
  category are `cfg.footprint_specs`, defaulting to `FOOTPRINT_SPECS`.
- A boundary band whose kind has no theme stays bare instead of failing, so a
  partial theme set still bakes.
- `mesh_footprint` takes `cfg`. A footprint's radius comes from the asset
  table, so there is no process-wide default library to fall back on.
- Engine tests use a frozen fixture copy of the robot content
  (`engine/location/tests/data/`, via `engine.location.testing.content_config`).
  Robot content can therefore change without moving engine test expectations.
- The robot content is byte-identical to the old engine defaults. Bakes are
  identical to the pre-move pipeline (same `tile_identity` report).

## Placement query performance

- `BoundaryRule.apply_layer_weights(grid, regions)` runs once per kind per
  leaf tile with all of that kind's regions, and each rule chooses per-region
  or union painting. The road shoulder paints the union: the old per-region
  hook ran it once per road over all roads, which made the pass O(roads^2)
  per tile (23 s of a 30 s Lujiazui bake) and compounded the 0.40 blend once
  per road, so shoulder strength depended on road density.
- Threshold distance masks over many points (`_points_near_segments`) use a
  kd-tree over the points and one radius query per segment piece (pieces
  <= 16 m so long roads stay local), instead of the dense N x S distance
  matrix. `LayerWeightGrid.near_segments` builds the tree once per grid and
  shares it across all rules.
- Region queries go through `RegionIndex` (`procedual_generator/
  region_index.h`), a native index: ring and buffered-segment boxes in a
  uniform 16 m grid (CSR cells), then exact tests. Placement asks one
  candidate at a time (a few points), where any NumPy pass costs 50-90 us
  in call overhead alone; natively a query is ~3 us. This took a dense
  partition's `scatter_region` from 2.2 s to 0.8 s. The Python rules stay
  sequential; only the queries moved.
  - Placed footprints work the same way: `FootprintIndex`
    (`footprint_index.h`) holds them in grid cells and does the exact
    disc/box overlap test, so a candidate is one call
    (`Occupancy.overlaps`/`overlapping`) instead of a Python loop
    over cell neighbours (0.8 s down to 0.7 s). `footprints_overlap` stays
    as the Python reference the tests compare against.
  - Both are `libvcore.placement_index`, re-exported as
    `engine.placement_index`. They once had a module of their own so that
    bake worker processes loaded them without the engine; with the bake in
    one process, libvcore is the only extension (specs/api/design.md), and
    importing it costs some 7 ms. `engine.planar` is the same.
  - Results must equal the NumPy reference bit for bit, so placement is
    unchanged: the same crossing rule as `_points_in_polygon`, distances in
    NumPy's operation order, and FP contraction off in that file.
  - Kind filters are per-region masks (`RegionMap.selection`), cached per
    kind set, so a query skips regions without a Python loop.
  - The generic region (the partition ring) has its own one-region index.
    Regions from outside the map get a throwaway index, so callers never
    need a NumPy fallback.

## Partition bake in one process

The budget is one lod13 partition (1.2 km, 64 leaves) in under 5 s, since
tiles stream to the client. It went from 43 s to 4.3-5.1 s next to baked
partitions, all in the server's process; a partition whose sites owners
were never evaluated adds 2-4 s of sites graph (round 1, below), once, as
the memo is kept on disk.

- Roads are built a leaf at a time (`LeafRoads`). The network stays
  partition-wide, but each leaf builds its areas from only the ways within
  `WINDOW_MARGIN_M` (40 m) of it. Inside the leaf the areas match the whole
  network's (kerb fillets, sidewalks and deck joints reach a few metres,
  medians pair carriageways under 30 m apart). Each leaf then paints from
  them and cuts its own road chunks. Partition-wide areas cost 4 s, and the
  road sites 2.6 s, all on one core.
- No worker processes. A pool of 16 spawned processes once baked the
  leaves (0.2-0.4 s each in Python and shapely), but its spawn, pickled
  partition and warm-up cost about 1.7 s per partition once the leaves
  became native and batched. The leaves now take 2.5-2.9 s in total:
  Clipper2 road areas (`engine.planar`), and VernonDSL kernels batched
  over all 64 leaves (field_kernels.py, ground_kernels.py).
- Road areas are C++ (`RoadPlan`, procedual_generator/road_areas.h, in
  `engine.planar`): the network's ways, junction arms and median strips
  go in once, and all 64 leaf windows come back from one call, built on
  threads of its own. That is 0.1 s per partition, down from 0.9 s in
  Python on one core, or 0.25 s on a Python thread pool that has gone
  with it. The port matched the Python bit for bit over 576 leaf windows
  and the road tests: the same Clipper2 calls in the same order, NumPy's
  operation order, and its two-element dot fused as OpenBLAS fuses it.
  Network building, heights and road sites stay in Python.
  Threading the Python-bound steps lost time: the ground pass (layer
  weights per leaf) and the road network built beside mesh placement.

## Surface fields and relief (surface_fields.py)

Roads and water are painted onto the layer weights from signed distance
fields at full leaf resolution (about 0.6 m), not rasterized as masks.
- The old masks at 64 cells per leaf left stair-stepped shores and road
  edges. Exact distances anti-aliased over 0.7 m give smooth curves at any
  zoom, as UE's PCG and Houdini's terrain tools build masks from SDFs.
- Every distance is exact, computed by VernonDSL CPU kernels
  (`field_kernels.py`) for all of a partition's leaves in one dispatch
  (`leaf_fields`), 1 s for 64 leaves. They replaced a cKDTree over 1 m
  samples with an 8th-cell lattice that was exact only inside each
  consumer's window (3.7 s, and off by up to 0.3 m near pavement corners).
  Moving the fields to C++ was rejected: the kernels keep the rules in
  Python and parallelize without the bake's process pool.
  - Query points are grouped in buckets (16x16 cells of a leaf, 8 m boxes
    for scattered points). The distance to a segment is convex, so its
    maximum over a box is at a corner: a bucket keeps only the segments
    whose nearest box distance is under the least corner bound over all
    segments. The cull is exact, not a heuristic. Each bucket scans its own
    list.
  - Each field has its own reach, the farthest any consumer reads, and is
    infinite beyond it: water 40 m (the shore fade), roads 6 m (swell
    flattening), trails 0.7 m, flow 0.5 m, ramps their blend reach. A short
    reach mainly drops far segments from the bucket lists.
  - Leaves sharing a segment set (by identity) are batched into one
    dispatch, so 64 leaves cost one kernel launch per field, not 64.
  - A launch costs about 1 ms on the host whatever its size (VernonDSL
    re-hashes the kernel's sources and resolves its annotations each
    time), so callers read in batches: road sites read every chunk's
    heights at once per leaf. Read per chunk, a partition's roads made
    4000 launches and took 10.7 s instead of 5.9 s in one process.
- A ring's inside is an exact even-odd count of a +x ray's crossings, so a
  wide lake's middle reads wet (-inf beyond the reach) and no convex corner
  paints wedges of lake on the land. Buckets keep every edge that may cross
  their rays.
- Embankment is read within the ramps' blend reach, and flow where the
  water is under 0.5 m; both are 0 elsewhere.
- Roads and waterways are painted at their placement buffer less
  `road_safety_margin`, the margin that keeps props off the shoulder.
- The paint order is sandy banks (1.8 m, 65%), then water, then roads. Roads
  go last so a bridge reads as road.
- Relief is two-octave value noise keyed to cube-face metres, so leaves and
  bake partitions meet seamlessly.
  - It combines hills (320 m, 12 m tall) with swells (60 m, 2 m). Swells
    flatten toward roads, which keep the hills' long grades.
  - Relief fades to water level (0 m) from 2 to 40 m off a shore, so water
    lies level in its valley.
  - The ground under water stays at 0 m, so the water, drawn on the
    terrain, lies level. Rejected: carving beds (1.6 m over 2 m), which
    drew a river as a trough sunk mid-stream under its banks.
- Vegetation noise, the paint and the relief are VernonDSL kernels too
  (`ground_kernels.py`), each one launch over a partition's leaves: 0.44 s
  for 64 leaves, against 1.5 s in numpy. They round as the numpy did
  (float32 weights, rint half to even), so tiles stayed bit for bit.
  - The kernels have no 64-bit integers, so the SplitMix64 lattice is
    hashed on the host, a table per leaf and noise, and the kernels
    interpolate it.
  - A launch also costs about 5 ns per element of each output, written or
    not: VernonDSL stages compute outputs and copies them twice on one
    thread (commit-after-success). So layer weights travel packed, a cell's
    5 bytes in two u32 words.
- Water bakes its depth and flow into the tile (`TerrainTile::water`,
  `encode_water`). The depth only shades the water. It deepens to 2.5 m over
  4 m from the shore (`water_depth`), so a narrow river's middle darkens and a
  lake has a shallow shelf.
- Rivers bake their flow (`SurfaceFields.flow`).
  The flow runs along the nearest waterway segment, whose OSM direction is
  downstream. Its speed is 0.8 m/s from 1.5 m inside the edge, falling to
  still 0.5 m outside it, so the flow reaches the painted bank. Lakes are
  still.
  - Velocities turn from the partition's local frame into the face's a and
    b axes by the leaf's mean step between neighbouring cell centres, since
    the patch scrolls water along its layer uv.
  - Ancestors box-filter their children's water, and the flood fill over
    missing children copies it as it copies layers.

## Buildings (placement/buildings.py, scene/building_mesh.cpp)

Buildings are grown, not placed as assets. The server sends a small
`BuildingPayload`: the footprint in the building's frame, kind, levels, roof,
front edge and seed. The client's facade grammar builds the mesh from it.
- The grammar is a CGA-style split grammar (Mueller et al., "Procedural
  Modeling of Buildings", SIGGRAPH 2006), without occlusion queries.
  - A wall splits into floors, a floor into bays, and a bay into an opening
    and the wall around it.
  - The ground-floor bays of the front edge take the doors.
- The front edge is the one whose outside lies nearest a road. Tags are
  sparse in OSM, so the kind and the number of levels fall back to the
  footprint's area. Roof and level choices come from the OSM id's seed, so
  every bake and client grows the same building.
- Pitched roofs:
  - A footprint filling 90% of its minimum-area rectangle takes the
    rectangle and its gabled or hipped roof.
  - An orthogonal footprint (edges within 10 degrees of the rectangle's axes)
    splits into up to 6 overlapping maximal rectangles on the grid of its
    vertex coordinates, each with a hipped roof. The roofs interpenetrate
    into cross-hips, as real L and U houses do.
  - Any other footprint gets a flat roof with a parapet.
- Placement:
  - A footprint crossing a partition edge appears in both partitions. It is
    placed whole by the partition that holds its center, rather than clipped
    away by both. Clipping dropped 68 of 152 buildings.
  - Buildings stand on a 1.5 m paved apron.
- Theme stand-ins: houses that themes scatter as `simple_cottage` (see
  `HOUSE_STAND_INS`) become procedural houses in the stand-in's reserved
  square.
  - They are a rectangle, or two in five an L with a back wing.
  - Their seed comes from their position, since no OSM way traces them.
- Softening, all in the grammar (no extra textures or passes):
  - Convex wall corners are rounded to 0.3 m arcs in three strips with
    interpolated normals. The plinth, bands and parapet follow the arcs.
  - Ambient occlusion is baked into the vertex colours. Walls darken to 76%
    at the ground and to 84% under pitched eaves; roofs darken toward their
    eaves. Extra wall-grid rows make the gradient curve.
  - Colours come from coordinated wall, roof and accent schemes, not
    independent picks. Independent saturated roofs and shutters clashed.
- Greenhouse walls are matte film. As glossy glass they mirrored the dark
  ground and read as black boxes.
- Materials are per slot (`building_slot_names`): matte, glass, window,
  plaster, roof, stone, wood. Vertex colour tints a shared grey-ish texture,
  so the colour schemes and baked occlusion still apply.
  - UVs are world-anchored: u = Z × normal (X on horizontal faces),
    v = normal × u, scaled by `building_slot_meters`. Coplanar faces and
    adjacent wings continue one texture with no unwrapping, and v runs up
    walls and roof slopes so tile courses stay level.
  - Textures are generated by `scripts/make_building_textures.py` (periodic
    value noise in numpy, height-derived normal maps), not Blender, so they
    tile exactly and regenerate deterministically. PNG rows are flipped
    because texture v runs down the rows.
- Windows use interior mapping (van Dongen 2008, "Interior Mapping: A new
  technique for rendering realistic buildings"), `render/shader/window.py`.
  - The pane's uv is its cell on the room's front wall plus `2 * variant`;
    the variant (0..63) is hashed from the building seed and pane position,
    and picks furniture, wall colour and curtain/blind style per window.
  - The view ray is scaled into a unit room by `room` (width, height,
    depth) and the nearest wall, floor or ceiling hit is shaded, darkened
    with depth.
  - The result is fed to DefaultLit with low roughness rather than emitted,
    so sky reflection and sun shading apply and the interior needs no
    exposure calibration. Brightness 0.3: at 0.55 panes read as frosted.

### House detail kit (props_kit/house_kit.py)

The grammar grows only what follows the footprint and places a kit of
Blender-made modules for the rest, as shipped games build towns. Grammar
geometry is unique per building and cannot be instanced. A kit module is
modelled once (bevels, louvers, flowers) and drawn as one instanced renderer
per module and tint per tile.
- Grown, because their size follows the footprint: walls, roofs, half-round
  gutters under every eave, and rounded ridge and hip caps. These are swept
  convex profiles (`MeshBuilder::sweep`).
- Placed: window sills (stretched along X to the window), louvered shutters
  (stretched up to the window), flower boxes, door canopies, porches, and
  downpipes. A downpipe is three pieces: a swan-neck head, a straight pipe
  stretched to fit, and a shoe.
  - The grammar emits `BuildingPart`s in the site frame. `PlanetActor`
    caches them with the building's mesh and gathers each tile's parts into
    `MeshInstances` keyed by module and packed sRGB tint.
  - A module's "paint" node takes the building's roof or accent colour as a
    derived material's base colour, as tree leaves take their tint. That
    covers 8 schemes without 8 assets.
  - Wall modules pivot on the wall plane at their bottom centre, front along
    -Y in Blender (+Z in glTF). Pipe pieces pivot on the pipe's axis, 0.1 m
    off the wall. The head's reach (0.4 m) is the eave (0.45) plus the
    gutter offset (0.05) less 0.1, so `eave_overhang` and the head must
    change together.
- Choices come from the seed but from a separate random stream (or position
  hashes), so adding the kit left every building's colours and chimney as
  they were.
  - Houses pick an entrance: canopy 40%, porch 35%, slab awning 25%.
  - 55% of houses have flower boxes, one colour each, on about 60% of
    windows 0.95 m or wider.
  - Downpipes go at opposite ends of the two long sides.
- Entrances stay under the gutter. A door under an eave (any hipped side, or
  a gabled long side) downgrades porch and canopy to an awning, or to bare
  steps when even that would hit the gutter. One-floor hipped houses
  therefore get none. A wall takes one porch, and only with 1.7 m of wall
  beside the door.
- Wing gutters are clipped where they pass under another wing's eave (wing
  rectangle grown by 0.55 m). A downpipe stands only where `onWall` finds
  the footprint outline, so none hangs inside an L's junction.
- Steps are a stair of 0.18 m risers and 0.3 m treads down to the lowest
  ground under the footprint, not one block.

### Lots and street infill (placement/lots.py, dressLot in building_mesh.cpp)

A house's garden is a rectangle in its ring frame that the server plans and
the client dresses (payload version 2 appends the lot's x0, y0, x1, y1, the
street-side and other-side `LotFence` styles, and a 4-bit fenced-sides
mask; an empty lot means none).
- The dressing is grown on the client, not placed as server meshes:
  - The server places only uniformly scaled meshes, but fence runs stretch
    to split each side evenly.
  - The door's bay is the client grammar's, so only the client can lead the
    path to it.
  - The region mesh budgets were already full.
- Dressing modules (`props_kit/lot_kit.py`, `street_kit.py`) are instanced
  like the house kit. Lot parts carry `ground_reach`: `PlanetActor` lifts
  each onto the lowest ground at its pivot and `reach` either way along it,
  so fences step down slopes rather than float.
  - A picket run has a post at every joint, shared at corners; a hedge run
    has none and reaches 0.3 m on through hedge-hedge corners to close them.
  - The gate (or a 1.5 m gap in a hedge) stands where the line from the door
    steps crosses the front fence, if it is more than a gate's width from a
    corner. Stepping stones run from the steps to it.
  - Beds flank the entrance clear of the porch or canopy; shrubs, a mailbox
    by the gate, bins beside the house and a back-garden tree are seeded.
  - A separate random stream, so a lot leaves its house as it was.
- Planning (server), after every traced building is placed so gardens never
  keep one out, and before any scatter so scatter keeps out of gardens:
  - Seeded margins: front 4.5-6.5 m, sides 2.5-4, back 5-8.
  - Cut back from samples blocked by water, the road pavement plus 0.6 m
    (not the scatter's road safety margin, so a front fence lines the
    pavement), the partition edge, buildings (1.2 m gap) and earlier lots
    (shared edge). Each obstacle moves the side that loses least area; ones
    beside the house's extent can only be cut by the side they face and go
    first, so a road strip trims the front rather than a corner sample
    trimming a side. No lot when the front would be under 2.2 m.
  - A side flush against a neighbour's lot is left unfenced; the neighbour's
    fence serves both.
  - Fences: picket all round 40%, hedge all round 25%, picket front with
    hedge sides 35%.
  - The lot is registered as a footprint and painted lawn instead of the
    dirt patch around other buildings.
- Infill walks both sides of residential and living streets (and of
  tertiary, secondary and unclassified roads inside residential landuse),
  facing each house to its street. OSM often leaves landuse around
  residential streets untagged, so a residential street needs no landuse
  polygon, only frontage no other region claims.
  - No infill within 30 m of a building whose footprint box exceeds
    200 m²: cottages between blocks of flats looked lost.
  - An infill house stands only with its lot. Its cap (`max_infill_houses`)
    is outside the region mesh budget, which it would otherwise use up.
  - Themes no longer scatter `simple_cottage`, fences or hedges in
    residential areas; houses and their fences come from lots.

## Roads (placement/road_network.py, road_areas.py, roads.py, procedual_generator/road_areas.cpp, scene/road_mesh.cpp)

Roads are grown, like buildings, but as areas rather than pieces: the
server unions every way's outline into polygons and sends them
triangulated in 32 m chunks; the client lays them on its terrain.
- **Native areas (`procedual_generator/planar_area.h`, Python
  `engine.planar`):** Clipper2 (integer paths at 0.1 mm) does the booleans
  and offsets, CDT the chunk triangulation; shapely was dropped. The
  densest lod13 partition's 64 leaves spent 6.6 s in `roads.leaf` under
  shapely, two thirds of them in GEOS overlays and the Python wrapping
  around them, which only a worker pool could hide. Natively: 2.9 s, most
  of it reading heights. Integer paths come out valid from every
  operation, so the `make_valid` and polygonal-filtering passes are gone.
  - Clipper builds clipped open paths along its sweep, not along their
    lines; `PlanarLines` turns each piece back to run with its source
    segment, since a line's left side is the surface it bounds.
  - Outlines hold vertices a fraction of a millimetre apart; road sites
    weld at 1 mm and drop the slivers that collapse.
  - The areas themselves are built in C++ too (`RoadPlan`); road_areas.py
    only feeds it the network and wraps its layers as `RoadAreas`. The
    network (pairing, lifts, deck carrying) stays in Python, where its
    rules are still moving.
- **Why areas:** the earlier per-piece model (centre lines with mitres, and
  junction outlines fitted to their arms) broke where pieces met: zebras cut
  at piece ends, slivers in junctions, sidewalks that did not join. A union
  has no seams to fit, so junctions, corners and medians are correct by
  construction. Pieces owned per partition can't see their neighbours; areas
  are cut from a network built with the 8 neighbour tiles' highways as
  `context`, so partitions agree at seams.
- Class sets the look (`road_profiles.py`): style, centre marking, sidewalks
  (OSM `sidewalk*` tags override). Width comes from
  `estimate_road_width_meters` (lanes, halved for a oneway way; an explicit
  `width` wins).
- The network (`RoadNetwork`): ways noded at crossings between nodes (OSM
  often omits them), junctions with arms, and dual carriageways (a name on
  opposite oneways within 30 m) paired, their gap filled as a median island.
- Areas: outlines round where ways meet and flat at dead ends, closed by a
  3 m kerb fillet. Small enclosed holes are islands, paved under 4 m wide.
  Sidewalks are a 2 m band round the carriageway on the sides that have them.
- Zebras: one per junction mouth, laid past the mouth inside the
  carriageway. A junction complex (dual x dual) is crossed at its outer
  mouths only: an arm must hold the crossing clear of the next junction's
  zone, and an arm through a paired carriageway's median gap gets none.
- Lines carry kerbs, edges, deck edges, abutments, piers and centre
  markings; the client builds their walls and paint.
- Areas are built from the ways simplified to 2 cm (`_plan`), not their
  2 m grade resampling: 98% of those points turn under 1 degree, and they
  made a partition's carriageway and sidewalks some 285k vertices, its road
  areas 7.4 s and its lines 220k points. Simplified, 3.3 s and half the
  points; surfaces move under a millimetre on average. Heights don't
  suffer: road_sites resamples outlines every 4 m and lines every 2 m
  before reading the grade.
  - Long two-point edges make overlays leave zero-width parts and
    spikes where two boundaries coincide (a span's flat end on its deck
    mask). Decks are opened by 1 cm with mitred joins, which keeps corners,
    and an abutment is a stretch of deck boundary with ground 10 cm outside
    it, probed per segment, not one within 5 cm of ground, which a spike
    along a deck's side turned into one abutment.

### Grade line and bridges

- Heights are absolute: base relief plus a per-point lift. A bridge span
  (`bridge=*`, layer >= 1) is a level deck at max(1.5 m, bank + 0.3 m) with
  a crown of 1.5% of its length (at most 0.5 m). Lifts spread out along the
  network graph at a 6% grade (Dijkstra-like, highest first), so ramps run
  on into the next ways and stop at the ground.
- Lifts are read through `WayField`: linear along each way, blended by
  (1 - d/16)^2 / (d + 0.5)^2 between the nearest way and the ways meeting it
  (sharing a node, directly or through one way between). Road meshes and
  the terrain bank read the same field, which sums over every way in reach
  exactly (the `_blend` kernel); it used to sum only the 32 nearest
  samples' ways. A nearest-way-point lookup was
  dropped: where arms of different lifts meet in a junction on a ramp it
  stepped by up to 0.4 m, and the terrain showed through the road. Ways
  that do not meet are not blended, so a ramp starting beside a street it
  passes over does not pull the street up.
- No land lies below the water's surface (`relief_heights`): the hills'
  hollows are plains 0.3 m above it (a max softened over 1 m, the softening
  fading to nothing at the shore). The hills used to dip 4 m below the river
  40 m from its banks, and bridge ramps ran 100 m on down into the hollow,
  lifting the junctions there by 3 m. A flood plain fading with the water
  distance was tried first; it cannot reach past the water field's 40 m.
- A ground ramp's end where it runs onto an elevated deck draws no edge.
  Each layer once ended in a flat cap square to its own last segment, so
  where the road bends at the joint the two caps left a wedge (up to 1.1 m
  across the sidewalk) that drew an edge and so a retaining railing. Now
  the deck runs on past the joint with round caps and gives up whatever the
  ground layer's pavement already covers near the joint, so the two share
  one boundary. It gives up only the ramp's own pavement: a street passing
  under the deck near the joint once cut the deck back to a railing across
  the road.
- OSM ends a bridge just past the street it passes over, so its ramp starts
  at deck height right beside that street. In one ground layer the two
  pavements merge across the height between them. `_carry_decks` splits the
  ramp at the first point whose pavement keeps 1 m clear of every ground
  street more than 0.6 m (road_mesh.cpp's retaining wall) above or below it,
  and the run before it joins the elevated layer as deck, on piers. It runs
  after the lifts, which the split leaves as they are, and before junctions
  and medians, since it adds ways.
- Two ways of a layer meeting end to end each end their sidewalk square to
  themselves, leaving a wedge unpaved outside a bend; their side masks run on
  past such a node where the next way has that side too. Zero-area slivers
  where sidewalks meet the carriageway are dropped from the surface before
  its edges are traced, or they draw as tiny railing loops.
- Each layer draws only the medians of its own carriageway pairs
  (`RoadNetwork.medians_of`); the elevated layer once drew every median of
  the tile at deck height.
- The terrain raises its ground under the ramps by their lift, and beside
  them by at most 1.5 m (`_EARTH_BANK_M`) falling at 0.5. A taller ramp
  stands on retaining walls (the client makes an edge stone and railed when
  the ground 1 m outside lies 0.6 / 1.0 m below) so its bank does not bury
  the lots along it.
- **Elevated layer:** a span crossing a lower-layer road between nodes is
  kept only when it also crosses water; its deck then clears that road's
  whole width (its reach / sin of the crossing angle) by 4.5 m plus a 0.5 m
  slab, and falls from there at the grade. Such ways form a second
  `RoadAreas` layer drawn over the ground layer: the union of one layer
  would merge the deck into the street below. Each layer takes its heights
  from its own ways only, so the street under keeps lift 0. Vertices weld
  within a layer only. The deck meets the ground layer at abutments where
  it touches the outlines of the ways it runs on from; piers keep 1 m clear
  of the lower roads. Only the ground layer paints pavement and banks the
  terrain.
- Flyovers over dry roads only (and viaducts, motorway and trunk bridges)
  are not drawn yet; the same clearance solver will lift them.
- Elevation is decided per tile from its own water field, so a bridge whose
  water lies only in a neighbour tile might be judged differently there.

### Chunks

- Chunks are 32 m squares on a grid anchored at multiples of 32 m, owned by
  the partition the surfaces are clipped to; vertices travel on the tangent
  plane at the chunk's anchor (gnomonic projection, inverted exactly by the
  client), so partitions meet to the centimetre.
- The anchor is a point on the chunk's road inside the partition, not the
  square's centre, so the site lands in a leaf the partition bakes.
- Trails (paths, tracks, unpaved ways) get no mesh and are painted as dirt.
