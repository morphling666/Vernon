# Multi-Object Placement Plan

## Goal

Improve procedural scene quality by replacing simple random placement with a
theme-aware composition pass. The placement system should create readable,
intentional scenes from GIS polygons, inferred terrain, and asset pools while
leaving enough empty space for gameplay, camera readability, and future data
updates.

The core rule is:

```text
Place a meaningful focal object first, then decorate around it in a themed
cluster.
```

## Problem

Simple random placement creates several visible problems:

- Objects are evenly scattered instead of grouped.
- Everything has similar visual importance, so there is no focal point.
- Repeated assets appear at the same scale and spacing.
- Open areas become noisy when filled too densely.
- GIS polygon gaps, such as unlabeled space between a park and a road, fall back
  to generic dirt and look like missing data.

The generator should treat these as composition and semantics problems, not just
sampling problems.

## Scene Composition Layer

Run a lightweight composition pass after terrain semantics and object candidates
are known.

Use this hierarchy:

1. Pick a biome or theme for the cell, such as `park`, `lake_edge`, `urban`,
   `ruin`, or `magic`.
2. Pick `1-3` focal anchors. Examples: large tree, shrine, house, creature
   nest, bridge, campfire, statue, crystal, or special flower patch.
3. Around each anchor, expand one cluster recipe.
4. Add edge decorations along semantic boundaries, paths, roads, waterlines, and
   building edges.
5. Add small ground details only until the density budget is reached.
6. Preserve negative space for readability, movement, and future observations.

Initial density target:

- `60%` empty or navigable ground.
- `30%` small decoration such as grass, flowers, pebbles, reeds, signs, and
  lamps.
- `10%` focal or gameplay objects.

The exact percentages are tuning knobs. The important rule is that empty space
is deliberate; reserve it before small props consume the whole cell.

## Cluster Recipes

A cluster recipe is the data-driven unit of placement. It describes the anchor,
support assets, detail assets, radius ranges, counts, spacing, and orientation
rules.

Example:

```text
ParkBigTreeCluster
anchor:
  asset_pool: [tree_large_a, tree_large_b]
  count: 1
  scale: 1.1-1.35
support:
  asset_pool: [rock_small, rock_medium, tree_small]
  count: 3 or 5
  radius: 1.5-5.0m
detail:
  asset_pool: [grass_patch, flower_red, flower_yellow]
  count: 7-15
  radius: 2.0-7.0m
gameplay:
  asset_pool: [creature_nest]
  count: 0-1
  radius: 1.5-3.5m
```

Prefer odd counts such as `3`, `5`, and `7`, plus varied asset scale and
rotation. This avoids mechanical repetition without needing a complex art
system.

## Candidate Scoring

Do not place objects by direct random scatter. Generate candidate positions,
score them, then keep the best valid candidates.

Useful score terms:

- Positive: near a compatible focal anchor.
- Positive: near an interesting edge, such as road, water, building, slope, or
  park boundary.
- Positive: compatible with the current theme.
- Negative: too close to an existing object.
- Negative: blocks road, path, or navigation space.
- Negative: exceeds the local density budget.
- Reject: intersects a reserved gameplay area or violates asset-specific
  placement rules.

Use Poisson disk sampling or a simple minimum-distance grid to keep props from
overlapping while avoiding a visible grid pattern. The candidate scorer can still
choose asymmetric, natural-looking layouts.

## GIS Polygon Transition Regions

GIS polygons often label only strong semantic regions. If a `park` polygon and a
`road` polygon do not touch exactly, the unlabeled gap should not become plain
dirt by default. Treat these gaps as transition regions inferred from nearby
polygon boundaries.

Recommended policy:

1. Rasterize semantic polygons into the placement grid.
2. For unlabeled cells, compute the nearest labeled regions within a small
   search radius.
3. If the nearest labels form a known pair, assign a transition type instead of
   the generic dirt fallback.
4. Give transition cells low confidence so later real observations or better GIS
   data can overwrite them.
5. Use the transition type to select terrain material blending and edge
   decoration recipes.

Examples:

```text
park + road      -> verge / sidewalk / grass-dirt shoulder
road + building  -> sidewalk / curb / planter strip
park + water     -> reeds / stones / muddy bank
urban + park     -> fence / path edge / flower bed
field + road     -> gravel shoulder / weeds / ditch
```

For the `park + road` case, a good default is:

- Blend ground from grass near the park to compact dirt, gravel, curb, or
  sidewalk near the road.
- Place a sparse edge band instead of filling the whole gap: grass tufts,
  flowers, small rocks, low fence pieces, lamps, signs, or benches depending on
  the theme.
- Keep road and path clearances empty.
- Orient directional assets toward meaning. Benches face the road or view,
  signs face approaching traffic/player direction, and lamps follow the road
  edge.

This makes unlabeled space look like a designed boundary instead of a
missing-data hole.

## Transition Band Algorithm

Use boundary distance fields for stable transition placement:

1. Build a distance field for each important semantic label, or at minimum for
   `road`, `water`, `building`, `park`, and `urban`.
2. For each unlabeled cell, find the two nearest semantic labels and their
   distances.
3. If both distances are below the transition radius, assign a transition pair
   such as `park_road`.
4. Compute a normalized blend value:

   ```text
   t = distance_to_park / (distance_to_park + distance_to_road)
   ```

5. Use `t` for terrain material blending and for selecting decoration bands.
   Example for `park_road`:
   - `t` near `0`: grass, flowers, tree roots.
   - `t` near `0.5`: sparse grass, dirt, rocks, low fence.
   - `t` near `1`: curb, gravel, sidewalk, lamps, signs.
6. Reserve a clearance strip next to roads and paths before placing props.

If no known transition pair is found, use nearby-region extrapolation before
falling back to dirt. Generic dirt should be the last fallback, not the default
for every unlabeled polygon gap.

## Asset Direction

Start with a small, consistent low-poly asset set. Consistency matters more than
quantity for early scene quality.

Recommended first set:

- `3` tree variants.
- `3` rock variants.
- `3` flower variants.
- `2` grass patch variants.
- `2` lamp/sign variants.
- `1` bench.
- `1` simple house or ruin.
- `1` nest.
- `1` crystal or portal.

Avoid mixing unrelated art styles in the same theme.

## Verification Targets

1. Add a transition-region unit test with two simple polygons, `park` and
   `road`, separated by an unlabeled gap. Confirm the gap resolves to a
   `park_road` transition instead of generic dirt, keeps low confidence, and
   reserves road clearance before placing props.
2. Add a cluster recipe test that places one focal anchor and verifies support
   and detail props obey radius, spacing, density, and theme constraints.
3. Add a candidate scoring test where invalid candidates are rejected for
   collisions, road/path blocking, or density budget overflow.
