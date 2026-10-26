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

## App placement policies

- App policies (robot monster spawn fields) live on the `PlacementConfig`
  passed to `scatter_region` (`add_region_policy` / `add_boundary_policy`),
  not in a module-level registry. The old global decorator registry leaked
  them into every later scatter in the process, so engine results depended on
  which app code had run (it broke engine tests run after robot tests). They
  are code, not YAML: `PlacementConfig.load` rejects them as globals.
- The robot builds one config (`game_runtime.placement_config()`) and passes
  it to every bake's `PlanetSink`.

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
- Small placement queries (<= 16 points, one per mesh candidate) gather
  nearby regions from the spatial index and test them in one batched pass
  (`RegionMap._blocked_by`); ring parity uses `bitwise_xor.reduceat` over
  concatenated edges. Region bounds were only a prefilter for these exact
  tests, so results are unchanged; per-region NumPy calls (~340k on a dense
  tile) were the cost.
