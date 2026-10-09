# General Placement Dispatch Implementation

This document describes the current OSM-driven placement implementation. It is
no longer a proposed plan: the rule registries, dense layer weights, footprint
collision checks, and Python-to-C++ tile data API are now implemented.

## Current Goal

The placement system turns GIS features into:

- visible meshes such as buildings, trees, fences, benches, rocks, lamps, reeds,
  cottages, ruins, crystals, and other scene props;
- dense terrain layer weights for each lod16 terrain tile;
- optional future tile height data through the same `TileData` path.

The guiding design is still rule dispatch, but the output is now centered on
`PlacementResult(meshes=..., tile_data=...)` instead of polygon fallback data.

## Main Modules

- `frontend/python/engine/location/placement/region_map.py`
  normalizes raw OSM/GIS features into `SemanticRegion` entries and fast blocker
  structures.
- `frontend/python/engine/location/placement/scatter.py`
  orchestrates mesh placement.
- `frontend/python/engine/location/placement/layer_weights.py`
  builds dense terrain `TileData` weights.
- `frontend/python/engine/location/placement/footprint.py`
  owns mesh safe footprints and spatial collision checks.
- `frontend/python/engine/location/rules/region_rule.py`
  handles inside-region placement and region layer-weight contribution.
- `frontend/python/engine/location/rules/boundry_rule.py`
  handles region boundary decoration and boundary layer-weight contribution.
- `frontend/python/engine/location/rules/transition_rule.py`
  handles transition areas and generic open-gap mesh placement.
- `frontend/python/engine/scene/planet.py`
  sends meshes and `TileData` to the native `PyPlanet` wrapper.

## Data Flow

```mermaid
flowchart TD
    gisFeatures["GIS Features"] --> regionMap["RegionMap"]
    regionMap --> scatterRegion["scatter_region"]
    scatterRegion --> regionRules["Region Rules"]
    scatterRegion --> genericRule["Generic Open Region Rule"]
    scatterRegion --> boundaryRules["Boundary Rules"]
    regionRules --> meshes["PlacedMesh List"]
    genericRule --> meshes
    boundaryRules --> meshes
    gisFeatures --> buildTileData["build_tile_data"]
    meshes --> buildTileData
    buildTileData --> tileData["TileData Weights and Optional Height"]
    meshes --> planet["Planet.place_osm_region"]
    tileData --> planet
    planet --> pyPlanet["PyPlanet.assignTileData and addMesh"]
```

## Semantic Region Model

`RegionMap` builds a local ENU view around the current anchor. It stores:

- `semantic_regions`: normalized `SemanticRegion` values for road, water,
  building, residential, park, forest, commercial, farmland, grass, and other
  supported semantics.
- `plantable`: landuse polygons that can receive vegetation or themed clusters.
- `building_rings` and `water_rings`: polygon blockers.
- `road_a`, `road_b`, `road_buffer`: buffered road line segments.
- `water_a`, `water_b`, `water_buffer`: buffered waterway line segments.
- ring bounding boxes for faster exclusion tests.

`RegionMap.excluded(points, margin)` rejects candidate mesh positions that fall
inside buildings, water, roads, or waterways.

## Mesh Placement Flow

`scatter_region(...)` is the main mesh placement entry point.

Placement order:

1. Building meshes are placed first so their footprints reserve space.
2. `GenericRegionRule` may fill wide non-feature gaps when residential regions
   are near roads or water.
3. Region rules place inside semantic regions.
4. Boundary rules decorate edges after core region meshes are placed.

All mesh placement goes through `PlacementContext` and `try_place_mesh(...)`.
The context tracks:

- current `RegionMap`;
- placement config;
- per-species counts;
- accepted footprints;
- a spatial hash for fast collision checks;
- optional tile-local clip bounds, so one coarse OSM bake does not scatter into
  neighboring tiles.

## Region Rules

Implemented region responsibilities:

- Road and water are blockers.
- Building regions create building meshes when rendering is enabled.
- Themed semantic regions create scenic clusters:
  - park/tree clusters;
  - cottage corners;
  - urban rest spots;
  - stone markers;
  - magic glades;
  - ruin corners.
- CSV-authored vegetation still works as a compatibility path when custom
  vegetation config is provided.
- `GenericRegionRule` fills open non-GIS gaps with transition-like clusters.

Region rules also contribute dense layer weights through
`apply_layer_weights(...)`.

## Boundary Rules

Implemented boundary behavior:

- Residential boundaries place low fence and hedge segments aligned to polygon
  boundary yaw.
- Water boundaries place reeds, rocks, grass patches, and bank details.
- Road boundaries place lamps, direction signs, and benches along road lines.

Boundary rules also apply local terrain blends:

- residential edges blend toward dirt/pavement/grass;
- water banks blend toward dirt/grass/sand;
- road shoulders blend toward pavement/dirt/grass.

## Transition Rules

The current explicit transition rule is `ParkRoadTransitionRule`.

It contributes:

- legacy raster classification for park-road shoulder cells;
- dense layer-weight blending near both plantable boundaries and road edges.

Open-gap mesh placement is handled by `place_open_gap_meshes(...)`, used by
`GenericRegionRule`. It samples unlabeled space around nearby semantic regions
and places benches, trees, rocks, flowers, ruins, crystals, cottages, and other
details while respecting blockers and footprints.

## Dense Terrain Layer Weights

`build_tile_data(...)` creates dense per-tile terrain weights. It returns a list
of `TileData` objects:

```python
@dataclass
class TileData:
    fid: int
    lod: int
    u_idx: int
    v_idx: int
    weights: np.ndarray
    height: np.ndarray | None = None
```

Current weights use five terrain channels matching C++ `TerrainLayerKind`:

- Dirt
- Pavement
- Grass
- Sand
- Water

Layer assignment order:

1. Start every sampled cell from `_context_base_weights(region)`.
2. Apply deterministic noise variation to dirt/grass.
3. Let region rules blend weights inside semantic regions.
4. Apply direct GIS road/water masks on the soft sample grid.
5. Let boundary rules blend local edge terrain.
6. Let transition rules blend transition areas.
7. Let nearby meshes influence terrain:
   - buildings, benches, lamps, signs: pavement/dirt;
   - trees: grass;
   - rocks, crystals, ruins: dirt/grass.
8. Restore hard road/water masks after mesh influence.
9. Normalize each cell to `uint8` weights summing to 255.

Soft layer weights are sampled at `32x32`, upsampled to the final `256x256`
tile matrix, then hard road/water masks are restored at `128x128` to avoid
visibly jagged GIS water while keeping bake time low.

## TileData Native API

The old polygon layer fallback and `addLayerPolygon` Python binding were
removed. The native wrapper now receives tile terrain data through:

```cpp
PyPlanet::assignTileData(fid, lod, u_idx, v_idx, weights, height)
```

The current OSM path passes weights and an empty height matrix. The API already
accepts optional height data so DEM support can later assign both terrain layer
weights and height through the same tile-centered path.

## Current Limitations

### Non-GIS Open Space

Non-GIS cells currently receive a broad context-aware base blend, then local
boundary, transition, and mesh influence. They do not yet have strong per-cell
semantic ownership.

This means open areas near residential and park regions can still look similar,
because both are grass-dominant unless boundary or mesh effects are nearby.

The next likely improvement is a non-GIS semantic field:

- classify open cells by nearest semantic regions;
- distinguish residential courtyards, park-adjacent open grass, road verges,
  water banks, and generic meadow/open terrain;
- apply stronger per-cell weights before mesh influence and hard masks.

### Transition Coverage

Only park-road is registered as an explicit transition layer rule. Generic open
gap meshes exist, but more transition pairs should be added for:

- road-residential;
- water-residential;
- park-residential;
- commercial-road;
- water-park.

### Legacy Raster Helpers

`rasterize_region_layers(...)` and related tests still exist for classification
coverage and compatibility, but production OSM terrain assignment now uses
dense `TileData` weights instead of polygon fallback.

## Testing

The current placement tests cover:

- semantic tag classification;
- mesh density and variety;
- generic open region filling;
- boundary yaw alignment;
- footprint overlap rejection;
- hard water/road layer masks;
- dense tile water mask resolution;
- dense non-GIS base blend behavior;
- rule registry loading.

Native wrapper changes are verified by building `libvcore` and checking that
`PyPlanet.assignTileData` is exposed while removed APIs are absent.
