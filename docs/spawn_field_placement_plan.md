# Spawn Field Placement Plan

## Goal

Add a unified `SpawnField` placement primitive for client-expanded region spawns:
vegetation, monsters, NPCs, and items.

## Design

The current placement pipeline emits concrete `PlacedMesh` objects for scenery
and `TileData` for terrain weights. That is a poor fit for huge grass coverage
and future gameplay spawns, because those are better represented as rules that
the client expands locally.

Keep `PlacedMesh` for sparse concrete objects:

- buildings;
- benches, lamps, signs, fences;
- rocks, trees, cottages, ruins, portals, crystals when they are intentionally
  placed as individual scene props.

Add `SpawnField` for region-local spawn rules:

- `vegetation`: grass, flowers, reeds, small dense plants;
- `monster`: local-world monsters;
- `npc`: vendors, quest NPCs, ambient characters;
- `item`: herbs, mushrooms, crystals, lootable world items.

`SpawnField` is metadata, not an instance. The client expands it using the
field seed, category, spawn weights, density, semantic blockers, and local
save-state overrides.

## Data Model

```python
@dataclass
class SpawnTypeWeight:
    label: str
    weight: float
    scale_range: tuple[float, float] | None = None
    level_range: tuple[int, int] | None = None
    stat_profile: str | None = None
    drop_table: str | None = None


@dataclass
class SpawnField:
    field_id: str
    category: str  # "vegetation", "monster", "npc", or "item"
    region_kind: str
    center: np.ndarray
    radius: float
    seed: int
    spawn_types: list[SpawnTypeWeight]
    density: float
    max_count: int | None = None
    allowed_semantics: tuple[str, ...] = ()
    blocked_semantics: tuple[str, ...] = ()
    min_spacing: float = 0.0
    collision_policy: str = "none"  # "none", "soft", or "blocking"
```

`lod_policy` is intentionally absent. LOD is a client renderer concern.

## Placement Output

Extend `PlacementResult`:

```python
@dataclass
class PlacementResult:
    meshes: list[PlacedMesh]
    tile_data: list[TileData] = field(default_factory=list)
    spawn_fields: list[SpawnField] = field(default_factory=list)
```

Generate spawn fields from the same fine-grained rules that create attractive
mesh composition:

- region rules emit fields around themed anchor clusters;
- boundary rules emit fields along residential edges, water banks, and road
  shoulders;
- transition helpers emit fields in open gaps between nearby semantic regions.

Existing mesh placement stays compatible because `meshes` remains the first
required field.

## Implementation Tasks

1. Add `SpawnCategory`, `CollisionPolicy`, `SpawnTypeWeight`, and `SpawnField`
   to `frontend/python/engine/location/placement/models.py`.
2. Add focused tests proving `scatter_region(...)` returns vegetation
   `SpawnField` entries for plantable regions while preserving existing mesh
   output.
3. Add combined `place(...)` entry points in region and boundary rules, keeping
   `place_meshes(...)` and `place_spawn_fields(...)` as compatibility wrappers.
4. Let `GenericRegionRule` own open-gap placement orchestration while reusing
   transition helpers for segment lookup and candidate generation.
5. Make `scatter_region(...)` collect meshes and spawn fields from one rule call
   per placement path.
6. Run the focused placement tests.
