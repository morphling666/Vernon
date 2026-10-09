# Placement Policy Architecture Implementation Plan

## Goal

Refactor placement so `RegionRule`, `BoundaryRule`, and `TransitionRule` choose
ordered placement policies, while reusable policy classes implement the actual
placement algorithms.

The intended split is:

```text
Rule = semantic dispatcher and art-direction sequence
Policy = reusable placement algorithm
Context = accumulated state, constraints, and outputs
Contribution = meshes, spawn fields, and optional terrain influence
```

This makes anchor clusters, spawn fields, boundary bands, clearings, landmarks,
and future algorithms interchangeable without rewriting each rule.

## Current Problem

The current rule classes mix several responsibilities:

- semantic selection: forest, meadow, water bank, road shoulder;
- art direction: which themes appear and in what order;
- placement algorithm: cluster anchors, open-gap samples, boundary samples;
- output construction: `PlacedMesh` and `SpawnField`.

This works, but adding a new style such as clearings, density rhythm, rare
landmarks, or different tree distribution will keep increasing rule complexity.

## Target Architecture

### Core Types

Create a focused policy module:

```text
frontend/python/engine/location/placement/policies.py
```

Initial types:

```python
@dataclass
class PlacementContribution:
    meshes: list[PlacedMesh] = field(default_factory=list)
    spawn_fields: list[SpawnField] = field(default_factory=list)
    layer_edits: list[LayerEdit] = field(default_factory=list)


@dataclass
class PlacementPolicyContext:
    placement: PlacementContext
    semantic: SemanticRegion
    budget: int | None = None
    meshes: list[PlacedMesh] = field(default_factory=list)
    spawn_fields: list[SpawnField] = field(default_factory=list)
    reserved_zones: list[MeshFootprint] = field(default_factory=list)


class PlacementPolicy:
    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        return PlacementContribution()
```

`PlacementPolicyContext` wraps the existing `PlacementContext` instead of
replacing it. Existing footprint collision and blocker checks remain unchanged.

### Layer Weight Compatibility

This refactor must preserve the current terrain layer-weight behavior. The goal
is not to replace the working layer-weight pipeline in one step.

Current responsibilities that must keep working:

- `RegionRule.apply_layer_weights(...)` blends semantic region terrain;
- `BoundaryRule.apply_layer_weights(...)` blends water banks, road shoulders,
  and residential edges;
- `TransitionRule.apply_layer_weights(...)` handles transition areas such as
  park-road;
- `build_tile_data(...)` still combines GIS masks, rule weights, transition
  weights, and mesh influence into dense `TileData`.

Policy extraction should initially focus on mesh and spawn-field generation.
Layer weight behavior should remain in existing rule methods until a dedicated
terrain policy migration is planned and tested.

Long-term, policies may contribute terrain influence through `layer_edits`, but
that should be introduced conservatively:

```python
@dataclass
class LayerEdit:
    # Placeholder design: exact shape should follow current LayerWeightGrid
    # usage when terrain policies are implemented.
    target_weights: np.ndarray
    strength: float
```

Migration rule:

```text
Do not move layer-weight logic into policies unless the existing dense TileData
tests continue to pass without changing expected behavior.
```

### Rule API

Rules should expose ordered policies:

```python
class RegionRule:
    def policies(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        budget: int | None = None,
    ) -> list[PlacementPolicy]:
        return []

    def place(...):
        policy_ctx = PlacementPolicyContext(ctx, region, budget)
        for policy in self.policies(ctx, region, budget):
            contribution = policy.apply(policy_ctx)
            policy_ctx.meshes.extend(contribution.meshes)
            policy_ctx.spawn_fields.extend(contribution.spawn_fields)
        return policy_ctx.meshes, policy_ctx.spawn_fields
```

`BoundaryRule` should use the same pattern. `TransitionRule` can remain focused
on layer classification and terrain blending for now; generic open-gap placement
can be represented as a policy used by `GenericRegionRule`.

### Policy Configuration

The same policy class may produce very different contributions depending on the
semantic rule that creates it. This should be handled by **parameterized policy
instances**, not by putting large semantic dispatch tables inside the policy.

```text
Policy class = reusable algorithm
Policy instance = semantic-specific configured behavior
Rule.policies() = creates the right policy instances for that semantic
```

Example:

```python
class ForestRegionRule(RegionRule):
    def policies(self, ctx, region, budget=None):
        return [
            SpawnFieldPolicy(
                theme=SpawnFieldTheme(
                    theme_id="forest_tree_field",
                    output="static",
                    category="vegetation",
                    density=0.8,
                    min_spacing=5.0,
                    collision_policy="blocking",
                    spawn_types=("tree_large_pine_b", "tree_large_round_a"),
                ),
            ),
            AnchorClusterPolicy(
                themes=(
                    AnchorClusterTheme(
                        theme_id="park_tree_cluster",
                        output="static",
                        focal_labels=("tree_large_round_a",),
                        support_labels=("tree_small_sapling_c", "grass_patch_a"),
                        signature_labels=("rock_stack_c",),
                        anchor_radius_range=(14.0, 32.0),
                        support_radius_range=(4.0, 11.0),
                    ),
                    AnchorClusterTheme(
                        theme_id="ruin_corner",
                        output="static",
                        focal_labels=("friendly_ruin_arch",),
                        support_labels=("rock_small_a", "flower_blue_single"),
                        signature_labels=("rock_stack_c",),
                        anchor_radius_range=(14.0, 32.0),
                        support_radius_range=(4.0, 11.0),
                    ),
                ),
            ),
        ]


class ResidentialRegionRule(RegionRule):
    def policies(self, ctx, region, budget=None):
        return [
            SpawnFieldPolicy(
                theme=SpawnFieldTheme(
                    theme_id="garden_field",
                    output="static",
                    category="vegetation",
                    density=0.25,
                    min_spacing=0.8,
                    collision_policy="none",
                    spawn_types=("grass_patch_b", "flower_yellow_single"),
                ),
            ),
            AnchorClusterPolicy(
                themes=(
                    AnchorClusterTheme(
                        theme_id="cottage_corner",
                        output="static",
                        focal_labels=("simple_cottage",),
                        support_labels=("hedge_segment", "flower_red_single"),
                        signature_labels=("wooden_bench",),
                        anchor_radius_range=(10.0, 18.0),
                        support_radius_range=(4.0, 11.0),
                    ),
                    AnchorClusterTheme(
                        theme_id="urban_rest_spot",
                        output="static",
                        focal_labels=("wooden_bench", "lamp_round_top"),
                        support_labels=("flower_yellow_single", "grass_patch_b"),
                        signature_labels=("wooden_direction_sign",),
                        anchor_radius_range=(10.0, 18.0),
                        support_radius_range=(4.0, 11.0),
                    ),
                ),
            ),
        ]
```

The policy may still read geometry and constraints from `PlacementPolicyContext`
such as `semantic.ring`, `semantic.biome`, blockers, existing meshes, and
reserved zones. But it should avoid becoming another semantic dispatcher:

```text
Good:
  ForestRule configures SpawnFieldPolicy(density=0.8)
  ResidentialRule configures SpawnFieldPolicy(density=0.25)

Avoid:
  SpawnFieldPolicy internally checks if semantic.kind == forest/residential
  and changes all behavior there.
```

## Policy Set

### 1. AnchorClusterPolicy

Purpose:

- place composed focal clusters such as groves, cottages, ruins, magic glades;
- produce pretty `PlacedMesh` hero props;
- optionally produce anchor-local vegetation `SpawnField`s.

Moved from:

```text
frontend/python/engine/location/rules/region_rule.py
```

Inputs:

- one or more `AnchorClusterTheme` values;
- anchor radius formula;
- seed salt;
- semantic geometry from `PlacementPolicyContext`.

Theme/config shape:

```python
@dataclass(frozen=True)
class AnchorClusterTheme:
    theme_id: str
    output: str  # "static" or "dynamic"
    focal_labels: tuple[str, ...]
    support_labels: tuple[str, ...]
    signature_labels: tuple[str, ...]
    companion_labels: tuple[str, ...] = ()
    anchor_radius_range: tuple[float, float] = (8.0, 32.0)
    support_radius_range: tuple[float, float] = (4.0, 11.0)
```

Outputs:

- static themes produce `PlacedMesh` focal/support meshes;
- dynamic themes produce client-facing placement field metadata around anchors.

### 2. SpawnFieldPolicy

Purpose:

- create broad field-based placement or runtime spawn metadata;
- support vegetation, monster, NPC, and item categories;
- carry density, spacing, weights, and future density profile metadata.

For current implementation:

- static vegetation themes for forests, meadows, gardens, water banks;
- later dynamic themes for monsters, NPCs, and items.

Theme/config shape:

```python
@dataclass(frozen=True)
class SpawnFieldTheme:
    theme_id: str
    output: str  # "static" or "dynamic"
    category: str  # "vegetation", "monster", "npc", or "item"
    spawn_types: tuple[str, ...]
    density: float
    min_spacing: float
    collision_policy: str
    density_profile: str = "uniform"
    max_count: int | None = None
```

Static `SpawnFieldTheme`s are expanded by placement/rendering into meshes or
static render detail. Dynamic `SpawnFieldTheme`s are emitted as client-facing
runtime metadata for local gameplay generation.

Do not force `AnchorClusterPolicy` and `SpawnFieldPolicy` to share one generic
theme class. They have different art-direction data:

```text
AnchorClusterTheme:
  focal/support/signature/companion composition

SpawnFieldTheme:
  density/spacing/collision/profile spawn recipe
```

### 3. BoundaryBandPolicy

Purpose:

- place edge-dependent meshes and fields;
- handle water banks, road shoulders, residential edges.

Moved from:

```text
frontend/python/engine/location/rules/boundry_rule.py
```

Outputs:

- edge meshes such as fence, hedge, lamp, bench, reeds, rocks;
- edge spawn fields such as `water_bank`, `road_shoulder`,
  `residential_edge`.

### 4. OpenGapPolicy

Purpose:

- fill open unlabeled gaps between semantic regions;
- use transition helper geometry, but own placement output as a policy.

Moved from:

```text
GenericRegionRule._place_open_gap(...)
frontend/python/engine/location/rules/transition_rule.py helper calls
```

Outputs:

- open-gap scenic meshes;
- open-gap vegetation spawn fields.

### 5. ClearingPolicy

Purpose:

- reserve negative space;
- keep focal props readable;
- avoid overfilling forests/meadows.

Initial implementation can be metadata-only:

```python
reserved_zones.append(mesh_footprint_like_area)
```

Other policies should check `reserved_zones` before adding dense meshes or
fields. This does not create fake roads or fake walkable paths.

### 6. LandmarkPolicy

Purpose:

- place rare hero objects such as giant tree, statue, portal, cave entrance,
  special rock.

This can initially be a thin specialization of `AnchorClusterPolicy`, but should
be separate once rarity and uniqueness rules matter.

## Rule Examples

### Forest / Wood Region

Policy sequence:

```python
return [
    ClearingPolicy(...),
    SpawnFieldPolicy(category="vegetation", region_kind="forest_tree_field"),
    AnchorClusterPolicy(themes=("park_tree_cluster", "stone_marker", "ruin_corner")),
    LandmarkPolicy(... rare giant tree ...),
]
```

### Meadow / Grass Region

Policy sequence:

```python
return [
    ClearingPolicy(...),
    SpawnFieldPolicy(category="vegetation", region_kind="meadow_grass_field"),
    SpawnFieldPolicy(category="vegetation", region_kind="flower_patch_field"),
    AnchorClusterPolicy(themes=("stone_marker", "magic_glade")),
]
```

### Water Boundary

Policy sequence:

```python
return [
    BoundaryBandPolicy(region_kind="water_bank"),
    SpawnFieldPolicy(category="vegetation", region_kind="reed_bank_field"),
]
```

### Generic Open Gap

Policy sequence:

```python
return [
    OpenGapPolicy(pairs=("water_residential", "road_residential")),
]
```

## Implementation Tasks

### Task 1: Add Policy Core Types

Files:

- Create: `frontend/python/engine/location/placement/policies.py`
- Modify: `frontend/python/engine/location/placement/__init__.py`

Steps:

- [ ] Add `PlacementContribution`.
- [ ] Add `PlacementPolicyContext`.
- [ ] Add `PlacementPolicy`.
- [ ] Export these from `placement/__init__.py`.
- [ ] Add a focused unit test proving a dummy policy contribution is collected
      through a rule `place(...)` call.

### Task 2: Refactor RegionRule Base

Files:

- Modify: `frontend/python/engine/location/rules/region_rule.py`
- Test: `frontend/python/engine/location/tests/test_placement.py`

Steps:

- [ ] Add `RegionRule.policies(...)`.
- [ ] Make `RegionRule.place(...)` execute policies in order.
- [ ] Keep `_place_meshes(...)` and `_place_spawn_fields(...)` only as a
      temporary adapter if needed during migration.
- [ ] Add a test proving policy order is preserved.

### Task 3: Extract AnchorClusterPolicy

Files:

- Modify: `frontend/python/engine/location/rules/region_rule.py`
- Modify: `frontend/python/engine/location/placement/policies.py`
- Test: `frontend/python/engine/location/tests/test_placement.py`

Steps:

- [ ] Move anchor planning and theme mesh placement into `AnchorClusterPolicy`.
- [ ] Move anchor-local vegetation spawn fields into the same policy.
- [ ] Make `ThemedRegionRule.policies(...)` return `AnchorClusterPolicy`.
- [ ] Keep `RegionRule.apply_layer_weights(...)` unchanged in this task.
- [ ] Verify existing themed placement tests still pass.

### Task 4: Extract OpenGapPolicy

Files:

- Modify: `frontend/python/engine/location/rules/region_rule.py`
- Modify: `frontend/python/engine/location/rules/transition_rule.py`
- Modify: `frontend/python/engine/location/placement/policies.py`
- Test: `frontend/python/engine/location/tests/test_placement.py`

Steps:

- [ ] Move `_OpenGapSpec` and open-gap orchestration into `OpenGapPolicy`.
- [ ] Keep transition helpers for segment lookup and gap candidate geometry.
- [ ] Make `GenericRegionRule.policies(...)` return `OpenGapPolicy`.
- [ ] Do not change `TransitionRule.apply_layer_weights(...)` in this task.
- [ ] Verify generic open-gap mesh and footprint tests still pass.

### Task 5: Extract BoundaryBandPolicy

Files:

- Modify: `frontend/python/engine/location/rules/boundry_rule.py`
- Modify: `frontend/python/engine/location/placement/policies.py`
- Test: `frontend/python/engine/location/tests/test_placement.py`

Steps:

- [ ] Move boundary sample mesh/field creation into `BoundaryBandPolicy`.
- [ ] Make residential, water, and road boundary rules return ordered policies.
- [ ] Keep terrain layer blending in boundary rules until layer policies are
      introduced.
- [ ] Verify boundary yaw and bank spawn field tests still pass.

### Task 6: Add Static/Dynamic Theme Output

Files:

- Modify: `frontend/python/engine/location/placement/models.py`
- Test: `frontend/python/engine/location/tests/test_placement.py`

Steps:

- [ ] Add `AnchorClusterTheme.output`.
- [ ] Add `SpawnFieldTheme.output`.
- [ ] Use `output="static"` for current vegetation/prop themes.
- [ ] Reserve `output="dynamic"` for future monster/NPC/item runtime fields.
- [ ] Do not merge anchor-cluster theme config and spawn-field theme config.
- [ ] Add tests proving static themes keep current mesh/spawn-field behavior.

### Task 7: Preserve Layer-Weight Behavior

Files:

- Test: `frontend/python/engine/location/tests/test_placement.py`
- Existing implementation:
  - `frontend/python/engine/location/placement/layer_weights.py`
  - `frontend/python/engine/location/rules/region_rule.py`
  - `frontend/python/engine/location/rules/boundry_rule.py`
  - `frontend/python/engine/location/rules/transition_rule.py`

Steps:

- [ ] Run all dense `TileData` and layer-weight placement tests before and after
      policy extraction.
- [ ] Confirm region, boundary, transition, and mesh-influence layer behavior is
      unchanged.
- [ ] Leave layer-weight logic in existing `apply_layer_weights(...)` methods
      until a dedicated terrain-policy migration is designed.
- [ ] Only introduce `LayerEdit`-based terrain policies after preserving current
      expected outputs.

### Task 8: Update Documentation

Files:

- Modify: `doc/spawn_field_placement_plan.md`
- Optional: create `doc/placement_policy_architecture.md`

Steps:

- [ ] Document rule/policy/context/contribution responsibilities.
- [ ] Document policy execution order as art direction.
- [ ] Document static vs dynamic spawn field lifecycle.

## Migration Strategy

Do this incrementally:

1. Introduce policy core types without changing behavior.
2. Convert one simple rule path first, preferably `GenericRegionRule`.
3. Convert `ThemedRegionRule`.
4. Convert boundary rules.
5. Add lifecycle metadata.
6. Remove temporary adapter methods after all rules use policies.

At every step, keep the existing placement tests passing.

## Verification

Run after each task:

```bash
uv run pytest frontend/python/engine/location/tests/test_placement.py -q
uv run ruff check frontend/python/engine/location/placement frontend/python/engine/location/rules frontend/python/engine/location/tests/test_placement.py
```

Expected result:

- all placement tests pass;
- ruff reports no errors.
