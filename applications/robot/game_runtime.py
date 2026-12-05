import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from engine.location import placement as p
from engine.location.osm_gis import GlobalLocation, GlobalPosition
from engine.location.region_cache import OsmRegionDbService
from engine.scene.planet import Planet
from engine.scene.world import TileRegion

from pcg.payloads import NpcDefinition, NpcPayload, load_npc_definition
from placement_content import load_placement_content

_ASSETS_DIR = Path(__file__).resolve().parent / "assets"
_MONSTER_DIR = _ASSETS_DIR / "monsters"


@dataclass(frozen=True)
class MonsterState:
    name: str
    archetype: str
    level: int
    remain_hp: int
    exp: int


@dataclass(frozen=True)
class MonsterSpawnType:
    label: str
    weight: float
    scale_range: tuple[float, float]


@dataclass(frozen=True)
class MonsterDefinition:
    category: str
    region_kind: str
    radius: float
    density: float
    max_count: int
    min_spacing: float
    spawn_types: tuple[MonsterSpawnType, ...]


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as file:
        data = json.load(file)
    if not isinstance(data, dict):
        raise ValueError(f"asset must contain a JSON object: {path}")
    return data


def load_monster_definition(name: str) -> MonsterDefinition:
    data = _load_json(_MONSTER_DIR / f"{name}.json")
    spawn_types = []
    for entry in data["spawn_types"]:
        scale_range = entry.get("scale_range", [1.0, 1.0])
        spawn_types.append(
            MonsterSpawnType(
                label=str(entry["label"]),
                weight=float(entry.get("weight", 1.0)),
                scale_range=(float(scale_range[0]), float(scale_range[1])),
            )
        )
    return MonsterDefinition(
        category=str(data.get("category", p.SpawnCategory.MONSTER.value)),
        region_kind=str(data["region_kind"]),
        radius=float(data["radius"]),
        density=float(data["density"]),
        max_count=int(data["max_count"]),
        min_spacing=float(data["min_spacing"]),
        spawn_types=tuple(spawn_types),
    )


def _semantic_center(region: p.SemanticRegion) -> np.ndarray | None:
    if region.ring is None:
        return None
    area, centroid = p._ring_area_centroid(region.ring)
    if area <= 0.0:
        return None
    return np.array([centroid[0], centroid[1]], dtype=np.float64)


@dataclass
class GameState:
    version: int = 0
    timestamp: int = 0
    # meters user have walked
    accumulated_distance: float = 0.0
    location: GlobalLocation | None = None
    in_used_monsters: list[MonsterState] = field(default_factory=list)
    in_storage_monsters: list[list[MonsterState]] = field(default_factory=list)
    # archetype -> count
    catched_types: dict[str, int] = field(default_factory=dict)
    # slot_name -> list[archetype]
    bag_slots: dict[str, list[str]] = field(default_factory=dict)


class MonsterSpawnPolicy(p.PlacementPolicy):
    def __init__(self, definition: MonsterDefinition):
        self.definition = definition

    def apply(self, ctx: p.PlacementPolicyContext) -> p.PlacementContribution:
        center = _semantic_center(ctx.semantic)
        if center is None:
            return p.PlacementContribution()
        definition = self.definition
        field = p.RuntimeSpawnField(
            category=definition.category,
            region_kind=definition.region_kind,
            config=p.FieldConfig(
                shape=p.FieldShape(
                    points=center.reshape(1, 2),
                    radius=definition.radius,
                ),
                seed=p._seed_from_id(ctx.semantic.feature.osm_id, 0xD3A0),
                spawn_types=[
                    p.FieldEntry(
                        label=spawn_type.label,
                        weight=spawn_type.weight,
                        scale_range=spawn_type.scale_range,
                    )
                    for spawn_type in definition.spawn_types
                ],
                density=definition.density,
                max_count=definition.max_count,
                min_spacing=definition.min_spacing,
            ),
        )
        return p.PlacementContribution(spawn_fields=[field])


FLOWER_LABELS = ("flower_red", "flower_yellow", "flower_blue")


class MeadowPolicy(p.PlacementPolicy):
    """Flower patches in a green region, as vegetation spawn fields the
    client grows as dense ground cover (PlanetActor): one per
    `area_per_patch` square meters up to `max_patches`, discs apart from one
    another inside the region's ring. A patch is mostly one color, as flower
    beds in the monster games are, so a field reads as one splash from afar.
    """

    def __init__(
        self,
        area_per_patch: float = 900.0,
        max_patches: int = 6,
        radius_range: tuple[float, float] = (3.5, 7.0),
        density: float = 1.6,
        dominant_weight: float = 0.75,
    ):
        self.area_per_patch = area_per_patch
        self.max_patches = max_patches
        self.radius_range = radius_range
        # Flower clumps per square meter at a patch's heart.
        self.density = density
        self.dominant_weight = dominant_weight

    def apply(self, ctx: p.PlacementPolicyContext) -> p.PlacementContribution:
        ring = ctx.semantic.ring
        if ring is None or ring.shape[0] < 3:
            return p.PlacementContribution()
        area, _ = p._ring_area_centroid(ring)
        count = min(self.max_patches, int(area // self.area_per_patch))
        if count == 0 and area >= self.area_per_patch * 0.25:
            count = 1
        if count == 0:
            return p.PlacementContribution()

        osm_id = ctx.semantic.feature.osm_id
        rng = np.random.default_rng(p._seed_from_id(osm_id, 0xF10E))
        low, high = ctx.semantic.bounds_min, ctx.semantic.bounds_max
        candidates = rng.uniform(low, high, size=(count * 24, 2))
        radii = rng.uniform(*self.radius_range, size=candidates.shape[0])
        inside = p._points_in_polygon(candidates, ring)
        centers: list[tuple[np.ndarray, float]] = []
        for center, radius in zip(candidates[inside], radii[inside]):
            if all(
                np.linalg.norm(center - other) >= radius + other_radius
                for other, other_radius in centers
            ):
                centers.append((center, float(radius)))
            if len(centers) == count:
                break

        fields = []
        for index, (center, radius) in enumerate(centers):
            dominant = int(rng.integers(len(FLOWER_LABELS)))
            rest = (1.0 - self.dominant_weight) / (len(FLOWER_LABELS) - 1)
            fields.append(
                p.RuntimeSpawnField(
                    category=p.SpawnCategory.VEGETATION.value,
                    region_kind="flower_meadow",
                    config=p.FieldConfig(
                        shape=p.FieldShape(
                            points=center.reshape(1, 2), radius=radius
                        ),
                        seed=p._seed_from_id(osm_id, 0xF10E + index + 1),
                        spawn_types=[
                            p.FieldEntry(
                                label=label,
                                weight=(
                                    self.dominant_weight
                                    if i == dominant
                                    else rest
                                ),
                                scale_range=(0.8, 1.2),
                            )
                            for i, label in enumerate(FLOWER_LABELS)
                        ],
                        density=self.density,
                        max_count=int(self.density * np.pi * radius**2) + 1,
                    ),
                )
            )
        return p.PlacementContribution(spawn_fields=fields)


@dataclass(frozen=True)
class MileStoneDefinition:
    label: str
    stage_id: int


class MileStonePolicy(p.PlacementPolicy):
    def __init__(self, definition: MileStoneDefinition):
        self.definition = definition

    def apply(self, ctx: p.PlacementPolicyContext) -> p.PlacementContribution:
        center = _semantic_center(ctx.semantic)
        if center is None:
            return p.PlacementContribution()
        definition = self.definition
        payload = NpcPayload(
            name=definition.name,
            dialogue_id=definition.dialogue_id,
            shop_item_count=definition.shop_item_count,
        )
        mesh = p.PlacedMesh(
            label=definition.label,
            center=center,
            size_scale=definition.scale,
            yaw=definition.yaw,
            archetype=definition.archetype,
            payload=payload,
        )
        return p.PlacementContribution(meshes=[mesh])


def placement_config() -> p.PlacementConfig:
    """The robot's placement content plus its monster spawn fields and
    flower meadows."""
    cfg = load_placement_content()
    monster = load_monster_definition("slime_green")
    cfg.add_region_policy(
        lambda: MonsterSpawnPolicy(monster),
        p.SemanticKind.RESIDENTIAL,
        p.SemanticKind.PARK,
    )
    cfg.add_region_policy(
        MeadowPolicy,
        p.SemanticKind.PARK,
        p.SemanticKind.MEADOW,
        p.SemanticKind.GRASS,
        p.SemanticKind.GARDEN,
    )
    return cfg


@dataclass
class Milestone:
    id: int
    name: str
    description: str
    condition: callable
    action: callable


class GameplayOrchestrator:
    def __init__(self, planet: Planet, osm_service: OsmRegionDbService):
        self.planet = planet
        self.osm_service = osm_service
        self.runtime_policies = {}
        self.game_state = self.load_game_state(self.osm_service._connection)
        self.milestones = {}
        self.milestones["startup"] = Milestone(
            id=0,
            name="Startup",
            description="Reach the first milestone",
            condition=lambda event: event.type == "start_up",
            action=self.start_up,
        )

    def load_game_state(self, connection) -> GameState:
        # TODO: load game state from database
        return GameState()

    def save_game_state(self) -> None:
        # TODO: save game state to database
        pass

    def _runtime_region(self, anchor: GlobalPosition) -> TileRegion:
        tile = self.planet.get_tile_index(anchor, 13)
        cache_key = f"face{tile.fid}_lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}"
        result = self.osm_service.features_for_tile(cache_key)
        return self.planet.load_tile_region(result.features, tile)

    @staticmethod
    def _nearby_runtime_candidates(radius_m: float) -> list[np.ndarray]:
        radius = max(float(radius_m), 0.0)
        if radius <= 0.0:
            return [np.zeros(2, dtype=np.float64)]
        candidates: list[np.ndarray] = []
        for scale in (1.0, 0.75, 0.5, 0.25):
            distance = radius * scale
            for angle in np.linspace(0.0, 2.0 * np.pi, 16, endpoint=False):
                candidates.append(
                    np.array(
                        [
                            np.cos(angle) * distance,
                            np.sin(angle) * distance,
                        ],
                        dtype=np.float64,
                    )
                )
        candidates.append(np.zeros(2, dtype=np.float64))
        return candidates

    @staticmethod
    def _runtime_clip_bounds(
        region_map: p.RegionMap,
    ) -> tuple[np.ndarray, np.ndarray]:
        return (
            region_map.generic_region.bounds_min,
            region_map.generic_region.bounds_max,
        )

    def spawn_runtime_npc_near_user(
        self,
        anchor: GlobalPosition,
        definition: NpcDefinition,
        *,
        radius_m: float = 30.0,
    ) -> p.PlacementContribution:
        """Mesh centers are in the tile's `Planet.local_frame`, like every
        other placement on that tile."""
        tile_region = self._runtime_region(anchor)
        region_map = tile_region.region
        user_en = region_map.frame.to_local(
            [[anchor.latitude, anchor.longitude]]
        )[0]
        ctx = p.PlacementContext(
            region_map,
            region_map.cfg,
            clip_bounds=self._runtime_clip_bounds(region_map),
            claims=tile_region.occupancy.open(budget=1),
        )
        try:
            return self._place_runtime_npc(ctx, user_en, definition, radius_m)
        finally:
            tile_region.occupancy = ctx.claims.close()

    def _place_runtime_npc(
        self,
        ctx: p.PlacementContext,
        user_en: np.ndarray,
        definition: NpcDefinition,
        radius_m: float,
    ) -> p.PlacementContribution:
        region_map = ctx.region
        payload = NpcPayload(
            name=definition.name,
            dialogue_id=definition.dialogue_id,
            shop_item_count=definition.shop_item_count,
        )

        def proposals():
            for offset in self._nearby_runtime_candidates(radius_m):
                center = user_en + offset
                point = center.reshape(1, 2)
                if region_map.exclude_kind(point, p.SemanticKind.ROAD)[0]:
                    continue
                if region_map.exclude_kind(point, p.SemanticKind.WATER)[0]:
                    continue
                yield p.Proposal(
                    p.PlacedMesh(
                        label=definition.label,
                        center=center,
                        size_scale=definition.scale,
                        yaw=definition.yaw,
                        archetype=definition.archetype,
                        payload=payload,
                    )
                )

        return p.PlacementContribution(
            meshes=p.claim(ctx, proposals(), limit=1)
        )

    def start_up(self, anchor: GlobalPosition) -> None:
        # Place the first special NPC near the player, avoiding roads, water,
        # and runtime/static footprints already known for the tile.
        return self.spawn_runtime_npc_near_user(
            anchor,
            load_npc_definition("shopkeeper_mika"),
            radius_m=30.0,
        )

    def sync_states(self, event) -> None:
        if event.type == "reach_milestone":
            self.game_state = event.game_state
            self.save_game_state()
            return
        # check if any condition matched
        if event.type in self.milestones:
            milestone = self.milestones[event.type]
            if milestone.condition(event):
                milestone.action()
