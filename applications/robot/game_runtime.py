import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from engine.location import placement as p
from engine.location.osm_gis import GlobalLocation, GlobalPosition
from engine.location.region_cache import OsmRegionDbService
from engine.scene.planet import Planet
from engine.utils.serialization import I32, Serialization

_ASSETS_DIR = Path(__file__).resolve().parent / "assets"
_MONSTER_DIR = _ASSETS_DIR / "monsters"
_NPC_DIR = _ASSETS_DIR / "npcs"
_POLICIES_REGISTERED = False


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


@dataclass(frozen=True)
class NpcDefinition:
    label: str
    archetype: str
    name: str
    dialogue_id: str
    shop_item_count: int
    scale: float
    yaw: float


@Serialization.register("npc_shopkeeper_mika")
class NpcPayload:
    name: str
    dialogue_id: str
    shop_item_count: I32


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


def load_npc_definition(name: str) -> NpcDefinition:
    data = _load_json(_NPC_DIR / f"{name}.json")
    return NpcDefinition(
        label=str(data["label"]),
        archetype=str(data["archetype"]),
        name=str(data["name"]),
        dialogue_id=str(data["dialogue_id"]),
        shop_item_count=int(data["shop_item_count"]),
        scale=float(data.get("scale", 1.0)),
        yaw=float(data.get("yaw", 0.0)),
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


class NpcPlacementPolicy(p.PlacementPolicy):
    def __init__(self, definition: NpcDefinition):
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


def register_policies() -> None:
    global _POLICIES_REGISTERED
    if _POLICIES_REGISTERED:
        return

    @p.register_region_policy(p.SemanticKind.RESIDENTIAL, p.SemanticKind.PARK)
    def monster_policy():
        return MonsterSpawnPolicy(load_monster_definition("slime_green"))

    @p.register_boundary_policy(p.SemanticKind.RESIDENTIAL)
    def npc_policy():
        return NpcPlacementPolicy(load_npc_definition("shopkeeper_mika"))

    _POLICIES_REGISTERED = True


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
        # register policies
        self.register_policies()

    def register_policies(self) -> None:
        register_policies()

    def load_game_state(self, connection) -> GameState:
        # TODO: load game state from database
        return GameState()

    def save_game_state(self) -> None:
        # TODO: save game state to database
        pass

    def _runtime_region(
        self, anchor: GlobalPosition
    ) -> tuple[p.RegionMap, object]:
        tile = self.planet.get_tile_index(anchor, 13)
        cache_key = f"face{tile.fid}_lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}"
        result = self.osm_service.features_for_tile(cache_key)
        return self.planet.load_region_map(result.features, anchor, tile), tile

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
        region_map, _tile = self._runtime_region(anchor)
        ctx = p.PlacementContext(
            region_map,
            region_map.cfg,
            clip_bounds=self._runtime_clip_bounds(region_map),
        )
        payload = NpcPayload(
            name=definition.name,
            dialogue_id=definition.dialogue_id,
            shop_item_count=definition.shop_item_count,
        )
        for center in self._nearby_runtime_candidates(radius_m):
            point = center.reshape(1, 2)
            if region_map.exclude_kind(point, p.SemanticKind.ROAD)[0]:
                continue
            if region_map.exclude_kind(point, p.SemanticKind.WATER)[0]:
                continue
            mesh = p.PlacedMesh(
                label=definition.label,
                center=center,
                size_scale=definition.scale,
                yaw=definition.yaw,
                archetype=definition.archetype,
                payload=payload,
            )
            placed: list[p.PlacedMesh] = []
            if p.try_place_mesh(ctx, placed, mesh):
                return p.PlacementContribution(meshes=placed)
        return p.PlacementContribution()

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
