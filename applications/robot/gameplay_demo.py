import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from engine.location import placement as p
from engine.utils.serialization import I32, Serialization

_ASSETS_DIR = Path(__file__).resolve().parent / "assets"
_MONSTER_DIR = _ASSETS_DIR / "monter"
_NPC_DIR = _ASSETS_DIR / "npc"
_POLICIES_REGISTERED = False


@dataclass(frozen=True)
class MonsterDefinition:
    label: str
    category: str
    region_kind: str
    radius: float
    density: float
    max_count: int
    min_spacing: float
    weight: float
    scale_range: tuple[float, float]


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
    scale_range = data.get("scale_range", [1.0, 1.0])
    return MonsterDefinition(
        label=str(data["label"]),
        category=str(data.get("category", p.SpawnCategory.MONSTER.value)),
        region_kind=str(data["region_kind"]),
        radius=float(data["radius"]),
        density=float(data["density"]),
        max_count=int(data["max_count"]),
        min_spacing=float(data["min_spacing"]),
        weight=float(data.get("weight", 1.0)),
        scale_range=(float(scale_range[0]), float(scale_range[1])),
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


class RobotDemoMonsterPolicy(p.PlacementPolicy):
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
                        label=definition.label,
                        weight=definition.weight,
                        scale_range=definition.scale_range,
                    )
                ],
                density=definition.density,
                max_count=definition.max_count,
                min_spacing=definition.min_spacing,
            ),
        )
        return p.PlacementContribution(spawn_fields=[field])


class RobotDemoNpcPolicy(p.PlacementPolicy):
    def __init__(self, definition: NpcDefinition):
        self.definition = definition

    def apply(self, ctx: p.PlacementPolicyContext) -> p.PlacementContribution:
        center = _semantic_center(ctx.semantic)
        if center is None:
            return p.PlacementContribution()
        definition = self.definition
        payload = Serialization.serialize(
            NpcPayload(
                name=definition.name,
                dialogue_id=definition.dialogue_id,
                shop_item_count=definition.shop_item_count,
            )
        )
        mesh = p.PlacedMesh(
            label=definition.label,
            center=center,
            size_scale=definition.scale,
            yaw=definition.yaw,
            payload_archetype=definition.archetype,
            payload_data=payload,
        )
        return p.PlacementContribution(meshes=[mesh])


def register_policies() -> None:
    global _POLICIES_REGISTERED
    if _POLICIES_REGISTERED:
        return

    @p.register_region_policy(p.SemanticKind.PARK)
    def demo_monster_policy():
        return RobotDemoMonsterPolicy(load_monster_definition("slime_green"))

    @p.register_boundary_policy(p.SemanticKind.WATER)
    def demo_water_npc_policy():
        return RobotDemoNpcPolicy(load_npc_definition("shopkeeper_mika"))

    _POLICIES_REGISTERED = True


def place_demo_region(
    features,
    anchor,
    cfg: p.PlacementConfig | None = None,
    *,
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> p.PlacementResult:
    register_policies()
    return p.scatter_region(
        features,
        anchor,
        cfg,
        clip_bounds=clip_bounds,
    )


__all__ = [
    "MonsterDefinition",
    "NpcDefinition",
    "NpcPayload",
    "RobotDemoMonsterPolicy",
    "RobotDemoNpcPolicy",
    "load_monster_definition",
    "load_npc_definition",
    "place_demo_region",
    "register_policies",
]
