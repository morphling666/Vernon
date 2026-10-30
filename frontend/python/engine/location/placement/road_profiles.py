"""How each OSM road class draws: its carriageway's width and surface, its
sidewalks and its centre line. The road network (roads.py) grows meshes from
these, and the region map's road buffers keep sites off the carriageway and
its sidewalks."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Any

from engine.location.osm_gis import estimate_road_width_meters


class RoadStyle(IntEnum):
    """road_mesh.h's RoadStyle."""

    MAJOR = 0
    MINOR = 1
    LANE = 2
    SHARED = 3


class RoadMarking(IntEnum):
    NONE = 0
    DASHED = 1
    DOUBLE = 2


# road_mesh.h's road_sidewalk_m: a sidewalk's width from the carriageway's
# edge, its kerb included.
SIDEWALK_M = 2.0
# Narrower carriageways are drawn this wide, so a lane still reads as one.
MIN_HALF_WIDTH_M = 1.5

_STYLES = {
    "motorway": RoadStyle.MAJOR,
    "trunk": RoadStyle.MAJOR,
    "primary": RoadStyle.MAJOR,
    "secondary": RoadStyle.MAJOR,
    "tertiary": RoadStyle.MAJOR,
    "motorway_link": RoadStyle.MAJOR,
    "trunk_link": RoadStyle.MAJOR,
    "primary_link": RoadStyle.MAJOR,
    "secondary_link": RoadStyle.MAJOR,
    "tertiary_link": RoadStyle.MAJOR,
    "unclassified": RoadStyle.MINOR,
    "residential": RoadStyle.MINOR,
    "road": RoadStyle.MINOR,
    "service": RoadStyle.LANE,
    "living_street": RoadStyle.SHARED,
    "pedestrian": RoadStyle.SHARED,
}
_DOUBLE_LINED = {"motorway", "trunk", "primary"}
_DASHED = {"secondary", "tertiary"}
# Town streets have sidewalks unless tagged otherwise; motorways, lanes and
# shared streets do not. Unclassified roads are often the plain streets of
# towns mapped without residential tags, so they count as town streets.
_SIDEWALKED = {
    "primary",
    "secondary",
    "tertiary",
    "unclassified",
    "residential",
}
# Classes paved unless their surface says otherwise, and paths and tracks,
# which are earth unless it says they are paved.
_TRAILS = {"track", "path", "bridleway"}
_PAVED_SURFACES = {
    "paved",
    "asphalt",
    "concrete",
    "concrete:plates",
    "concrete:lanes",
    "paving_stones",
    "sett",
    "cobblestone",
    "unhewn_cobblestone",
    "bricks",
    "metal",
    "wood",
    "chipseal",
}
_UNPAVED_SURFACES = {
    "unpaved",
    "compacted",
    "fine_gravel",
    "gravel",
    "pebblestone",
    "rock",
    "ground",
    "dirt",
    "earth",
    "grass",
    "grass_paver",
    "mud",
    "sand",
    "woodchips",
    "clay",
}
_NO_SIDEWALK = {"no", "none", "separate"}


@dataclass(frozen=True)
class RoadProfile:
    style: RoadStyle
    marking: RoadMarking
    half_width: float
    # Seen along the way's drawn direction.
    sidewalk_left: bool
    sidewalk_right: bool

    def reversed(self) -> RoadProfile:
        """The profile seen along the way against its drawn direction."""
        return RoadProfile(
            self.style,
            self.marking,
            self.half_width,
            self.sidewalk_right,
            self.sidewalk_left,
        )

    @property
    def reach(self) -> float:
        """How far from the centre line the road covers the ground."""
        sidewalk = self.sidewalk_left or self.sidewalk_right
        return self.half_width + (SIDEWALK_M if sidewalk else 0.0)


def _surface(tags: dict[str, Any]) -> str:
    return str(tags.get("surface", "")).lower()


def is_trail(tags: dict[str, Any]) -> bool:
    """Whether a highway is earth, which the terrain paints as dirt."""
    highway = str(tags.get("highway", "")).lower()
    surface = _surface(tags)
    if surface in _UNPAVED_SURFACES:
        return True
    return highway in _TRAILS and surface not in _PAVED_SURFACES


def _sidewalks(tags: dict[str, Any], highway: str) -> tuple[bool, bool]:
    both = str(tags.get("sidewalk:both", tags.get("sidewalk", ""))).lower()
    left = str(tags.get("sidewalk:left", "")).lower()
    right = str(tags.get("sidewalk:right", "")).lower()
    if both in ("both", "yes"):
        default = (True, True)
    elif both == "left":
        default = (True, False)
    elif both == "right":
        default = (False, True)
    elif both in _NO_SIDEWALK:
        default = (False, False)
    else:
        default = (highway in _SIDEWALKED,) * 2
    has_left = default[0] if not left else left not in _NO_SIDEWALK
    has_right = default[1] if not right else right not in _NO_SIDEWALK
    return has_left, has_right


def is_elevated(tags: dict[str, Any]) -> bool:
    """Whether a highway runs on a deck above the streets: viaducts, and
    bridges of motorways and trunk roads, which in towns are expressways
    rather than river crossings. Draped on the ground they would lie across
    the streets beneath them."""
    bridge = str(tags.get("bridge", "no")).lower()
    if bridge in ("no", ""):
        return False
    highway = str(tags.get("highway", "")).lower().removesuffix("_link")
    return bridge == "viaduct" or highway in ("motorway", "trunk")


def road_profile(tags: dict[str, Any]) -> RoadProfile | None:
    """How a highway draws as a road mesh; None for one painted only or not
    drawn: paths, tracks, unpaved roads, areas, tunnels and elevated roads."""
    highway = str(tags.get("highway", "")).lower()
    style = _STYLES.get(highway)
    if style is None or is_trail(tags):
        return None
    if str(tags.get("area", "")).lower() == "yes":
        return None
    if str(tags.get("tunnel", "no")).lower() not in ("no", ""):
        return None
    if is_elevated(tags):
        return None
    oneway = str(tags.get("oneway", "no")).lower() in ("yes", "1", "-1", "true")
    if oneway or highway.endswith("_link"):
        marking = RoadMarking.NONE
    elif highway in _DOUBLE_LINED:
        marking = RoadMarking.DOUBLE
    elif highway in _DASHED:
        marking = RoadMarking.DASHED
    else:
        marking = RoadMarking.NONE
    left, right = _sidewalks(tags, highway)
    half_width = max(estimate_road_width_meters(tags) * 0.5, MIN_HALF_WIDTH_M)
    return RoadProfile(style, marking, half_width, left, right)


def road_reach_m(tags: dict[str, Any]) -> float:
    """How far from its centre line a highway covers the ground: a road
    mesh's carriageway and sidewalks, else its painted half width."""
    profile = road_profile(tags)
    if profile is not None:
        return profile.reach
    return estimate_road_width_meters(tags) * 0.5
