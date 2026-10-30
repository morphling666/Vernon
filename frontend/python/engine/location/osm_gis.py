from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any

import numpy as np

from engine.pcg.tags import is_poi

Coordinate = tuple[float, float]
Geometry = list[Coordinate] | list[list[Coordinate]]

_DEFAULT_ROAD_WIDTH_METERS = {
    "motorway": 28.0,
    "trunk": 18.0,
    "primary": 14.0,
    "secondary": 10.0,
    "tertiary": 8.0,
    "unclassified": 6.0,
    "residential": 6.0,
    "living_street": 4.0,
    "service": 4.0,
    "track": 3.0,
    "path": 2.0,
    "cycleway": 2.0,
    "footway": 1.5,
    "pedestrian": 4.0,
    "steps": 1.5,
}


def estimate_road_width_meters(tags: dict[str, Any]) -> float:
    explicit_width = _parse_meters(tags.get("width"))
    if explicit_width is not None:
        return explicit_width

    lane_count = _parse_lane_count(tags.get("lanes"))
    if lane_count is not None:
        return lane_count * _lane_width_meters(tags.get("highway"))

    highway = str(tags.get("highway", "")).lower()
    width = _DEFAULT_ROAD_WIDTH_METERS.get(highway, 6.0)
    # The defaults are both directions'; a oneway way is one carriageway of
    # them, as a dual carriageway maps each direction.
    oneway = str(tags.get("oneway", "no")).lower()
    if oneway in ("yes", "1", "true", "-1") and not highway.endswith("_link"):
        return width * 0.5
    return width


def _parse_meters(value: Any) -> float | None:
    if value is None:
        return None

    text = str(value).strip().lower()
    match = re.search(r"\d+(?:\.\d+)?", text)
    if match is None:
        return None

    width = float(match.group(0))
    if "'" in text or "ft" in text or "feet" in text:
        return width * 0.3048
    return width


def _parse_lane_count(value: Any) -> int | None:
    if value is None:
        return None

    text = str(value).strip()
    match = re.search(r"\d+", text)
    if match is None:
        return None
    return int(match.group(0))


def _lane_width_meters(highway: Any) -> float:
    if highway in {"motorway", "trunk", "primary", "secondary"}:
        return 3.5
    if highway in {"path", "cycleway", "footway", "steps"}:
        return 1.5
    return 3.0


@dataclass
class GlobalPosition:
    """
    Express a GPS position with latitude/longitude in degrees.
    """

    latitude: float
    longitude: float
    altitude: float

    @staticmethod
    def gps_to_unit_from_degrees(
        latitude: float, longitude: float
    ) -> np.ndarray:
        """
        Compute an ECEF (Earth-centered, Earth-fixed) unit direction.
        """
        lat = np.radians(latitude)
        lon = np.radians(longitude)
        x = np.cos(lat) * np.cos(lon)
        y = np.cos(lat) * np.sin(lon)
        z = np.sin(lat)
        return np.array([x, y, z])

    def gps_to_unit(self) -> np.ndarray:
        return GlobalPosition.gps_to_unit_from_degrees(
            self.latitude, self.longitude
        )

    def get_enu_basis(self) -> np.ndarray:
        """
        Return the East-North-Up local tangent basis.
        """
        up = self.gps_to_unit()
        longitude = np.radians(self.longitude)

        east = np.array([-np.sin(longitude), np.cos(longitude), 0.0])
        east /= np.linalg.norm(east)

        north = np.cross(up, east)
        north /= np.linalg.norm(north)
        return np.stack([east, north, up], axis=1)

    def getENUBasis(self) -> np.ndarray:
        return self.get_enu_basis()


@dataclass(frozen=True)
class GlobalLocation:
    anchor: GlobalPosition
    offset: np.ndarray


@dataclass(frozen=True)
class GISFeature:
    kind: str
    # osm_type: "node", "way", "relation"
    osm_type: str
    # osm_id: the OSM id of the feature
    osm_id: int
    # tags: the tags of the feature
    tags: dict[str, Any]
    # geometry_type: "point", "line", "polygon", "multipolygon"
    geometry_type: str
    # coordinates: the coordinates of the feature
    coordinates: Geometry

    def to_dict(self) -> dict[str, Any]:
        """JSON-serializable form used by the per-tile disk cache.

        Coordinate tuples are written as lists so the round-trip survives
        json.dump/json.load; `from_dict` restores them to tuples.
        """
        return {
            "kind": self.kind,
            "osm_type": self.osm_type,
            "osm_id": self.osm_id,
            "tags": self.tags,
            "geometry_type": self.geometry_type,
            "coordinates": _coordinates_to_json(self.coordinates),
        }

    @staticmethod
    def from_dict(data: dict[str, Any]) -> "GISFeature":
        return GISFeature(
            kind=data["kind"],
            osm_type=data["osm_type"],
            osm_id=int(data["osm_id"]),
            tags=dict(data.get("tags", {})),
            geometry_type=data["geometry_type"],
            coordinates=_coordinates_from_json(data["coordinates"]),
        )


def _coordinates_to_json(coordinates: Geometry) -> list:
    if (
        coordinates
        and isinstance(coordinates[0], (list, tuple))
        and (
            len(coordinates[0]) == 0
            or isinstance(coordinates[0][0], (list, tuple))
        )
    ):
        # multipolygon: list of rings
        return [[list(point) for point in ring] for ring in coordinates]
    return [list(point) for point in coordinates]


def _coordinates_from_json(data: list) -> Geometry:
    if (
        data
        and isinstance(data[0], (list, tuple))
        and (len(data[0]) == 0 or isinstance(data[0][0], (list, tuple)))
    ):
        return [[tuple(point) for point in ring] for ring in data]
    return [tuple(point) for point in data]


def classify_osm_tags(tags: dict[str, Any]) -> str | None:
    """Map raw OSM tags to a terrain-constraint kind, or None to drop.

    Shared by local GIS sources so a feature classifies consistently regardless
    of where the data came from.
    """
    if "highway" in tags:
        return "road"
    if tags.get("natural") == "water" or "water" in tags or "waterway" in tags:
        return "water"
    if "building" in tags:
        return "building"
    if (
        "landuse" in tags
        or tags.get("leisure") in {"park", "garden", "nature_reserve"}
        or tags.get("natural") in {"wood", "grassland", "scrub", "wetland"}
    ):
        return "landuse"
    return None


TERRAIN_FEATURE_KINDS = ("road", "water", "building", "landuse")
FEATURE_KINDS = (*TERRAIN_FEATURE_KINDS, "railway", "poi")


def classify_osm_feature(tags: dict[str, Any]) -> str | None:
    """Terrain kind first, else `railway`, else `poi` for POI-keyed objects.

    A hospital that is also `building=*` stays a building; POI consumers read
    tags, not kinds, so it is still found as a POI.
    """
    kind = classify_osm_tags(tags)
    if kind is not None:
        return kind
    if "railway" in tags:
        return "railway"
    if is_poi(tags):
        return "poi"
    return None
