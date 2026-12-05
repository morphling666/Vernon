"""Local OSM-extract GIS source.

`LocalPbfGISClient` reads an OSM extract (`.osm.pbf` from Geofabrik/BBBike, or
`.osm`/`.osm.bz2`) with pyosmium and streams parsed features to a callback.

Why this exists: terrain OSM data is generated from local extracts so cache
generation does not depend on network availability or rate limits.

Geometry sourcing:
- roads (`highway`), watercourses (`waterway`) and open `railway` ways come
  from raw ways as lines;
- POI nodes (see `engine.pcg.tags.POI_PRIMARY_KEYS`) are points;
- all polygons come from pyosmium's assembled *areas* (closed ways +
  multipolygon relations). A closed water way is therefore taken as an area,
  not a way, to avoid double-counting.
Coordinates are (lat, lon) tuples, matching `GISFeature` everywhere else.

`osmium` is required by this module because parsing is now only done through
the local extract callback path.
"""

from __future__ import annotations

import os

import osmium

from engine.location.osm_gis import (
    FEATURE_KINDS,
    Coordinate,
    Geometry,
    GISFeature,
    classify_osm_feature,
)

# Feature bbox stored alongside each parsed feature for fast query filtering:
# (min_lat, min_lon, max_lat, max_lon).
_FeatureBBox = tuple[float, float, float, float]


def _is_closed_ring(coords: list[Coordinate]) -> bool:
    return len(coords) >= 4 and coords[0] == coords[-1]


def _coords_bbox(geometry: Geometry) -> _FeatureBBox:
    lats: list[float] = []
    lons: list[float] = []

    def walk(node) -> None:
        if (
            isinstance(node, (tuple, list))
            and len(node) == 2
            and isinstance(node[0], (int, float))
        ):
            lats.append(node[0])
            lons.append(node[1])
        else:
            for child in node:
                walk(child)

    walk(geometry)
    return (min(lats), min(lons), max(lats), max(lons))


class LocalPbfGISClient:
    """Stream `GISFeature`s from a local OSM extract (no network)."""

    def __init__(self, pbf_path: str, location_storage: str = "flex_mem"):
        if not os.path.exists(pbf_path):
            raise FileNotFoundError(f"OSM extract not found: {pbf_path}")

        self._pbf_path = pbf_path
        self._location_storage = location_storage

    def process_features_with_bboxes(
        self,
        callback,
        feature_kinds: set[str] | None = None,
    ) -> None:
        """Process parsed features directly inside the pyosmium loops."""
        selected = set(feature_kinds or FEATURE_KINDS)
        processor = (
            osmium.FileProcessor(self._pbf_path)
            .with_locations(self._location_storage)
            .with_areas()
        )
        for obj in processor:
            # Most nodes are untagged way vertices; skip them before
            # materializing a tag dict.
            if len(obj.tags) == 0:
                continue
            tags = {tag.k: tag.v for tag in obj.tags}
            kind = classify_osm_feature(tags)
            if kind not in selected:
                continue
            if obj.is_node():
                feature = self._node_feature(obj, tags, kind)
            elif obj.is_way():
                feature = self._way_feature(obj, tags, kind)
            elif obj.is_area():
                feature = self._area_feature(obj, tags, kind)
            else:
                feature = None
            if feature is not None:
                callback(feature, _coords_bbox(feature.coordinates))

    def _node_feature(self, node, tags, kind) -> GISFeature | None:
        # Only POIs are point features; tagged vertices of roads (crossings,
        # traffic signals) are part of their ways.
        if kind != "poi" or not node.location.valid():
            return None
        coords = [(node.location.lat, node.location.lon)]
        return GISFeature(kind, "node", node.id, tags, "point", coords)

    def _way_feature(self, way, tags, kind) -> GISFeature | None:
        coords = [
            (node.location.lat, node.location.lon)
            for node in way.nodes
            if node.location.valid()
        ]
        if len(coords) < 2:
            return None
        closed = _is_closed_ring(coords)
        # Only linear features come from raw ways. Polygonal water/landuse/
        # building are emitted as areas, so a closed water way is skipped to
        # avoid double-counting it with its assembled area.
        if kind == "road":
            geom_type = "polygon" if closed else "line"
            return GISFeature(kind, "way", way.id, tags, geom_type, coords)
        if "waterway" in tags and not closed:
            return GISFeature("water", "way", way.id, tags, "line", coords)
        if kind == "railway" and not closed:
            return GISFeature(kind, "way", way.id, tags, "line", coords)
        return None

    def _area_feature(self, area, tags, kind) -> GISFeature | None:
        rings: list[list[Coordinate]] = []
        for outer in area.outer_rings():
            ring = [(node.lat, node.lon) for node in outer]
            if len(ring) >= 4:
                rings.append(ring)
        if not rings:
            return None
        osm_type = "way" if area.from_way() else "relation"
        osm_id = area.orig_id()
        if len(rings) == 1:
            return GISFeature(kind, osm_type, osm_id, tags, "polygon", rings[0])
        return GISFeature(kind, osm_type, osm_id, tags, "multipolygon", rings)
