"""Real-world OSM laid on a flat landscape by `FlatOsm`."""

import numpy as np
from engine.location.flat_osm import FlatOsm
from engine.location.local_frame import EARTH_RADIUS_M, FlatFrame, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.grid import CellKey

_CENTER = GlobalPosition(31.185, 121.63, 0.0)
_PROJECTION = LocalFrame(_CENTER, EARTH_RADIUS_M)
# Partitions 512 m across at lod 3; (4, 4) is the one north-east of the
# center, local meters [0, 512]^2.
_DOMAIN = FlatDomain(4096.0, 5)
_PARTITION = CellKey(0, 3, 4, 4)


class _Store:
    """Every tile holds every record, as a record crossing tiles is stored."""

    store_id = "fake"

    def __init__(self, records):
        self._records = [r.to_dict() for r in records]
        self.asked: list[str] = []

    def digests(self, keys):
        return dict.fromkeys(keys, "d")

    def load(self, keys):
        self.asked = list(keys)
        return {key: self._records for key in keys}


def _feature(osm_id, kind, tags, geometry, en):
    latlon = _PROJECTION.to_latlon(np.asarray(en, dtype=np.float64))
    return GISFeature(
        kind, "way", osm_id, tags, geometry, [tuple(p) for p in latlon]
    )


_STREET = _feature(
    1, "road", {"highway": "residential"}, "line", [(100, 50), (400, 50)]
)
_NEIGHBOUR_STREET = _feature(
    2, "road", {"highway": "residential"}, "line", [(600, 100), (900, 100)]
)
_NEIGHBOUR_PARK = _feature(
    3,
    "park",
    {"leisure": "park"},
    "polygon",
    [(600, 200), (900, 200), (900, 400), (600, 200)],
)
# Past the landscape's east edge, 2048 m from its center.
_OFF_LANDSCAPE = _feature(
    4, "road", {"highway": "primary"}, "line", [(1900, 0), (2200, 0)]
)


def _osm():
    store = _Store(
        [_STREET, _NEIGHBOUR_STREET, _NEIGHBOUR_PARK, _OFF_LANDSCAPE]
    )
    return FlatOsm.load(store, _DOMAIN, _CENTER), store


def test_records_under_the_landscape_are_read_once_from_every_tile():
    osm, store = _osm()
    assert len(store.asked) > 1, "a 4 km landscape spans several lod13 tiles"
    assert [r.osm_id for r in osm.records] == [1, 2, 3]


def test_a_partition_takes_its_records_and_its_neighbours_highways():
    osm, _ = _osm()
    assert [r.osm_id for r in osm.features(_PARTITION)] == [1]
    assert [r.osm_id for r in osm.road_context(_PARTITION)] == [2]
    assert [r.osm_id for r in osm.features(CellKey(0, 3, 5, 4))] == [2, 3]


def test_pcg_reads_the_records_where_the_dressing_does():
    osm, _ = _osm()
    (street,) = [f for f in osm.source().items if f.source_id.endswith("way/1")]
    landscape_m = _DOMAIN.to_landscape_m(street.q)
    half = _DOMAIN.length_m / 2.0
    origin = (2304.0, 2304.0)
    frame = FlatFrame(
        origin, osm.projection, (half, half), length_m=_DOMAIN.length_m
    )
    dressed = frame.to_local(np.asarray(_STREET.coordinates)) + origin
    assert np.allclose(landscape_m, dressed, atol=_DOMAIN.step_m)
    assert np.allclose(landscape_m, [[2148, 2098], [2448, 2098]], atol=1e-3)
