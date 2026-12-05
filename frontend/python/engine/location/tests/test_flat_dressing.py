"""Dressing on a flat landscape: `FlatFrame` and `FlatTile` against the
invariants the planet's frame and tiles keep."""

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest
from engine.location.local_frame import EARTH_RADIUS_M, FlatFrame, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import Dressing, FlatTile, PlanetTile
from engine.location.placement.roads import ROAD_ARCHETYPE
from engine.location.testing import content_config
from engine.pcg.domains.planet import FACE_BASIS, directions_to_latlon
from engine.pcg.module import Cook
from engine.pcg.tools.stages import diverged

_LENGTH_M = 4096.0
# Leaves 256 m across at lod 4, of 1 m cells.
_LOD_NUM = 5
_POWER = 8
_CENTER = (_LENGTH_M / 2.0, _LENGTH_M / 2.0)
_PROJECTION = LocalFrame(GlobalPosition(30.0, 120.0, 0.0), EARTH_RADIUS_M)


def _flat(lod, u, v):
    tile = FlatTile(lod, u, v, _LOD_NUM, _POWER, _LENGTH_M)
    step = _LENGTH_M / (1 << lod)
    frame = FlatFrame(
        ((u + 0.5) * step, (v + 0.5) * step),
        _PROJECTION,
        _CENTER,
        length_m=_LENGTH_M,
    )
    return tile, frame


def _planet(fid, lod, u, v):
    tile = PlanetTile(fid, lod, u, v, 17, _POWER, FACE_BASIS)
    a = 2.0 * (u + 0.5) / (1 << lod) - 1.0
    b = 2.0 * (v + 0.5) / (1 << lod) - 1.0
    up = a * FACE_BASIS[fid][0] + b * FACE_BASIS[fid][1] + FACE_BASIS[fid][2]
    lat, lon = directions_to_latlon(up / np.linalg.norm(up))[0]
    frame = LocalFrame(GlobalPosition(lat, lon, 0.0), EARTH_RADIUS_M)
    return tile, frame


def test_flat_frame_round_trips_lat_lon_and_keys_noise_to_landscape_meters():
    _, frame = _flat(3, 4, 4)
    en = np.array([[0.0, 0.0], [-120.5, 33.25], [250.0, -250.0]])
    assert np.allclose(frame.to_local(frame.to_latlon(en)), en, atol=1e-6)
    spaces, x, y = frame.noise_coords(en)
    assert np.all(spaces == 0)
    assert np.allclose(np.column_stack([x, y]), en + frame.origin_m)
    plane = frame.site_plane(en[1])
    # The native landscape is centered on its origin.
    native = en[1] + frame.origin_m - _LENGTH_M / 2.0
    assert np.allclose(plane.anchor, [*native, 0.0])
    assert np.allclose(plane.points(en), en - en[1])


def test_a_flat_frame_without_a_projection_takes_no_lat_lon():
    with pytest.raises(ValueError, match="projection"):
        FlatFrame((0.0, 0.0), length_m=_LENGTH_M).to_local([[30.0, 120.0]])


@pytest.mark.parametrize(
    "make", [lambda: _flat(3, 4, 4), lambda: _planet(2, 13, 6618, 7008)]
)
def test_leaves_key_noise_where_the_frame_does(make):
    # base_relief reads the ground at local points by the frame's noise
    # coordinates; the leaves bake it by theirs. Road meshes stand on the
    # baked terrain only if the two agree.
    tile, frame = make()
    leaf = tile.leaves()[-1]
    spaces, x, y = frame.noise_coords(tile.leaf_cells(leaf, frame))
    nx, ny = tile.leaf_noise(leaf, frame)
    assert np.all(spaces == tile.space)
    assert np.allclose(x, nx, atol=1e-6) and np.allclose(y, ny, atol=1e-6)


def test_flat_tiles_tile_the_landscape_and_meet_across_partitions():
    tile, frame = _flat(3, 4, 4)
    ring = tile.ring(frame) + frame.origin_m
    assert np.allclose(ring[:-1].min(axis=0), [2048.0, 2048.0])
    assert np.allclose(ring[:-1].max(axis=0), [2560.0, 2560.0])
    leaves = tile.leaves()
    assert leaves == [(8, 8), (8, 9), (9, 8), (9, 9)]
    # The east edge of leaf (9, 8) seen from this partition is the west edge
    # of leaf (10, 8) seen from its eastern neighbour.
    east, east_frame = _flat(3, 5, 4)
    mine = tile.leaf_ring((9, 8), frame) + frame.origin_m
    theirs = east.leaf_ring((10, 8), east_frame) + east_frame.origin_m
    assert np.allclose(mine[1:3], theirs[[0, 3]], atol=1e-9)
    cells = tile.leaf_cells((8, 8), frame) + frame.origin_m
    assert cells.shape == (256 * 256, 2)
    # u fastest, as the native layer columns run.
    assert np.allclose(cells[:2], [[2048.5, 2048.5], [2049.5, 2048.5]])


def _latlon(frame, points):
    return [tuple(p) for p in frame.to_latlon(np.asarray(points, float))]


def _mixed_features(frame) -> list[GISFeature]:
    """A trunk road, a footway, a river, a park, homes and a building."""
    park = [(-200.0, 20.0), (-200.0, 200.0), (-20.0, 200.0), (-20.0, 20.0)]
    homes = [(20.0, 20.0), (20.0, 230.0), (230.0, 230.0), (230.0, 20.0)]
    house = [(60.0, 60.0), (60.0, 75.0), (78.0, 75.0), (78.0, 60.0)]

    def line(osm_id, tags, points):
        return GISFeature(
            "road", "way", osm_id, tags, "line", _latlon(frame, points)
        )

    def area(osm_id, tags, ring):
        return GISFeature(
            "area",
            "way",
            osm_id,
            tags,
            "polygon",
            _latlon(frame, [*ring, ring[0]]),
        )

    return [
        line(1, {"highway": "trunk", "lanes": "8"}, [(-300, -40), (300, -40)]),
        line(2, {"highway": "footway"}, [(-10, -250), (-10, 250)]),
        line(
            3, {"waterway": "river", "width": "30"}, [(-250, 260), (250, 300)]
        ),
        area(4, {"leisure": "park"}, park),
        area(5, {"landuse": "residential"}, homes),
        area(6, {"building": "house"}, house),
    ]


def test_a_larger_ground_halo_bakes_the_same_leaves():
    # The halo only has to cover what the rules reach; a ground stage whose
    # output read more of its window (a road's buffer from the widest road
    # near it, a base ground from every kind in reach) would change here.
    tile, frame = _flat(3, 4, 4)
    features = _mixed_features(frame)
    cfg = content_config()
    near = Dressing(cfg)(features, frame, tile).tile_data
    wide = Dressing(cfg).configure({"tiles.ground.halo": 120.0})
    far = wide(features, frame, tile).tile_data
    for a, b in zip(near, far, strict=True):
        assert np.array_equal(a.weights, b.weights)
        assert np.array_equal(a.height, b.height)


# One file per platform: the native kernels' float results are only
# reproducible on the platform they were pinned on.
_GOLDENS = Path(__file__).with_name("goldens") / (
    f"flat_dressing_stages.{sys.platform}.json"
)


def test_each_dressing_stage_bakes_its_pinned_output():
    # Pins every stage's output, so a change names the first stage whose
    # output moved instead of only the tile bytes. After an intended change,
    # rerun with PCG_UPDATE_GOLDENS=1 and review the diff.
    tile, frame = _flat(3, 4, 4)
    cook = Cook(digest=True)
    with cook.active():
        Dressing(content_config())(_mixed_features(frame), frame, tile)
    if os.environ.get("PCG_UPDATE_GOLDENS") == "1":
        _GOLDENS.parent.mkdir(exist_ok=True)
        _GOLDENS.write_text(
            json.dumps(cook.digests, indent=1) + "\n", encoding="utf-8"
        )
    if not _GOLDENS.exists():
        pytest.skip(f"no {_GOLDENS.name}; pin it with PCG_UPDATE_GOLDENS=1")
    expected = json.loads(_GOLDENS.read_text(encoding="utf-8"))
    changed = diverged(expected, cook.digests)
    assert not changed, f"stages changed, earliest first: {changed}"


def test_dressing_bakes_a_flat_partition_with_its_roads_on_the_landscape():
    tile, frame = _flat(3, 4, 4)
    park = [(-200.0, 20.0), (-200.0, 200.0), (-20.0, 200.0), (-20.0, 20.0)]
    features = [
        GISFeature(
            "road",
            "way",
            1,
            {"highway": "residential"},
            "line",
            _latlon(frame, [(-300.0, 0.0), (300.0, 0.0)]),
        ),
        GISFeature(
            "park",
            "way",
            2,
            {"leisure": "park"},
            "polygon",
            _latlon(frame, [*park, park[0]]),
        ),
    ]
    result = Dressing(content_config())(features, frame, tile)
    assert [(t.fid, t.lod, t.u_idx, t.v_idx) for t in result.tile_data] == [
        (0, 4, u, v) for u, v in tile.leaves()
    ]
    for data in result.tile_data:
        assert data.weights.shape[1] == 256 * 256
        assert data.height.shape == (256, 256)
        assert np.all(np.isfinite(data.height))
    roads = [
        m
        for data in result.tile_data
        for m in data.meshes
        if m.archetype == ROAD_ARCHETYPE
    ]
    assert roads
    half = _LENGTH_M / 2.0
    for mesh in roads:
        payload = mesh.payload
        # The anchor is a native landscape point, inside the partition.
        anchor = np.array([payload.anchor_x, payload.anchor_y])
        assert payload.anchor_z == 0.0
        assert np.all(np.abs(anchor + half - frame.origin_m) <= 256.0)
        vertices = np.asarray(payload.vertices).reshape(-1, 3)
        # The street runs along y = 0; its chunk sits on the plane around
        # the anchor.
        assert np.all(np.abs(vertices[:, 1] + mesh.center[1]) < 10.0)
    assert result.meshes
