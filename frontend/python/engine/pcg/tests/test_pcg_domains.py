"""Domain conformance suite, parametrized over every domain (section 18)."""

import ast
from pathlib import Path

import numpy as np
import pytest
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import (
    FACE_BASIS,
    PlanetDomain,
    canonical_to_directions,
    directions_to_canonical,
)
from engine.pcg.grid import GRID_BITS, CellKey, cell_uv

EARTH_RADIUS_M = 6_371_000.0
PARTITION_LOD = 13

FLAT = FlatDomain(length_m=2048.0, lod_num=12)
PLANET = PlanetDomain(radius_m=EARTH_RADIUS_M, lod_num=17)

FLAT_PARTITIONS = [
    CellKey(0, 3, 0, 0),
    CellKey(0, 3, 4, 5),
    CellKey(0, 3, 7, 7),
]
PLANET_PARTITIONS = [
    CellKey(0, PARTITION_LOD, 4096, 4096),  # face center
    CellKey(2, PARTITION_LOD, 1203, 877),
    CellKey(4, PARTITION_LOD, 8191, 4000),  # +Z seam
    CellKey(5, PARTITION_LOD, 0, 0),  # cube corner
    CellKey(1, PARTITION_LOD, 8191, 8191),  # cube corner
]
CASES = [(FLAT, p) for p in FLAT_PARTITIONS] + [
    (PLANET, p) for p in PLANET_PARTITIONS
]
IDS = [f"{d.domain_id}-{p}" for d, p in CASES]


def _points_in(key: CellKey, n: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    i0, j0, i1, j1 = key.grid_bounds()
    return np.column_stack(
        [
            np.full(n, key.space),
            rng.integers(i0, i1, n),
            rng.integers(j0, j1, n),
        ]
    ).astype(np.int64)


@pytest.mark.parametrize(("domain", "partition"), CASES, ids=IDS)
class TestConformance:
    def test_round_trip_within_1cm(self, domain, partition):
        chart = domain.chart(partition)
        q = _points_in(partition, 2000, 1)
        en = chart.to_local(q)
        back = chart.quantize(en)
        error = np.abs(chart.to_local(back) - en).max()
        assert error < 0.01
        # Re-quantizing a quantized point is a fixed point for most samples.
        assert np.mean(np.all(back == q, axis=1)) > 0.99

    def test_chart_origin_is_partition_center(self, domain, partition):
        chart = domain.chart(partition)
        assert np.abs(chart.to_local(partition.center_q())).max() < 0.02

    def test_cell_polygon_is_ccw_and_cell_sized(self, domain, partition):
        ring = domain.chart(partition).cell_polygon(partition)
        x, y = ring[:, 0], ring[:, 1]
        area = 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)
        assert area > 0.0
        # Cells are not squares (cube-corner cells are 120 degree rhombi), so
        # compare against Heron's formula on exact pair distances.
        c = partition.corners_q()

        def heron(a, b, d):
            sides = [
                domain.pair_distance(c[i], c[j])[0]
                for i, j in ((a, b), (b, d), (d, a))
            ]
            s = sum(sides) / 2.0
            return np.sqrt(s * np.prod([s - side for side in sides]))

        exact = heron(0, 1, 2) + heron(0, 2, 3)
        assert abs(area - exact) / exact < 1e-4

    def test_pair_distance_matches_local_metric(self, domain, partition):
        chart = domain.chart(partition)
        a = _points_in(partition, 500, 2)
        b = _points_in(partition, 500, 3)
        local = np.linalg.norm(chart.to_local(a) - chart.to_local(b), axis=1)
        exact = domain.pair_distance(a, b)
        # Tangent-plane distortion grows as (d/R)^2; 1 mm inside a partition.
        assert np.abs(local - exact).max() < 1e-3
        assert np.array_equal(
            domain.pair_distance(a, b), domain.pair_distance(b, a)
        )

    def test_overlapping_charts_agree(self, domain, partition):
        chart = domain.chart(partition)
        for neighbor in domain.neighbors(partition):
            other = domain.chart(neighbor)
            q = _points_in(neighbor, 200, 4)
            d_here = np.linalg.norm(
                chart.to_local(q[:100]) - chart.to_local(q[100:]), axis=1
            )
            d_there = np.linalg.norm(
                other.to_local(q[:100]) - other.to_local(q[100:]), axis=1
            )
            assert np.abs(d_here - d_there).max() < 0.01

    def test_neighbors_symmetric_and_adjacent(self, domain, partition):
        neighbors = domain.neighbors(partition)
        assert neighbors == sorted(set(neighbors))
        assert partition not in neighbors
        corners = partition.corners_q()
        for neighbor in neighbors:
            assert partition in domain.neighbors(neighbor)
            # Adjacent cells share at least one corner; grid corners sit one
            # step inside the far edge, hence the small tolerance.
            other = neighbor.corners_q()
            gaps = domain.pair_distance(
                np.repeat(corners, 4, axis=0), np.tile(other, (4, 1))
            )
            assert gaps.min() < 0.1

    def test_ring_two_contains_ring_one(self, domain, partition):
        one = set(domain.neighbors(partition, 1))
        two = set(domain.neighbors(partition, 2))
        assert one < two

    def test_lod_for_size(self, domain, partition):
        size = domain.cell_size_m(partition)
        assert domain.lod_for_size(size, partition) == partition.lod
        assert domain.lod_for_size(size / 2, partition) == partition.lod + 1
        assert domain.lod_for_size(size * 4, partition) == partition.lod - 2
        assert domain.lod_for_size(1e-6, partition) == domain.lod_num - 1


def test_flat_neighbor_counts_clip_at_extent():
    assert len(FLAT.neighbors(CellKey(0, 3, 0, 0))) == 3
    assert len(FLAT.neighbors(CellKey(0, 3, 0, 4))) == 5
    assert len(FLAT.neighbors(CellKey(0, 3, 4, 4))) == 8


def test_flat_meters_round_trip():
    xy = np.array([[0.0, 0.0], [1024.0, 512.25], [2047.99, 3.0]])
    back = FLAT.to_landscape_m(FLAT.to_canonical(xy))
    assert np.abs(back - xy).max() <= FLAT.step_m


def test_planet_cube_corner_has_seven_neighbors():
    # Three faces meet at a cube corner, so one of the 8 grid neighbors is
    # missing.
    assert len(PLANET.neighbors(CellKey(5, PARTITION_LOD, 0, 0))) == 7
    assert len(PLANET.neighbors(CellKey(4, PARTITION_LOD, 8191, 4000))) == 8


def test_planet_seam_neighbors_cross_faces():
    # +Z's u axis is +y, so its u = max edge borders the +Y face.
    seam = CellKey(4, PARTITION_LOD, 8191, 4000)
    faces = {n.space for n in PLANET.neighbors(seam)}
    assert faces == {4, 2}


def test_planet_direction_round_trip_and_grid_step():
    rng = np.random.default_rng(5)
    d = rng.normal(size=(5000, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    back = canonical_to_directions(directions_to_canonical(d))
    error_m = np.linalg.norm(back - d, axis=1).max() * EARTH_RADIUS_M
    assert error_m < 0.01


def test_planet_face_basis_matches_scene_planet():
    # Parsed rather than imported: engine.scene.planet needs the native lib.
    source = Path(__file__).resolve().parents[2] / "scene" / "planet.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    basis = next(
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Assign)
        and any(
            isinstance(t, ast.Name) and t.id == "_CUBE_FACE_BASIS"
            for t in node.targets
        )
    )
    assert isinstance(basis, ast.Call)
    assert np.array_equal(np.array(ast.literal_eval(basis.args[0])), FACE_BASIS)


def test_planet_cells_match_scene_map_to_tile():
    planet_module = pytest.importorskip(
        "engine.scene.planet", exc_type=ImportError
    )
    rng = np.random.default_rng(6)
    d = rng.normal(size=(3000, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    q = directions_to_canonical(d)
    for lod in (0, 5, PARTITION_LOD, 17):
        u, v = cell_uv(q, lod)
        expected = np.array(
            [planet_module.Planet.map_to_tile(x, lod) for x in d]
        )
        mismatched = np.any(
            expected != np.column_stack([q[:, 0], u, v]), axis=1
        )
        # Only points within half a grid step of a cell edge may differ.
        assert mismatched.sum() <= 1, (lod, d[mismatched])


def test_planet_latlon_round_trip():
    lat = np.array([31.2304, -33.86, 89.9999, -90.0, 0.0])
    lon = np.array([121.4737, 151.21, 10.0, 0.0, 180.0])
    back = PLANET.canonical_to_latlon(PLANET.latlon_to_canonical(lat, lon))
    assert np.abs(back[:4, 0] - lat[:4]).max() < 1e-6
    assert np.abs(back[:2, 1] - lon[:2]).max() < 1e-6


def test_domain_ids_are_stable():
    assert FLAT.domain_id == "flat:l2048.0:lod12"
    assert PLANET.domain_id == "planet:r6371000.0:lod17"
    assert PlanetDomain(6371000.5, 17).domain_id != PLANET.domain_id
    assert GRID_BITS == 30
