"""Timing benchmark for the OSM region bake (`Planet.place_osm_region`).

This is the heavy part of `VisionService.bake_osm_region`: the OSM fetch is a
separate (cached/network) cost, but the *bake* itself is
`Planet.place_osm_region`, which runs the pure-Python scatter
(`scatter_region`) plus the native `addMesh`/`commit` marshalling. We want
that to be fast, so this test builds a representative dense urban chunk and
reports a per-phase timing breakdown.

Run it (with stdout shown) via:

    pytest engine/scene/tests/test_planet_bake.py -s

Tune the workload / iterations with env vars:
    VERNON_BAKE_ITERS      (default 5)
    VERNON_BAKE_BUILDINGS  (default 18 -> an 18x18 grid)
"""

import math
import os
import statistics
import tempfile
import time
import unittest

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import scatter_region

EARTH_RADIUS = 6371000
_ANCHOR = GlobalPosition(30.0, 120.0, 0.0)
_M_PER_DEG = math.pi * 6_378_137.0 / 180.0
_COS_LAT = math.cos(math.radians(_ANCHOR.latitude))


def _to_lonlat(east_m: float, north_m: float) -> tuple[float, float]:
    lat = _ANCHOR.latitude + north_m / _M_PER_DEG
    lon = _ANCHOR.longitude + east_m / (_M_PER_DEG * _COS_LAT)
    return (lat, lon)


def _square(kind, osm_id, tags, e0, n0, e1, n1) -> GISFeature:
    corners = [(e0, n0), (e0, n1), (e1, n1), (e1, n0), (e0, n0)]
    coords = [_to_lonlat(e, n) for e, n in corners]
    return GISFeature(kind, "way", osm_id, tags, "polygon", coords)


def _line(kind, osm_id, tags, pts) -> GISFeature:
    coords = [_to_lonlat(e, n) for e, n in pts]
    return GISFeature(kind, "way", osm_id, tags, "line", coords)


def _build_urban_chunk(grid: int) -> list[GISFeature]:
    """A plausibly dense ~700 m chunk: building grid + roads + parks + water.

    `grid` is the side of the building grid (grid*grid footprints). The other
    feature counts scale with it so the workload stays representative.
    """
    features: list[GISFeature] = []
    oid = 1
    step = 40.0  # meters between building cells
    span = grid * step

    # Building grid: ~15 x 10 m footprints, a few tall enough to be landmarks.
    for i in range(grid):
        for j in range(grid):
            e0 = i * step
            n0 = j * step
            levels = 8 if (i + j) % 23 == 0 else 3
            features.append(
                _square(
                    "building",
                    oid,
                    {"building": "yes", "building:levels": str(levels)},
                    e0,
                    n0,
                    e0 + 15.0,
                    n0 + 10.0,
                )
            )
            oid += 1

    # Road grid every 4 cells, both directions.
    for i in range(0, grid, 4):
        x = i * step + 20.0
        features.append(
            _line(
                "road", oid, {"highway": "residential"}, [(x, 0.0), (x, span)]
            )
        )
        oid += 1
        y = i * step + 20.0
        features.append(
            _line(
                "road", oid, {"highway": "residential"}, [(0.0, y), (span, y)]
            )
        )
        oid += 1

    # A handful of green polygons (parks / forest / grass) that get scattered.
    green_specs = [
        ("forest", {"landuse": "forest"}),
        ("park", {"leisure": "park"}),
        ("grass", {"landuse": "grass"}),
        ("garden", {"leisure": "garden"}),
    ]
    for k, (_, tags) in enumerate(green_specs):
        e0 = (k % 2) * span * 0.5 + 30.0
        n0 = (k // 2) * span * 0.5 + 30.0
        features.append(
            _square("landuse", oid, tags, e0, n0, e0 + 120.0, n0 + 120.0)
        )
        oid += 1

    # One water body.
    features.append(
        _square(
            "water",
            oid,
            {"natural": "water"},
            span * 0.6,
            span * 0.6,
            span * 0.6 + 90.0,
            span * 0.6 + 90.0,
        )
    )
    return features


class PlaceOsmRegionPerfTest(unittest.TestCase):
    def setUp(self):
        try:
            from engine.scene.planet import Planet
        except ImportError as exc:  # native libvcore not built
            self.skipTest(f"native libvcore unavailable: {exc!r}")
        self._Planet = Planet
        self._iters = int(os.environ.get("VERNON_BAKE_ITERS", "5"))
        self._grid = int(os.environ.get("VERNON_BAKE_BUILDINGS", "18"))
        self._features = _build_urban_chunk(self._grid)
        self._tile_index = self._Planet.get_tile_index(_ANCHOR, 13)

    def _fresh_planet(self, parent: str):
        # Fresh planet (in its OWN storage subdir) per run so native buffers /
        # on-disk chunk state don't accumulate across iterations and skew the
        # timing. Sharing one storage dir across instances also crashes the
        # native side, so each planet must get a unique directory.
        storage = tempfile.mkdtemp(dir=parent)
        return self._Planet(EARTH_RADIUS, 17, 8, storage)

    def test_place_osm_region_timing(self):
        features = self._features
        scatter_ms: list[float] = []
        place_ms: list[float] = []
        mesh_count = 0

        with tempfile.TemporaryDirectory() as parent:
            # Warm-up (JIT/native caches, first-touch allocations) excluded.
            warm = self._fresh_planet(parent)
            warm.place_osm_region(
                features, _ANCHOR, self._tile_index, region_seed=1
            )

            for it in range(self._iters):
                t0 = time.perf_counter()
                result = scatter_region(features, _ANCHOR)
                scatter_ms.append(1000.0 * (time.perf_counter() - t0))
                mesh_count = len(result.meshes)

                planet = self._fresh_planet(parent)
                t1 = time.perf_counter()
                planet.place_osm_region(
                    features, _ANCHOR, self._tile_index, region_seed=it
                )
                place_ms.append(1000.0 * (time.perf_counter() - t1))

        native_ms = [p - s for p, s in zip(place_ms, scatter_ms, strict=True)]
        print(
            "\n[bake-perf] "
            f"features={len(features)} meshes={mesh_count} "
            f"iters={self._iters}\n"
            f"  scatter_region (python): "
            f"min={min(scatter_ms):.1f} mean={statistics.mean(scatter_ms):.1f} "
            f"max={max(scatter_ms):.1f} ms\n"
            f"  place_osm_region (total): "
            f"min={min(place_ms):.1f} mean={statistics.mean(place_ms):.1f} "
            f"max={max(place_ms):.1f} ms\n"
            f"  native addMesh+commit (~total-scatter): "
            f"mean={statistics.mean(native_ms):.1f} ms"
        )

        # Sanity only: the bake ran and produced meshes. No hard time bound
        # here (hardware-dependent); read the printed numbers to optimize.
        self.assertGreater(mesh_count, 0)
        self.assertTrue(all(t >= 0.0 for t in place_ms))

    def test_place_osm_region_phase_breakdown(self):
        """Per-phase native timing for the polygon-rasterization layer path.

        `place_osm_region` does, in order: scatter (python) -> addLayerPolygon
        (stash N rings) -> addMesh (stash N instances) -> commit (bin + create
        chunks + rasterize layer polygons into the cell grid + height
        flood-fill + serialize). Here we replicate those steps against the raw
        `planet._impl` so each phase is timed independently — the layer
        rasterization is now folded into `commit`, so the headline number to
        watch is `commit` vs the old point-cloud bake.
        """
        features = self._features
        lat, lon, alt = _ANCHOR.latitude, _ANCHOR.longitude, _ANCHOR.altitude
        scatter_ms: list[float] = []
        add_layer_ms: list[float] = []
        add_mesh_ms: list[float] = []
        commit_full_ms: list[float] = []
        commit_mesh_only_ms: list[float] = []
        commit_layer_only_ms: list[float] = []
        meshes = polys = ring_verts = 0
        chunks_full = chunks_mesh = chunks_layer = 0

        with tempfile.TemporaryDirectory() as parent:
            warm = self._fresh_planet(parent)
            warm.place_osm_region(
                features, _ANCHOR, self._tile_index, region_seed=1
            )

            for it in range(self._iters):
                t0 = time.perf_counter()
                result = scatter_region(features, _ANCHOR, region_seed=it)
                scatter_ms.append(1000.0 * (time.perf_counter() - t0))

                rings = [
                    (label, int(priority), ring)
                    for label, priority, ring in result.layer_polygons.polygons
                    if ring.shape[0] >= 3
                ]
                meshes = len(result.meshes)
                polys = len(rings)
                ring_verts = sum(r.shape[0] for _, _, r in rings)

                # (1) Full bake: layers + meshes, one planet.
                impl = self._fresh_planet(parent)._impl
                t1 = time.perf_counter()
                for label, priority, ring in rings:
                    impl.addLayerPolygon(label, priority, ring.T)
                add_layer_ms.append(1000.0 * (time.perf_counter() - t1))
                t2 = time.perf_counter()
                for mesh in result.meshes:
                    impl.addMesh(
                        mesh.label, mesh.center, mesh.size_scale, mesh.yaw
                    )
                add_mesh_ms.append(1000.0 * (time.perf_counter() - t2))
                t3 = time.perf_counter()
                chunks_full = len(
                    impl.commitTile(
                        lat,
                        lon,
                        alt,
                        self._tile_index.fid,
                        self._tile_index.lod,
                        self._tile_index.u_idx,
                        self._tile_index.v_idx,
                    )
                )
                commit_full_ms.append(1000.0 * (time.perf_counter() - t3))

                # (2) Mesh-only commit (no layer polygons) — isolates the
                # chunk-alloc + height flood-fill + serialize cost.
                impl_m = self._fresh_planet(parent)._impl
                for mesh in result.meshes:
                    impl_m.addMesh(
                        mesh.label, mesh.center, mesh.size_scale, mesh.yaw
                    )
                t4 = time.perf_counter()
                chunks_mesh = len(impl_m.commit(lat, lon, alt))
                commit_mesh_only_ms.append(1000.0 * (time.perf_counter() - t4))

                # (3) Layer-only commit (no meshes) — isolates rasterization +
                # the chunks it forces resident.
                impl_l = self._fresh_planet(parent)._impl
                for label, priority, ring in rings:
                    impl_l.addLayerPolygon(label, priority, ring.T)
                t5 = time.perf_counter()
                chunks_layer = len(
                    impl_l.commitTile(
                        lat,
                        lon,
                        alt,
                        self._tile_index.fid,
                        self._tile_index.lod,
                        self._tile_index.u_idx,
                        self._tile_index.v_idx,
                    )
                )
                commit_layer_only_ms.append(1000.0 * (time.perf_counter() - t5))

        def _fmt(name: str, samples: list[float]) -> str:
            return (
                f"  {name:<28} "
                f"min={min(samples):7.2f} mean={statistics.mean(samples):7.2f} "
                f"max={max(samples):7.2f} ms"
            )

        print(
            "\n[bake-phase] "
            f"features={len(features)} meshes={meshes} "
            f"layer_polys={polys} ring_verts={ring_verts} iters={self._iters}\n"
            f"  chunks: full={chunks_full} mesh_only={chunks_mesh} "
            f"layer_only={chunks_layer}\n"
            + _fmt("scatter_region (python)", scatter_ms)
            + "\n"
            + _fmt("addLayerPolygon (stash)", add_layer_ms)
            + "\n"
            + _fmt("addMesh (stash)", add_mesh_ms)
            + "\n"
            + _fmt("commit FULL (layer+mesh)", commit_full_ms)
            + "\n"
            + _fmt("commit mesh-only", commit_mesh_only_ms)
            + "\n"
            + _fmt("commit layer-only", commit_layer_only_ms)
        )

        self.assertGreater(chunks_full, 0)
        self.assertGreater(polys, 0)


if __name__ == "__main__":
    unittest.main()
