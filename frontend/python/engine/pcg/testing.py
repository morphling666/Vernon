"""Deterministic synthetic worlds for tests, property checks and benchmarks.

Kept in the package (not a test module) so worker processes can import it.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence

import numpy as np

from engine.pcg.domains.flat import FlatDomain
from engine.pcg.feature import Capability, Feature, GeomType
from engine.pcg.graphs.sites import SitesRunner
from engine.pcg.graphs.sites_spec import SitesSpec, parse_site_specs
from engine.pcg.grid import CellKey
from engine.pcg.keys import uniform
from engine.pcg.sources.basic import MemorySource
from engine.pcg.world import World

TOWN_DOMAIN = FlatDomain(4096.0, 14)
TOWN_PARTITION_LOD = 3  # 512 m partitions
TOWN_SPEC = {
    "max_move_m": 100,
    "sites": {
        "cubit_center": {
            "footprint_radius_m": 9,
            "footprint_label": "cubit_center",
            "density": {
                "levels": [
                    {"cell_m": 1024, "min_spacing_m": 400},
                    {"cell_m": 512, "threshold": 0.5, "min_spacing_m": 220},
                ],
                "min_urbanity": 0.1,
            },
            "candidates": [
                {"poi": {"amenity": ["pharmacy"]}},
                {"synthetic": {"samples_per_side": 4}},
            ],
            "scorers": {
                "tag_strength": 1.0,
                "walk_access": 0.6,
                "cell_center": 0.3,
                "clearance": 0.3,
            },
            "clearance_m": 3,
        },
        "mart": {
            "footprint_radius_m": 6,
            "footprint_label": "mart",
            "density": {
                "levels": [
                    {"cell_m": 512, "min_spacing_m": 200},
                    {"cell_m": 256, "threshold": 0.6, "min_spacing_m": 110},
                ],
                "min_urbanity": 0.15,
            },
            "candidates": [
                {"poi": {"shop": ["convenience", "supermarket"]}},
                {"synthetic": {"samples_per_side": 4}},
            ],
            "scorers": {
                "tag_strength": 1.0,
                "walk_access": 0.8,
                "cell_center": 0.2,
            },
            "clearance_m": 2,
        },
    },
}


def town_spec() -> SitesSpec:
    return parse_site_specs(TOWN_SPEC)


def _q(xy: Sequence[Sequence[float]]) -> np.ndarray:
    return TOWN_DOMAIN.to_canonical(np.asarray(xy, dtype=np.float64))


def _feature(source_id, kind, geom, xy, **tags) -> Feature:
    return Feature(source_id, kind, geom, _q(xy), tags)


def _square(cx: float, cy: float, half: float) -> list[tuple[float, float]]:
    return [
        (cx - half, cy - half),
        (cx + half, cy - half),
        (cx + half, cy + half),
        (cx - half, cy + half),
        (cx - half, cy - half),
    ]


def synthetic_town(
    lo: float = 1024.0,
    hi: float = 3072.0,
    seed: int = 7,
    dense_lo: float = 1664.0,
    dense_hi: float = 2432.0,
) -> list[Feature]:
    """Street grid (120 m, plus 60 m streets through a central band), block
    buildings, POIs, a hospital, a park and a motorway. Every street has a
    vertex at every crossing so the road graph is connected."""
    coarse = np.arange(lo, hi + 1e-9, 120.0)
    fine = np.arange(dense_lo, dense_hi + 1e-9, 60.0)
    lines = np.unique(np.round(np.concatenate([coarse, fine]), 6))
    features: list[Feature] = []
    for k, x in enumerate(lines):
        highway = "secondary" if k % 6 == 0 else "residential"
        for prefix, points in (
            ("v", [(x, y) for y in lines]),
            ("h", [(y, x) for y in lines]),
        ):
            features.append(
                _feature(
                    f"{prefix}{k:03d}",
                    "road",
                    GeomType.LINE,
                    points,
                    highway=highway,
                )
            )
    features.append(
        _feature(
            "motorway",
            "road",
            GeomType.LINE,
            [(lo - 200.0, lo + 30.0), (hi + 200.0, lo + 30.0)],
            highway="motorway",
        )
    )
    cells = 0.5 * (lines[1:] + lines[:-1])
    rand = uniform(seed, np.arange(cells.size * cells.size * 4))
    i = 0
    for cx in cells:
        for cy in cells:
            r0, r1, r2, r3 = rand[i : i + 4]
            i += 4
            block = (cx - lines[lines < cx].max()) * 2.0
            if r0 < 0.15:
                continue
            half = 0.3 * block * (0.6 + 0.4 * r1)
            features.append(
                _feature(
                    f"b{i:05d}",
                    "building",
                    GeomType.POLYGON,
                    _square(cx, cy, half),
                    building="house" if r2 < 0.2 else "yes",
                )
            )
            if r3 < 0.05:
                features.append(
                    _feature(
                        f"shop{i:05d}",
                        "poi",
                        GeomType.POINT,
                        [(cx, cy)],
                        shop="convenience",
                    )
                )
            elif r3 > 0.985:
                features.append(
                    _feature(
                        f"pharm{i:05d}",
                        "poi",
                        GeomType.POINT,
                        [(cx + half * 0.5, cy)],
                        amenity="pharmacy",
                    )
                )
    centre = 0.5 * (dense_lo + dense_hi)
    features.append(
        _feature(
            "hospital",
            "landuse",
            GeomType.POLYGON,
            _square(centre + 90.0, centre + 90.0, 80.0),
            amenity="hospital",
        )
    )
    features.append(
        _feature(
            "park",
            "landuse",
            GeomType.POLYGON,
            _square(centre - 300.0, centre + 200.0, 55.0),
            leisure="park",
        )
    )
    return features


def town_world(
    features: Iterable[Feature] | None = None,
    capabilities: Iterable[Capability] | None = None,
    real_world: bool = True,
) -> World:
    source = MemorySource.of(
        synthetic_town() if features is None else features,
        capabilities=capabilities,
    )
    return World(
        "town", 11, real_world, TOWN_DOMAIN, TOWN_PARTITION_LOD, source
    )


TOWN_CENTER = CellKey(0, TOWN_PARTITION_LOD, 3, 3)


def town_block(center: CellKey = TOWN_CENTER) -> list[CellKey]:
    return sorted([center, *TOWN_DOMAIN.neighbors(center, 1)])


def town_runner() -> SitesRunner:
    """A fresh runner of the town."""
    return SitesRunner(town_world(), town_spec())


def bake_hashes(partitions: Sequence[str]) -> dict[str, str]:
    """Process-pool worker: bake partitions with a fresh runner."""
    runner = town_runner()
    return {p: runner.run(CellKey.parse(p)).outputs_hash() for p in partitions}
