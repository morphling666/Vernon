"""Cube-sphere planet, mirroring C++ `Planet` (exact gnomonic mapping)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from engine.pcg.domain import lod_from_ratio
from engine.pcg.grid import GRID_SIZE, CellKey, as_canonical

# Rows are (u_dir, v_dir, normal) per face; must equal
# `engine.scene.planet.Planet._CUBE_FACE_BASIS` and C++ `Planet`.
FACE_BASIS = np.array(
    [
        [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],  # +X
        [[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]],  # -X
        [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],  # +Y
        [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],  # -Y
        [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],  # +Z
        [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],  # -Z
    ]
)
_FACE_NORMAL_AXIS = np.array([0, 0, 1, 1, 2, 2])
_FACE_NORMAL_SIGN = np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])


def _faces_of(directions: np.ndarray) -> np.ndarray:
    # Same tie-break order as Planet.direction_to_face: x, then y, then z.
    absolute = np.abs(directions)
    ax, ay, az = absolute[:, 0], absolute[:, 1], absolute[:, 2]
    x_major = (ax >= ay) & (ax >= az)
    y_major = ~x_major & (ay >= az)
    faces = np.where(
        x_major,
        np.where(directions[:, 0] > 0, 0, 1),
        np.where(
            y_major,
            np.where(directions[:, 1] > 0, 2, 3),
            np.where(directions[:, 2] > 0, 4, 5),
        ),
    )
    return faces.astype(np.int64)


def face_ab_to_grid(ab: np.ndarray) -> np.ndarray:
    """Cube coordinates in [-1, 1] -> nearest grid index."""
    grid = np.rint((np.asarray(ab, dtype=np.float64) + 1.0) * (GRID_SIZE * 0.5))
    return np.clip(grid, 0, GRID_SIZE - 1).astype(np.int64)


def grid_to_face_ab(ij: np.ndarray) -> np.ndarray:
    # Exact in float64: integers below 2^31 and a power-of-two divisor.
    return (2.0 * np.asarray(ij, dtype=np.float64) - GRID_SIZE) / GRID_SIZE


def directions_to_canonical(directions: np.ndarray) -> np.ndarray:
    directions = np.asarray(directions, dtype=np.float64).reshape(-1, 3)
    faces = _faces_of(directions)
    basis = FACE_BASIS[faces]
    scale = directions[np.arange(len(faces)), _FACE_NORMAL_AXIS[faces]]
    scale = scale * _FACE_NORMAL_SIGN[faces]
    a = np.einsum("nk,nk->n", directions, basis[:, 0]) / scale
    b = np.einsum("nk,nk->n", directions, basis[:, 1]) / scale
    ij = face_ab_to_grid(np.stack([a, b], axis=1))
    return np.hstack([faces[:, None], ij])


def canonical_to_directions(q: np.ndarray) -> np.ndarray:
    q = as_canonical(q)
    basis = FACE_BASIS[q[:, 0]]
    ab = grid_to_face_ab(q[:, 1:])
    raw = ab[:, :1] * basis[:, 0] + ab[:, 1:] * basis[:, 1] + basis[:, 2]
    return raw / np.linalg.norm(raw, axis=1, keepdims=True)


def latlon_to_directions(
    lat_deg: np.ndarray, lon_deg: np.ndarray
) -> np.ndarray:
    lat = np.radians(np.asarray(lat_deg, dtype=np.float64))
    lon = np.radians(np.asarray(lon_deg, dtype=np.float64))
    cos_lat = np.cos(lat)
    return np.stack(
        [cos_lat * np.cos(lon), cos_lat * np.sin(lon), np.sin(lat)], axis=-1
    ).reshape(-1, 3)


def directions_to_latlon(directions: np.ndarray) -> np.ndarray:
    directions = np.asarray(directions, dtype=np.float64).reshape(-1, 3)
    lat = np.degrees(np.arcsin(np.clip(directions[:, 2], -1.0, 1.0)))
    lon = np.degrees(np.arctan2(directions[:, 1], directions[:, 0]))
    return np.stack([lat, lon], axis=1)


def _enu_basis(up: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    east = np.array([-up[1], up[0], 0.0])
    norm = np.linalg.norm(east)
    # At the poles longitude is undefined; any tangent east works.
    east = np.array([0.0, 1.0, 0.0]) if norm < 1e-12 else east / norm
    north = np.cross(up, east)
    return east, north / np.linalg.norm(north)


@dataclass(frozen=True)
class PlanetDomain:
    radius_m: float
    lod_num: int

    def __post_init__(self) -> None:
        if self.radius_m <= 0.0:
            raise ValueError("radius_m must be positive")
        if not 1 <= self.lod_num <= 30:
            raise ValueError("lod_num must be in [1, 30]")

    @property
    def domain_id(self) -> str:
        return f"planet:r{float(self.radius_m)!r}:lod{self.lod_num}"

    @property
    def spaces(self) -> tuple[int, ...]:
        return (0, 1, 2, 3, 4, 5)

    def cell_size_m(self, key: CellKey) -> float:
        corners = canonical_to_directions(key.corners_q()) * self.radius_m
        edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
        return float(edges.mean())

    def lod_for_size(self, size_m: float, partition: CellKey) -> int:
        return lod_from_ratio(
            partition.lod, self.cell_size_m(partition), size_m, self.lod_num
        )

    def neighbors(self, key: CellKey, ring: int = 1) -> list[CellKey]:
        """Probe cell centers one step away in this face's cube coordinates.

        Off-face probes still give a valid direction, which re-projects onto
        the adjacent face, so seams and corners need no adjacency table.
        """
        if ring < 1:
            raise ValueError("ring must be >= 1")
        side = float(1 << key.lod)
        steps = np.arange(-ring, ring + 1, dtype=np.float64)
        du, dv = np.meshgrid(steps, steps, indexing="ij")
        a = 2.0 * (key.u + du.ravel() + 0.5) / side - 1.0
        b = 2.0 * (key.v + dv.ravel() + 0.5) / side - 1.0
        basis = FACE_BASIS[key.space]
        raw = a[:, None] * basis[0] + b[:, None] * basis[1] + basis[2]
        q = directions_to_canonical(
            raw / np.linalg.norm(raw, axis=1, keepdims=True)
        )
        shift = 30 - key.lod
        found = {
            CellKey(int(face), key.lod, int(i >> shift), int(j >> shift))
            for face, i, j in q
        }
        found.discard(key)
        return sorted(found)

    def chart(self, partition: CellKey) -> PlanetChart:
        return PlanetChart(self, partition)

    def pair_distance(self, q_a: np.ndarray, q_b: np.ndarray) -> np.ndarray:
        chord = canonical_to_directions(q_a) - canonical_to_directions(q_b)
        return np.linalg.norm(chord, axis=1) * self.radius_m

    def latlon_to_canonical(
        self, lat_deg: np.ndarray, lon_deg: np.ndarray
    ) -> np.ndarray:
        return directions_to_canonical(latlon_to_directions(lat_deg, lon_deg))

    def canonical_to_latlon(self, q: np.ndarray) -> np.ndarray:
        return directions_to_latlon(canonical_to_directions(q))

    def parse_position(self, data: Mapping[str, Any]) -> np.ndarray:
        if set(data) != {"lat", "lon"}:
            raise ValueError(f"planet position needs exactly lat, lon: {data}")
        return self.latlon_to_canonical(
            np.array([float(data["lat"])]), np.array([float(data["lon"])])
        )


@dataclass(frozen=True)
class PlanetChart:
    """ENU tangent frame at the partition center.

    Matches the placement convention `(dir * R - anchor_ecef) @ enu`, dropping
    the up component; `quantize` is its exact inverse on the sphere.
    """

    domain: PlanetDomain
    owner: CellKey
    _up: np.ndarray = field(init=False, repr=False, compare=False)
    _east: np.ndarray = field(init=False, repr=False, compare=False)
    _north: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        up = canonical_to_directions(self.owner.center_q())[0]
        east, north = _enu_basis(up)
        object.__setattr__(self, "_up", up)
        object.__setattr__(self, "_east", east)
        object.__setattr__(self, "_north", north)

    @property
    def basis(self) -> np.ndarray:
        """(3, 3) ECEF columns east, north, up."""
        return np.stack([self._east, self._north, self._up], axis=1)

    @property
    def origin_latlon(self) -> tuple[float, float]:
        lat, lon = directions_to_latlon(self._up)[0]
        return float(lat), float(lon)

    def to_local(self, q: np.ndarray) -> np.ndarray:
        radius = self.domain.radius_m
        offset = canonical_to_directions(q) * radius - self._up * radius
        return np.stack([offset @ self._east, offset @ self._north], axis=1)

    def quantize(self, en: np.ndarray) -> np.ndarray:
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        radius = self.domain.radius_m
        planar = en[:, :1] * self._east + en[:, 1:2] * self._north
        sq = np.sum(en * en, axis=1)
        if np.any(sq >= radius * radius):
            raise ValueError("local point lies beyond the planet horizon")
        height = np.sqrt(radius * radius - sq) - radius
        points = self._up * radius + planar + height[:, None] * self._up
        return directions_to_canonical(points / radius)

    def cell_polygon(self, key: CellKey) -> np.ndarray:
        return self.to_local(key.corners_q())
