"""The continuum's materials and their sampling into material points (architecture.md 7.3).

A body of continuum material is points filling a region, a fixed count per grid cell at the cooked spacing, each
carrying an equal share of its cell's volume and mass. The materials' rows are `continuum.MAT_*`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence, Union

import numpy as np

from .continuum import CLAY, ELASTIC, LIQUID, MATERIAL_FIELDS, SAND, SNOW


def _lame(young: float, poisson: float) -> tuple[float, float]:
    return young / (2.0 * (1.0 + poisson)), young * poisson / (
        (1.0 + poisson) * (1.0 - 2.0 * poisson)
    )


@dataclass(frozen=True)
class Elastic:
    """Fixed corotated elasticity of Young's modulus `young` (Pa) and Poisson's ratio `poisson`."""

    young: float = 1.0e5
    poisson: float = 0.3
    density: float = 1000.0

    def row(self) -> np.ndarray:
        mu, lam = _lame(self.young, self.poisson)
        return np.array([ELASTIC, mu, lam, 0.0, 0.0, 0.0, 0.0])

    def wave_speed(self) -> float:
        mu, lam = _lame(self.young, self.poisson)
        return float(np.sqrt((lam + 2.0 * mu) / self.density))


@dataclass(frozen=True)
class Liquid:
    """A weakly compressible liquid of bulk modulus `bulk` (Pa), Tait exponent `exponent` and dynamic viscosity
    `viscosity` (Pa s). Its sound speed `sqrt(bulk / density)` bounds the substep, so the bulk modulus trades
    compressibility for speed: 1e5 Pa keeps water within a few percent of its volume under a meter of depth."""

    bulk: float = 1.0e5
    density: float = 1000.0
    viscosity: float = 1.0e-3
    exponent: float = 7.0

    def row(self) -> np.ndarray:
        return np.array(
            [LIQUID, self.viscosity, self.bulk, self.exponent, 0.0, 0.0, 0.0]
        )

    def wave_speed(self) -> float:
        return float(np.sqrt(self.bulk / self.density))


@dataclass(frozen=True)
class Sand:
    """Cohesionless Mohr-Coulomb sand of friction angle `friction_angle` (degrees) on Hencky elasticity, flowing
    without dilatancy."""

    young: float = 3.5e5
    poisson: float = 0.3
    density: float = 1600.0
    friction_angle: float = 30.0

    def row(self) -> np.ndarray:
        mu, lam = _lame(self.young, self.poisson)
        return np.array(
            [
                SAND,
                mu,
                lam,
                np.sin(np.radians(self.friction_angle)),
                0.0,
                0.0,
                0.0,
            ]
        )

    def wave_speed(self) -> float:
        mu, lam = _lame(self.young, self.poisson)
        return float(np.sqrt((lam + 2.0 * mu) / self.density))


@dataclass(frozen=True)
class Snow:
    """Stomakhin et al. 2013 snow: fixed corotated elasticity hardened by `exp(hardening (1 - Jp))`, at most by
    `hardest`, yielding past `compression` and `stretch` of critical strain. Hardening raises the wave speed and so
    shortens the substep; `hardest` bounds it, and snow compacted further stops hardening."""

    young: float = 1.4e5
    poisson: float = 0.2
    density: float = 400.0
    hardening: float = 10.0
    compression: float = 2.5e-2
    stretch: float = 7.5e-3
    hardest: float = 4.0

    def row(self) -> np.ndarray:
        mu, lam = _lame(self.young, self.poisson)
        return np.array(
            [
                SNOW,
                mu,
                lam,
                self.hardening,
                self.compression,
                self.stretch,
                self.hardest,
            ]
        )

    def wave_speed(self) -> float:
        mu, lam = _lame(self.young, self.poisson)
        return float(np.sqrt(self.hardest * (lam + 2.0 * mu) / self.density))


@dataclass(frozen=True)
class Clay:
    """Von Mises clay, mud or dough: Hencky elasticity yielding where the norm of its deviatoric stress reaches
    `yield_stress` (Pa), keeping its new shape."""

    young: float = 2.0e5
    poisson: float = 0.3
    density: float = 1500.0
    yield_stress: float = 2.0e3

    def row(self) -> np.ndarray:
        mu, lam = _lame(self.young, self.poisson)
        return np.array([CLAY, mu, lam, self.yield_stress, 0.0, 0.0, 0.0])

    def wave_speed(self) -> float:
        mu, lam = _lame(self.young, self.poisson)
        return float(np.sqrt((lam + 2.0 * mu) / self.density))


Material = Union[Elastic, Liquid, Sand, Snow, Clay]


@dataclass(frozen=True)
class ContinuumBody:
    """Points of one material filling a region (`box_points`, `mesh_points`), moving at `velocity`."""

    points: np.ndarray
    material: Material
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class CookedContinuum:
    """Material points and their materials: each point's position, velocity, mass, rest volume and material row,
    the grid's spacing and origin, and the fastest wave any material carries."""

    positions: np.ndarray
    velocities: np.ndarray
    mass: np.ndarray
    volume: np.ndarray
    material: np.ndarray
    materials: np.ndarray
    spacing: float
    origin: np.ndarray
    wave_speed: float

    @property
    def points(self) -> int:
        return int(self.positions.shape[0])


def box_points(low, high, spacing: float, per_axis: int = 2) -> np.ndarray:
    """Points filling the box from `low` to `high`, `per_axis` per grid spacing along each axis, at the centers of
    a regular lattice."""
    low = np.asarray(low, dtype=np.float64)
    high = np.asarray(high, dtype=np.float64)
    step = spacing / per_axis
    counts = np.maximum(np.round((high - low) / step).astype(np.int64), 1)
    axes = [
        low[k] + (np.arange(counts[k]) + 0.5) * (high[k] - low[k]) / counts[k]
        for k in range(3)
    ]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)
    return grid.reshape(-1, 3)


def mesh_points(
    vertices, triangles, spacing: float, per_axis: int = 2
) -> np.ndarray:
    """The lattice points of `box_points` over a closed mesh's bounds that lie inside it (winding number above
    1/2)."""
    from .. import libvcore

    vertices = np.asarray(vertices, dtype=np.float64)
    triangles = np.asarray(triangles, dtype=np.int64)
    candidates = box_points(
        vertices.min(axis=0), vertices.max(axis=0), spacing, per_axis
    )
    winding = libvcore.deformables.winding_numbers(
        candidates, vertices, triangles
    )
    return candidates[winding > 0.5]


def cook_continuum(
    bodies: Sequence[ContinuumBody], spacing: float, per_axis: int = 2
) -> CookedContinuum:
    """The bodies' points with `per_axis ** 3` per grid cell of side `spacing`, each with that share of a cell's
    volume; the grid's origin on a node near the points' middle."""
    if not bodies:
        raise ValueError("a continuum holds at least one body")
    materials: list[Material] = []
    index: list[np.ndarray] = []
    for body in bodies:
        if body.material not in materials:
            materials.append(body.material)
        index.append(
            np.full(
                len(body.points), materials.index(body.material), dtype=np.int32
            )
        )
    positions = np.concatenate(
        [np.asarray(b.points, dtype=np.float64).reshape(-1, 3) for b in bodies]
    )
    velocities = np.concatenate(
        [
            np.tile(
                np.asarray(b.velocity, dtype=np.float64), (len(b.points), 1)
            )
            for b in bodies
        ]
    )
    material = np.concatenate(index)
    volume = np.full(positions.shape[0], spacing**3 / per_axis**3)
    density = np.array([m.density for m in materials])[material]
    middle = 0.5 * (positions.min(axis=0) + positions.max(axis=0))
    return CookedContinuum(
        positions=positions,
        velocities=velocities,
        mass=density * volume,
        volume=volume,
        material=material,
        materials=np.stack([m.row() for m in materials]).reshape(
            -1, MATERIAL_FIELDS
        ),
        spacing=float(spacing),
        origin=np.round(middle / spacing) * spacing,
        wave_speed=max(m.wave_speed() for m in materials),
    )
