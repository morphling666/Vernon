"""Local tangent-plane frame on the planet sphere.

Every lat/lon -> meters conversion in placement goes through `LocalFrame`, so
OSM features, terrain tile cells, pcg charts and the native `Planet` (which
maps `anchor_ecef + enu @ local` back onto its sphere) agree to float
precision. The planet is a sphere of `radius_m`, not the WGS84 ellipsoid:
lat/lon are treated as spherical coordinates, exactly as `Planet` does.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike

from engine.location.osm_gis import GlobalPosition
from engine.pcg.domains.planet import (
    directions_to_latlon,
    latlon_to_directions,
)

# The engine's Earth sphere. Frames never default to it: the radius must be
# the one the meters are consumed on (native `Planet`, pcg domain).
EARTH_RADIUS_M = 6_371_000.0


@dataclass(frozen=True)
class LocalFrame:
    """ENU tangent plane at `origin` on a sphere of `radius_m`.

    `to_local` is `(dir * R - up * R) @ [east, north]`; the dropped up
    component makes the origin's altitude irrelevant. `to_latlon` is its
    exact inverse (points are lifted back onto the sphere).
    """

    origin: GlobalPosition
    radius_m: float
    _basis: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        if self.radius_m <= 0.0:
            raise ValueError("radius_m must be positive")
        object.__setattr__(self, "_basis", self.origin.get_enu_basis())

    @property
    def basis(self) -> np.ndarray:
        """(3, 3) ECEF columns east, north, up."""
        return self._basis

    @property
    def up(self) -> np.ndarray:
        return self._basis[:, 2]

    def directions_to_local(self, dirs: ArrayLike) -> np.ndarray:
        dirs = np.asarray(dirs, dtype=np.float64).reshape(-1, 3)
        offset = (dirs - self.up) * self.radius_m
        return offset @ self._basis[:, :2]

    def to_local(self, latlon: ArrayLike) -> np.ndarray:
        """(N, 2) lat/lon degrees -> (N, 2) east/north meters."""
        arr = np.asarray(latlon, dtype=np.float64).reshape(-1, 2)
        if arr.shape[0] == 0:
            return np.zeros((0, 2), dtype=np.float64)
        return self.directions_to_local(
            latlon_to_directions(arr[:, 0], arr[:, 1])
        )

    def to_latlon(self, en: ArrayLike) -> np.ndarray:
        """(N, 2) east/north meters -> (N, 2) lat/lon degrees."""
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        r = self.radius_m
        sq = np.sum(en * en, axis=1)
        if np.any(sq >= r * r):
            raise ValueError("local point lies beyond the planet horizon")
        height = np.sqrt(r * r - sq)
        points = en @ self._basis[:, :2].T + height[:, None] * self.up
        return directions_to_latlon(points / r)
