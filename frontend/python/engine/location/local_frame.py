"""The frames dressing works in: local east/north meters around a
partition, on a planet sphere (`LocalFrame`) or a flat landscape
(`FlatFrame`).

Every lat/lon -> meters conversion in placement goes through a frame, so
OSM features, terrain tile cells, pcg charts and the native world agree to
float precision. The planet is a sphere of `radius_m`, not the WGS84
ellipsoid: lat/lon are treated as spherical coordinates, exactly as the
native `Planet` does.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike

from engine.location.osm_gis import GlobalPosition
from engine.pcg.domains.planet import (
    FACE_BASIS,
    _faces_of,
    directions_to_latlon,
    latlon_to_directions,
)

# The engine's Earth sphere. Frames never default to it: the radius must be
# the one the meters are consumed on (native `Planet`, pcg domain).
EARTH_RADIUS_M = 6_371_000.0


class SitePlane(Protocol):
    """The plane a site's points are sent on, as the client reads them back
    (road_mesh.h's RoadShape): `anchor` is the point the native surface
    keys the plane by (terrain_surface.h), `points` local meters as
    coordinates on the plane, the anchor at its origin."""

    anchor: np.ndarray

    def points(self, en: np.ndarray) -> np.ndarray: ...


class Frame(Protocol):
    """Local east/north meters around a partition.

    `noise_coords` are where the ground kernels' noise is keyed
    (ground_kernels.py): a chart space and meters within it, so leaves and
    every partition that reads the ground at a point agree.
    """

    def to_local(self, latlon: ArrayLike) -> np.ndarray: ...

    def to_latlon(self, en: ArrayLike) -> np.ndarray: ...

    def noise_coords(
        self, en: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]: ...

    def site_plane(self, anchor: np.ndarray) -> SitePlane: ...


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

    def directions(self, en: np.ndarray) -> np.ndarray:
        """The exact inverse of `directions_to_local`: unit directions from
        the planet's centre."""
        r = self.radius_m
        height = np.sqrt(r * r - np.sum(en * en, axis=1))
        points = en @ self._basis[:, :2].T + height[:, None] * self.up
        return points / r

    def noise_coords(
        self, en: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Each point's cube face and face meters, as `noise.face_meters`
        lays a face's [-1, 1] over 2 radii."""
        directions = self.directions(en)
        faces = _faces_of(directions)
        x = np.empty(faces.shape[0])
        y = np.empty(faces.shape[0])
        r = self.radius_m
        for fid in np.unique(faces):
            mine = faces == fid
            u_dir, v_dir, normal = FACE_BASIS[fid]
            d = directions[mine]
            k = d @ normal
            x[mine] = (d @ u_dir / k + 1.0) * r
            y[mine] = (d @ v_dir / k + 1.0) * r
        return faces, x, y

    def site_plane(self, anchor: np.ndarray) -> _SpherePlane:
        return _SpherePlane(self, anchor)


class _SpherePlane:
    """The plane tangent to the sphere at a site's anchor, with road_mesh.cpp's
    basis: east the z axis cross up, north up cross east. Points go on it by
    their direction from the planet's centre, so planes anchored apart meet
    exactly. Its anchor is the anchor's unit direction."""

    def __init__(self, frame: LocalFrame, anchor: np.ndarray):
        self._frame = frame
        up = frame.directions(anchor.reshape(1, 2))[0]
        east = np.cross(np.array([0.0, 0.0, 1.0]), up)
        if np.linalg.norm(east) < 1e-12:
            east = np.array([1.0, 0.0, 0.0])
        self.up = up
        self.anchor = up
        self.east = east / np.linalg.norm(east)
        self.north = np.cross(up, self.east)

    def points(self, en: np.ndarray) -> np.ndarray:
        d = self._frame.directions(en)
        q = d / (d @ self.up)[:, None] - self.up
        r = self._frame.radius_m
        return np.column_stack([r * (q @ self.east), r * (q @ self.north)])


@dataclass(frozen=True)
class FlatFrame:
    """Local meters on a flat landscape: landscape meters (from its min
    corner, as pcg's `FlatDomain`) less `origin_m`, the partition's center,
    on a landscape `length_m` across.

    Lat/lon reach the landscape through `projection`, an ENU frame whose
    origin sits at landscape point `projection_at_m`; a world without GIS
    input has none. Noise is keyed to landscape meters in space 0.
    """

    origin_m: tuple[float, float]
    projection: LocalFrame | None = None
    projection_at_m: tuple[float, float] = (0.0, 0.0)
    length_m: float = field(kw_only=True)

    def _offset(self) -> np.ndarray:
        if self.projection is None:
            raise ValueError("this flat frame has no lat/lon projection")
        return np.subtract(self.projection_at_m, self.origin_m)

    def landscape_to_local(self, xy: ArrayLike) -> np.ndarray:
        xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
        return xy - np.asarray(self.origin_m)

    def to_local(self, latlon: ArrayLike) -> np.ndarray:
        offset = self._offset()
        return self.projection.to_local(latlon) + offset

    def to_latlon(self, en: ArrayLike) -> np.ndarray:
        offset = self._offset()
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        return self.projection.to_latlon(en - offset)

    def noise_coords(
        self, en: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        xy = np.asarray(en, dtype=np.float64).reshape(-1, 2) + self.origin_m
        return np.zeros(xy.shape[0], np.int64), xy[:, 0], xy[:, 1]

    def site_plane(self, anchor: np.ndarray) -> _FlatPlane:
        anchor = np.asarray(anchor, dtype=np.float64).reshape(2)
        native = anchor + np.asarray(self.origin_m) - self.length_m / 2.0
        return _FlatPlane(anchor, native)


class _FlatPlane:
    """The landscape plane itself, anchored at a site, with road_mesh.cpp's
    basis the x and y axes. Its anchor is the site's point in the native
    `Landscape`'s meters, centered on its origin, at height 0."""

    def __init__(self, anchor: np.ndarray, native: np.ndarray):
        self._anchor = anchor
        self.anchor = np.array([native[0], native[1], 0.0])

    def points(self, en: np.ndarray) -> np.ndarray:
        return np.asarray(en, dtype=np.float64).reshape(-1, 2) - self._anchor
