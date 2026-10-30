"""The quadtree tiles dressing bakes: a cube-sphere planet's (`PlanetTile`)
or a flat landscape's (`FlatTile`), both as the native `Landscape` tiles a
square chart, and the leaves each is baked at.

A tile maps its chart's grid into its frame (local_frame.py): the planet's
through the sphere into a `LocalFrame`, the landscape's by a shift into a
`FlatFrame`. Everything else, leaves, rings, cell centers and noise
coordinates, is the same quadtree arithmetic for both.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from engine.location.local_frame import FlatFrame, LocalFrame
from engine.location.osm_gis import GISFeature
from engine.location.placement.models import GENERIC_REGION, SemanticRegion
from engine.location.placement.noise import grid_meters


class Tile:
    """A tile (`lod`, `u_idx`, `v_idx`) of chart `space`, of a quadtree with
    `lod_num` lods whose leaves are `1 << resolution_power` cells across."""

    space: int
    lod: int
    u_idx: int
    v_idx: int
    lod_num: int
    resolution_power: int

    def grid_to_local(
        self, frame, lod: int, grid_u: np.ndarray, grid_v: np.ndarray
    ) -> np.ndarray:
        """Points of lod `lod`'s grid (tile corners at integers) in `frame`."""
        raise NotImplementedError

    def span_m(self, frame) -> float:
        """The chart's side in the meters its noise is keyed to."""
        raise NotImplementedError

    def ring(self, frame) -> np.ndarray:
        return self._ring(frame, self.lod, self.u_idx, self.v_idx)

    def generic_region(self, frame) -> SemanticRegion:
        return SemanticRegion(
            GENERIC_REGION,
            GISFeature(GENERIC_REGION, "synthetic", 0, {}, "polygon", []),
            ring=self.ring(frame),
        )

    def leaves(self) -> list[tuple[int, int]]:
        """Its leaf tiles' (u, v), u major; none above the leaf lod."""
        leaf_lod = self.lod_num - 1
        if self.lod > leaf_lod:
            return []
        span = 1 << (leaf_lod - self.lod)
        return [
            (leaf_u, leaf_v)
            for leaf_u in range(self.u_idx * span, (self.u_idx + 1) * span)
            for leaf_v in range(self.v_idx * span, (self.v_idx + 1) * span)
        ]

    def leaf_ring(self, leaf: tuple[int, int], frame) -> np.ndarray:
        return self._ring(frame, self.lod_num - 1, *leaf)

    def leaf_cells(
        self,
        leaf: tuple[int, int],
        frame,
        sample_resolution_power: int | None = None,
    ) -> np.ndarray:
        """A leaf's cell centers in `frame`, u fastest, at `1 <<
        sample_resolution_power` cells across (its full resolution when
        None)."""
        leaf_u, leaf_v = leaf
        resolution = 1 << self.resolution_power
        sample_resolution = 1 << (
            self.resolution_power
            if sample_resolution_power is None
            else sample_resolution_power
        )
        sample_step = resolution / sample_resolution
        cells = (
            np.arange(sample_resolution, dtype=np.float64) + 0.5
        ) * sample_step
        global_u = leaf_u * resolution + cells
        global_v = leaf_v * resolution + cells
        uu, vv = np.meshgrid(global_u, global_v, indexing="xy")
        max_lod = self.lod_num - 1 + self.resolution_power
        # C++ layer columns are `iv * resolution + iu`, so keep u as the
        # fastest varying coordinate when flattening.
        return self.grid_to_local(frame, max_lod, uu.ravel(), vv.ravel())

    def leaf_noise(
        self, leaf: tuple[int, int], frame
    ) -> tuple[np.ndarray, np.ndarray]:
        """A leaf's cell centers in noise meters (`Frame.noise_coords`)."""
        return grid_meters(
            *leaf, self.lod_num, self.resolution_power, self.span_m(frame)
        )

    def _ring(self, frame, lod: int, u_idx: int, v_idx: int) -> np.ndarray:
        corners = np.array(
            [
                [u_idx, v_idx],
                [u_idx + 1, v_idx],
                [u_idx + 1, v_idx + 1],
                [u_idx, v_idx + 1],
                [u_idx, v_idx],
            ],
            dtype=np.float64,
        )
        return self.grid_to_local(frame, lod, corners[:, 0], corners[:, 1])


@dataclass(frozen=True)
class PlanetTile(Tile):
    """A tile of cube face `fid`, in a `LocalFrame` on the planet."""

    fid: int
    lod: int
    u_idx: int
    v_idx: int
    lod_num: int
    resolution_power: int
    cube_face_basis: np.ndarray

    @property
    def space(self) -> int:
        return self.fid

    def grid_to_local(
        self,
        frame: LocalFrame,
        lod: int,
        grid_u: np.ndarray,
        grid_v: np.ndarray,
    ) -> np.ndarray:
        return _cube_face_grid_to_local(
            frame, self.fid, lod, grid_u, grid_v, self.cube_face_basis
        )

    def span_m(self, frame: LocalFrame) -> float:
        # A face's [-1, 1] spans 2 radii at its center (noise.face_meters).
        return 2.0 * frame.radius_m


@dataclass(frozen=True)
class FlatTile(Tile):
    """A tile of a flat landscape `length_m` across, in a `FlatFrame`. Its
    grid starts at the landscape's min corner, where C++ `Landscape`'s, which
    is centered, starts at `-length_m / 2`."""

    lod: int
    u_idx: int
    v_idx: int
    lod_num: int
    resolution_power: int
    length_m: float

    @property
    def space(self) -> int:
        return 0

    def grid_to_local(
        self,
        frame: FlatFrame,
        lod: int,
        grid_u: np.ndarray,
        grid_v: np.ndarray,
    ) -> np.ndarray:
        step = self.length_m / float(1 << lod)
        return frame.landscape_to_local(
            np.column_stack([grid_u * step, grid_v * step])
        )

    def span_m(self, frame: FlatFrame) -> float:
        return self.length_m


def _leaf_tile_cell_centers(
    frame: LocalFrame,
    fid: int,
    leaf_u: int,
    leaf_v: int,
    lod_num: int,
    resolution_power: int,
    cube_face_basis: np.ndarray,
    sample_resolution_power: int | None = None,
) -> np.ndarray:
    tile = PlanetTile(
        fid,
        lod_num - 1,
        leaf_u,
        leaf_v,
        lod_num,
        resolution_power,
        cube_face_basis,
    )
    return tile.leaf_cells((leaf_u, leaf_v), frame, sample_resolution_power)


def _cube_face_grid_to_local(
    frame: LocalFrame,
    fid: int,
    lod: int,
    grid_u: np.ndarray,
    grid_v: np.ndarray,
    cube_face_basis: np.ndarray,
) -> np.ndarray:
    denom = float(1 << lod)
    a = (grid_u / denom) * 2.0 - 1.0
    b = (grid_v / denom) * 2.0 - 1.0
    basis = cube_face_basis[fid]
    dirs = (
        a[:, None] * basis[0][None, :]
        + b[:, None] * basis[1][None, :]
        + basis[2][None, :]
    )
    dirs = dirs / np.linalg.norm(dirs, axis=1)[:, None]
    return frame.directions_to_local(dirs)


def tile_local_bounds(
    frame: LocalFrame,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    cube_face_basis: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    local_xy = tile_local_polygon(
        frame, fid, lod, u_idx, v_idx, cube_face_basis
    )
    return local_xy[:-1].min(axis=0), local_xy[:-1].max(axis=0)


def tile_local_polygon(
    frame: LocalFrame,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    cube_face_basis: np.ndarray,
) -> np.ndarray:
    """Tile (`lod`, `u_idx`, `v_idx`) of face `fid` as a closed ring in
    `frame`."""
    tile = PlanetTile(fid, lod, u_idx, v_idx, lod + 1, 0, cube_face_basis)
    return tile.ring(frame)
