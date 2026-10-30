"""A flat landscape baked a partition tile at a time into the native
`Landscape`'s storage, as `Planet` bakes a cube-sphere's."""

import numpy as np
from engine.lib_loader import libvcore
from engine.location.local_frame import FlatFrame, LocalFrame
from engine.location.placement import FlatTile
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.grid import CellKey
from engine.scene.world import TileIndex, TileWorld


class FlatWorld(TileWorld):
    """A square landscape `length_m` across, of one chart: its tiles are
    (0, lod, u, v), and each tile's frame is a `FlatFrame` at its center.

    Landscape meters run from its min corner, as pcg's `FlatDomain`, where
    the native `Landscape` is centered on its origin; `_commit` converts.
    Lat/lon input reaches the landscape through `projection`, an ENU frame
    whose origin sits at landscape point `projection_at_m` (the landscape's
    center when None); a world built without one takes no GIS features.
    """

    def __init__(
        self,
        length_m: float,
        lod_num: int = 17,
        resolution_power: int = 8,
        storage_path: str = "./",
        *,
        projection: LocalFrame | None = None,
        projection_at_m: tuple[float, float] | None = None,
    ):
        self._length_m = float(length_m)
        self._projection = projection
        self._projection_at_m = (
            (self._length_m / 2.0, self._length_m / 2.0)
            if projection_at_m is None
            else (float(projection_at_m[0]), float(projection_at_m[1]))
        )
        self._init_world(
            libvcore.PyLandscape(
                self._length_m, lod_num, resolution_power, storage_path
            ),
            lod_num,
            resolution_power,
            storage_path,
        )

    @property
    def length_m(self) -> float:
        return self._length_m

    def tile_center_m(self, tile_index: TileIndex) -> tuple[float, float]:
        step = self._length_m / float(1 << tile_index.lod)
        return (
            (tile_index.u_idx + 0.5) * step,
            (tile_index.v_idx + 0.5) * step,
        )

    def get_tile_index(self, xy_m: np.ndarray, lod: int) -> TileIndex:
        """The tile of `lod` at landscape point `xy_m`, clamped to it."""
        tiles = 1 << lod
        u, v = np.clip(
            np.floor(
                np.asarray(xy_m, dtype=np.float64) / self._length_m * tiles
            ),
            0,
            tiles - 1,
        ).astype(int)
        return TileIndex(0, lod, int(u), int(v), 0)

    def local_frame(self, tile_index: TileIndex) -> FlatFrame:
        return FlatFrame(
            self.tile_center_m(tile_index),
            self._projection,
            self._projection_at_m,
            length_m=self._length_m,
        )

    def tile(self, tile_index: TileIndex) -> FlatTile:
        return FlatTile(
            tile_index.lod,
            tile_index.u_idx,
            tile_index.v_idx,
            self._lod_num,
            self._resolution_power,
            self._length_m,
        )

    def _commit(
        self, frame: FlatFrame, tile_index: TileIndex
    ) -> list[tuple[int, int, int, int]]:
        half = self._length_m / 2.0
        return self._impl.commit(
            frame.origin_m[0] - half, frame.origin_m[1] - half
        )

    def _chart_folder(self, fid: int) -> str:
        return f"surface{fid}"

    def check_domain(self, domain) -> None:
        if not (
            isinstance(domain, FlatDomain) and domain.length_m == self._length_m
        ):
            raise ValueError(
                f"{domain} is not a flat domain {self._length_m} m across"
            )

    def canonical_to_local(self, frame: FlatFrame, q: np.ndarray) -> np.ndarray:
        domain = FlatDomain(self._length_m, self._lod_num)
        return frame.landscape_to_local(domain.to_landscape_m(q))

    def chart_yaw(
        self, domain: FlatDomain, partition: CellKey, frame: FlatFrame
    ) -> float:
        # A flat chart's axes are the landscape's, as the frame's are.
        return 0.0
