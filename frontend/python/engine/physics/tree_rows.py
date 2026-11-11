"""A scene's articulations as the rows of one batch in which every row has its own template (`kernels.py`, EXACT 0).

The rows are split into cap classes of ascending lanes: class `c` owns rows `[start_c, start_c + rows_c)`, each of
at most `lanes_c` links and dofs, and its launches are specialized on LANES = LINK_CAP = DOF_CAP = `lanes_c`. The
storages' extents are the largest class's, so every row has the same stride and the islands index a tree by its row
alone. An articulation takes the lowest free row of the smallest class it fits, else of the next larger one, and
keeps that row until it is removed: rows never move, so its proxies' link column stays valid.

A row has no ground of its own: its links touch the world through their proxies' shapes in the scene's pools.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from functools import cache

import numpy as np
import vernon_dsl as vd

from . import kernels as k
from .model import LOOP_ROWS, TOPOLOGY_TYPES, numpy_dtype, topology_row
from .pools import Handle
from .reference import assemble
from .spatial import DOFS, REAL
from .template import MAT_FIELDS, WorldTemplate

# The classes' lanes; a class's rows take templates of up to its lanes links and dofs.
CLASS_LANES = (16, 32, 64)
# Loop closures per row.
ROW_LOOPS = 4
# Rows have no contacts of their own, so the cone only sizes the kernels' empty contact storage.
ROW_CONE = 3


@dataclass(frozen=True)
class RowLayout:
    """The classes as `(lanes, rows)` of ascending lanes, and the extents every row shares."""

    real: object
    classes: tuple[tuple[int, int], ...]
    loops: int = ROW_LOOPS

    def __post_init__(self) -> None:
        lanes = [lane for lane, _ in self.classes]
        if not self.classes or any(rows < 1 for _, rows in self.classes):
            raise ValueError(
                "a row layout has at least one class, each of at least one row"
            )
        if any(lane not in CLASS_LANES for lane in lanes) or lanes != sorted(
            set(lanes)
        ):
            raise ValueError(
                f"a row layout's classes have ascending lanes from {CLASS_LANES}"
            )
        if self.loops < 0:
            raise ValueError(
                "a row takes a non-negative number of loop closures"
            )

    @property
    def worlds(self) -> int:
        return sum(rows for _, rows in self.classes)

    @property
    def cap(self) -> int:
        return self.classes[-1][0]

    @property
    def starts(self) -> tuple[int, ...]:
        return tuple(
            int(start)
            for start in np.cumsum([0] + [rows for _, rows in self.classes])[
                :-1
            ]
        )

    @property
    def sizes(self) -> dict[str, int]:
        cap = self.cap
        loop_rows = max(LOOP_ROWS.values()) * self.loops
        # Per row at most a joint stop's two rows per link and a dry friction row per dof, besides its loops' rows.
        constraints = 2 * cap + cap + loop_rows
        return {
            "links": cap,
            "dofs": cap,
            # A ball joint's 4 entries for its 3 dofs is the most a joint takes beyond its dofs.
            "configs": cap + cap // 3,
            "shapes": 1,
            "loops": max(self.loops, 1),
            "contacts": 1,
            "constraints": constraints,
            "rows": constraints,
            "dense_rows": max(loop_rows, 1),
            "cone": ROW_CONE,
            "imus": 0,
            "rays": 0,
        }

    @property
    def specializations(self) -> dict:
        sizes = self.sizes
        return {
            REAL: self.real,
            k.LINKS: sizes["links"],
            DOFS: sizes["dofs"],
            k.CONFIGS: sizes["configs"],
            k.SHAPES: sizes["shapes"],
            k.LOOPS: sizes["loops"],
            k.CONTACTS: sizes["contacts"],
            k.CONSTRAINTS: sizes["constraints"],
            k.ROWS: sizes["rows"],
            k.DENSE_ROWS: sizes["dense_rows"],
            k.TRIANGLE: sizes["dofs"] * (sizes["dofs"] + 1) // 2,
            k.CONE_SIZE: ROW_CONE,
            k.WORLDS: self.worlds,
            k.GROUND: 0,
            k.IMUS: 0,
            k.RAYS: 0,
            k.EXACT: 0,
        }

    def launches(self) -> tuple[tuple[int, int, dict], ...]:
        """Per class its first row, its rows and its launches' specializations."""
        shared = self.specializations
        return tuple(
            (
                start,
                rows,
                {**shared, k.LANES: lanes, k.LINK_CAP: lanes, k.DOF_CAP: lanes},
            )
            for start, (lanes, rows) in zip(
                self.starts, self.classes, strict=True
            )
        )

    def fits(self, template: WorldTemplate) -> int:
        """The first class `template` fits; raises ValueError when it fits none."""
        size = max(template.link_count, template.dof_count)
        if len(template.loops) > self.loops:
            raise ValueError(f"a row takes at most {self.loops} loop closures")
        for index, (lanes, _) in enumerate(self.classes):
            if size <= lanes:
                return index
        raise ValueError(f"a row takes at most {self.cap} links and dofs")


class ArticulationRows:
    """The storages of a `RowLayout`'s rows, the host's free rows per class, and per live row its handle and
    template. An empty row has no links, so the kernels pass over it."""

    def __init__(self, layout: RowLayout) -> None:
        self.layout = layout
        self.real = layout.real
        self.dtype = numpy_dtype(layout.real)
        rows = layout.worlds
        sizes = layout.sizes
        real = self.real
        links, dofs, configs = sizes["links"], sizes["dofs"], sizes["configs"]
        triangle = dofs * (dofs + 1) // 2

        def zeros(shape, dtype=real):
            return vd.storage.zeros(
                dtype=dtype, shape=tuple(int(extent) for extent in shape)
            )

        empty = self._empty_topology()
        self.topology = k.Topology(
            **{
                name: vd.storage.from_numpy(
                    np.ascontiguousarray(
                        np.broadcast_to(array, (rows, *array.shape)),
                        dtype=numpy_dtype(TOPOLOGY_TYPES.get(name, real)),
                    )
                )
                for name, array in empty.items()
            }
        )
        ground = np.zeros(8)
        ground[2] = 1.0
        self.parameters = k.Parameters(
            inertia=zeros((rows, links, 10)),
            dofs=zeros((rows, dofs, 8)),
            actuators=zeros((rows, dofs, 10)),
            materials=zeros((rows, 1, MAT_FIELDS)),
            gravity=zeros((rows, 3)),
            ground=vd.storage.from_numpy(
                np.ascontiguousarray(
                    np.broadcast_to(ground, (rows, 8)), dtype=self.dtype
                )
            ),
        )
        self.terrain = k.Terrain(
            heights=zeros((2, 2)),
            grid=vd.storage.from_numpy(
                np.array([1.0, 1.0, 2.0, 2.0], dtype=self.dtype)
            ),
        )
        self.state = k.State(q=zeros((rows, configs)), v=zeros((rows, dofs)))
        self.control = k.Control(
            force=zeros((rows, dofs)),
            command=zeros((rows, dofs)),
            wrench=zeros((rows, links, 6)),
        )
        self.dynamics = k.Dynamics(
            mass=zeros((rows, triangle)),
            inverse=zeros((rows, triangle)),
            free=zeros((rows, dofs)),
            applied=zeros((rows, dofs)),
            poses=zeros((rows, links, 12)),
            twists=zeros((rows, links, 6)),
            columns=zeros((rows, dofs, 6)),
        )
        self.rows = k.Rows(
            constraints=zeros((rows, sizes["constraints"], 4), vd.i32),
            bounds=zeros((rows, sizes["constraints"])),
            rows=zeros((rows, sizes["rows"], 3)),
            jacobian=zeros((rows, sizes["dense_rows"], dofs)),
            impulses=zeros((rows, sizes["rows"])),
            contacts=zeros((rows, sizes["contacts"], 12)),
            counts=zeros((rows, 4), vd.i32),
            coupled=zeros((rows,), vd.i32),
        )
        self._free = [
            list(range(start, start + count))
            for start, (_, count) in zip(
                layout.starts, layout.classes, strict=True
            )
        ]
        self._generation = np.zeros(rows, dtype=np.int64)
        # Per live row its template.
        self.templates: dict[int, WorldTemplate] = {}

    def _empty_topology(self) -> dict[str, np.ndarray]:
        sizes = self.layout.sizes
        links, dofs, loops = sizes["links"], sizes["dofs"], sizes["loops"]
        frames = np.zeros((links, 10))
        frames[:, 6] = 1.0
        loop_frames = np.zeros((loops, 14))
        loop_frames[:, 3] = 1.0
        loop_frames[:, 10] = 1.0
        shape_geometry = np.zeros((1, 10))
        shape_geometry[:, 6] = 1.0
        return {
            "sizes": np.zeros(k.SIZE_FIELDS, dtype=np.int32),
            "joints": np.zeros((links, 5), dtype=np.int32),
            "frames": frames,
            "spans": np.zeros(links, dtype=np.int32),
            "dof_links": np.zeros(dofs, dtype=np.int32),
            "shapes": np.zeros((1, 3), dtype=np.int32),
            "shape_geometry": shape_geometry,
            "contact_slots": np.array([(-1, 0)], dtype=np.int32),
            "loops": np.zeros((loops, 3), dtype=np.int32),
            "loop_frames": loop_frames,
        }

    # ---- queries -----------------------------------------------------------------------------------------------------

    def row(self, handle: Handle) -> int:
        """The handle's row; a removed articulation's handle raises KeyError."""
        if (
            handle.slot not in self.templates
            or self._generation[handle.slot] != handle.generation
        ):
            raise KeyError(f"{handle} does not name a live articulation")
        return handle.slot

    def handles(self) -> list[Handle]:
        return [
            Handle(row, int(self._generation[row]))
            for row in sorted(self.templates)
        ]

    def class_of(self, row: int) -> int:
        return int(
            np.searchsorted(np.asarray(self.layout.starts), row, side="right")
            - 1
        )

    # ---- changes -----------------------------------------------------------------------------------------------------

    def add(self, template: WorldTemplate, gravity, q=None, v=None) -> Handle:
        """A row for `template` at configuration `q` (its rest configuration by default) and velocity `v`; raises
        ValueError when no class it fits has a free row."""
        template.validate()
        first = self.layout.fits(template)
        free = next((rows for rows in self._free[first:] if rows), None)
        if free is None:
            raise ValueError(
                f"no free row takes {template.link_count} links and {template.dof_count} dofs"
            )
        row = heapq.heappop(free)
        sizes = self.layout.sizes
        dofs, configs = template.dof_count, template.config_count
        topology = topology_row(template)
        topology["sizes"][k.SIZE_CONTACTS] = 0
        empty = self._empty_topology()
        for name in (
            "sizes",
            "joints",
            "frames",
            "spans",
            "dof_links",
            "loops",
            "loop_frames",
        ):
            values = empty[name]
            given = topology[name]
            if name in ("loops", "loop_frames"):
                given = given[: len(template.loops)]
            values[tuple(slice(0, extent) for extent in given.shape)] = given
            getattr(self.topology, name)[row] = values.astype(
                numpy_dtype(TOPOLOGY_TYPES.get(name, self.real))
            )

        def padded(array, shape):
            values = np.zeros(shape, dtype=self.dtype)
            values[tuple(slice(0, extent) for extent in array.shape)] = array
            return values

        self.parameters.inertia[row] = padded(
            template.inertias(), (sizes["links"], 10)
        )
        self.parameters.dofs[row] = padded(
            template.dof_parameters()[:dofs], (sizes["dofs"], 8)
        )
        self.parameters.actuators[row] = padded(
            template.actuators()[:dofs], (sizes["dofs"], 10)
        )
        self.parameters.gravity[row] = np.asarray(gravity, dtype=self.dtype)
        configuration = (
            assemble(template, template.rest_configuration())
            if q is None
            else np.asarray(q)
        )
        velocity = np.zeros(dofs) if v is None else np.asarray(v)
        if configuration.shape != (configs,) or velocity.shape != (dofs,):
            raise ValueError(
                f"an articulation's q has {configs} entries and its v {dofs}"
            )
        self.state.q[row] = padded(configuration[:configs], (sizes["configs"],))
        self.state.v[row] = padded(velocity, (sizes["dofs"],))
        self.control.force[row] = np.zeros(sizes["dofs"], dtype=self.dtype)
        self.control.command[row] = np.zeros(sizes["dofs"], dtype=self.dtype)
        self.control.wrench[row] = np.zeros(
            (sizes["links"], 6), dtype=self.dtype
        )
        self.rows.coupled[row] = np.int32(0)
        self.templates[row] = template
        return Handle(row, int(self._generation[row]))

    def remove(self, handle: Handle) -> None:
        """Empties the articulation's row and frees it."""
        row = self.row(handle)
        self.topology.sizes[row] = np.zeros(k.SIZE_FIELDS, dtype=np.int32)
        del self.templates[row]
        self._generation[row] += 1
        heapq.heappush(self._free[self.class_of(row)], row)

    # ---- checks ------------------------------------------------------------------------------------------------------

    def validate(self, device: bool = False) -> None:
        """Every row is free or live, in its class, live ones fitting it; with `device`, the rows' sizes match."""
        free = {row for rows in self._free for row in rows}
        if (
            free & set(self.templates)
            or len(free) + len(self.templates) != self.layout.worlds
        ):
            raise AssertionError("a row is both free and live, or neither")
        for index, rows in enumerate(self._free):
            if any(self.class_of(row) != index for row in rows):
                raise AssertionError(
                    f"class {index}'s free rows are outside its range"
                )
        for row, template in self.templates.items():
            lanes = self.layout.classes[self.class_of(row)][0]
            if max(template.link_count, template.dof_count) > lanes:
                raise AssertionError(
                    f"row {row} holds a template wider than its class"
                )
        if device:
            sizes = self.topology.sizes.to_numpy()
            for row in range(self.layout.worlds):
                template = self.templates.get(row)
                expected = (
                    (0, 0)
                    if template is None
                    else (template.link_count, template.dof_count)
                )
                if (
                    sizes[row, k.SIZE_LINKS],
                    sizes[row, k.SIZE_DOFS],
                ) != expected:
                    raise AssertionError(
                        f"row {row}'s sizes differ from its template"
                    )


@cache
def placeholder(real) -> ArticulationRows:
    """The one empty row a scene without articulations passes."""
    return ArticulationRows(RowLayout(real, ((CLASS_LANES[0], 1),), loops=0))
