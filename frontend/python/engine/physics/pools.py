"""Fixed-capacity pools: rows of one kind of object, each with a world and an active flag (architecture.md 3.4).

The host owns which rows are live. Spawns take the lowest free row, so a sequence of spawns and despawns lands in
the same rows on every run, and write their columns through `TensorStorage` item assignment, so only those rows
upload. A despawn clears the row's active flag and leaves its other columns as they were; kernels skip inactive
rows. Kernels launch over `rows`, the rows ever handed out, not over the capacity.

A handle is a slot and its generation. The slot maps to the object's current row, so handles stay valid when a full
pool doubles and when `compact` moves rows; a despawn bumps the slot's generation, so an old handle is refused.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from typing import Annotated

import numpy as np
import vernon_dsl as vd

ELEMENT = vd.specialization("ELEMENT", vd.type)
COPY_LANES = 64


@vd.kernel(workgroup_size=(COPY_LANES, 1, 1))
def copy_prefix(
    source: vd.TensorView[ELEMENT, (vd.dyn,), vd.read],
    target: vd.TensorView[ELEMENT, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        target[i] = source[i]


@vd.kernel(workgroup_size=(COPY_LANES, 1, 1))
def move_rows(
    moves: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    data: vd.TensorView[ELEMENT, (vd.dyn,), vd.read_write],
    width: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Element `i` of the moves' rows: row `moves[m, 0]` to row `moves[m, 1]`. Every source row is at or past the
    compacted count and every target row before it, so no lane reads what another writes."""
    i = gid[0]
    if i < count:
        m = vd.i32(i // width)
        j = vd.i32(i % width)
        span = vd.i32(width)
        vd.scatter(data, moves[m, 1] * span + j, data[moves[m, 0] * span + j])


_NUMPY = {vd.f64: np.float64, vd.f32: np.float32, vd.i32: np.int32}


def _groups(count: int) -> tuple[int, int, int]:
    return (max(-(-count // COPY_LANES), 1), 1, 1)


def _flat(storage: vd.storage.TensorStorage, access: str) -> vd.TensorView:
    return storage.view(
        shape=(int(np.prod(storage.shape)),), strides=(1,), access=access
    )


@dataclass(frozen=True)
class Column:
    """A per-row field: `shape` elements of `dtype` per row, `default` (broadcast to `shape`) where a spawn gives no
    value."""

    dtype: object
    shape: tuple[int, ...] = ()
    default: object = 0

    @property
    def width(self) -> int:
        return int(np.prod(self.shape, dtype=np.int64))


@dataclass(frozen=True)
class Handle:
    slot: int
    generation: int


WORLD = "world"
ACTIVE = "active"


class Pool:
    """Rows of `columns`, plus `world` and `active` (i32, 1 for live rows), starting at `capacity` rows."""

    def __init__(self, columns: dict[str, Column], capacity: int = 64) -> None:
        if capacity < 1:
            raise ValueError("a pool holds at least one row")
        if WORLD in columns or ACTIVE in columns:
            raise ValueError(
                f"'{WORLD}' and '{ACTIVE}' are every pool's own columns"
            )
        self.columns = {
            **columns,
            WORLD: Column(vd.i32),
            ACTIVE: Column(vd.i32),
        }
        self.capacity = int(capacity)
        self.rows = 0
        self.storages = {
            name: self._allocate(column, self.capacity)
            for name, column in self.columns.items()
        }
        self._free_rows: list[int] = []
        self._row_slot = np.full(self.capacity, -1, dtype=np.int64)
        self._row_world = np.zeros(self.capacity, dtype=np.int64)
        self._slot_row: list[int] = []
        self._slot_generation: list[int] = []
        self._free_slots: list[int] = []

    @staticmethod
    def _allocate(column: Column, capacity: int) -> vd.storage.TensorStorage:
        default = np.broadcast_to(
            np.asarray(column.default, dtype=_NUMPY[column.dtype]), column.shape
        )
        if not np.any(default):
            return vd.storage.zeros(
                dtype=column.dtype, shape=(capacity, *column.shape)
            )
        return vd.storage.from_numpy(
            np.ascontiguousarray(
                np.broadcast_to(default, (capacity, *column.shape))
            )
        )

    # ---- queries -----------------------------------------------------------------------------------------------------

    @property
    def live(self) -> int:
        return self.rows - len(self._free_rows)

    def row(self, handle: Handle) -> int:
        """The handle's current row; a despawned object's handle raises KeyError."""
        if (
            not 0 <= handle.slot < len(self._slot_row)
            or self._slot_generation[handle.slot] != handle.generation
        ):
            raise KeyError(f"{handle} does not name a live object")
        row = self._slot_row[handle.slot]
        if row < 0:
            raise KeyError(f"{handle} does not name a live object")
        return row

    def world(self, handle: Handle) -> int:
        return int(self._row_world[self.row(handle)])

    def handles(self) -> list[Handle]:
        """The live objects' handles in row order."""
        rows = np.flatnonzero(self._row_slot[: self.rows] >= 0)
        return [
            Handle(int(slot), self._slot_generation[slot])
            for slot in self._row_slot[rows]
        ]

    # ---- changes -----------------------------------------------------------------------------------------------------

    def spawn(self, world: int, **values) -> Handle:
        return self.spawn_many(
            np.array([world]),
            **{name: np.asarray(value)[None] for name, value in values.items()},
        )[0]

    def spawn_many(self, worlds, **values) -> list[Handle]:
        """One object per entry of `worlds`; each value has the objects as its first axis."""
        worlds = np.asarray(worlds, dtype=np.int64).reshape(-1)
        count = worlds.size
        unknown = set(values) - set(self.columns) | (
            {WORLD, ACTIVE} & set(values)
        )
        if unknown:
            raise KeyError(f"no columns {sorted(unknown)} to spawn into")
        if np.any(worlds < 0):
            raise ValueError("a world index is not negative")
        reused = [
            heapq.heappop(self._free_rows)
            for _ in range(min(count, len(self._free_rows)))
        ]
        appended = list(range(self.rows, self.rows + count - len(reused)))
        if appended and appended[-1] >= self.capacity:
            self.grow(max(2 * self.capacity, appended[-1] + 1))
        self.rows += len(appended)
        rows = np.array(reused + appended, dtype=np.int64)
        handles = []
        for row, world in zip(rows, worlds, strict=True):
            if self._free_slots:
                slot = heapq.heappop(self._free_slots)
                self._slot_row[slot] = int(row)
            else:
                slot = len(self._slot_row)
                self._slot_row.append(int(row))
                self._slot_generation.append(0)
            self._row_slot[row] = slot
            self._row_world[row] = world
            handles.append(Handle(slot, self._slot_generation[slot]))
        columns = {
            name: self._column_values(name, values.get(name), count)
            for name in self.columns
            if name != ACTIVE
        }
        columns[WORLD] = worlds.astype(np.int32)
        columns[ACTIVE] = np.ones(count, dtype=np.int32)
        self._write_rows(rows, columns)
        return handles

    def write(self, handle: Handle, **values) -> None:
        """Edits a live object's columns in place."""
        unknown = set(values) - set(self.columns) | (
            {WORLD, ACTIVE} & set(values)
        )
        if unknown:
            raise KeyError(f"no columns {sorted(unknown)} to write")
        row = self.row(handle)
        for name, value in values.items():
            column = self.columns[name]
            self.storages[name][row] = np.asarray(
                value, dtype=_NUMPY[column.dtype]
            ).reshape(column.shape)

    def write_world(self, world: int, **values) -> None:
        """Writes one value per column to every live row of `world`."""
        unknown = set(values) - set(self.columns) | (
            {WORLD, ACTIVE} & set(values)
        )
        if unknown:
            raise KeyError(f"no columns {sorted(unknown)} to write")
        rows = np.flatnonzero(
            (self._row_slot[: self.rows] >= 0)
            & (self._row_world[: self.rows] == world)
        )
        if rows.size:
            columns = {
                name: np.broadcast_to(
                    np.asarray(value, dtype=_NUMPY[self.columns[name].dtype]),
                    (rows.size, *self.columns[name].shape),
                )
                for name, value in values.items()
            }
            self._write_rows(rows, columns)

    def despawn(self, handle: Handle) -> None:
        row = self.row(handle)
        self.storages[ACTIVE][row] = 0
        self._row_slot[row] = -1
        heapq.heappush(self._free_rows, row)
        self._slot_row[handle.slot] = -1
        self._slot_generation[handle.slot] += 1
        heapq.heappush(self._free_slots, handle.slot)

    def grow(self, capacity: int) -> None:
        """Reallocates every column at `capacity` rows and copies the current rows over on the device."""
        if capacity <= self.capacity:
            raise ValueError("a pool grows to more rows than it has")
        for name, column in self.columns.items():
            old = self.storages[name]
            new = self._allocate(column, capacity)
            count = self.rows * column.width
            if count:
                copy_prefix(
                    _flat(old, "read"),
                    _flat(new, "write"),
                    np.uint32(count),
                    grid=_groups(count),
                    specializations={ELEMENT: column.dtype},
                )
            self.storages[name] = new
        self._row_slot = np.concatenate(
            [
                self._row_slot,
                np.full(capacity - self.capacity, -1, dtype=np.int64),
            ]
        )
        self._row_world = np.concatenate(
            [
                self._row_world,
                np.zeros(capacity - self.capacity, dtype=np.int64),
            ]
        )
        self.capacity = int(capacity)

    def compact(self) -> np.ndarray:
        """Moves the live rows past the live count into the free rows before it, on the device, and returns each old
        row's new row (-1 for rows that held nothing). Rows already before the live count keep their place, so the
        live rows keep their relative order only up to those moves."""
        live = self.live
        remap = np.where(
            self._row_slot[: self.rows] >= 0, np.arange(self.rows), -1
        )
        holes = np.flatnonzero(self._row_slot[:live] < 0)
        movers = np.flatnonzero(self._row_slot[live : self.rows] >= 0) + live
        moves = np.stack([movers, holes], axis=1).astype(np.int32)
        if moves.size:
            plan = vd.storage.from_numpy(moves)
            for name, column in self.columns.items():
                count = moves.shape[0] * column.width
                move_rows(
                    plan,
                    _flat(self.storages[name], "read_write"),
                    np.uint32(column.width),
                    np.uint32(count),
                    grid=_groups(count),
                    specializations={ELEMENT: column.dtype},
                )
            for source, target in moves:
                slot = self._row_slot[source]
                self._row_slot[target] = slot
                self._row_world[target] = self._row_world[source]
                self._row_slot[source] = -1
                self._slot_row[slot] = int(target)
                remap[source] = target
        # The rows past the live count are free; their active flags are 0 already, from their despawns or the moves'
        # sources, which a move leaves inactive below.
        if moves.size:
            self._clear_active(movers)
        self.rows = live
        self._free_rows = []
        return remap

    # ---- checks ------------------------------------------------------------------------------------------------------

    def validate(self, device: bool = False) -> None:
        """Checks that the free rows, the row-to-slot map and the slots' rows agree; with `device`, also that the
        device's active and world columns match (a readback)."""
        if not 0 <= self.rows <= self.capacity:
            raise AssertionError(
                f"rows {self.rows} outside capacity {self.capacity}"
            )
        if (
            len(self._row_slot) != self.capacity
            or len(self._row_world) != self.capacity
        ):
            raise AssertionError("host row tables do not span the capacity")
        free = sorted(self._free_rows)
        if len(set(free)) != len(free) or any(
            not 0 <= row < self.rows for row in free
        ):
            raise AssertionError(
                "free rows repeat or fall outside the handed-out rows"
            )
        occupied = self._row_slot >= 0
        if np.any(occupied[self.rows :]):
            raise AssertionError(
                "a row past the handed-out rows holds an object"
            )
        if set(np.flatnonzero(~occupied[: self.rows])) != set(free):
            raise AssertionError(
                "the free rows are not exactly the unoccupied handed-out rows"
            )
        if len(self._slot_row) != len(self._slot_generation):
            raise AssertionError("slot tables differ in length")
        free_slots = set(self._free_slots)
        if len(free_slots) != len(self._free_slots):
            raise AssertionError("a free slot repeats")
        for slot, row in enumerate(self._slot_row):
            if row < 0:
                if slot not in free_slots:
                    raise AssertionError(
                        f"slot {slot} holds no row but is not free"
                    )
            elif (
                slot in free_slots
                or not 0 <= row < self.rows
                or self._row_slot[row] != slot
            ):
                raise AssertionError(
                    f"slot {slot} and row {row} do not name each other"
                )
        if int(occupied.sum()) != len(self._slot_row) - len(free_slots):
            raise AssertionError("live rows and live slots differ in number")
        if device:
            active = self.storages[ACTIVE].to_numpy()
            if not np.array_equal(
                active[: self.rows] != 0, occupied[: self.rows]
            ):
                raise AssertionError(
                    "the device's active flags differ from the live rows"
                )
            world = self.storages[WORLD].to_numpy()
            if not np.array_equal(world[occupied], self._row_world[occupied]):
                raise AssertionError(
                    "the device's world indices differ from the host's"
                )

    # ---- helpers -----------------------------------------------------------------------------------------------------

    def _column_values(self, name: str, value, count: int) -> np.ndarray:
        column = self.columns[name]
        dtype = _NUMPY[column.dtype]
        if value is None:
            return np.broadcast_to(
                np.asarray(column.default, dtype=dtype), (count, *column.shape)
            )
        array = np.asarray(value, dtype=dtype)
        try:
            return np.broadcast_to(
                array.reshape((count, *column.shape)), (count, *column.shape)
            )
        except ValueError:
            raise ValueError(
                f"column '{name}' takes {count} rows of shape {column.shape}"
            ) from None

    def _write_rows(
        self, rows: np.ndarray, columns: dict[str, np.ndarray]
    ) -> None:
        """Writes each run of consecutive rows as one slice, so each run uploads one byte range per column."""
        order = np.argsort(rows, kind="stable")
        rows = rows[order]
        breaks = np.flatnonzero(np.diff(rows) != 1) + 1
        for run in np.split(np.arange(rows.size), breaks):
            first = int(rows[run[0]])
            for name, values in columns.items():
                self.storages[name][first : first + run.size] = values[
                    order[run]
                ]

    def _clear_active(self, rows: np.ndarray) -> None:
        breaks = np.flatnonzero(np.diff(rows) != 1) + 1
        for run in np.split(rows, breaks):
            self.storages[ACTIVE][int(run[0]) : int(run[-1]) + 1] = 0
