"""A model and its step driven from numpy, for the physics tests."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import vernon_dsl as vd
from engine.physics.model import Model, Step

ASSETS = Path(__file__).resolve().parents[5] / "assets"


def unpack(packed: np.ndarray, size: int) -> np.ndarray:
    """The symmetric matrix of a packed lower triangle, row `i` holding entries `(i, 0..i)`."""
    matrix = np.zeros((size, size))
    rows, columns = np.tril_indices(size)
    matrix[rows, columns] = packed
    matrix[columns, rows] = packed
    return matrix


class Runner:
    def __init__(
        self,
        template,
        worlds: int = 1,
        *,
        dt: float = 0.01,
        substeps: int = 1,
        real=vd.f64,
        **options,
    ):
        self.model = Model(template, worlds, real=real, **options)
        self.model.write_settings(dt, substeps)
        self.step = Step(self.model.shape, substeps)
        self.template = template
        self.dt = dt
        self.h = dt / substeps

    @property
    def q(self) -> np.ndarray:
        return self.model.state.q.to_numpy().astype(np.float64)

    @property
    def v(self) -> np.ndarray:
        return self.model.state.v.to_numpy().astype(np.float64)

    def _write(self, storage, array) -> None:
        """`array` into a (worlds, n) storage, the same row in every world when it is one row."""
        array = np.asarray(array, dtype=np.float64)
        rows = np.broadcast_to(array, (self.model.worlds, array.shape[-1]))
        storage.copy_from_numpy(
            np.ascontiguousarray(rows, dtype=self.model.dtype)
        )

    def set_state(self, q=None, v=None) -> None:
        if q is not None:
            self._write(self.model.state.q, q)
        if v is not None:
            self._write(self.model.state.v, v)

    def set_command(self, command) -> None:
        self._write(self.model.control.command, command)

    def set_force(self, force) -> None:
        self._write(self.model.control.force, force)

    def write_parameter(self, name: str, array: np.ndarray) -> None:
        self.model.parameter_arrays[name] = array
        getattr(self.model.parameters, name).copy_from_numpy(
            np.ascontiguousarray(array, dtype=self.model.dtype)
        )

    def run(self, steps: int = 1, each=None) -> None:
        arguments = self.model.arguments()
        for index in range(steps):
            self.step(*arguments)
            if each is not None:
                each(index)
