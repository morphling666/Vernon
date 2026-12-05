"""Reference benchmarks against hardware recordings, and the identification of their parameters (architecture.md 11).

A benchmark is a scene that a hardware rig records: a fabric strip's cantilever bending test, a box dropped on a
hammock and a finger squeezing a soft cube against a force sensor. It simulates the rig's observations for named
parameters at fixed solver settings, which are the settings training uses. Block descent stops before
convergence at real-time iteration counts, so the parameters identified at those settings are the ones that
reproduce the recording there, not the fabric's measured ones (design.md "Identification").

    recording = Recording.load("drop.npz")
    fit = identify(DropOnCloth(), recording, {"mass": 0.3, "stretch": 2e3}, {"mass": (0.05, 2.0)})
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Mapping, Protocol

import numpy as np
import vernon_dsl as vd

from .. import libvcore
from .bodies import Scene, SleepOptions
from .coupling import MeshDeformables, PoolCoupling
from .deformable_pool import (
    DeformableMaterial,
    DeformablePool,
    DeformableSpawn,
    Hold,
    fitting_tier,
)
from .islands import ContactStep
from .template import (
    Actuator,
    JointType,
    Motor,
    MotorControl,
    ShapeKind,
    TemplateBuilder,
)
from .vbd import VbdOptions

DT = 1.0 / 60.0
# A membrane's stretch stiffness is its material's `young` at thickness 1 (`DeformableMaterial.cloth`), its hinge
# bending the shell's.
CLOTH_FIELDS = {"stretch": "young", "bending": "shell_bending"}


def _cloth_material(
    material: DeformableMaterial, values: Mapping[str, float]
) -> DeformableMaterial:
    return replace(
        material, **{CLOTH_FIELDS.get(k, k): v for k, v in values.items()}
    )


def _sheet(size, cells, origin=(0.0, 0.0, 0.0)):
    sheet = libvcore.deformables.grid_sheet(
        size=size, cells=cells, origin=origin, axes=[0, 1]
    )
    return sheet["positions"], sheet["triangles"]


@dataclass(frozen=True)
class Recording:
    """A rig's observations at `times` (s): `values[k]` is what it observed at `times[k]`, NaN where it observed
    nothing (a marker hidden from the camera)."""

    times: np.ndarray
    values: np.ndarray

    def save(self, path: Path | str) -> None:
        np.savez(path, times=self.times, values=self.values)

    @staticmethod
    def load(path: Path | str) -> Recording:
        with np.load(path) as data:
            return Recording(times=data["times"], values=data["values"])


class Benchmark(Protocol):
    """A rig's scene: its observations for `values` of the parameters `parameters` names, each of the others at
    the benchmark's own value, and `scale`, an observation's typical error, which weighs it in a fit."""

    parameters: tuple[str, ...]
    scale: float

    def simulate(self, values: Mapping[str, float]) -> Recording: ...


def _check(benchmark: Benchmark, values: Mapping[str, float]) -> None:
    unknown = set(values) - set(benchmark.parameters)
    if unknown:
        raise ValueError(
            f"{type(benchmark).__name__} has no parameters {sorted(unknown)}"
        )


@dataclass(frozen=True)
class FabricCantilever:
    """The cantilever bending test (ASTM D1388) on a fabric strip of `length` x `width`, its first cell clamped at
    one short edge, held flat and released: the free edge's vertices' positions each step, as markers filmed from
    the side."""

    length: float = 0.2
    width: float = 0.04
    cells: tuple[int, int] = (10, 2)
    material: DeformableMaterial = DeformableMaterial.cloth(
        density=0.2, stretch=5e3, bending=3e-3, damping=1e-3
    )
    steps: int = 60
    options: VbdOptions = VbdOptions(substeps=5, iterations=10)
    drag: float = 1.0
    parameters: tuple[str, ...] = ("bending", "damping")
    scale: float = 1e-3

    def simulate(self, values: Mapping[str, float]) -> Recording:
        _check(self, values)
        rest, triangles = _sheet((self.length, self.width), self.cells)
        # One pinned column is a hinge line the first cell turns about freely; a clamp holds a cell.
        clamp = np.flatnonzero(rest[:, 0] <= self.length / self.cells[0] + 1e-9)
        spawn = DeformableSpawn(
            libvcore.deformables.derive_cloth(rest, triangles),
            rest,
            _cloth_material(self.material, values),
            drag=self.drag,
            holds=(Hold(clamp),),
        )
        pool = DeformablePool(fitting_tier([spawn]), vd.f64, self.options)
        pool.set_world(0, ground=None)
        handle = pool.spawn(0, spawn)
        tip = np.flatnonzero(np.isclose(rest[:, 0], self.length))
        observed = []
        for _ in range(self.steps):
            pool.step(DT)
            observed.append(pool.positions(handle)[tip])
        return Recording(
            times=DT * np.arange(1, self.steps + 1), values=np.array(observed)
        )


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


@dataclass(frozen=True)
class DropOnCloth:
    """A box of `mass` released at `height` above a square hammock pinned along its border: the box's height each
    step, as filmed against a scale. A box dropped from higher bounces off the cloth, and when it lands again
    turns on parameters' last digits, which no fit follows; released at rest where its bottom meets the contact
    radius (`VbdOptions.contact_radius`, 5 mm above the cloth), it rides the cloth. Released nearer, it starts inside
    the contacts' offset energy and is thrown up by it, and the throw again turns on the last digits. The ride fixes
    `stretch` over `mass` far better than either: at 0.5 mm of noise their ratio to 0.5%, each to about 4%, so a rig
    weighs the box."""

    size: float = 0.4
    cells: int = 8
    material: DeformableMaterial = DeformableMaterial.cloth(
        stretch=5e3, damping=2e-3
    )
    half: tuple[float, float, float] = (0.04, 0.04, 0.04)
    mass: float = 0.2
    height: float = 0.045
    steps: int = 60
    options: VbdOptions = VbdOptions(substeps=10, iterations=10)
    drag: float = 1.0
    parameters: tuple[str, ...] = ("mass", "stretch", "damping")
    scale: float = 1e-3

    def simulate(self, values: Mapping[str, float]) -> Recording:
        _check(self, values)
        mass = values.get("mass", self.mass)
        material = _cloth_material(
            self.material, {k: v for k, v in values.items() if k != "mass"}
        )
        half = 0.5 * self.size
        rest, triangles = _sheet(
            (self.size, self.size),
            (self.cells, self.cells),
            (-half, -half, 0.0),
        )
        border = np.isclose(np.abs(rest[:, :2]), half).any(axis=1)
        hammock = DeformableSpawn(
            libvcore.deformables.derive_cloth(rest, triangles),
            rest,
            material,
            drag=self.drag,
            holds=(Hold(np.flatnonzero(border)),),
        )
        scene = Scene(1, real=vd.f64, capacity=8, pair_capacity=8)
        body = scene.spawn_body(
            0,
            mass=mass,
            inertia=_box_inertia(mass, self.half),
            position=(0.0, 0.0, self.height),
        )
        shape = scene.attach_shape(body, ShapeKind.BOX, self.half)
        coupling = PoolCoupling(
            scene,
            [shape],
            MeshDeformables([hammock], self.options, ground=None),
        )
        row = scene.bodies.row(body)
        observed = []
        for _ in range(self.steps):
            coupling.step(DT)
            observed.append(scene.bodies.storages["q"].to_numpy()[row, 6])
        return Recording(
            times=DT * np.arange(1, self.steps + 1),
            values=np.array(observed, dtype=np.float64),
        )


@dataclass(frozen=True)
class SoftSqueeze:
    """A finger on a position-controlled slider presses a soft cube of `side` against a fixed wall, its command
    ramping `depth` past the touch over the first half of the steps, without gravity: the force its slider's force
    sensor reads each step, which is its actuator's force. The servo is ten times stiffer than the cube, so the force
    follows the cube's stiffness; its explicit force needs the finger's mass to stay stable at the substep."""

    side: float = 0.04
    cells: tuple[int, int, int] = (2, 2, 2)
    material: DeformableMaterial = DeformableMaterial.solid(
        density=500.0, young=5e4, poisson=0.3, damping=0.005
    )
    radius: float = 0.003
    depth: float = 0.004
    kp: float = 2e4
    kv: float = 100.0
    finger_mass: float = 1.0
    steps: int = 60
    substeps: int = 4
    parameters: tuple[str, ...] = ("young", "damping")
    scale: float = 0.05

    def simulate(self, values: Mapping[str, float]) -> Recording:
        _check(self, values)
        material = replace(self.material, **values)
        mesh = libvcore.deformables.box_tets(
            (self.side,) * 3,
            self.cells,
            (0.0, -0.5 * self.side, -0.5 * self.side),
        )
        rest = mesh["positions"]
        cube = DeformableSpawn(
            libvcore.deformables.derive_solid(rest, mesh["tets"]),
            rest,
            material,
        )
        pool = DeformablePool(fitting_tier([cube]), vd.f64)
        pool.set_world(0, gravity=(0.0, 0.0, 0.0), ground=None)
        handle = pool.spawn(0, cube)
        scene = Scene(
            1,
            real=vd.f64,
            capacity=64,
            pair_capacity=128,
            gravity=(0.0, 0.0, 0.0),
            articulation_classes=((16, 1),),
        )
        scene.sleep = SleepOptions(time=0.0)
        wall = (0.01, self.side, self.side)
        scene.attach_shape(
            None,
            ShapeKind.BOX,
            wall,
            world=0,
            position=(-self.radius - wall[0], 0.0, 0.0),
        )
        scene.promote_solid(0, pool, handle, radius=self.radius)
        pad = (0.01, self.side, self.side)
        touch = self.side + self.radius + pad[0]
        finger = TemplateBuilder()
        link = finger.add_link(
            "finger",
            -1,
            JointType.PRISMATIC,
            mass=self.finger_mass,
            inertia=_box_inertia(self.finger_mass, pad),
            axis=(-1.0, 0.0, 0.0),
            position=(touch, 0.0, 0.0),
            actuator=Actuator(
                Motor(control=MotorControl.POSITION, kp=self.kp, kv=self.kv)
            ),
        )
        finger.add_shape(link, ShapeKind.BOX, pad)
        articulation = scene.add_articulation(finger.build(), 0)
        scene.write_settings(DT, self.substeps)
        step = ContactStep.for_scene(scene, self.substeps)
        arguments = scene.step_arguments()
        trees = scene.articulations
        row = trees.row(articulation)
        command = np.zeros(trees.layout.sizes["dofs"], dtype=scene.dtype)
        observed = []
        for k in range(self.steps):
            command[0] = self.depth * min(2.0 * (k + 1) / self.steps, 1.0)
            trees.control.command[row] = command
            step(*arguments)
            observed.append(trees.dynamics.applied.to_numpy()[row, 0])
        return Recording(
            times=DT * np.arange(1, self.steps + 1),
            values=np.array(observed, dtype=np.float64),
        )


@dataclass(frozen=True)
class Comparison:
    """A simulation against a recording: the residual where both observed, its RMS and its largest magnitude."""

    residual: np.ndarray
    rms: float
    peak: float


def compare(
    benchmark: Benchmark, recording: Recording, values: Mapping[str, float]
) -> Comparison:
    """The trajectory error of `benchmark` at `values` against `recording`, sampled at the same steps."""
    simulated = benchmark.simulate(values)
    if simulated.values.shape != recording.values.shape or not np.allclose(
        simulated.times, recording.times
    ):
        raise ValueError(
            "the recording samples other steps than the benchmark simulates"
        )
    residual = simulated.values - recording.values
    seen = residual[np.isfinite(residual)]
    return Comparison(
        residual=residual,
        rms=float(np.sqrt(np.mean(seen**2))),
        peak=float(np.abs(seen).max()),
    )


def synthesize(
    benchmark: Benchmark,
    values: Mapping[str, float],
    noise: float = 0.0,
    seed: int = 0,
) -> Recording:
    """A recording the benchmark makes at `values`, with Gaussian noise of deviation `noise` on each observation:
    a hardware recording with known parameters, to validate a fit."""
    simulated = benchmark.simulate(values)
    jitter = noise * np.random.default_rng(seed).normal(
        size=simulated.values.shape
    )
    return Recording(times=simulated.times, values=simulated.values + jitter)


@dataclass(frozen=True)
class Fit:
    values: dict[str, float]
    rms: float
    evaluations: int
    history: list[tuple[dict[str, float], float]] = field(default_factory=list)


def identify(
    benchmark: Benchmark,
    recording: Recording,
    initial: Mapping[str, float],
    bounds: Mapping[str, tuple[float, float]] | None = None,
    max_evaluations: int = 60,
) -> Fit:
    """The values of `initial`'s parameters, from there, that minimize the benchmark's trajectory error against the
    recording, each observation weighed by the benchmark's `scale`. The parameters are positive and fitted by
    their logarithms, so a stiffness and a damping time move by ratios; `bounds` limit them, and default to a
    factor of 100 either way of their initial values."""
    from scipy.optimize import least_squares

    _check(benchmark, initial)
    names = list(initial)
    start = np.log([initial[name] for name in names])
    limits = {
        name: (initial[name] / 100.0, initial[name] * 100.0) for name in names
    }
    limits.update(bounds or {})
    low = np.log([limits[name][0] for name in names])
    high = np.log([limits[name][1] for name in names])
    history = []

    def residual(x: np.ndarray) -> np.ndarray:
        values = dict(zip(names, np.exp(x).tolist(), strict=True))
        compared = compare(benchmark, recording, values)
        history.append((values, compared.rms))
        weighed = compared.residual / benchmark.scale
        return weighed[np.isfinite(weighed)]

    result = least_squares(
        residual,
        np.clip(start, low, high),
        bounds=(low, high),
        diff_step=1e-4,
        max_nfev=max_evaluations,
    )
    values = dict(zip(names, np.exp(result.x).tolist(), strict=True))
    rms = float(np.sqrt(np.mean(result.fun**2))) * benchmark.scale
    return Fit(
        values=values, rms=rms, evaluations=len(history), history=history
    )
