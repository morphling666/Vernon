"""A template stepped as the one articulation of each world of a scene, on that world's ground, driven from numpy, for
the physics tests."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import vernon_dsl as vd
from engine.physics.bodies import Scene, SolverOptions
from engine.physics.ground import FLAT_GROUND, Heightmap, Plane
from engine.physics.islands import ContactStep
from engine.physics.template import (
    NO_SENSORS,
    JointDynamics,
    JointType,
    SensorOptions,
    ShapeKind,
    TemplateBuilder,
    WorldTemplate,
)
from engine.physics.tree_rows import CLASS_LANES

ASSETS = Path(__file__).resolve().parents[5] / "assets"
# Pairs a world's link shapes may make with its ground; a heightmap's triangles under a shape each make one.
PAIRS_PER_SHAPE = 32


def unpack(packed: np.ndarray, size: int) -> np.ndarray:
    """The symmetric matrix of a packed lower triangle, row `i` holding entries `(i, 0..i)`."""
    matrix = np.zeros((size, size))
    rows, columns = np.tril_indices(size)
    matrix[rows, columns] = packed[: rows.size]
    matrix[columns, rows] = packed[: rows.size]
    return matrix


class Runner:
    """`worlds` copies of `template`, world `w`'s in articulation row `w`, each on its own `ground` (none for None)
    made of the template's material 0, stepped by `islands.ContactStep`."""

    def __init__(
        self,
        template: WorldTemplate,
        worlds: int = 1,
        *,
        dt: float = 0.01,
        substeps: int = 1,
        real=vd.f64,
        ground: Plane | Heightmap | None = FLAT_GROUND,
        sensors: SensorOptions = NO_SENSORS,
        solver: SolverOptions | None = None,
        **step_options,
    ):
        widest = max(template.link_count, template.dof_count)
        lanes = next(lane for lane in CLASS_LANES if lane >= widest)
        shapes = max(len(template.shapes), 1)
        self.scene = Scene(
            worlds,
            real=real,
            capacity=(max(template.link_count, shapes) + 1) * worlds,
            pair_capacity=PAIRS_PER_SHAPE * shapes * worlds,
            gravity=tuple(template.gravity),
            articulation_classes=((lanes, worlds),),
            articulation_sensors=(
                len(sensors.imus),
                sensors.ray_origins().shape[0],
            ),
        )
        if solver is not None:
            self.scene.solver = solver
        material = self.scene.material_row(template.materials[0])
        # Per world its template shapes' handles, in the template's order.
        self.shapes: list[list] = []
        for world in range(worlds):
            if isinstance(ground, Plane):
                normal = np.asarray(ground.normal, dtype=np.float64)
                normal = normal / np.linalg.norm(normal)
                self.scene.attach_plane(
                    world, normal, normal * ground.offset, material=material
                )
            elif isinstance(ground, Heightmap):
                self.scene.attach_heightmap(
                    world,
                    ground.heights,
                    ground.cell,
                    position=ground.center,
                    material=material,
                )
            before = set(self.scene.shapes.handles())
            if (
                self.scene.add_articulation(
                    template, world, sensors=sensors
                ).slot
                != world
            ):
                raise AssertionError("world w's articulation is row w")
            self.shapes.append(
                sorted(
                    set(self.scene.shapes.handles()) - before,
                    key=lambda handle: handle.slot,
                )
            )
        self.rows = self.scene.articulations
        self.scene.write_settings(dt, substeps)
        self.step = ContactStep.for_scene(self.scene, substeps, **step_options)
        self.arguments = self.scene.step_arguments()
        self.template = template
        self.worlds = worlds
        self.dtype = self.scene.dtype
        self.dt = dt
        self.h = dt / substeps

    # ---- reads -------------------------------------------------------------------------------------------------------

    @property
    def q(self) -> np.ndarray:
        return self._read(self.rows.state.q, self.template.config_count)

    @property
    def v(self) -> np.ndarray:
        return self._read(self.rows.state.v, self.template.dof_count)

    @property
    def cone_size(self) -> int:
        return self.scene.cone_size

    def _read(self, storage, *extents) -> np.ndarray:
        """`storage`'s worlds trimmed from the rows' extents to the template's `extents` (a readback)."""
        array = storage.to_numpy().astype(np.float64)
        return array[(slice(0, self.worlds), *(slice(0, e) for e in extents))]

    def sensor(self, name: str) -> np.ndarray:
        """Per world the reading `name` (`kernels.Sensors`), its link axis trimmed to the template's links."""
        storage = getattr(self.rows.sensors, name)
        if name in ("link_poses", "link_velocities", "contact_forces"):
            return self._read(storage, self.template.link_count)
        return self._read(storage)

    def dynamics(self, name: str) -> np.ndarray:
        """Per world the last substep's `kernels.Dynamics` field `name`, trimmed to the template's dofs; the packed
        mass matrices keep their rows' prefix, which is the template's triangle."""
        dofs = self.template.dof_count
        storage = getattr(self.rows.dynamics, name)
        if name in ("mass", "inverse"):
            return self._read(storage, dofs * (dofs + 1) // 2)
        return self._read(storage, dofs)

    def parameter(self, name: str) -> np.ndarray:
        """Per world the `kernels.Parameters` field `name` trimmed to the template's dofs or links."""
        extent = {
            "inertia": self.template.link_count,
            "dofs": self.template.dof_count,
            "actuators": self.template.dof_count,
        }[name]
        return self._read(getattr(self.rows.parameters, name), extent)

    def contacts(self) -> int:
        """The cones the last substep filled across every world (a readback)."""
        live = self.scene.live_slots()
        return int((self.scene.cones.sizes.to_numpy()[:live] > 0).sum())

    # ---- writes ------------------------------------------------------------------------------------------------------

    def _write(self, storage, array) -> None:
        """`array` into the worlds' rows of a (rows, n, ...) storage, padded past the template; one world's array
        goes to every world."""
        values = storage.to_numpy()
        array = np.asarray(array, dtype=np.float64)
        given = values[: self.worlds][
            (
                slice(None),
                *(slice(0, e) for e in array.shape[-(values.ndim - 1) :]),
            )
        ]
        given[...] = np.broadcast_to(array, given.shape)
        storage.copy_from_numpy(np.ascontiguousarray(values, dtype=self.dtype))

    def set_state(self, q=None, v=None) -> None:
        if q is not None:
            self._write(self.rows.state.q, q)
        if v is not None:
            self._write(self.rows.state.v, v)

    def set_command(self, command) -> None:
        self._write(self.rows.control.command, command)

    def set_force(self, force) -> None:
        self._write(self.rows.control.force, force)

    def write_parameter(self, name: str, array) -> None:
        self._write(getattr(self.rows.parameters, name), array)

    # ---- stepping ----------------------------------------------------------------------------------------------------

    def run(self, steps: int = 1, each=None) -> None:
        for index in range(steps):
            self.step(*self.arguments)
            if self.scene.grow_pairs():
                raise AssertionError("a step overflowed the pair buffer")
            if each is not None:
                each(index)


# A quadruped's legs by where their hips sit on the trunk.
LEGS = {
    "front_left": (0.1, 0.04),
    "front_right": (0.1, -0.04),
    "back_left": (-0.1, 0.04),
    "back_right": (-0.1, -0.04),
}


def quadruped(builder: TemplateBuilder, position=(0.0, 0.0, 0.0)) -> int:
    """Adds a LittleDog-sized quadruped to `builder` and returns its trunk's link: a floating trunk and per leg of LEGS
    a rolling hip, a pitching upper leg and a knee to a lower leg with a spherical foot, the joints limited and with
    armature, so its tree branches four ways on joints of two axes."""
    trunk = builder.add_link(
        "body",
        -1,
        JointType.FREE,
        mass=1.8,
        inertia=(0.004, 0.012, 0.014),
        center=(0.005, 0.0, 0.0),
        initial=(1.0, 0.0, 0.0, 0.0, *position),
    )
    builder.add_shape(trunk, ShapeKind.BOX, (0.12, 0.05, 0.025))
    geared = JointDynamics(armature=0.0005)
    for leg, (x, y) in LEGS.items():
        hip = builder.add_link(
            f"{leg}_hip",
            trunk,
            JointType.REVOLUTE,
            mass=0.062,
            inertia=(2e-5, 2e-5, 2e-5),
            axis=(1, 0, 0),
            position=(x, y, 0.0),
            dynamics=geared,
            limit=(-0.6, 0.6),
        )
        upper = builder.add_link(
            f"{leg}_upper_leg",
            hip,
            JointType.REVOLUTE,
            mass=0.128,
            inertia=(1e-4, 1e-4, 1e-5),
            center=(0.0, 0.0, -0.04),
            axis=(0, 1, 0),
            dynamics=geared,
            limit=(-3.1, 3.1),
        )
        lower = builder.add_link(
            f"{leg}_lower_leg",
            upper,
            JointType.REVOLUTE,
            mass=0.046,
            inertia=(4e-5, 4e-5, 1e-6),
            center=(0.0, 0.0, -0.045),
            axis=(0, 1, 0),
            position=(0.0, 0.0, -0.08),
            dynamics=geared,
            limit=(-3.1, 3.1),
        )
        builder.add_shape(
            lower, ShapeKind.SPHERE, (0.01,), position=(0.0, 0.0, -0.09)
        )
    return trunk
