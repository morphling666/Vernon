"""A batch of worlds instantiated from one template: the Model (read-only during a step), the State (advanced by a
step), the Control (written by the host or a policy each step), the scratch, and the sensors, all as storages; and
the Step Module that advances them.

Model parameters carry a world axis, so masses, friction, gains and gravity are randomized per world by writing rows.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import vernon_dsl as vd

from . import kernels as k
from .reference import assemble
from .spatial import DOFS, REAL
from .template import JOINT_DOF, ShapeKind, WorldTemplate

# Contact points a shape can have against the ground.
SHAPE_POINTS = {
    ShapeKind.SPHERE: 1,
    ShapeKind.CAPSULE: 2,
    ShapeKind.BOX: 4,
    ShapeKind.CYLINDER: 4,
}
LOOP_ROWS = {0: 6, 1: 5, 2: 3}


@dataclass(frozen=True)
class Plane:
    normal: tuple[float, float, float] = (0.0, 0.0, 1.0)
    offset: float = 0.0


@dataclass(frozen=True)
class Heightmap:
    """Heights over a grid centered on `center`, rows along y and columns along x, as geometry::Heightmap."""

    heights: np.ndarray
    cell: tuple[float, float]
    center: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class SolverOptions:
    newton_iterations: int = 100
    relative_tolerance: float = 1e-6
    absolute_tolerance: float = 1e-14
    search_iterations: int = 100
    search_tolerance: float = 1e-8

    @staticmethod
    def for_real(real) -> SolverOptions:
        if real is vd.f64:
            return SolverOptions()
        return SolverOptions(
            newton_iterations=20,
            relative_tolerance=1e-4,
            absolute_tolerance=1e-7,
            search_iterations=30,
            search_tolerance=1e-4,
        )


@dataclass(frozen=True)
class SensorOptions:
    # Per IMU its link name, and its position and rotation (w, x, y, z) in the link's frame.
    imus: tuple[tuple[str, tuple[float, ...], tuple[float, ...]], ...] = ()
    # The link a height scan follows, and the scan's ray origins in that link's heading frame.
    ray_link: str | None = None
    rays: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))


FLAT_GROUND = Plane()
NO_SENSORS = SensorOptions()


def numpy_dtype(dtype) -> type:
    return {vd.f64: np.float64, vd.f32: np.float32, vd.i32: np.int32}[dtype]


def _storage(array: np.ndarray, dtype) -> vd.storage.TensorStorage:
    return vd.storage.from_numpy(
        np.ascontiguousarray(array, dtype=numpy_dtype(dtype))
    )


def _zeros(shape, dtype) -> vd.storage.TensorStorage:
    return vd.storage.zeros(
        dtype=dtype, shape=tuple(int(extent) for extent in shape)
    )


# The `Topology` fields of integers; the others are REAL.
TOPOLOGY_TYPES = {
    name: vd.i32
    for name in (
        "sizes",
        "joints",
        "spans",
        "dof_links",
        "shapes",
        "contact_slots",
        "loops",
    )
}


def topology_row(template: WorldTemplate) -> dict[str, np.ndarray]:
    """Per `Topology` field the template's row, its contact slots against its own ground included."""
    topology = template.topology()
    dof_links = np.zeros(template.dof_count, dtype=np.int32)
    for index, link in enumerate(template.links):
        start = int(template.dof_starts[index])
        dof_links[start : start + JOINT_DOF[link.joint]] = index
    shapes = template.shape_arrays()
    loops = template.loop_arrays()
    slots = [
        (index, point)
        for index, shape in enumerate(template.shapes)
        for point in range(SHAPE_POINTS[shape.kind])
    ]
    sizes = np.zeros(k.SIZE_FIELDS, dtype=np.int32)
    sizes[
        [
            k.SIZE_LINKS,
            k.SIZE_DOFS,
            k.SIZE_CONFIGS,
            k.SIZE_LOOPS,
            k.SIZE_CONTACTS,
        ]
    ] = (
        template.link_count,
        template.dof_count,
        template.config_count,
        len(template.loops),
        len(slots),
    )
    return {
        "sizes": sizes,
        "joints": topology["joints"],
        "frames": topology["frames"],
        "spans": topology["spans"],
        "dof_links": dof_links,
        "shapes": shapes["shape_ints"],
        "shape_geometry": shapes["shape_geometry"],
        "contact_slots": np.array(slots or [(-1, 0)], dtype=np.int32),
        "loops": loops["loop_ints"],
        "loop_frames": loops["loop_frames"],
    }


@dataclass(frozen=True)
class BatchShape:
    """What a batch's kernels are specialized on, without its storages, so a Step can be cooked from it alone."""

    worlds: int
    real: object
    sizes: dict[str, int]
    specializations: dict


def batch_shape(
    template: WorldTemplate,
    worlds: int,
    *,
    real=vd.f64,
    ground: Plane | Heightmap = FLAT_GROUND,
    sensors: SensorOptions = NO_SENSORS,
) -> BatchShape:
    template.validate()
    links = template.link_count
    dofs = template.dof_count
    lanes = (
        k.SOLVE_LANES
        if max(links, dofs) <= k.SOLVE_LANES
        else 2 * k.SOLVE_LANES
    )
    if max(links, dofs) > lanes:
        raise ValueError(
            f"a world takes at most {lanes} links and dofs, one per lane of its workgroup"
        )
    limited = sum(1 for link in template.links if link.limit is not None)
    frictional = sum(
        JOINT_DOF[link.joint]
        for link in template.links
        if link.dynamics.frictionloss > 0.0
    )
    contacts = sum(SHAPE_POINTS[shape.kind] for shape in template.shapes)
    cone_rows = 3
    if any(
        material.torsional_friction > 0.0 for material in template.materials
    ):
        cone_rows += 1
    if any(material.rolling_friction > 0.0 for material in template.materials):
        cone_rows += 2
    loop_rows = sum(LOOP_ROWS[int(loop.kind)] for loop in template.loops)
    sizes = {
        "links": links,
        "dofs": dofs,
        "configs": template.config_count,
        "shapes": len(template.shapes),
        "loops": len(template.loops),
        "contacts": max(contacts, 1),
        "constraints": max(contacts + 2 * limited + frictional + loop_rows, 1),
        "rows": max(
            contacts * cone_rows + 2 * limited + frictional + loop_rows, 1
        ),
        "dense_rows": max(contacts * cone_rows + loop_rows, 1),
        "cone": cone_rows,
        "imus": len(sensors.imus),
        "rays": int(np.asarray(sensors.rays).reshape(-1, 3).shape[0]),
    }
    specializations = {
        REAL: real,
        k.LINKS: links,
        DOFS: dofs,
        k.CONFIGS: sizes["configs"],
        k.SHAPES: sizes["shapes"],
        k.LOOPS: sizes["loops"],
        k.CONTACTS: sizes["contacts"],
        k.CONSTRAINTS: sizes["constraints"],
        k.ROWS: sizes["rows"],
        k.DENSE_ROWS: sizes["dense_rows"],
        k.TRIANGLE: dofs * (dofs + 1) // 2,
        k.CONE_SIZE: cone_rows,
        k.WORLDS: int(worlds),
        k.GROUND: 1 if isinstance(ground, Heightmap) else 0,
        k.IMUS: sizes["imus"],
        k.RAYS: sizes["rays"],
        k.LANES: lanes,
        k.LINK_CAP: links,
        k.DOF_CAP: dofs,
        k.EXACT: 1,
    }
    return BatchShape(int(worlds), real, sizes, specializations)


class Model:
    """The storages of `worlds` copies of `template`, stepped by `step` with `substeps` substeps of `dt / substeps`."""

    def __init__(
        self,
        template: WorldTemplate,
        worlds: int,
        *,
        real=vd.f64,
        ground: Plane | Heightmap = FLAT_GROUND,
        sensors: SensorOptions = NO_SENSORS,
        solver: SolverOptions | None = None,
    ) -> None:
        self.shape = batch_shape(
            template, worlds, real=real, ground=ground, sensors=sensors
        )
        self.template = template
        self.worlds = self.shape.worlds
        self.real = real
        self.dtype = numpy_dtype(real)
        self.ground = ground
        self.solver = solver or SolverOptions.for_real(real)
        self.sizes = self.shape.sizes
        self._build_topology()
        self._build_parameters()
        self._build_state()
        self._build_scratch()
        self._build_sensors(sensors)
        self.settings = _zeros((k.SETTINGS,), real)

    # ---- construction ------------------------------------------------------------------------------------------------

    def _build_topology(self) -> None:
        real = self.real
        row = topology_row(self.template)
        # One topology row, the template's: an exact batch's kernels read it for every world.
        self.topology = k.Topology(
            **{
                name: _storage(array[None], TOPOLOGY_TYPES.get(name, real))
                for name, array in row.items()
            }
        )
        if isinstance(self.ground, Heightmap):
            heights = np.asarray(self.ground.heights, dtype=np.float64)
            if heights.ndim != 2 or min(heights.shape) < 2:
                raise ValueError(
                    "a heightmap has at least two rows and two columns"
                )
            grid = np.array(
                [
                    self.ground.cell[0],
                    self.ground.cell[1],
                    heights.shape[0],
                    heights.shape[1],
                ]
            )
        else:
            heights = np.zeros((2, 2))
            grid = np.array([1.0, 1.0, 2.0, 2.0])
        self.terrain = k.Terrain(
            heights=_storage(heights, real), grid=_storage(grid, real)
        )

    def _tile(self, array: np.ndarray) -> np.ndarray:
        return np.broadcast_to(array, (self.worlds, *array.shape)).copy()

    def _build_parameters(self) -> None:
        template = self.template
        real = self.real
        ground = np.zeros(8)
        if isinstance(self.ground, Plane):
            normal = np.asarray(self.ground.normal, dtype=np.float64)
            ground[0:3] = normal / np.linalg.norm(normal)
            ground[3] = self.ground.offset
        else:
            ground[0:3] = (0.0, 0.0, 1.0)
            ground[4:7] = self.ground.center
        self.parameter_arrays = {
            "inertia": self._tile(template.inertias()),
            "dofs": self._tile(template.dof_parameters()),
            "actuators": self._tile(template.actuators()),
            "materials": self._tile(template.material_array()),
            "gravity": self._tile(template.gravity),
            "ground": self._tile(ground),
        }
        self.parameters = k.Parameters(
            **{
                name: _storage(array, real)
                for name, array in self.parameter_arrays.items()
            }
        )

    def _build_state(self) -> None:
        q = assemble(self.template, self.template.rest_configuration())
        self.initial_q = q
        self.state = k.State(
            q=_storage(self._tile(q), self.real),
            v=_zeros((self.worlds, self.template.dof_count), self.real),
        )
        self.control = k.Control(
            force=_zeros((self.worlds, self.template.dof_count), self.real),
            command=_zeros((self.worlds, self.template.dof_count), self.real),
            wrench=_zeros(
                (self.worlds, self.template.link_count, 6), self.real
            ),
        )

    def _build_scratch(self) -> None:
        # The world is the scratch's first axis, so a world's workgroup reads and writes contiguous memory.
        w = self.worlds
        s = self.sizes
        real = self.real
        links = s["links"]
        dofs = s["dofs"]
        triangle = dofs * (dofs + 1) // 2
        self.dynamics = k.Dynamics(
            mass=_zeros((w, triangle), real),
            inverse=_zeros((w, triangle), real),
            free=_zeros((w, dofs), real),
            applied=_zeros((w, dofs), real),
            poses=_zeros((w, links, 12), real),
            twists=_zeros((w, links, 6), real),
            columns=_zeros((w, dofs, 6), real),
        )
        self.rows = k.Rows(
            constraints=_zeros((w, s["constraints"], 4), vd.i32),
            bounds=_zeros((w, s["constraints"]), real),
            rows=_zeros((w, s["rows"], 3), real),
            jacobian=_zeros((w, s["dense_rows"], dofs), real),
            impulses=_zeros((w, s["rows"]), real),
            contacts=_zeros((w, s["contacts"], 12), real),
            counts=_zeros((w, 4), vd.i32),
            coupled=_zeros((w,), vd.i32),
        )

    def counts(self) -> np.ndarray:
        """Per world its constraints, rows and contacts of the last substep, and the Newton iterations taken."""
        return self.rows.counts.to_numpy()

    def _build_sensors(self, options: SensorOptions) -> None:
        template = self.template
        real = self.real
        imu_count = max(len(options.imus), 1)
        imu_links = np.zeros(imu_count, dtype=np.int32)
        imu_frames = np.zeros((imu_count, 7))
        imu_frames[:, 3] = 1.0
        for index, (name, position, rotation) in enumerate(options.imus):
            imu_links[index] = template.link_index(name)
            imu_frames[index, 0:3] = position
            imu_frames[index, 3:7] = np.asarray(rotation) / np.linalg.norm(
                rotation
            )
        rays = np.asarray(options.rays, dtype=np.float64).reshape(-1, 3)
        ray_link = (
            template.link_index(options.ray_link)
            if options.ray_link is not None
            else 0
        )
        self.layout = k.SensorLayout(
            imu_links=_storage(imu_links, vd.i32),
            imu_frames=_storage(imu_frames, real),
            ray_link=_storage(np.array([ray_link]), vd.i32),
            rays=_storage(rays if rays.shape[0] else np.zeros((1, 3)), real),
        )
        w = self.worlds
        links = template.link_count
        self.sensors = k.Sensors(
            link_poses=_zeros((w, links, 7), real),
            link_velocities=_zeros((w, links, 6), real),
            contact_forces=_zeros((w, links, 3), real),
            imu=_zeros((w, imu_count, 6), real),
            imu_velocity=_zeros((w, imu_count, 3), real),
            heights=_zeros((w, max(rays.shape[0], 1)), real),
        )

    # ---- stepping ----------------------------------------------------------------------------------------------------

    def write_settings(self, dt: float, substeps: int) -> None:
        options = self.solver
        values = np.zeros(k.SETTINGS)
        values[k.SET_STEP] = dt / substeps
        values[k.SET_RELATIVE_TOLERANCE] = options.relative_tolerance
        values[k.SET_ABSOLUTE_TOLERANCE] = options.absolute_tolerance
        values[k.SET_NEWTON_ITERATIONS] = options.newton_iterations
        values[k.SET_SEARCH_ITERATIONS] = options.search_iterations
        values[k.SET_SEARCH_TOLERANCE] = options.search_tolerance
        values[k.SET_FRAME_STEP] = dt
        self.settings = _storage(values, self.real)

    def storages(self) -> dict[str, vd.storage.TensorStorage]:
        """Every storage `arguments` passes, named by its dotted leaf in `Step.forward`, the names a cooked Step
        binds."""
        groups = (
            "topology",
            "parameters",
            "terrain",
            "state",
            "control",
            "dynamics",
            "rows",
            "layout",
            "sensors",
        )
        named = {
            f"{group}.{field}": storage
            for group in groups
            for field, storage in vars(getattr(self, group)).items()
        }
        named["settings"] = self.settings
        return named

    def arguments(self) -> tuple:
        return (
            self.topology,
            self.parameters,
            self.terrain,
            self.state,
            self.control,
            self.dynamics,
            self.rows,
            self.layout,
            self.sensors,
            self.settings,
            np.uint32(self.worlds),
        )


class Step(vd.Module):
    """One step of a batch: `substeps` substeps of predict, constrain and solve, then the sensors, each a workgroup
    per world."""

    def __init__(self, shape: BatchShape, substeps: int) -> None:
        super().__init__()
        self.substeps = int(substeps)
        self.cooked = dict(shape.specializations)

    def forward(
        self,
        topology: k.Topology,
        parameters: k.Parameters,
        terrain: k.Terrain,
        state: k.State,
        control: k.Control,
        dynamics: k.Dynamics,
        rows: k.Rows,
        layout: k.SensorLayout,
        sensors: k.Sensors,
        settings: vd.TensorView[REAL, (k.SETTINGS,), vd.read],
        count: vd.u32,
    ) -> None:
        for _ in range(self.substeps):
            k.predict(
                topology,
                parameters,
                state,
                control,
                dynamics,
                settings,
                count,
                0,
                grid=(count, 1, 1),
                specializations=self.cooked,
            )
            k.constrain(
                topology,
                parameters,
                terrain,
                state,
                dynamics,
                rows,
                settings,
                count,
                0,
                grid=(count, 1, 1),
                specializations=self.cooked,
            )
            k.solve(
                topology,
                state,
                dynamics,
                rows,
                settings,
                count,
                0,
                grid=(count, 1, 1),
                specializations=self.cooked,
            )
        k.sense(
            topology,
            parameters,
            terrain,
            state,
            rows,
            layout,
            sensors,
            settings,
            count,
            0,
            grid=(count, 1, 1),
            specializations=self.cooked,
        )
