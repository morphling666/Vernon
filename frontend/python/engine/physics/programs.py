"""Cooked physics batches: a Step Program per batch and the world file the engine binds it with.

A cooked Step is specialized on its template's sizes and its world count, so a batch is one template, one world count,
one scalar type and one substep count. The world file holds every storage the Step binds, by its dotted leaf name,
with its initial contents; the engine allocates and binds them without knowing what they mean.

    python -m engine.physics.programs littledog_stand -o <dir>

writes `<dir>/littledog_stand.world.json` and `.world.bin` for the batch whose Step `programs.py:littledog_stand`
declares.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path

import numpy as np
import vernon_dsl as vd

from engine.physics.cook import add_robot
from engine.physics.model import (
    Heightmap,
    Model,
    Plane,
    SensorOptions,
    Step,
    batch_shape,
)
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    JointType,
    Material,
    MotorControl,
    ShapeKind,
    TemplateBuilder,
    WorldTemplate,
)

ASSETS = Path(__file__).resolve().parents[4] / "assets"
LITTLEDOG = (
    ASSETS
    / "builtin"
    / "robotics"
    / "urdf"
    / "littledog"
    / "littledog.robot.json"
)

_DTYPES = {
    np.dtype(np.float64): "f64",
    np.dtype(np.float32): "f32",
    np.dtype(np.int32): "i32",
    np.dtype(np.uint32): "u32",
}


@dataclass(frozen=True)
class Batch:
    """`worlds` copies of `template()` stepped `dt` at a time in `substeps` substeps; `configure` edits the model's
    storages before they are written."""

    id: str
    template: Callable[[], WorldTemplate]
    worlds: int
    dt: float
    substeps: int = 4
    real: object = vd.f64
    ground: Plane | Heightmap = field(default_factory=Plane)
    sensors: SensorOptions = field(default_factory=SensorOptions)
    configure: Callable[[Model], None] | None = None

    def asset(self):
        shape = batch_shape(
            self.template(),
            self.worlds,
            real=self.real,
            ground=self.ground,
            sensors=self.sensors,
        )
        return vd.program_asset(id=self.id, program=Step(shape, self.substeps))

    def model(self) -> Model:
        model = Model(
            self.template(),
            self.worlds,
            real=self.real,
            ground=self.ground,
            sensors=self.sensors,
        )
        model.write_settings(self.dt, self.substeps)
        if self.configure is not None:
            self.configure(model)
        return model


def write_storages(
    header: dict,
    storages: dict[str, vd.storage.TensorStorage],
    name: str,
    directory: Path,
) -> Path:
    """Writes the world file `name.world.json`, `header` with `storages` listed, and its data into `directory`,
    returning the JSON's path."""
    directory.mkdir(parents=True, exist_ok=True)
    entries = []
    blob = bytearray()
    for leaf, storage in storages.items():
        array = np.ascontiguousarray(storage.to_numpy())
        entry = {
            "name": leaf,
            "dtype": _DTYPES[array.dtype],
            "shape": list(array.shape),
        }
        # All-zero storages, the scratch and the outputs, carry no bytes.
        if array.any():
            blob.extend(bytes(-len(blob) % 16))
            entry["offset"] = len(blob)
            entry["bytes"] = array.nbytes
            blob.extend(array.tobytes())
        entries.append(entry)
    (directory / f"{name}.world.bin").write_bytes(bytes(blob))
    path = directory / f"{name}.world.json"
    path.write_text(
        json.dumps(
            {**header, "storages": entries, "data": f"{name}.world.bin"},
            indent=1,
        )
    )
    return path


def write_world(batch: Batch, name: str, directory: Path) -> Path:
    """Writes `batch`'s world file `name.world.json` and its data into `directory`, returning the JSON's path."""
    model = batch.model()
    header = {
        "id": batch.id,
        "worlds": batch.worlds,
        "dt": batch.dt,
        "substeps": batch.substeps,
        "real": _DTYPES[np.dtype(model.dtype)],
        "dofs": model.template.dof_count,
        "configs": model.template.config_count,
        "links": [link.name for link in model.template.links],
        "values": {"count": batch.worlds},
    }
    return write_storages(header, model.storages(), name, directory)


# ---- batches ---------------------------------------------------------------------------------------------------------


def _pendulum(
    limit: tuple[float, float] | None = None, swing: float = 0.1
) -> WorldTemplate:
    """A unit mass a meter below a hinge about y three meters up, as `physics_system_test.cpp`'s pendulum."""
    builder = TemplateBuilder()
    builder.add_link(
        "bob",
        -1,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=(1e-4, 1e-4, 1e-4),
        center=(0.0, 0.0, -1.0),
        axis=(0.0, 1.0, 0.0),
        position=(0.0, 0.0, 3.0),
        limit=limit,
        initial=(swing,),
    )
    return builder.build()


def _ball(
    material: Material | None = None, ground: Material | None = None
) -> WorldTemplate:
    """A free unit ball of radius 0.5 dropped from 0.7 onto the plane, as `physics_system_test.cpp`'s ball."""
    builder = TemplateBuilder(ground_material=ground)
    link = builder.add_link(
        "ball",
        -1,
        JointType.FREE,
        mass=1.0,
        inertia=(0.1, 0.1, 0.1),
        initial=(1, 0, 0, 0, 0.0, 0.0, 0.7),
    )
    builder.add_shape(link, ShapeKind.SPHERE, (0.5,), material=material)
    return builder.build()


BOUNCY = Material(restitution=0.5)


def _littledog() -> WorldTemplate:
    builder = TemplateBuilder()
    add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 0.2))
    return builder.build()


def _stand(model: Model) -> None:
    """Position control at soft gains toward a crouched stance, the physics tests' standing LittleDog."""
    actuators = model.parameter_arrays["actuators"].copy()
    actuated = actuators[:, :, ACT_CONTROL] == MotorControl.TORQUE
    actuators[:, :, ACT_CONTROL][actuated] = MotorControl.POSITION
    actuators[:, :, ACT_KP][actuated] = 5.0
    actuators[:, :, ACT_KV][actuated] = 0.1
    model.parameters.actuators.copy_from_numpy(
        np.ascontiguousarray(actuators, dtype=model.dtype)
    )
    template = model.template
    stand = np.zeros(template.dof_count)
    for index, link in enumerate(template.links):
        start = int(template.dof_starts[index])
        if link.joint_name.endswith("hip_pitch"):
            stand[start] = 0.6
        elif link.joint_name.endswith("knee"):
            stand[start] = -1.2
    rows = np.broadcast_to(stand, (model.worlds, stand.size))
    model.control.command.copy_from_numpy(
        np.ascontiguousarray(rows, dtype=model.dtype)
    )


BATCHES = {
    "pendulum": Batch(
        "physics/tests/pendulum", _pendulum, worlds=1, dt=1e-3, substeps=1
    ),
    "limited_pendulum": Batch(
        "physics/tests/limited_pendulum",
        partial(_pendulum, (-0.2, 0.2), 0.0),
        worlds=1,
        dt=1e-3,
        substeps=1,
    ),
    "ball": Batch("physics/tests/ball", _ball, worlds=1, dt=0.01, substeps=1),
    "soft_ball": Batch(
        "physics/tests/soft_ball",
        partial(_ball, Material(stiffness=1000.0, damping=50.0)),
        worlds=1,
        dt=1e-3,
        substeps=1,
    ),
    "bouncy_ball": Batch(
        "physics/tests/bouncy_ball",
        partial(_ball, BOUNCY, BOUNCY),
        worlds=1,
        dt=0.005,
        substeps=1,
    ),
    "littledog_stand": Batch(
        "physics/tests/littledog_stand",
        _littledog,
        worlds=2,
        dt=0.02,
        configure=_stand,
    ),
}

pendulum = BATCHES["pendulum"].asset()
limited_pendulum = BATCHES["limited_pendulum"].asset()
ball = BATCHES["ball"].asset()
soft_ball = BATCHES["soft_ball"].asset()
bouncy_ball = BATCHES["bouncy_ball"].asset()
littledog_stand = BATCHES["littledog_stand"].asset()


def _main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m engine.physics.programs",
        description=__doc__.split("\n")[0],
    )
    parser.add_argument(
        "batch",
        choices=sorted(BATCHES),
        help="the batch, named as its Step's asset declaration",
    )
    parser.add_argument("-o", "--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    vd.init(arch=vd.cpu)
    print(
        write_world(BATCHES[arguments.batch], arguments.batch, arguments.output)
    )
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
