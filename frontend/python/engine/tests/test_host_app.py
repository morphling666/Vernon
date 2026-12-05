"""A Host app in an application's schedule beside a Python system, in Python
mode, and its main run as `python patrol.py` and as the executable its AOT
build links (HostPatrolApp)."""

import importlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from engine import api, application
from engine.system import Clock, System
from vernon_dsl.hostlang import ExternRegistry, HostModule

_REPO_ROOT = Path(__file__).resolve().parents[4]
_PROGRAMS = Path(__file__).resolve().parent / "host_programs"
_FRAMES = 8
_STEP = 0.25
# Patrol's rover east of the origin after each frame: 2 m/s for 0.25 s steps,
# turning back past 1 m; the first frame advances nothing.
_EASTS = [0.0, 0.5, 1.0, 1.5, 1.0, 0.5, 0.0, -0.5]
_MAIN_OPTIONS = ["--frames", str(_FRAMES), "--step", str(_STEP), "--save"]


def _executable() -> Path | None:
    """The HostPatrolApp a build of this checkout linked, if any."""
    for build in ("windows_build", "linux_build", "osx_build", "asan_build"):
        tests = _REPO_ROOT / build / "Vernon" / "api" / "tests"
        for name in ("Release/HostPatrolApp.exe", "HostPatrolApp"):
            if (tests / name).is_file():
                return tests / name
    return None


def _entities(scene: Path) -> list:
    """The scene's entities without their ids, which each run draws anew."""
    saved = json.loads(scene.read_text(encoding="utf-8"))
    return [entity["components"] for entity in saved["entities"]]


def _program(name: str):
    return importlib.import_module(name)


class Follower(System):
    """A Python system reading what the Host system Patrol writes."""

    reads = (api.ParentFromLocal,)

    def __init__(self):
        super().__init__()
        self.easts = []

    def run(self, access: api.Access, clock: Clock) -> None:
        for rover in access.entities(api.ParentFromLocal):
            placed = access.get(rover, api.ParentFromLocal)
            self.easts.append(float(placed.transform.translation[0]))


class HostAppTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Host modules import the schema as Vernon.api.schema.vernon.
        for path in (_REPO_ROOT, _PROGRAMS):
            if str(path) not in sys.path:
                sys.path.insert(0, str(path))

    def setUp(self):
        self.app = api.Application.create()
        self.app.set_frame_step(_STEP)

    def tearDown(self):
        if self.app is not None:
            self.app.destroy()

    def run_patrol(self, follower=False) -> api.World:
        world = api.World(_program("patrol").patrol_world(self.app, 2.0))
        if follower:
            self.follower = Follower()
            application.add_system(self.app, world, self.follower)
        for _ in range(_FRAMES):
            self.app.update()
        return world

    def test_host_and_python_systems_share_a_schedule(self):
        world = self.run_patrol(follower=True)
        # The reader of what Patrol writes runs after it in every frame.
        self.assertEqual(self.follower.easts, _EASTS)
        access = world.access()
        (rover,) = access.entities(api.Name)
        self.assertEqual(api.name_get_value(access, rover), "rover 7")

    def test_the_app_configures_the_systems_it_adds(self):
        world = api.World(_program("patrol").patrol_world(self.app, 4.0))
        for _ in range(3):
            self.app.update()
        access = world.access()
        (rover,) = access.entities(api.ParentFromLocal)
        placed = access.get(rover, api.ParentFromLocal)
        # 4 m/s for two 0.25 s steps, past the 1 m reach on the second.
        self.assertEqual(float(placed.transform.translation[0]), 2.0)

    def test_destroying_the_app_removes_its_systems_but_not_its_worlds(self):
        world = api.World(_program("patrol").patrol_world(self.app, 2.0))
        self.app.update()
        self.app.destroy()
        self.app = None
        access = world.access()
        (rover,) = access.entities(api.Name)
        world.destroy()
        with self.assertRaisesRegex(Exception, "is not alive"):
            access.entities(api.Name)

    def test_main_runs_as_python_and_as_the_executable(self):
        world = self.run_patrol()
        with tempfile.TemporaryDirectory() as directory:
            expected = Path(directory) / "expected.scene.json"
            api.scene_save(world, str(expected))
            python_mode = Path(directory) / "python.scene.json"
            environment = dict(
                os.environ, PYTHONPATH=os.pathsep.join(map(str, sys.path))
            )
            ran = subprocess.run(
                [
                    sys.executable,
                    str(_PROGRAMS / "patrol.py"),
                    *_MAIN_OPTIONS,
                    str(python_mode),
                ],
                capture_output=True,
                text=True,
                env=environment,
                check=False,
            )
            self.assertEqual(ran.returncode, 0, ran.stderr)
            self.assertEqual(_entities(python_mode), _entities(expected))
            executable = _executable()
            if executable is None:
                self.skipTest("no build linked HostPatrolApp")
            linked = Path(directory) / "linked.scene.json"
            ran = subprocess.run(
                [str(executable), *_MAIN_OPTIONS, str(linked)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(ran.returncode, 0, ran.stderr)
            self.assertEqual(_entities(linked), _entities(expected))

    def test_a_host_system_reaching_past_its_declaration_is_refused(self):
        with self.assertRaisesRegex(
            Exception, "Builder.run calls .*entity_create.*structural"
        ):
            _program("unstructured").start(self.app)

    def test_a_host_system_takes_what_its_declaration_reaches(self):
        with self.assertRaisesRegex(
            Exception, "reaches its world through its Access"
        ):
            _program("unstructured").grab(self.app)

    def test_a_failed_run_keeps_the_python_exception(self):
        def policy(observation):
            raise ValueError("no policy loaded")

        faulty = _program("faulty")
        module = HostModule.attach(
            faulty, ExternRegistry().bind("faulty_policy", policy)
        )
        faulty.start(self.app)
        with self.assertRaisesRegex(
            Exception, "Faulty: run failed with status 1"
        ):
            self.app.update()
        self.assertIsInstance(module.take_error(), ValueError)


if __name__ == "__main__":
    unittest.main()
