"""Python systems in an application's schedule, without graphics."""

import time
import unittest

import numpy as np
from engine import api
from engine.application import Application
from engine.system import Clock, Event, Phase, System

_PLACED = api.ParentFromLocal(
    parent=api.Entity(),
    transform=api.Transform(
        kind=api.TransformKind.rigid,
        rotation=np.eye(3).tolist(),
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[[0.0] * 3] * 3,
        translation=[1.0, 0.0, 0.0],
    ),
)


class _Calling(System):
    """Records its name and then calls `call(self)` each run."""

    def __init__(self, world, entity, log, call=None):
        super().__init__(world)
        self.entity = entity
        self.log = log
        self.call = call

    def run(self, clock: Clock) -> None:
        self.log.append(type(self).__name__)
        if self.call is not None:
            self.call(self)


class Placer(_Calling):
    writes = (api.ParentFromLocal,)


class Watcher(_Calling):
    reads = (api.WorldFromLocal,)


class Builder(_Calling):
    structural = True


class LatePlacer(_Calling):
    writes = (api.ParentFromLocal,)
    after = (Placer,)


class Painter(_Calling):
    phase = Phase.Present


class Misnamed(_Calling):
    reads = (Clock,)


class Paced(_Calling):
    fixed_step = 0.1


class Ping(Event):
    def __init__(self, value):
        self.value = value


class Pinger(_Calling):
    publishes = (Ping,)


class Listener(_Calling):
    reads = (Ping,)


def _ping(system):
    system.publish(Ping(len(system.log)))


class Steering(_Calling):
    sets = ("Control",)


class PathPlanner(_Calling):
    sets = ("Planning",)


class Pauser(System):
    """Records its clocks, and pauses the game from its second run on."""

    writes = (api.TimeControl,)

    def __init__(self, world, entity):
        super().__init__(world)
        self.entity = entity
        self.clocks = []

    def run(self, clock: Clock) -> None:
        self.clocks.append(clock)
        if len(self.clocks) >= 2:
            api.time_control_set(
                self.world,
                self.entity,
                api.TimeControl(scale=1.0, paused=True),
            )


def _place(system):
    api.parent_from_local_set(system.world, system.entity, _PLACED)


class SystemTest(unittest.TestCase):
    def setUp(self):
        self.app = Application()
        self.world = api.world_create()
        self.entity = api.entity_create(self.world)
        self.log = []

    def tearDown(self):
        self.app.shutdown()

    def system(self, kind, call=None):
        return kind(self.world, self.entity, self.log, call)

    def test_a_writer_runs_before_the_reader_of_what_it_derives(self):
        self.app.add_system(self.system(Painter))
        self.app.add_system(self.system(Watcher))
        self.app.add_system(self.system(Placer, _place))
        self.app.update()
        self.assertEqual(self.log, ["Placer", "Watcher", "Painter"])

    def test_two_writers_of_a_component_need_an_order(self):
        self.app.add_system(self.system(Placer))
        with self.assertRaisesRegex(ValueError, "both write"):
            self.app.add_system(self.system(Placer))
        self.app.add_system(self.system(LatePlacer))

    def test_a_component_the_api_does_not_name_is_refused(self):
        with self.assertRaisesRegex(ValueError, "no component of the API"):
            self.app.add_system(self.system(Misnamed))

    def test_only_a_fixed_system_has_a_fixed_step(self):
        with self.assertRaisesRegex(ValueError, "declares a fixed step"):
            self.app.add_system(self.system(Paced))
        handle = self.app.add_system(self.system(Watcher))
        with self.assertRaisesRegex(ValueError, "is not a fixed system"):
            self.app.set_fixed_step(handle, 0.1)

    def test_sets_order_and_conditions_guard_systems_by_name(self):
        self.app.add_system(self.system(Steering))
        self.app.add_system(self.system(PathPlanner))
        self.app.order_sets("Planning", "Control")
        armed = []
        self.app.run_if("Control", lambda: bool(armed))
        self.app.update()
        self.assertEqual(self.log, ["PathPlanner"])
        armed.append(True)
        self.app.update()
        self.assertEqual(self.log, ["PathPlanner", "PathPlanner", "Steering"])

    def test_a_condition_reads_only_what_it_declares(self):
        def lensed():
            return api.camera_lens_get(self.world, self.entity) is None

        self.app.add_system(self.system(Steering))
        self.app.run_if(
            "Control", lensed, self.world, reads=(api.WorldFromLocal,)
        )
        with self.assertRaisesRegex(
            RuntimeError, "reads vernon:CameraLens without declaring it"
        ):
            self.app.update()

    def test_publishers_run_before_the_readers_of_their_events(self):
        heard = []

        def listen(system):
            heard.extend(event.value for event in system.events(Ping))

        self.app.add_system(self.system(Listener, listen))
        self.app.add_system(self.system(Pinger, _ping))
        self.app.update()
        self.app.update()
        self.assertEqual(self.log, ["Pinger", "Listener"] * 2)
        self.assertEqual(heard, [1, 3])

    def test_pausing_stops_the_game_clock_from_the_next_frame(self):
        api.time_control_set(
            self.world,
            self.entity,
            api.TimeControl(scale=1.0, paused=False),
        )
        self.app.set_time_control(self.world, self.entity)
        pauser = Pauser(self.world, self.entity)
        self.app.add_system(pauser)
        for _ in range(3):
            self.app.update()
            time.sleep(0.01)
        first, second, paused = pauser.clocks
        self.assertEqual(first.step, 0.0)
        self.assertGreater(second.step, 0.0)
        self.assertEqual(second.step, second.real_step)
        self.assertEqual(paused.step, 0.0)
        self.assertEqual(paused.time, second.time)
        self.assertGreater(paused.real_step, 0.0)

    def test_a_time_control_takes_a_living_entity(self):
        api.entity_destroy(self.world, self.entity)
        with self.assertRaisesRegex(ValueError, "is not alive"):
            self.app.set_time_control(self.world, self.entity)

    def test_publishing_takes_a_declaration(self):
        self.app.add_system(self.system(Listener, _ping))
        with self.assertRaisesRegex(
            RuntimeError, "publishes events:Ping without declaring it"
        ):
            self.app.update()

    def test_a_system_reaching_past_its_declaration_fails_the_update(self):
        def light(system):
            lens = api.CameraLens(vertical_fov=0.5, z_near=0.1, z_far=10.0)
            api.camera_lens_set(system.world, system.entity, lens)

        self.app.add_system(self.system(Placer, light))
        with self.assertRaisesRegex(
            RuntimeError, "writes vernon:CameraLens without declaring it"
        ):
            self.app.update()

    def test_creating_entities_takes_a_structural_system(self):
        def build(system):
            api.entity_create(system.world)

        self.app.add_system(self.system(Placer, build))
        with self.assertRaisesRegex(RuntimeError, "is not structural"):
            self.app.update()
        self.app.shutdown()
        self.app = Application()
        self.app.add_system(self.system(Builder, build))
        self.app.update()

    def test_only_a_present_system_acts_outside_the_process(self):
        def create(system):
            api.world_create()

        self.app.add_system(self.system(Watcher, create))
        with self.assertRaisesRegex(RuntimeError, "outside the process"):
            self.app.update()
        self.app.shutdown()
        self.app = Application()
        self.app.add_system(self.system(Painter, create))
        self.app.update()


if __name__ == "__main__":
    unittest.main()
