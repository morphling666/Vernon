"""Python systems in an application's schedule, without graphics."""

import time
import unittest

import numpy as np
from engine import api, application
from engine.system import Clock, Event, Phase, System

_PLACED = api.ParentFromLocal(
    parent=api.Entity(),
    transform=api.Transform(
        kind=api.TransformKind.rigid,
        rotation=np.eye(3).ravel().tolist(),
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[0.0] * 9,
        translation=[1.0, 0.0, 0.0],
    ),
)


class _Calling(System):
    """Records its name and then calls `call(self, access)` each run."""

    def __init__(self, entity, log, call=None):
        super().__init__()
        self.entity = entity
        self.log = log
        self.call = call

    def run(self, access, clock: Clock) -> None:
        self.log.append(type(self).__name__)
        if self.call is not None:
            self.call(self, access)


class Placer(_Calling):
    writes = (api.ParentFromLocal,)


class Watcher(_Calling):
    reads = (api.WorldFromLocal,)


class Builder(_Calling):
    """Calls `call(self, world)` each run, as a structural system reaches
    its whole world."""

    structural = True

    def run(self, world, clock: Clock) -> None:
        super().run(world, clock)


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


def _ping(system, access):
    system.publish(Ping(len(system.log)))


class Steering(_Calling):
    sets = ("Control",)


class PathPlanner(_Calling):
    sets = ("Planning",)


class Pauser(System):
    """Records its clocks, and pauses the game from its second run on."""

    writes = (api.TimeControl,)

    def __init__(self, entity):
        super().__init__()
        self.entity = entity
        self.clocks = []

    def run(self, access, clock: Clock) -> None:
        self.clocks.append(clock)
        if len(self.clocks) >= 2:
            access.set(self.entity, api.TimeControl(scale=1.0, paused=True))


def _place(system, access):
    access.set(system.entity, _PLACED)


class SystemTest(unittest.TestCase):
    def setUp(self):
        self.app = api.Application.create()
        self.world = api.World.create()
        self.entity = api.entity_create(self.world)
        self.log = []

    def tearDown(self):
        self.app.destroy()
        self.world.destroy()

    def add(self, kind, call=None):
        return application.add_system(
            self.app, self.world, kind(self.entity, self.log, call)
        )

    def test_a_writer_runs_before_the_reader_of_what_it_derives(self):
        self.add(Painter)
        self.add(Watcher)
        self.add(Placer, _place)
        self.app.update()
        self.assertEqual(self.log, ["Placer", "Watcher", "Painter"])

    def test_two_writers_of_a_component_need_an_order(self):
        self.add(Placer)
        with self.assertRaisesRegex(ValueError, "both write"):
            self.add(Placer)
        self.add(LatePlacer)

    def test_a_component_the_api_does_not_name_is_refused(self):
        with self.assertRaisesRegex(ValueError, "no component of the API"):
            self.add(Misnamed)

    def test_only_a_fixed_system_has_a_fixed_step(self):
        with self.assertRaisesRegex(ValueError, "declares a fixed step"):
            self.add(Paced)
        handle = self.add(Watcher)
        with self.assertRaisesRegex(ValueError, "is not a fixed system"):
            application.set_fixed_step(self.app, handle, 0.1)

    def test_sets_order_systems_by_name(self):
        self.add(Steering)
        self.add(PathPlanner)
        application.order_sets(self.app, "Planning", "Control")
        self.app.update()
        self.assertEqual(self.log, ["PathPlanner", "Steering"])

    def test_publishers_run_before_the_readers_of_their_events(self):
        heard = []

        def listen(system, access):
            heard.extend(event.value for event in system.events(Ping))

        self.add(Listener, listen)
        self.add(Pinger, _ping)
        self.app.update()
        self.app.update()
        self.assertEqual(self.log, ["Pinger", "Listener"] * 2)
        self.assertEqual(heard, [1, 3])

    def test_a_system_on_no_world_runs_without_an_access(self):
        reached = []
        system = Steering(self.entity, self.log, lambda _, a: reached.append(a))
        application.add_system(self.app, None, system)
        self.app.update()
        self.assertEqual(reached, [None])

    def test_pausing_stops_the_game_clock_from_the_next_frame(self):
        self.world.access().set(
            self.entity, api.TimeControl(scale=1.0, paused=False)
        )
        application.set_time_control(self.app, self.world, self.entity)
        pauser = Pauser(self.entity)
        application.add_system(self.app, self.world, pauser)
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
            application.set_time_control(self.app, self.world, self.entity)

    def test_publishing_takes_a_declaration(self):
        self.add(Listener, _ping)
        with self.assertRaisesRegex(
            RuntimeError, "publishes events:Ping without declaring it"
        ):
            self.app.update()

    def test_a_system_reaching_past_its_declaration_fails_the_update(self):
        def light(system, access):
            lens = api.CameraLens(vertical_fov=0.5, z_near=0.1, z_far=10.0)
            access.set(system.entity, lens)

        self.add(Placer, light)
        with self.assertRaisesRegex(
            RuntimeError, "writes vernon:CameraLens without declaring it"
        ):
            self.app.update()

    def test_creating_entities_takes_a_structural_system(self):
        def build(system, reached):
            api.entity_create(self.world)

        self.add(Placer, build)
        with self.assertRaisesRegex(RuntimeError, "is not structural"):
            self.app.update()
        self.app.destroy()
        self.app = api.Application.create()
        self.add(Builder, build)
        self.app.update()

    def test_a_system_reaches_its_world_only_through_its_access(self):
        def grab(system, access):
            self.world.access().set(system.entity, _PLACED)

        self.add(Placer, grab)
        with self.assertRaisesRegex(RuntimeError, "is not structural"):
            self.app.update()

    def test_an_access_lives_only_for_its_run(self):
        kept = []
        self.add(Placer, lambda _, access: kept.append(access))
        self.app.update()
        with self.assertRaisesRegex(
            api.HostExecutionError, "lives only for its run"
        ):
            kept[0].set(self.entity, _PLACED)

    def test_only_a_present_system_acts_outside_the_process(self):
        def create(system, access):
            api.World.create()

        self.add(Watcher, create)
        with self.assertRaisesRegex(RuntimeError, "outside the process"):
            self.app.update()
        self.app.destroy()
        self.app = api.Application.create()
        self.add(Painter, create)
        self.app.update()


if __name__ == "__main__":
    unittest.main()
