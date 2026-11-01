"""The robot binding, under a GUI, whose asset service URDF materials need.

It opens a window, so run it on the desktop.
"""

import gc
import unittest
from pathlib import Path

import numpy as np
from engine import api, application
from engine.robotics.joint import BaseJointType
from engine.robotics.robot import ArticulationSimBody
from engine.scene.scene import SceneSystem

_URDF_DIR = Path(__file__).resolve().parents[5] / "assets/builtin/robotics/urdf"
_ACROBOT = str(_URDF_DIR / "acrobot/Acrobot.urdf")


class RobotTest(unittest.TestCase):
    def setUp(self):
        self.app = api.Application.create()
        self.app.open_window("gui", 64, 64, True)

    def tearDown(self):
        gc.collect()
        self.app.destroy()

    def test_a_floating_base_adds_a_quaternion_to_the_configuration(self):
        body = ArticulationSimBody("little dog")
        body.import_from_urdf(
            str(_URDF_DIR / "littledog/LittleDog.urdf"),
            BaseJointType.FloatingBase,
        )
        self.assertEqual(body.nv, 6 + 12)
        self.assertEqual(body.dof, body.nv)
        self.assertEqual(body.nq, 7 + 12)

    def test_the_regressor_has_a_row_per_degree_of_freedom(self):
        body = ArticulationSimBody("acrobot")
        body.import_from_urdf(_ACROBOT)
        self.assertEqual((body.nq, body.nv), (2, 2))
        regressor = body.compute_joint_torque_regressor(
            np.zeros(body.nq), np.zeros(body.nv), np.zeros(body.nv)
        )
        self.assertEqual(regressor.shape[0], body.nv)

    def test_importing_twice_is_an_error(self):
        body = ArticulationSimBody("acrobot")
        body.import_from_urdf(_ACROBOT)
        with self.assertRaises(RuntimeError):
            body.import_from_urdf(_ACROBOT)

    def test_a_robot_leaves_its_scene_when_it_goes(self):
        scene = SceneSystem(application.gui(self.app))
        application.add_system(self.app, scene.world, scene)
        body = ArticulationSimBody("acrobot", scene)
        body.import_from_urdf(_ACROBOT)
        self.assertEqual(body.dof, 2)
        self.app.update()
        del body
        gc.collect()
        self.app.update()
        another = ArticulationSimBody("acrobot", scene)
        another.import_from_urdf(_ACROBOT)
        self.app.update()


if __name__ == "__main__":
    unittest.main()
