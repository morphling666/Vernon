"""The robot binding, under a GUI, whose asset service URDF materials need.

It opens a window, so run it on the desktop.
"""

import gc
import unittest
from pathlib import Path

import numpy as np
from engine.application import Application
from engine.robotics.joint import BaseJointType
from engine.robotics.robot import ArticulationSimBody
from engine.scene.scene import SceneSystem
from engine.system import Clock

_URDF_DIR = Path(__file__).resolve().parents[5] / "assets/builtin/robotics/urdf"
_ACROBOT = str(_URDF_DIR / "acrobot/Acrobot.urdf")
_FRAME = Clock(time=0.0, step=0.0)


class RobotTest(unittest.TestCase):
    def setUp(self):
        self.app = Application()
        self.app.add_ui(width=64, height=64)

    def tearDown(self):
        gc.collect()
        self.app.shutdown()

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
        scene = SceneSystem(self.app._ui)
        body = ArticulationSimBody("acrobot", scene)
        body.import_from_urdf(_ACROBOT)
        self.assertEqual(body.dof, 2)
        scene.run(_FRAME)
        del body
        gc.collect()
        scene.run(_FRAME)
        another = ArticulationSimBody("acrobot", scene)
        another.import_from_urdf(_ACROBOT)
        scene.run(_FRAME)


if __name__ == "__main__":
    unittest.main()
