import unittest

import numpy as np
from engine.scene.landscape import PointsCloud, fit_obb_3d


class FitObb3DTest(unittest.TestCase):
    def test_fit_obb_3d_returns_center_size_and_yaw(self):
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [4.0, 0.0, 0.0],
                [0.0, 2.0, 2.0],
                [4.0, 2.0, 2.0],
            ]
        )
        confidence = np.ones(points.shape[0])

        center, length, width, height, yaw = fit_obb_3d(points, confidence)

        np.testing.assert_allclose(center, np.array([2.0, 1.0, 1.0]))
        self.assertAlmostEqual(length, 4.0)
        self.assertAlmostEqual(width, 2.0)
        self.assertAlmostEqual(height, 2.0)
        self.assertAlmostEqual(yaw, 0.0)


class PointsCloudTest(unittest.TestCase):
    def test_terrain_points_merge_by_label(self):
        points_cloud = PointsCloud()
        first_pos = np.array([[1.0], [2.0], [3.0]])
        second_pos = np.array([[4.0], [5.0], [6.0]])

        points_cloud.add_terrain_points("floor", first_pos, np.array([0.8]))
        points_cloud.add_terrain_points("floor", second_pos, np.array([0.9]))

        self.assertEqual(list(points_cloud.terrain.keys()), ["floor"])
        np.testing.assert_allclose(
            points_cloud.terrain["floor"].world_pos,
            np.array([[1.0, 4.0], [2.0, 5.0], [3.0, 6.0]]),
        )
        np.testing.assert_allclose(
            points_cloud.terrain["floor"].confidence,
            np.array([0.8, 0.9]),
        )

    def test_object_points_group_by_label_and_remain_distinct(self):
        points_cloud = PointsCloud()
        first_pos = np.array([[1.0], [2.0], [3.0]])
        second_pos = np.array([[4.0], [5.0], [6.0]])

        points_cloud.add_object_points("box", first_pos, np.array([0.8]))
        points_cloud.add_object_points("box", second_pos, np.array([0.9]))

        self.assertEqual(list(points_cloud.objects.keys()), ["box"])
        self.assertEqual(len(points_cloud.objects["box"]), 2)
        self.assertIsNot(
            points_cloud.objects["box"][0],
            points_cloud.objects["box"][1],
        )


if __name__ == "__main__":
    unittest.main()
