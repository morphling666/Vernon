import unittest

import numpy as np
from engine.scene.landscape import PointsCloud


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


if __name__ == "__main__":
    unittest.main()
