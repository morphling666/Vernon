import unittest

import numpy as np
from engine.location.osm_gis import (
    GlobalPosition,
    estimate_road_width_meters,
)


class GlobalPositionTest(unittest.TestCase):
    def test_gps_to_unit_from_degrees_returns_unit_ecef_direction(self):
        unit = GlobalPosition.gps_to_unit_from_degrees(0.0, 90.0)

        np.testing.assert_allclose(unit, np.array([0.0, 1.0, 0.0]), atol=1e-12)

    def test_get_enu_basis_returns_orthonormal_basis(self):
        basis = GlobalPosition(30.0, 120.0, 10.0).get_enu_basis()

        np.testing.assert_allclose(basis.T @ basis, np.eye(3), atol=1e-12)


class EstimateRoadWidthMetersTest(unittest.TestCase):
    def test_uses_explicit_meter_width_before_other_tags(self):
        width = estimate_road_width_meters(
            {"highway": "residential", "lanes": "4", "width": "6.5 m"}
        )

        self.assertEqual(width, 6.5)

    def test_estimates_width_from_lanes_when_width_is_missing(self):
        width = estimate_road_width_meters({"highway": "primary", "lanes": "3"})

        self.assertEqual(width, 10.5)

    def test_falls_back_to_highway_type_default(self):
        width = estimate_road_width_meters({"highway": "footway"})

        self.assertEqual(width, 1.5)


if __name__ == "__main__":
    unittest.main()
