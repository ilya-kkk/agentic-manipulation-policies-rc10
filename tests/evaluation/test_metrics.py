"""Container and grasp measurements."""

import math
import unittest

from rc10_evals.metrics import container_deviation, still_held
from rc10_evals.types import OutcomeMeasurement


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _yaw(angle: float):
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


class MetricsTest(unittest.TestCase):
    def test_cube_resting_in_the_bin_is_inside(self):
        outside, inside = container_deviation(OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY))
        self.assertEqual(outside, 0.0)
        self.assertTrue(inside)

    def test_cube_on_the_table_is_outside(self):
        outside, inside = container_deviation(OutcomeMeasurement((0.59, -0.23, 0.3202), IDENTITY))
        self.assertFalse(inside)
        self.assertGreater(outside, 0.005)

    def test_yaw_near_the_wall_sticks_out(self):
        outside, inside = container_deviation(
            OutcomeMeasurement((0.556, 0.28, 0.34), _yaw(math.pi / 4)),
        )
        self.assertFalse(inside)
        self.assertGreater(outside, 0.005)

    def test_missing_orientation_is_not_a_containment_decision(self):
        outside, inside = container_deviation(OutcomeMeasurement((0.64, 0.28, 0.34), None))
        self.assertIsNone(outside)
        self.assertIsNone(inside)

    def test_open_gap_is_not_held_without_a_tcp_sample(self):
        self.assertFalse(still_held(OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, None, 0.08)))

    def test_pinch_at_the_tcp_is_held(self):
        self.assertTrue(still_held(
            OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, (0.64, 0.28, 0.34), 0.04),
        ))

    def test_pinch_far_from_the_object_is_not_this_object(self):
        self.assertFalse(still_held(
            OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, (0.2, -0.4, 0.6), 0.04),
        ))

    def test_missing_gap_is_unknown(self):
        self.assertIsNone(still_held(
            OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, (0.2, -0.4, 0.6), None),
        ))

    def test_pinched_gap_without_tcp_is_unknown(self):
        self.assertIsNone(still_held(OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, None, 0.04)))


if __name__ == "__main__":
    unittest.main()
