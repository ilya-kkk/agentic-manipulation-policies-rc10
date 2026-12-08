import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/amp_ros_bridge"))
from amp_ros_bridge.composite import select_target, timing_violation, verification_boundary


class ContactRules(unittest.TestCase):
    pose = [0., 0., 0., 1., 0., 0., 0.]
    fingers = [.025, .025]
    obj = {"id": "part", "centroid": [0., 0., 0.], "size": [.04, .04, .04]}

    def test_only_a_measured_unambiguous_object_inside_the_pads(self):
        ids = {"col:part", "col:other"}
        self.assertEqual(select_target([self.obj], self.pose, self.fingers, ids)[0], "col:part")
        for row in ({**self.obj, "centroid": [0., .012, 0.]},
                    {**self.obj, "centroid": [0., 0., -.03]},
                    {**self.obj, "size": [.03, .06, .04]},
                    {**self.obj, "id": "missing"}):
            self.assertIsNone(select_target([row], self.pose, self.fingers, ids)[0])
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            select_target([self.obj, {**self.obj, "id": "other"}], self.pose, self.fingers, ids)

    def test_transport_or_rotation_before_verified_lift_is_rejected(self):
        for pose in ([.02, 0., .005, 1., 0., 0., 0.], [0., 0., -.01, 1., 0., 0., 0.],
                     [0., 0., 0., 0., 1., 0., 0.]):
            with self.assertRaisesRegex(ValueError, "unconfirmed grasp"):
                verification_boundary([self.pose, pose])
        self.assertEqual(verification_boundary([self.pose, [0., 0., .027, *self.pose[3:]],
                                                [.20, .04, .2, *self.pose[3:]]]), 1)

    def test_velocity_failure_identifies_joint_time_and_actual_limit(self):
        detail = timing_violation([0., .5, 1.5], np.array([[0., 0.], [0., .6], [0., .6]]),
                                  np.ones(2), np.full(2, 100.), ["j1", "j2"])
        self.assertEqual((detail["quantity"], detail["joint"], detail["t"]), ("velocity", "j2", .5))
        self.assertAlmostEqual(detail["value"], 1.2)
        self.assertEqual(detail["limit"], 1.)
        self.assertEqual(timing_violation([0., 2.], [[0.], [.05]], 1., 1., ["j"]), {})


if __name__ == "__main__":
    unittest.main()
