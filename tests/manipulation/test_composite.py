import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/amp_ros_bridge"))
from amp_ros_bridge.composite import (
    PAD_CONTACT_OVERTRAVEL_M, PhaseTimingError, controller_samples, select_target,
    timing_violation, verification_boundary,
)


class ContactRules(unittest.TestCase):
    pose = [0., 0., 0., 1., 0., 0., 0.]
    fingers = [.025, .025]
    obj = {"id": "part", "centroid": [0., 0., 0.], "size": [.04, .04, .04]}

    def test_only_a_measured_unambiguous_object_inside_the_pads(self):
        ids = {"col:part", "col:other"}
        target, close_m = select_target([self.obj], self.pose, self.fingers, ids)
        self.assertEqual(target, "col:part")
        self.assertAlmostEqual(close_m, .02 - .0017/2 - PAD_CONTACT_OVERTRAVEL_M)
        for row in ({**self.obj, "centroid": [0., .012, 0.]},
                    {**self.obj, "centroid": [0., 0., -.03]},
                    {**self.obj, "size": [.03, .06, .04]},
                    {**self.obj, "id": "missing"}):
            self.assertIsNone(select_target([row], self.pose, self.fingers, ids)[0])
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            select_target([self.obj, {**self.obj, "id": "other"}], self.pose, self.fingers, ids)

    def test_close_target_follows_the_farther_measured_pad_face(self):
        shifted = {**self.obj, "centroid": [0., .004, 0.]}
        _target, close_m = select_target([shifted], self.pose, self.fingers, {"col:part"})
        self.assertAlmostEqual(close_m, .024 - .0017/2 - PAD_CONTACT_OVERTRAVEL_M)
        self.assertGreater(close_m, 0.)
        self.assertLess(close_m, min(self.fingers))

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

    def test_controller_spline_checks_excursion_between_equal_knots(self):
        def point(t, velocity):
            return SimpleNamespace(positions=[0.], velocities=[velocity], accelerations=[0.],
                                   time_from_start=SimpleNamespace(sec=t, nanosec=0))
        path = SimpleNamespace(joint_names=["j"], points=[point(0, .6), point(1, -.6)])
        t, q = controller_samples(SimpleNamespace(joint_trajectory=path), ["j"], origin=4.)
        self.assertAlmostEqual(t[0], 4.)
        self.assertAlmostEqual(t[-1], 5.)
        self.assertGreater(float(q.max()), .18)
        self.assertLess(float(np.max(np.abs(np.diff(q[:, 0])))), .01)
        with self.assertRaises(PhaseTimingError) as err:
            controller_samples(SimpleNamespace(joint_trajectory=path), ["j"], limits=([.65], [1.2]))
        self.assertEqual(err.exception.detail["quantity"], "acceleration")
        self.assertGreater(abs(err.exception.detail["value"]), 1.2)


if __name__ == "__main__":
    unittest.main()
