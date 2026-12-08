import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/amp_ros_bridge"))
from amp_ros_bridge.composite import (
    PAD_CONTACT_OVERTRAVEL_M, PhaseTimingError, contact_geometry, controller_samples, select_target,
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

    def test_archived_seed_one_observed_box_at_measured_descend_pose(self):
        # Sensor AABB from 008 detection, and actual TCP at descend completion.
        # The archive has no post-descend RGB-D points; this is a geometric
        # replay of the saved earlier observation, not a live grasp proof.
        row = contact_geometry({"id": "obj3", "aabb": [
            [.5701450109481812, -.2488281899690628, .30701395869255066],
            [.6091348528862, -.20953212261199952, .34081482887268066]]})
        pose = [.5892869000424608, -.22962296581434832, .32476700617188625,
                -2.1764392887935155e-13, -.7071067811863938,
                .7071067811867012, -1.1851060548355207e-12]
        log = []
        target, close_m = select_target([row], pose, self.fingers, {"col:obj3"},
                                        diagnostics=log, require_registered=True)
        self.assertEqual(target, "col:obj3")
        self.assertLess(abs(close_m - .016), .001)
        self.assertEqual(log[0]["reason"], "candidate")

    def test_contact_geometry_does_not_use_visible_surface_centroid(self):
        row = contact_geometry({"id": "part", "aabb": [[-.02]*3, [.02]*3],
                                "points": [[.02, .02, .02]]})
        row["visible_extent"] = {"centroid": [.02, .02, .02], "size": [.006]*3}
        target, stop = select_target([row], self.pose, self.fingers, {"col:part"})
        self.assertEqual(target, "col:part")
        self.assertAlmostEqual(stop, .01615)
        with self.assertRaises(ValueError):
            contact_geometry({"id": "bad", "aabb": [[0.]*3, [0.]*3]})

    def test_contact_geometry_without_world_box_is_not_empty_close(self):
        log = []
        with self.assertRaisesRegex(ValueError, "no registered world box"):
            select_target([self.obj], self.pose, self.fingers, set(),
                          diagnostics=log, require_registered=True)
        self.assertEqual(log[0]["reason"], "missing_world_box")
        self.assertEqual(select_target([], self.pose, self.fingers, set(),
                                       require_registered=True), (None, 0.))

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
