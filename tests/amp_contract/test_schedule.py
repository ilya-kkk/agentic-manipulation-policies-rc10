"""Pure checks for path timing and object orientation. No ROS."""
import unittest

import numpy as np

from amp_ros_bridge.cartesian import gripper_changes, motion_slices, request_key
from amp_ros_bridge.perception import fit_obb


class Schedule(unittest.TestCase):
    def test_gripper_changes_at_waypoint_time(self):
        waypoints = [{"t": 1.0, "gripper": 0}, {"t": 2.5, "gripper": 1}]
        self.assertEqual(gripper_changes(0, waypoints), [(2.5, 1, 1)])
        phases = motion_slices([0.0, 1.0, 2.5], 0, waypoints)
        self.assertEqual(phases[0][:4], ("arm", 0.0, 2.5, 0))
        self.assertEqual(phases[1], ("gripper", 1))

    def test_midpoint_split_keeps_the_new_command(self):
        waypoints = [{"t": 1.0, "gripper": 1}, {"t": 3.0, "gripper": 1}]
        phases = motion_slices([0.0, 1.0, 2.0, 3.0], 0, waypoints)
        self.assertEqual([item[0] for item in phases], ["arm", "gripper", "arm"])
        self.assertEqual(phases[2][3], 1)

    def test_request_key_ignores_integer_float_noise(self):
        left = request_key([{"t": 1, "pos": [0.1, 0, 0], "quat": [1, 0, 0, 0], "gripper": 0}],
                           "minjerk", None, "cartesian")
        right = request_key([{"t": 1.0, "pos": [0.1, 0.0, 0.0], "quat": [1.0, 0.0, 0.0, 0.0], "gripper": 0.2}],
                            "minjerk", None, "cartesian")
        self.assertEqual(left, right)

    def test_rotated_rectangle_has_a_real_yaw(self):
        angle = np.radians(30.0)
        basis = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        grid = np.stack(np.meshgrid(np.linspace(-0.05, 0.05, 12), np.linspace(-0.015, 0.015, 6)), -1)
        xy = grid.reshape(-1, 2) @ basis.T
        pts = np.column_stack((xy, np.full(len(xy), 0.32)))
        box = fit_obb(pts)
        yaw = box["yaw_deg"] % 180
        self.assertLess(min(abs(yaw - 30), abs(yaw - 210), abs(yaw - 30 + 180)), 8)
        self.assertAlmostEqual(max(box["size"][:2]), 0.1, delta=0.015)
        self.assertAlmostEqual(min(box["size"][:2]), 0.03, delta=0.015)
        self.assertFalse(box["orientation_ambiguous"])


if __name__ == "__main__":
    unittest.main()
