"""Pure regression fixtures; no controller, ROS or Gazebo required."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "amp_ros_bridge"))
from amp_ros_bridge.gripper_model import FINGER_JOINTS, FINGER_VELOCITY_M_S
from amp_ros_bridge.gripper_motion import endpoint_reached, require_gripper_target, span_single_point


class Point:
    def __init__(self, positions, velocities=(), accelerations=(), ns=0):
        self.positions = list(positions)
        self.velocities = list(velocities)
        self.accelerations = list(accelerations)
        sec, nanosec = divmod(ns, 1_000_000_000)
        self.time_from_start = SimpleNamespace(sec=sec, nanosec=nanosec)


def path(*points):
    return SimpleNamespace(joint_names=list(FINGER_JOINTS), points=list(points))


class GripperMotionTest(unittest.TestCase):
    def test_both_jaws_required(self):
        self.assertTrue(endpoint_reached((.0249, .0242), .025))
        self.assertFalse(endpoint_reached((.025, .018), .025))
        self.assertTrue(endpoint_reached((.0008, .0003), 0.0))
        self.assertFalse(endpoint_reached((0., .006), 0.0))
        self.assertFalse(endpoint_reached((float('nan'), 0.), 0.0))

    def test_planner_cannot_leave_one_jaw_at_open_on_close(self):
        p = path(Point((.0001, .025)))
        with self.assertRaisesRegex(ValueError, 'endpoint differs'):
            require_gripper_target(p, 0.0)

    def test_planner_target_uses_joint_names_and_planning_tolerance(self):
        p = path(Point((.0001, 0.0)))
        p.joint_names.reverse()
        self.assertEqual(require_gripper_target(p, 0.0),
                         {FINGER_JOINTS[1]: .0001, FINGER_JOINTS[0]: 0.0})
        for invalid in ((.001, 0.0), (float('nan'), 0.0), (0.,)):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    require_gripper_target(path(Point(invalid)), 0.0)

    def test_zero_time_close_becomes_bounded_cubic(self):
        p = path(Point((0., 0.)))
        self.assertTrue(span_single_point(p, dict.fromkeys(FINGER_JOINTS, .025), Point))
        a, b = p.points
        self.assertEqual(a.positions, [.025, .025])
        self.assertEqual(b.positions, [0., 0.])
        self.assertEqual(a.velocities, [0., 0.])
        self.assertEqual(b.velocities, [0., 0.])
        duration = b.time_from_start.sec + b.time_from_start.nanosec * 1e-9
        self.assertLessEqual(1.5 * .025 / duration, FINGER_VELOCITY_M_S + 1e-12)

    def test_longer_requested_duration_is_preserved(self):
        p = path(Point((.025, .025), ns=2_000_000_000))
        span_single_point(p, dict.fromkeys(FINGER_JOINTS, 0.), Point)
        self.assertEqual(p.points[-1].time_from_start.sec, 2)

    def test_multi_knot_is_not_replaced_by_a_shortcut(self):
        p = path(Point((.025, .025)), Point((.02, .023), ns=10_000_000),
                 Point((0., 0.), ns=20_000_000))
        original = list(p.points)
        self.assertFalse(span_single_point(p, dict.fromkeys(FINGER_JOINTS, .025), Point))
        self.assertEqual(p.points, original)

    def test_implicit_multi_knot_start_is_rejected(self):
        p = path(Point((.025, .025), ns=1), Point((0., 0.), ns=2))
        with self.assertRaisesRegex(ValueError, 'initial knot'):
            span_single_point(p, dict.fromkeys(FINGER_JOINTS, .025), Point)

    def test_nonzero_derivatives_are_not_discarded(self):
        p = path(Point((0., 0.), velocities=(.01, .01)))
        with self.assertRaisesRegex(ValueError, 'nonzero derivatives'):
            span_single_point(p, dict.fromkeys(FINGER_JOINTS, .025), Point)

    def test_zero_travel_noop(self):
        p = path(Point((.025, .025)))
        self.assertFalse(span_single_point(p, dict.fromkeys(FINGER_JOINTS, .025), Point))


if __name__ == '__main__':
    unittest.main()
