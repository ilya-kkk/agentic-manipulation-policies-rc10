"""A repeated JointState stamp is one sample."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "amp_ros_bridge"))

from amp_ros_bridge.motion import confirm_stop, fresh_joint_window


def record(stamp, when, position):
    return {"stamp_ns": stamp, "monotonic": when, "position": position, "velocity": None}


class FreshJointWindowTest(unittest.TestCase):
    def test_one_cached_message_is_not_five_samples(self):
        position = {f"joint_{i}": 0.1 for i in range(1, 7)}
        records = [record(100, 1.0 + 0.12 * i, position) for i in range(5)]
        samples, times = fresh_joint_window(records)
        self.assertEqual(len(samples), 1)
        verdict = confirm_stop(
            terminal_status=5, samples=samples, sample_times=times, now=times[-1],
            goal_dispatched=True)
        self.assertFalse(verdict["confirmed"])
        self.assertIn("too_few_samples", verdict["reasons"])

    def test_five_distinct_stamps_keep_their_arrival_times(self):
        samples_in = []
        for index in range(5):
            position = {f"joint_{i}": 0.01 * index for i in range(1, 7)}
            samples_in.append(record(1000 + index, 10.0 + 0.12 * index, position))
        samples, times = fresh_joint_window(samples_in)
        self.assertEqual(len(samples), 5)
        self.assertEqual(times, [10.0, 10.12, 10.24, 10.36, 10.48])


if __name__ == "__main__":
    unittest.main()
