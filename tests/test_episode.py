"""Lifecycle, joint-state checks, and immutable stored waypoints. No robot required."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "amp_ros_bridge"))

from amp_ros_bridge.episode import STOP_UNCONFIRMED, EpisodeManager, arm_drift
from amp_ros_bridge.plans import PlanRecord, PlanRegistry

ARM = tuple(f"joint_{i}" for i in range(1, 7))


class LifecycleTest(unittest.TestCase):
    def test_dashboard_cancel_blocks_a_new_episode_until_resolved(self):
        episodes = EpisodeManager()
        episodes.open("one")
        self.assertEqual(episodes.begin_dashboard_cancel(), "CANCELLING")
        self.assertEqual(episodes.resolve_cancel(False), STOP_UNCONFIRMED)
        with self.assertRaises(RuntimeError):
            episodes.open("two")

    def test_confirmed_cancel_can_be_followed_by_a_new_episode(self):
        episodes = EpisodeManager()
        episodes.open("one")
        episodes.begin_dashboard_cancel()
        self.assertEqual(episodes.resolve_cancel(True), "CANCELLED")
        episodes.open("two")
        self.assertEqual(episodes.snapshot()["status"], "RUNNING")
        self.assertEqual(episodes.snapshot()["episode_id"], "two")

    def test_finish_is_idempotent(self):
        episodes = EpisodeManager()
        episodes.open("one")
        self.assertEqual(episodes.finish(), "FINISHED")
        self.assertEqual(episodes.finish(), "FINISHED")

    def test_agent_stop_keeps_the_episode(self):
        episodes = EpisodeManager()
        episodes.open("one")
        operation = episodes.operation("execute")
        episodes.agent_stop()
        self.assertFalse(episodes.current(operation))
        episodes.resume_after_agent_stop()
        self.assertEqual(episodes.snapshot()["status"], "RUNNING")
        self.assertEqual(episodes.operation("execute").episode_id, "one")


class DriftTest(unittest.TestCase):
    def test_missing_joint_is_an_error(self):
        expected = tuple((name, 0.0) for name in ARM)
        positions = {name: 0.0 for name in ARM if name != "joint_4"}
        with self.assertRaisesRegex(ValueError, "incomplete joint state"):
            arm_drift(expected, positions, ARM)

    def test_matching_pose_is_accepted(self):
        expected = tuple((name, 0.1) for name in ARM)
        positions = {name: 0.1 for name in ARM}
        self.assertIsNone(arm_drift(expected, positions, ARM))


class ImmutablePlanTest(unittest.TestCase):
    def test_mutating_the_request_does_not_change_the_stored_plan(self):
        waypoint = {"t": 1.0, "pos": [0.1, 0.2, 0.3], "quat": [1, 0, 0, 0], "gripper": 0}
        record = PlanRecord(
            plan_id="p", episode_id="e", created_monotonic=0, expires_monotonic=0,
            request_fingerprint=(), requested_waypoints=(waypoint,), interpolation="minjerk",
            speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
            initial_gripper_state=0, scene_revision=(), attached_objects=(), trajectory_payload=b"",
        )
        stored = PlanRegistry(clock=lambda: 10.0).add(record)
        waypoint["pos"][0] = 9
        self.assertEqual(stored.requested_waypoints[0][1][0], 0.1)


if __name__ == "__main__":
    unittest.main()
