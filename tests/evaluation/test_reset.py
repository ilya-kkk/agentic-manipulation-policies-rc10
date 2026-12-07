"""Reset is accepted only after a measurement."""

import unittest

from rc10_evals.reset import PoseGuard, SceneReset, confirm_pose_samples
from rc10_evals.scene_poses import for_seed
from rc10_evals.types import ObjectPose


def _shift(pose: ObjectPose, dx: float) -> ObjectPose:
    x, y, z = pose.position
    return ObjectPose((x + dx, y, z), pose.orientation)


class ResetTest(unittest.TestCase):
    def test_missing_measurer_does_not_command_or_confirm(self):
        commands = []
        result = SceneReset(None, command=lambda name, pose: commands.append(name)).prepare(1)
        self.assertFalse(result.confirmed)
        self.assertEqual(commands, [])
        self.assertIsNone(result.position_error_m)
        self.assertIn("no measurement source", result.reason)

    def test_scene_already_matching_is_not_commanded(self):
        expected = for_seed(1).poses
        commands = []
        result = SceneReset(lambda name: expected[name], command=lambda name, pose: commands.append(name)).prepare(1)
        self.assertTrue(result.confirmed)
        self.assertFalse(result.commanded)
        self.assertEqual(commands, [])
        self.assertLess(result.position_error_m["cube_red"], 0.01)

    def test_mismatch_is_commanded_and_then_measured(self):
        expected = for_seed(2).poses
        state = {name: _shift(pose, 0.05) for name, pose in expected.items()}
        commands = []

        def command(name, pose):
            commands.append(name)
            state[name] = pose

        result = SceneReset(lambda name: state[name], command).prepare(2)
        self.assertTrue(result.confirmed)
        self.assertTrue(result.commanded)
        self.assertEqual(sorted(commands), ["cube_blue", "cube_green", "cube_red"])

    def test_measurement_that_stays_wrong_does_not_confirm(self):
        expected = for_seed(1).poses
        result = SceneReset(lambda name: _shift(expected[name], 0.02), lambda name, pose: None).prepare(1)
        self.assertFalse(result.confirmed)
        self.assertTrue(result.commanded)
        self.assertGreater(result.position_error_m["cube_red"], 0.01)
        self.assertIn("differs", result.reason)

    def test_none_sample_does_not_command(self):
        commands = []
        result = SceneReset(lambda name: None, lambda name, pose: commands.append(name)).prepare(3)
        self.assertFalse(result.confirmed)
        self.assertEqual(commands, [])
        self.assertIn("missing", result.reason)

    def test_boolean_reset_claim_is_not_a_sample(self):
        result = confirm_pose_samples(1, None)
        self.assertFalse(result.confirmed)
        self.assertIsNone(result.position_error_m)

    def test_pose_guard_refuses_after_seal(self):
        calls = []
        guard = PoseGuard(lambda name, pose: calls.append(name))
        pose = for_seed(1).poses["cube_red"]
        guard.command_pose("cube_red", pose)
        guard.seal()
        with self.assertRaisesRegex(RuntimeError, "teleport refused"):
            guard.command_pose("cube_red", pose)
        self.assertEqual(calls, ["cube_red"])
        self.assertEqual(guard.refusals, 1)


if __name__ == "__main__":
    unittest.main()
