"""Gazebo commands require an explicitly selected simulator and a reset lock."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from rc10_evals.gazebo import (
    RUNNING_PROJECT_DOMAIN,
    SEPARATE_DOMAIN_ID,
    TRUTH_TOPICS,
    GazeboCommander,
    domain_problem,
    set_pose_argv,
)
from rc10_evals.lock import SimLock
from rc10_evals.scene_poses import for_seed


class GazeboTest(unittest.TestCase):
    def test_truth_topics_match_the_bridge(self):
        root = Path(__file__).resolve().parents[2]
        text = (root / "src/rc10_perception/config/bridge.yaml").read_text(encoding="utf-8")
        for name, topic in TRUTH_TOPICS.items():
            self.assertIn(f"ros_topic_name: {topic}", text)
            self.assertIn(f"gz_topic_name: /model/{name}/pose", text)

    def test_separate_domain_is_not_the_running_project(self):
        self.assertNotEqual(SEPARATE_DOMAIN_ID, RUNNING_PROJECT_DOMAIN)
        self.assertEqual(RUNNING_PROJECT_DOMAIN, "87")
        self.assertIsNotNone(domain_problem({"ROS_DOMAIN_ID": "87", "GZ_PARTITION": "rc10"}))
        self.assertIsNone(domain_problem({"ROS_DOMAIN_ID": "91", "GZ_PARTITION": "rc10_eval_test"}))
        self.assertIsNone(domain_problem({"ROS_DOMAIN_ID": "87", "GZ_PARTITION": "rc10",
                                          "RC10_EVAL_SHARED_SIM": "1"}))
        self.assertIsNotNone(domain_problem({"ROS_DOMAIN_ID": "87", "GZ_PARTITION": "other",
                                             "RC10_EVAL_SHARED_SIM": "1"}))

    def test_running_domain_does_not_call_gz(self):
        called = []
        commander = GazeboCommander(runner=lambda *args, **kwargs: called.append(args), lock=SimpleNamespace(held=True))
        pose = for_seed(1).poses["cube_red"]
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "87", "GZ_PARTITION": "rc10"}):
            with self.assertRaisesRegex(RuntimeError, "refusing Gazebo"):
                commander.command_pose("cube_red", pose)
        self.assertEqual(called, [])

    def test_unlocked_separate_domain_does_not_call_gz(self):
        called = []
        commander = GazeboCommander(runner=lambda *args, **kwargs: called.append(args))
        pose = for_seed(1).poses["cube_red"]
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "91", "GZ_PARTITION": "rc10_eval_test"}):
            with self.assertRaisesRegex(RuntimeError, "sim lock"):
                commander.command_pose("cube_red", pose)
        self.assertEqual(called, [])

    def test_sealed_trial_does_not_call_gz(self):
        called = []
        commander = GazeboCommander(runner=lambda *args, **kwargs: called.append(args), lock=SimpleNamespace(held=True))
        commander.seal()
        pose = for_seed(1).poses["cube_red"]
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "91", "GZ_PARTITION": "rc10_eval_test"}):
            with self.assertRaisesRegex(RuntimeError, "teleport refused"):
                commander.command_pose("cube_red", pose)
        self.assertEqual(called, [])

    def test_locked_separate_domain_builds_set_pose_without_a_simulator(self):
        seen = {}

        def runner(argv, **kwargs):
            seen["argv"] = argv
            return SimpleNamespace(returncode=0, stdout="data: true\n", stderr="")

        commander = GazeboCommander(runner=runner, lock=SimpleNamespace(held=True))
        pose = for_seed(1).poses["cube_red"]
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "91", "GZ_PARTITION": "rc10_eval_test"}):
            commander.command_pose("cube_red", pose)
        self.assertEqual(seen["argv"][:4], ["gz", "service", "-s", "/world/workcell/set_pose"])
        self.assertEqual(seen["argv"], set_pose_argv("workcell", "cube_red", pose))
        self.assertIn('name: "cube_red"', seen["argv"][-1])

    def test_lock_records_pid_and_branch_and_blocks_a_second_acquire(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sim.lock"
            first = SimLock(path, "feature/evaluation")
            ok, payload = first.acquire()
            self.assertTrue(ok)
            self.assertEqual(json.loads(payload)["branch"], "feature/evaluation")
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["pid"], os.getpid())
            second = SimLock(path, "other")
            blocked, holder = second.acquire()
            if blocked:
                self.fail("second acquire took the lock in this process; flock did not exclude it")
            self.assertIn("feature/evaluation", holder)
            self.assertFalse(second.held)
            first.release()
            self.assertFalse(path.exists())
            self.assertFalse(first.held)


if __name__ == "__main__":
    unittest.main()
