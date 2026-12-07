"""Five slots, retained failures, and no pass from a missing journal."""

import json
import tempfile
import unittest
from pathlib import Path

from rc10_evals.reset import PoseGuard, SceneReset
from rc10_evals.runner import list_attempts, run_batch
from rc10_evals.scene import executor_view, trials
from rc10_evals.scene_poses import conditions, for_seed
from rc10_evals.scripted import run_scripted_transfer
from rc10_evals.types import ObjectPose, OutcomeMeasurement


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _pose_payload(pose: ObjectPose):
    return {"position_m": list(pose.position), "orientation_xyzw": list(pose.orientation)}


class RunnerTest(unittest.TestCase):
    def test_public_slots_match_the_reset_conditions_without_poses(self):
        slots = trials()
        rows = conditions()
        self.assertEqual(len(slots), 5)
        self.assertEqual([slot.seed for slot in slots], [1, 2, 3, 4, 5])
        for slot, row in zip(slots, rows):
            self.assertEqual(slot.object_id, row.object_id)
            self.assertEqual(slot.scene_id, "bin-transfer")
            view = executor_view(slot)
            self.assertEqual(set(view), {"trial_id", "scene_id", "seed", "object_id", "task"})
            self.assertNotIn("poses", view)
            self.assertNotIn(str(row.poses[row.object_id].position[0]), json.dumps(view))

    def test_missing_source_writes_five_not_evaluated_slots(self):
        with tempfile.TemporaryDirectory() as tmp:
            results = run_batch(Path(tmp), "scripted-sdk")
            self.assertEqual(len(results), 5)
            for result in results:
                self.assertEqual(result.evaluation_result, "not_evaluated")
                self.assertEqual(result.runtime_status, "not_started")
                self.assertIsNone(result.agent_report)
                self.assertIn("scene_not_reset", result.failure_categories)
                self.assertIn("journal_missing", result.termination_reason)
                self.assertNotEqual(result.evaluation_result, "pass")
            records = list_attempts(Path(tmp))
            self.assertEqual(len(records), 5)
            manifest = json.loads((Path(tmp) / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["attempt_count"], 5)
            self.assertFalse(manifest["filtered_to_pass"])
            self.assertFalse(manifest["original_sdk_invoked"])
            self.assertFalse(manifest["paid_llm_called"])
            self.assertFalse(manifest["integrated"])

    def test_executor_is_not_called_without_a_confirmed_reset(self):
        called = []
        with tempfile.TemporaryDirectory() as tmp:
            run_batch(Path(tmp), "scripted-sdk", executor=lambda view: called.append(view))
        self.assertEqual(called, [])

    def test_wrong_reset_does_not_start_the_executor(self):
        expected = for_seed(1).poses

        def measure(name):
            return ObjectPose(
                (expected[name].position[0] + 0.02, expected[name].position[1], expected[name].position[2]),
                expected[name].orientation,
            )

        called = []
        with tempfile.TemporaryDirectory() as tmp:
            results = run_batch(
                Path(tmp), "scripted-sdk",
                prepare=SceneReset(measure, lambda name, pose: None).prepare,
                executor=lambda view: called.append(view),
            )
        self.assertEqual(called, [])
        self.assertTrue(all(result.runtime_status == "not_started" for result in results))
        self.assertTrue(all(result.evaluation_result == "not_evaluated" for result in results))
        self.assertTrue(all("scene_not_reset" in result.failure_categories for result in results))

    def test_scripted_success_report_loses_to_the_measured_scene(self):
        class Client:
            def __init__(self):
                self.moves = []

            def move_tcp(self, xyz, quat):
                self.moves.append(xyz)

            def open_gripper(self):
                pass

            def close_gripper(self):
                pass

        client = Client()

        def prepare(seed):
            return SceneReset(lambda name: for_seed(seed).poses[name]).prepare(seed)

        def execute(view):
            return run_scripted_transfer(
                view["object_id"],
                [{"object_id": view["object_id"], "position_m": (0.51, -0.27, 0.32)}],
                client,
            )

        def measure_outcome(object_id):
            pose = for_seed(1).poses[object_id]
            return OutcomeMeasurement(pose.position, pose.orientation, (0.2, -0.4, 0.6), 0.08)

        with tempfile.TemporaryDirectory() as tmp:
            results = run_batch(
                Path(tmp), "scripted-sdk",
                prepare=prepare, executor=execute, measure_outcome=measure_outcome,
            )
        self.assertGreater(len(client.moves), 0)
        self.assertAlmostEqual(client.moves[0][0], 0.51)
        self.assertAlmostEqual(client.moves[0][1], -0.27)
        for result in results:
            self.assertEqual(result.evaluation_result, "fail")
            self.assertIn("not_in_container", result.failure_categories)
            self.assertEqual(result.runtime_status, "completed")
            self.assertEqual(result.agent_report["executor"], "scripted-sdk")
            self.assertNotIn("evaluation_result", result.agent_report)

    def test_teleport_during_the_trial_is_refused_and_not_a_pass(self):
        def prepare(seed):
            return SceneReset(lambda name: for_seed(seed).poses[name]).prepare(seed)

        guard = PoseGuard(lambda name, pose: None)
        pose = for_seed(1).poses["cube_red"]

        def execute(view):
            guard.command_pose(view["object_id"], pose)
            return {"runtime_status": "completed", "agent_report": {"success": True}}

        def measure_outcome(object_id):
            start = for_seed(1).poses[object_id]
            return OutcomeMeasurement(start.position, start.orientation, (0.2, -0.4, 0.6), 0.08)

        with tempfile.TemporaryDirectory() as tmp:
            results = run_batch(
                Path(tmp), "scripted-sdk",
                prepare=prepare, executor=execute, measure_outcome=measure_outcome, seal=guard.seal,
            )
        self.assertGreater(guard.refusals, 0)
        self.assertTrue(all(result.evaluation_result == "fail" for result in results))
        self.assertTrue(all(result.runtime_status == "failed" for result in results))
        self.assertTrue(all("teleport refused" in result.termination_reason for result in results))

    def test_executor_pass_flag_without_measurements_is_not_evaluated(self):
        def prepare(seed):
            return SceneReset(lambda name: for_seed(seed).poses[name]).prepare(seed)

        def execute(view):
            return {"evaluation_result": "pass", "success": True}

        with tempfile.TemporaryDirectory() as tmp:
            results = run_batch(Path(tmp), "scripted-sdk", prepare=prepare, executor=execute)
        for result in results:
            self.assertEqual(result.evaluation_result, "not_evaluated")
            self.assertNotEqual(result.evaluation_result, "pass")

    def test_failed_and_missing_attempts_stay_in_the_history(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_batch(root, "scripted-sdk")
            slot = root / "bin-transfer-seed-1"
            failed = json.loads((slot / "attempt-001.json").read_text(encoding="utf-8"))
            failed["evaluation_result"] = "fail"
            failed["failure_categories"] = ["not_in_container"]
            (slot / "attempt-001.json").write_text(json.dumps(failed), encoding="utf-8")
            run_batch(root, "scripted-sdk")
            records = list_attempts(root)
            self.assertEqual(len(records), 10)
            self.assertTrue((slot / "attempt-001.json").is_file())
            self.assertTrue((slot / "attempt-002.json").is_file())
            self.assertIn("fail", [item["evaluation_result"] for item in records])
            self.assertIn("not_evaluated", [item["evaluation_result"] for item in records])
            manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["attempt_count"], 10)
            self.assertEqual(
                len(manifest["attempts"]),
                len([item for item in records]),
            )

    def test_journal_claim_does_not_pass_and_a_measured_journal_can_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            journals = root / "journals"
            journals.mkdir()
            outside = {
                "runtime_status": "completed",
                "termination_reason": "executor_finished",
                "evaluation_result": "pass",
                "agent_report": {"text": "PASS"},
                "reset_poses": {
                    name: _pose_payload(pose) for name, pose in for_seed(1).poses.items()
                },
                "outcome": {
                    "object_position_m": [0.59, -0.23, 0.3202],
                    "object_orientation_xyzw": [0, 0, 0, 1],
                    "tcp_position_m": [0.2, -0.4, 0.6],
                    "finger_gap_m": 0.08,
                },
            }
            (journals / "bin-transfer-seed-1.json").write_text(json.dumps(outside), encoding="utf-8")
            claim = {"runtime_status": "completed", "success": True, "evaluation_result": "pass"}
            (journals / "bin-transfer-seed-2.json").write_text(json.dumps(claim), encoding="utf-8")
            results = run_batch(root / "out", "scripted-sdk", journal_dir=journals)
            by_seed = {result.seed: result for result in results}
            self.assertEqual(by_seed[1].evaluation_result, "fail")
            self.assertEqual(by_seed[1].agent_report["text"], "PASS")
            self.assertIn("not_in_container", by_seed[1].failure_categories)
            self.assertEqual(by_seed[2].evaluation_result, "not_evaluated")
            self.assertTrue(by_seed[2].agent_report["_ignored_claims"]["success"])
            for seed in (3, 4, 5):
                self.assertEqual(by_seed[seed].evaluation_result, "not_evaluated")
                self.assertIn("journal_missing", by_seed[seed].termination_reason)

    def test_measured_release_passes_even_if_the_report_says_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            journals = Path(tmp)
            payload = {
                "runtime_status": "completed",
                "termination_reason": "executor_finished",
                "agent_report": {"text": "I failed"},
                "success": False,
                "reset_poses": {
                    name: _pose_payload(pose) for name, pose in for_seed(4).poses.items()
                },
                "outcome": {
                    "object_position_m": [0.64, 0.28, 0.34],
                    "object_orientation_xyzw": [0, 0, 0, 1],
                    "tcp_position_m": [0.2, -0.4, 0.6],
                    "finger_gap_m": 0.08,
                },
            }
            (journals / "bin-transfer-seed-4.json").write_text(json.dumps(payload), encoding="utf-8")
            results = run_batch(Path(tmp) / "out", "scripted-sdk", journal_dir=journals)
            scored = next(result for result in results if result.seed == 4)
            self.assertEqual(scored.evaluation_result, "pass")
            self.assertEqual(scored.runtime_status, "completed")
            self.assertEqual(scored.agent_report["text"], "I failed")
            self.assertFalse(scored.agent_report["_ignored_claims"]["success"])
            self.assertEqual(scored.failure_categories, ())


if __name__ == "__main__":
    unittest.main()
