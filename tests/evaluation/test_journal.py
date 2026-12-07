"""A journal is an attempt record. Its success flag is not the verdict."""

import json
import tempfile
import unittest
from pathlib import Path

from rc10_evals.journal import load_journal
from rc10_evals.scene_poses import for_seed


IDENTITY = [0, 0, 0, 1]


def _pose(pose):
    return {"position_m": list(pose.position), "orientation_xyzw": list(pose.orientation)}


def _reset(seed):
    return {name: _pose(pose) for name, pose in for_seed(seed).poses.items()}


def _inside():
    return {
        "object_position_m": [0.64, 0.28, 0.34],
        "object_orientation_xyzw": IDENTITY,
        "tcp_position_m": [0.2, -0.4, 0.6],
        "finger_gap_m": 0.08,
    }


def _write(directory: Path, payload: dict):
    path = directory / "bin-transfer-seed-1.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


class JournalTest(unittest.TestCase):
    def test_missing_file_is_absent(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(load_journal(Path(tmp), "bin-transfer-seed-1", 1))

    def test_success_claim_without_samples_is_not_a_measurement(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            _write(directory, {
                "trial_id": "bin-transfer-seed-1",
                "seed": 1,
                "runtime_status": "completed",
                "termination_reason": "executor_finished",
                "success": True,
                "evaluation_result": "pass",
                "reset_confirmed": True,
                "agent_report": {"text": "placed the cube"},
            })
            parsed = load_journal(directory, "bin-transfer-seed-1", 1)
            self.assertFalse(parsed.reset.confirmed)
            self.assertIsNone(parsed.outcome.object_position_m)
            self.assertTrue(parsed.agent_report["_ignored_claims"]["success"])
            self.assertEqual(parsed.agent_report["_ignored_claims"]["evaluation_result"], "pass")
            self.assertEqual(parsed.agent_report["text"], "placed the cube")
            self.assertIn("reset_not_confirmed", parsed.termination_reason)
            self.assertIn("journal_has_no_outcome_samples", parsed.termination_reason)

    def test_cooked_containment_flag_is_ignored(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            _write(directory, {
                "runtime_status": "completed",
                "termination_reason": "executor_finished",
                "reset_poses": _reset(1),
                "outcome": {"in_container": True, "success": True, "still_held": False},
            })
            parsed = load_journal(directory, "bin-transfer-seed-1", 1)
            self.assertTrue(parsed.reset.confirmed)
            self.assertIsNone(parsed.outcome.object_position_m)
            self.assertTrue(parsed.agent_report["_ignored_claims"]["outcome"]["in_container"])
            self.assertIn("journal_has_no_outcome_samples", parsed.termination_reason)

    def test_raw_samples_are_rechecked_against_the_scene(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            reset = _reset(1)
            reset["cube_red"]["position_m"][0] += 0.05
            _write(directory, {
                "runtime_status": "completed",
                "termination_reason": "executor_finished",
                "agent_report": {"success": True},
                "reset_poses": reset,
                "outcome": _inside(),
            })
            parsed = load_journal(directory, "bin-transfer-seed-1", 1)
            self.assertFalse(parsed.reset.confirmed)
            self.assertGreater(parsed.reset.position_error_m["cube_red"], 0.01)
            self.assertEqual(parsed.outcome.object_position_m, (0.64, 0.28, 0.34))

    def test_invalid_json_is_kept_as_an_invalid_journal(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bin-transfer-seed-1.json"
            path.write_text("{", encoding="utf-8")
            parsed = load_journal(Path(tmp), "bin-transfer-seed-1", 1)
            self.assertFalse(parsed.valid)
            self.assertIn("journal_invalid", parsed.termination_reason)

    def test_mismatched_trial_id_is_invalid(self):
        with tempfile.TemporaryDirectory() as tmp:
            _write(Path(tmp), {"trial_id": "other", "runtime_status": "completed"})
            parsed = load_journal(Path(tmp), "bin-transfer-seed-1", 1)
            self.assertFalse(parsed.valid)
            self.assertIn("trial_id", parsed.termination_reason)


if __name__ == "__main__":
    unittest.main()
