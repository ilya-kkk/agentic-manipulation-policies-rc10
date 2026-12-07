"""The verdict uses measurements. The agent report is only stored."""

import unittest

from rc10_evals.evaluate import evaluate_trial, independent_verdict
from rc10_evals.types import (
    CONTRACT_FIELDS,
    RUNTIME_COMPLETED,
    RUNTIME_INCOMPLETE,
    OutcomeMeasurement,
    ResetVerification,
    unconfirmed_reset,
)


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _reset_ok():
    return ResetVerification(True, "measured poses match the scene description", False, {"cube_red": 0.0}, {"cube_red": 0.0})


def _placed():
    return OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, (0.2, -0.4, 0.6), 0.08)


def _score(reset, outcome, runtime=RUNTIME_COMPLETED, report=None):
    return evaluate_trial(
        trial_id="bin-transfer-seed-1",
        scene_id="bin-transfer",
        seed=1,
        model_configuration="scripted-sdk",
        runtime_status=runtime,
        termination_reason="test",
        agent_report=report,
        reset=reset,
        outcome=outcome,
    )


class EvaluateTest(unittest.TestCase):
    def test_contract_fields_stay_separate(self):
        result = _score(_reset_ok(), _placed(), report={"success": True, "text": "PASS"})
        self.assertEqual(set(result.to_dict()), set(CONTRACT_FIELDS))
        self.assertEqual(result.runtime_status, "completed")
        self.assertEqual(result.evaluation_result, "pass")
        self.assertEqual(result.agent_report["text"], "PASS")
        self.assertNotEqual(result.runtime_status, result.evaluation_result)

    def test_opposite_reports_do_not_change_the_verdict(self):
        left = independent_verdict(RUNTIME_COMPLETED, _reset_ok(), _placed())
        right = independent_verdict(RUNTIME_COMPLETED, _reset_ok(), _placed())
        self.assertEqual(left[0], right[0])
        stored_fail = _score(_reset_ok(), _placed(), report={"success": False, "text": "I dropped it"})
        stored_pass = _score(_reset_ok(), _placed(), report={"success": True, "text": "PASS"})
        self.assertEqual(stored_fail.evaluation_result, stored_pass.evaluation_result)
        self.assertEqual(stored_fail.failure_categories, stored_pass.failure_categories)
        self.assertEqual(stored_fail.agent_report["text"], "I dropped it")

    def test_completed_runtime_without_measurements_is_not_a_pass(self):
        result = _score(_reset_ok(), OutcomeMeasurement(), report={"success": True})
        self.assertEqual(result.runtime_status, "completed")
        self.assertEqual(result.evaluation_result, "not_evaluated")
        self.assertIn("not_evaluated", result.failure_categories)
        self.assertNotIn("runtime_incomplete", result.failure_categories)
        self.assertIn("object_position_m", result.measurements["missing"])

    def test_unconfirmed_reset_does_not_start_or_pass(self):
        result = _score(unconfirmed_reset("no measurement source"), _placed(), runtime="not_started", report={"success": True})
        self.assertEqual(result.evaluation_result, "not_evaluated")
        self.assertEqual(result.runtime_status, "not_started")
        self.assertIn("scene_not_reset", result.failure_categories)
        self.assertIn("not_evaluated", result.failure_categories)
        self.assertNotIn("not_in_container", result.failure_categories)
        self.assertFalse(result.measurements["trial_started"])

    def test_object_outside_is_a_measured_fail(self):
        outcome = OutcomeMeasurement((0.59, -0.23, 0.3202), IDENTITY, (0.2, -0.4, 0.6), 0.08)
        result = _score(_reset_ok(), outcome, report={"success": True, "text": "the cube is in the bin"})
        self.assertEqual(result.evaluation_result, "fail")
        self.assertEqual(result.failure_categories, ("not_in_container",))
        self.assertGreater(result.measurements["outside_m"], 0.005)
        self.assertFalse(result.measurements["in_container"])

    def test_object_still_held_in_the_bin_fails(self):
        outcome = OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, (0.64, 0.28, 0.34), 0.04)
        result = _score(_reset_ok(), outcome, report={"success": True})
        self.assertEqual(result.evaluation_result, "fail")
        self.assertEqual(result.failure_categories, ("still_held",))

    def test_outside_and_held_are_both_recorded(self):
        outcome = OutcomeMeasurement((0.59, -0.23, 0.3202), IDENTITY, (0.59, -0.23, 0.3202), 0.04)
        result = _score(_reset_ok(), outcome)
        self.assertEqual(result.evaluation_result, "fail")
        self.assertEqual(result.failure_categories, ("not_in_container", "still_held"))

    def test_incomplete_runtime_can_still_pass_on_measurements(self):
        result = _score(_reset_ok(), _placed(), runtime=RUNTIME_INCOMPLETE)
        self.assertEqual(result.runtime_status, "incomplete")
        self.assertEqual(result.evaluation_result, "pass")
        self.assertEqual(result.failure_categories, ())

    def test_runtime_word_pass_is_not_the_evaluation(self):
        result = _score(unconfirmed_reset("no measurement source"), OutcomeMeasurement(), runtime="PASS")
        self.assertEqual(result.evaluation_result, "not_evaluated")
        self.assertIn("runtime_incomplete", result.failure_categories)
        self.assertNotEqual(result.evaluation_result, "PASS")

    def test_open_gap_without_tcp_can_pass_when_the_cube_is_inside(self):
        outcome = OutcomeMeasurement((0.64, 0.28, 0.34), IDENTITY, None, 0.08)
        result = _score(_reset_ok(), outcome)
        self.assertEqual(result.evaluation_result, "pass")
        self.assertIsNone(result.measurements["tcp_position_m"])
        self.assertIn("tcp_position_m", result.measurements["missing"])
        self.assertFalse(result.measurements["still_held"])

    def test_verdict_function_does_not_take_the_agent_report(self):
        import inspect

        parameters = inspect.signature(independent_verdict).parameters
        self.assertNotIn("agent_report", parameters)


if __name__ == "__main__":
    unittest.main()
