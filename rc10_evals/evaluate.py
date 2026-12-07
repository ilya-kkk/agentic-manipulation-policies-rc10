"""Independent verdict. The agent report is stored and never read."""

from __future__ import annotations

from rc10_evals.metrics import container_deviation, still_held
from rc10_evals.thresholds import geometry
from rc10_evals.types import (
    FAILURE_CATEGORIES,
    NOT_EVALUATED,
    NOT_IN_CONTAINER,
    RESULT_FAIL,
    RESULT_NOT_EVALUATED,
    RESULT_PASS,
    RUNTIME_COMPLETED,
    RUNTIME_INCOMPLETE_CATEGORY,
    SCENE_NOT_RESET,
    STILL_HELD,
    OutcomeMeasurement,
    ResetVerification,
    TrialResult,
    empty_outcome,
)


def _missing(outcome: OutcomeMeasurement, reset: ResetVerification) -> list[str]:
    missing = []
    if reset.position_error_m is None:
        missing.append("reset_measurement")
    if outcome.object_position_m is None:
        missing.append("object_position_m")
    if outcome.object_orientation_xyzw is None:
        missing.append("object_orientation_xyzw")
    if outcome.tcp_position_m is None:
        missing.append("tcp_position_m")
    if outcome.finger_gap_m is None:
        missing.append("finger_gap_m")
    return missing


def independent_verdict(runtime_status: str, reset: ResetVerification, outcome: OutcomeMeasurement):
    """Score a trial from reset and outcome measurements.

    ``runtime_status`` is recorded as given. Only the exact value ``completed``
    counts as a finished runtime, and that fact does not itself pass the trial.
    """

    scene = geometry()
    outside_m, in_container = container_deviation(outcome, scene)
    held = still_held(outcome, scene)
    found = set()
    if not reset.confirmed:
        result = RESULT_NOT_EVALUATED
        found.add(SCENE_NOT_RESET)
        found.add(NOT_EVALUATED)
    elif in_container is True and held is False:
        result = RESULT_PASS
    elif in_container is False or held is True:
        result = RESULT_FAIL
        if in_container is False:
            found.add(NOT_IN_CONTAINER)
        if held is True:
            found.add(STILL_HELD)
    else:
        result = RESULT_NOT_EVALUATED
        found.add(NOT_EVALUATED)
    if runtime_status != RUNTIME_COMPLETED and result != RESULT_PASS:
        found.add(RUNTIME_INCOMPLETE_CATEGORY)
    categories = tuple(name for name in FAILURE_CATEGORIES if name in found)
    measurements = {
        "trial_started": bool(reset.confirmed),
        "reset_confirmed": bool(reset.confirmed),
        "reset_reason": reset.reason,
        "reset_commanded": bool(reset.commanded),
        "reset_position_error_m": reset.position_error_m,
        "reset_orientation_error_rad": reset.orientation_error_rad,
        "object_position_m": outcome.object_position_m,
        "object_orientation_xyzw": outcome.object_orientation_xyzw,
        "tcp_position_m": outcome.tcp_position_m,
        "finger_gap_m": outcome.finger_gap_m,
        "outside_m": outside_m,
        "in_container": in_container,
        "still_held": held,
        "thresholds": scene.thresholds(),
        "missing": _missing(outcome, reset),
    }
    return result, categories, measurements


def evaluate_trial(
    *,
    trial_id: str,
    scene_id: str,
    seed: int,
    model_configuration: str,
    runtime_status: str,
    termination_reason: str,
    agent_report,
    reset: ResetVerification,
    outcome: OutcomeMeasurement | None = None,
    artifact_references: tuple[str, ...] = (),
) -> TrialResult:
    outcome = outcome if outcome is not None else empty_outcome()
    result, categories, measurements = independent_verdict(runtime_status, reset, outcome)
    return TrialResult(
        trial_id=trial_id,
        scene_id=scene_id,
        seed=seed,
        model_configuration=model_configuration,
        runtime_status=runtime_status,
        termination_reason=termination_reason,
        agent_report=agent_report,
        evaluation_result=result,
        measurements=measurements,
        failure_categories=categories,
        artifact_references=artifact_references,
    )
