"""Trial records. Runtime status and the evaluation result are different fields."""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from pathlib import Path


RESULT_PASS = "pass"
RESULT_FAIL = "fail"
RESULT_NOT_EVALUATED = "not_evaluated"
RESULTS = (RESULT_PASS, RESULT_FAIL, RESULT_NOT_EVALUATED)

RUNTIME_NOT_STARTED = "not_started"
RUNTIME_INCOMPLETE = "incomplete"
RUNTIME_COMPLETED = "completed"
RUNTIME_FAILED = "failed"

NOT_IN_CONTAINER = "not_in_container"
STILL_HELD = "still_held"
TRANSFER_PHASES_NOT_OBSERVED = "transfer_phases_not_observed"
SCENE_NOT_RESET = "scene_not_reset"
RUNTIME_INCOMPLETE_CATEGORY = "runtime_incomplete"
NOT_EVALUATED = "not_evaluated"
FAILURE_CATEGORIES = (
    NOT_IN_CONTAINER,
    STILL_HELD,
    TRANSFER_PHASES_NOT_OBSERVED,
    SCENE_NOT_RESET,
    RUNTIME_INCOMPLETE_CATEGORY,
    NOT_EVALUATED,
)

CONTRACT_FIELDS = (
    "trial_id",
    "scene_id",
    "seed",
    "model_configuration",
    "runtime_status",
    "termination_reason",
    "agent_report",
    "evaluation_result",
    "measurements",
    "failure_categories",
    "artifact_references",
)


@dataclass(frozen=True)
class ObjectPose:
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]


@dataclass(frozen=True)
class OutcomeMeasurement:
    """Raw poses and the finger gap. Booleans are computed later, not stored here."""

    object_position_m: tuple[float, float, float] | None = None
    object_orientation_xyzw: tuple[float, float, float, float] | None = None
    tcp_position_m: tuple[float, float, float] | None = None
    finger_gap_m: float | None = None


@dataclass(frozen=True)
class ResetVerification:
    confirmed: bool
    reason: str
    commanded: bool
    position_error_m: dict[str, float | None] | None
    orientation_error_rad: dict[str, float | None] | None


@dataclass(frozen=True)
class TrialResult:
    trial_id: str
    scene_id: str
    seed: int
    model_configuration: str
    runtime_status: str
    termination_reason: str
    agent_report: dict | None
    evaluation_result: str
    measurements: dict
    failure_categories: tuple[str, ...]
    artifact_references: tuple[str, ...]

    def to_dict(self) -> dict:
        if self.evaluation_result not in RESULTS:
            raise ValueError(f"invalid evaluation result: {self.evaluation_result}")
        unknown = set(self.failure_categories) - set(FAILURE_CATEGORIES)
        if unknown:
            raise ValueError(f"unknown failure category: {sorted(unknown)}")
        return {
            "trial_id": self.trial_id,
            "scene_id": self.scene_id,
            "seed": self.seed,
            "model_configuration": self.model_configuration,
            "runtime_status": self.runtime_status,
            "termination_reason": self.termination_reason,
            "agent_report": self.agent_report,
            "evaluation_result": self.evaluation_result,
            "measurements": self.measurements,
            "failure_categories": self.failure_categories,
            "artifact_references": self.artifact_references,
        }


def empty_outcome() -> OutcomeMeasurement:
    return OutcomeMeasurement()


def unconfirmed_reset(reason: str) -> ResetVerification:
    return ResetVerification(False, reason, False, None, None)


def to_jsonable(value):
    if isinstance(value, TrialResult):
        value = value.to_dict()
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        value = dataclasses.asdict(value)
    if isinstance(value, dict):
        return {str(key): to_jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_jsonable(item) for item in value]
    if isinstance(value, Path):
        return value.as_posix()
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value
