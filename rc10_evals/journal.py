"""External attempt journals. Verdict fields in the file are not measurements."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from rc10_evals.reset import confirm_pose_samples
from rc10_evals.types import (
    RUNTIME_INCOMPLETE,
    ObjectPose,
    OutcomeMeasurement,
    ResetVerification,
    empty_outcome,
)


IGNORED_CLAIM_KEYS = (
    "success",
    "passed",
    "pass",
    "evaluation_result",
    "independent_evaluation_result",
    "verdict",
    "reset_confirmed",
    "in_container",
    "still_held",
    "outside_m",
)


@dataclass(frozen=True)
class ParsedJournal:
    valid: bool
    runtime_status: str
    termination_reason: str
    agent_report: dict | None
    reset: ResetVerification
    outcome: OutcomeMeasurement
    path: str


def journal_path(directory: Path | None, trial_id: str) -> Path | None:
    if directory is None or not directory.is_dir():
        return None
    path = directory / f"{trial_id}.json"
    if path.is_file():
        return path
    return None


def load_journal(directory: Path | None, trial_id: str, seed: int) -> ParsedJournal | None:
    path = journal_path(directory, trial_id)
    if path is None:
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return _invalid(path, f"journal_invalid: {exc}")
    if not isinstance(data, dict):
        return _invalid(path, "journal_invalid: expected an object")
    if "trial_id" in data and data["trial_id"] != trial_id:
        return _invalid(path, "journal_invalid: trial_id does not match the slot")
    if "seed" in data and data["seed"] != seed:
        return _invalid(path, "journal_invalid: seed does not match the slot")
    runtime = data.get("runtime_status")
    if not isinstance(runtime, str) or not runtime:
        runtime = RUNTIME_INCOMPLETE
    reason = data.get("termination_reason")
    if not isinstance(reason, str) or not reason:
        reason = "journal_termination_missing"
    reset = confirm_pose_samples(seed, _poses(data.get("reset_poses")))
    outcome = _outcome(data.get("outcome"))
    notes = []
    if not reset.confirmed:
        notes.append(f"reset_not_confirmed: {reset.reason}")
    if not _has_raw_outcome(outcome):
        notes.append("journal_has_no_outcome_samples")
    if notes:
        reason = reason + "; " + "; ".join(notes)
    return ParsedJournal(True, runtime, reason, _report(data), reset, outcome, path.as_posix())


def _invalid(path: Path, reason: str) -> ParsedJournal:
    return ParsedJournal(
        False,
        RUNTIME_INCOMPLETE,
        reason,
        None,
        confirm_pose_samples(1, None),
        empty_outcome(),
        path.as_posix(),
    )


def _report(data: dict) -> dict | None:
    report = data.get("agent_report")
    if isinstance(report, dict):
        report = dict(report)
    elif report is None:
        report = None
    else:
        report = {"text": report}
    ignored = {key: data[key] for key in IGNORED_CLAIM_KEYS if key in data}
    outcome = data.get("outcome")
    if isinstance(outcome, dict):
        claimed = {key: outcome[key] for key in IGNORED_CLAIM_KEYS if key in outcome}
        if claimed:
            ignored["outcome"] = claimed
    if not ignored:
        return report
    report = dict(report or {})
    report["_ignored_claims"] = ignored
    return report


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _vector(value, length: int):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        return None
    numbers = tuple(_number(item) for item in value)
    if any(item is None for item in numbers):
        return None
    return numbers


def _poses(value) -> dict[str, ObjectPose | None] | None:
    if not isinstance(value, dict) or not value:
        return None
    poses = {}
    for name, raw in value.items():
        if not isinstance(raw, dict):
            poses[name] = None
            continue
        position = _vector(raw.get("position_m"), 3)
        orientation = _vector(raw.get("orientation_xyzw"), 4)
        if position is None or orientation is None:
            poses[name] = None
        else:
            poses[name] = ObjectPose(position, orientation)
    return poses


def _outcome(value) -> OutcomeMeasurement:
    if not isinstance(value, dict):
        return empty_outcome()
    return OutcomeMeasurement(
        object_position_m=_vector(value.get("object_position_m"), 3),
        object_orientation_xyzw=_vector(
            value.get("object_orientation_xyzw", value.get("orientation_xyzw")), 4
        ),
        tcp_position_m=_vector(value.get("tcp_position_m"), 3),
        finger_gap_m=_number(value.get("finger_gap_m")),
    )


def _has_raw_outcome(outcome: OutcomeMeasurement) -> bool:
    return any(
        item is not None
        for item in (
            outcome.object_position_m,
            outcome.object_orientation_xyzw,
            outcome.finger_gap_m,
        )
    )
