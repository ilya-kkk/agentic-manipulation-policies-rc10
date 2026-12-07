"""Batch runner. A missing journal or a finished process is not a pass."""

from __future__ import annotations

import json
from pathlib import Path

from rc10_evals.evaluate import evaluate_trial
from rc10_evals.journal import load_journal
from rc10_evals.scene import executor_view, trials
from rc10_evals.types import (
    RUNTIME_FAILED,
    RUNTIME_NOT_STARTED,
    TrialResult,
    empty_outcome,
    to_jsonable,
    unconfirmed_reset,
)


CONVENTIONAL_JOURNAL = Path("artifacts/manipulation/pick-place-trials")
NO_SOURCE_REASON = "reset_not_confirmed: no measurement source; journal_missing"


def run_batch(
    output_dir: Path,
    model_configuration: str,
    *,
    prepare=None,
    measure_outcome=None,
    executor=None,
    seal=None,
    journal_dir: Path | None = None,
    blocked_reason: str | None = None,
) -> list[TrialResult]:
    if not str(model_configuration).strip():
        raise ValueError("model configuration is required")
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for slot in trials():
        result = _one(
            slot, model_configuration, prepare, measure_outcome, executor, seal,
            journal_dir, blocked_reason,
        )
        path = _next_attempt(output_dir, slot.trial_id)
        relative = f"{slot.trial_id}/{path.name}"
        result = TrialResult(
            trial_id=result.trial_id,
            scene_id=result.scene_id,
            seed=result.seed,
            model_configuration=result.model_configuration,
            runtime_status=result.runtime_status,
            termination_reason=result.termination_reason,
            agent_report=result.agent_report,
            evaluation_result=result.evaluation_result,
            measurements=result.measurements,
            failure_categories=result.failure_categories,
            artifact_references=result.artifact_references + (relative,),
        )
        _write(path, result)
        written.append(result)
    _write_manifest(output_dir, model_configuration, journal_dir)
    return written


def list_attempts(output_dir: Path) -> list[dict]:
    rows = []
    root = Path(output_dir)
    if not root.is_dir():
        return rows
    for path in sorted(root.glob("*/attempt-*.json")):
        record = json.loads(path.read_text(encoding="utf-8"))
        record["_path"] = f"{path.parent.name}/{path.name}"
        rows.append(record)
    return rows


def _one(slot, model_configuration, prepare, measure_outcome, executor, seal, journal_dir, blocked_reason):
    if prepare is not None:
        return _live(slot, model_configuration, prepare, measure_outcome, executor, seal)
    journal = load_journal(journal_dir, slot.trial_id, slot.seed)
    if journal is None:
        reason = blocked_reason or NO_SOURCE_REASON
        return evaluate_trial(
            trial_id=slot.trial_id,
            scene_id=slot.scene_id,
            seed=slot.seed,
            model_configuration=model_configuration,
            runtime_status=RUNTIME_NOT_STARTED,
            termination_reason=reason,
            agent_report=None,
            reset=unconfirmed_reset(reason),
            outcome=empty_outcome(),
        )
    return evaluate_trial(
        trial_id=slot.trial_id,
        scene_id=slot.scene_id,
        seed=slot.seed,
        model_configuration=model_configuration,
        runtime_status=journal.runtime_status,
        termination_reason=journal.termination_reason,
        agent_report=journal.agent_report,
        reset=journal.reset,
        outcome=journal.outcome,
        artifact_references=(journal.path,),
    )


def _live(slot, model_configuration, prepare, measure_outcome, executor, seal):
    try:
        reset = prepare(slot.seed)
    except Exception as exc:
        reset = unconfirmed_reset(f"measurement failed before the trial: {exc}")
    if not reset.confirmed:
        return evaluate_trial(
            trial_id=slot.trial_id,
            scene_id=slot.scene_id,
            seed=slot.seed,
            model_configuration=model_configuration,
            runtime_status=RUNTIME_NOT_STARTED,
            termination_reason=f"reset_not_confirmed: {reset.reason}",
            agent_report=None,
            reset=reset,
            outcome=empty_outcome(),
        )
    if seal is not None:
        seal()
    runtime_status = RUNTIME_NOT_STARTED
    termination_reason = "executor_missing"
    report = None
    if executor is not None:
        try:
            record = executor(executor_view(slot)) or {}
        except Exception as exc:
            runtime_status = RUNTIME_FAILED
            termination_reason = f"executor_failed: {exc}"
        else:
            runtime_status = str(record.get("runtime_status") or RUNTIME_FAILED)
            termination_reason = str(record.get("termination_reason") or "executor_finished")
            report = record.get("agent_report")
            if not isinstance(report, dict) and report is not None:
                report = {"text": report}
    try:
        outcome = measure_outcome(slot.object_id) if measure_outcome is not None else empty_outcome()
    except Exception as exc:
        outcome = empty_outcome()
        termination_reason = f"{termination_reason}; outcome_measurement_failed: {exc}"
    return evaluate_trial(
        trial_id=slot.trial_id,
        scene_id=slot.scene_id,
        seed=slot.seed,
        model_configuration=model_configuration,
        runtime_status=runtime_status,
        termination_reason=termination_reason,
        agent_report=report,
        reset=reset,
        outcome=outcome,
    )


def _next_attempt(output_dir: Path, trial_id: str) -> Path:
    slot = output_dir / trial_id
    slot.mkdir(parents=True, exist_ok=True)
    numbers = []
    for path in slot.glob("attempt-*.json"):
        try:
            numbers.append(int(path.stem.split("-", 1)[1]))
        except ValueError:
            continue
    return slot / f"attempt-{max(numbers, default=0) + 1:03d}.json"


def _write(path: Path, result: TrialResult) -> None:
    path.write_text(json.dumps(to_jsonable(result), indent=2) + "\n", encoding="utf-8")


def _write_manifest(output_dir: Path, model_configuration: str, journal_dir: Path | None) -> None:
    attempts = list_attempts(output_dir)
    payload = {
        "scene_id": "bin-transfer",
        "model_configuration": model_configuration,
        "integrated": False,
        "original_sdk_invoked": False,
        "paid_llm_called": False,
        "runner_exit_is_evaluation": False,
        "journal_dir": None if journal_dir is None else journal_dir.as_posix(),
        "conventional_journal_dir": CONVENTIONAL_JOURNAL.as_posix(),
        "conventional_journal_dir_present": CONVENTIONAL_JOURNAL.is_dir(),
        "attempt_count": len(attempts),
        "filtered_to_pass": False,
        "attempts": [
            {
                "trial_id": item["trial_id"],
                "seed": item["seed"],
                "runtime_status": item["runtime_status"],
                "evaluation_result": item["evaluation_result"],
                "failure_categories": item["failure_categories"],
                "path": item["_path"],
            }
            for item in attempts
        ],
    }
    _write_raw(output_dir / "manifest.json", payload)


def _write_raw(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(to_jsonable(payload), indent=2) + "\n", encoding="utf-8")
