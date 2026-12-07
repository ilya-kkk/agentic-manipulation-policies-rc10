"""Score the five fixed transfer slots. This command does not call a model API."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from rc10_evals.preflight import capture_host, decide, write_preflight
from rc10_evals.runner import run_batch


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Score RC10 transfer trials from measurements.")
    parser.add_argument("--model-configuration", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--journal-dir", type=Path)
    parser.add_argument("--preflight", type=Path)
    args = parser.parse_args(argv)
    blocked = None
    if args.preflight is not None:
        snapshot, commands = capture_host()
        decision = decide(snapshot)
        write_preflight(args.preflight, snapshot, decision, commands)
        blocked = "reset_not_confirmed: no measurement source; journal_missing; " + decision.summary()
    results = run_batch(
        args.output,
        args.model_configuration,
        journal_dir=args.journal_dir,
        blocked_reason=blocked,
    )
    for result in results:
        print(
            f"{result.trial_id} runtime={result.runtime_status} "
            f"evaluation={result.evaluation_result}",
            flush=True,
        )
    print("process exit is not the evaluation result", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
