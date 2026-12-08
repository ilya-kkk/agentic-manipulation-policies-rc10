# Composite SDK fixture

Run after the other user of the single simulator has finished. The commands
below execute against the **existing** `rc10_amp` Compose services; no images
are built, services restarted, or models called. The host runner can run from
the fixture worktree; the existing `rc10` mount must contain the integrated
`physical_trials.py`, PGC model and SRDF. The agent/bridge must already be
running the integrated software.

```bash
cd /tmp/rc-composite-trials
python3 tests/amp_contract/composite_test.py                 # offline only
python3 tests/amp_contract/composite_trials.py --cases AB --seeds 1
python3 tests/amp_contract/composite_trials.py --cases ABCDEFG --seeds 1 4 5
```

Case definitions implemented by this fixture:

- A: segmented pickup, lift, carry, lower over the observed bin, release, retreat.
- B: identical nominal waypoints, same target/seed, one composite preview and execution.
- C: composite approach, close and vertical lift; physically hold at the endpoint.
- D: close in empty space; measured closed jaws, stationary TCP, undisturbed cube.
- E: open jaws descend through the observed target/support; collision rejection, no dispatch.
- F: impossible-duration Cartesian move then close; timing rejection, no dispatch.
- G: preview the nominal full transfer without executing; no controller goals or motion.

Each attempt first runs open/home/settle in a separate original `amp1_basic`
bwrap kernel, then resets/verifies the scene and independently reads all six
arm joints and both jaws against the same SRDF-ready/open state. No seed,
evaluator pose, or expected bin coordinate is sent to the test kernel.
The A/B trajectory generator uses the same perception, yaw policy, durations,
waypoints and interpolation. Measured AABBs will differ with sensor noise;
the exact generated path is recorded. Reversed trial order is `--cases BA`.
New directories prevent reruns from overwriting failed attempts.

The evaluator records Gazebo truth, TCP and jaw measurements while the SDK
runs, plus a settled final pose and the actual bridge controller goal delta.
Full transfer requires measured lift near the start, a later carried position,
all cube corners in the bin and measured reopened jaws. A successful SDK exit
alone never establishes a physical pass. Results are per-attempt `result.json`,
`truth.jsonl`, step logs, executed stdin sources and `commands.sh` (command
audit, **not** a sequential replay script: the observer is concurrent).
The host command above is the replay entrypoint. A nonzero exit means at least
one case failed or lacked evidence; remaining cases are still attempted.
