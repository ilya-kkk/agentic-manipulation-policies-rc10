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
python3 tests/amp_contract/composite_sdk_offline.py          # installed SDK/bwrap; synthetic routes only
python3 tests/amp_contract/composite_trials.py --cases AB --seeds 1
python3 tests/amp_contract/composite_trials.py --cases ABCDEFG --seeds 1
```

Case definitions implemented by this fixture:

- A: open reset, separate approach, descent, close, lift and measured hold confirmation.
- B: same nominal grasp/lift in a single plan; preview must not change joints, jaws, TCP,
  grasp state or cube, or dispatch a goal. Execute the exact returned plan.
- C: compound approach, descent, close, lift, carry, lower, release, retreat to clearance.
- D: six independently reset negative paths: table, housing, neighboring cube,
  carried cube against bin wall, forgotten semantic obstacle, and invalid closed
  finger contact. Require the specified contact bodies and waypoint, not an earlier
  IK/timing/unrelated collision. No physical goals may be issued.
- E: deliberately miss above the observed cube, require measured empty close, no
  false hold, no cube motion, and no subsequent controller dispatch.
- F: four independently reset compound runs. Request a stop only on measured
  approach, close, post-grasp lift or transfer. Require confirmed cancellation, a
  fresh stationary joint/jaw window and no later dispatch. A missed window or an
  inaccessible phase cannot pass.
- G: exactly C on each predefined start 1, 4 and 5, regardless of `--seeds`.
  Score each separately: initial lift, later carry, stable in-bin release, and retreat.

Each attempt first runs open/home/settle in a separate original `amp1_basic`
bwrap kernel, then resets/verifies the scene and independently reads all six
arm joints and both jaws against the same SRDF-ready/open state. No seed,
evaluator pose, or expected bin coordinate is sent to the test kernel.
The A/B trajectory generator uses the same perception, yaw policy, durations,
waypoints and interpolation. Measured AABBs will differ with sensor noise;
the exact generated path is recorded. Reversed trial order is `--cases BA`.
New directories prevent reruns from overwriting failed attempts.

The evaluator records Gazebo truth, TCP and jaw measurements while the SDK
runs, plus a settled final pose and the actual bridge controller goal delta. A
read-only watcher timestamps newly appended controller records (10 ms polling).
Full transfer requires measured lift near the start, a later carried position,
all cube corners in the bin, measured reopened jaws and retreat. A successful SDK exit
alone never establishes a physical pass. Results are per-attempt `result.json`,
`truth.jsonl`, step logs, executed stdin sources and `commands.sh` (command
audit, **not** a sequential replay script: the observer is concurrent).
The host command above is the replay entrypoint. A nonzero exit means at least
one case failed or lacked evidence; remaining cases are still attempted.
