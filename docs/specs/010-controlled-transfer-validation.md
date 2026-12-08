# 010 — Re-establish controlled start, then validate contact close

Status: TEST ONLY. Branch review/pgc-measured-motion-6bb2807.
Evidence parent 57b10568fd9cbd2dc497908318a2c6c9cdbb8246.
Simulation only; no real hardware, paid model, production edits or merge.

## Observed problem

009 passed all six unit suites but did not call ep.gripper(True).
Seed 1 initial red cube [0.5892962231,-0.2300000003,0.3199999600],
final [0.6445366715,-0.2329147314,0.3199999290], moved 55.317 mm and
rotated about 30.65 degrees around Z, without lift. Detection already
found the red object near x=0.6435 m BEFORE the approach, after the
program's initial open/home. This is strong evidence of a preparation
problem, not a confirmed contact event; no time-aligned truth during
that preparation was collected. A 40 mm cube rotated by 30.65 deg has
a 54.8 mm projected width along a world-aligned jaw, exceeding the
51.7 mm aperture. Preview correctly rejected both pad contacts at
t=1.900 s. Do not waive this collision or enlarge the gripper.
See artifacts/pgc-contact-selection-validation/p1/sdk.log and result-trial.json.

The old physical_trials runner reset objects before starting an SDK
program that opened and homed the robot. An interrupted previous grasp
can disturb the reset scene. The new runner reuses existing composite
Attempt/RESET preparation: checked open/home/hold, independent
ready/open readback, evaluator-only scene reset, recheck raw poses and
ready/open, THEN score a task that refuses an unprepared start and
does not home/open again before approach. New evaluator-only time
series and controller dispatch timing identify when any movement occurs.
Production backend, contact selection patch, controller and physical
parameters are unchanged. No new grasp policy or hidden action.

## A — Verify test runner and actual start

Fetch latest branch; record exact commit and runtime configuration.
Check Python syntax/imports and rerun 009 unit suites. Use actual
existing effort sim; no need to rebuild DART or change gains.
Inspect effective source mounted in agent/bridge and sim runtime.
Run only one test at a time with no active user episode. If reset-robot
fails in the current scene, stop; use documented safe simulation
restart to nominal initial configuration if required, never bypass
a collision or teleport while holding a part. Record why and preserve
the failed preparation. Do not reset the cubes with robot still near them.

Run existing physical trial runner from mounted checkout:
```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 tests/amp_contract/physical_trials.py --seed 1 --output artifacts/pgc-controlled-transfer-validation/runs
```
Capture raw stdout, exit status, reset-robot.log, robot-before-scene-reset.log,
reset-scene.log, robot-before-trial.log, sdk.log, truth.jsonl,
goal-times.jsonl, observer.log, result.json, and exact branch/runtime IDs.
Verify start pose from measured q, both jaw positions, cube positions
and orientations after preparation. Compare sensor detection with
evaluator only outside agent process. Record any movement before first
approach and during later stages. Keep full telemetry /tmp/rc10-grasp-targets.jsonl,
gripper-plans and controller-goals plus raw RGB-D observations as in 009.
Do not leak ground truth to SDK. No reset after scored start.
If first motion is home, fixture is wrong; do not score as successful.

## B — Actual contact validation

Resume P1 from 009. A properly prepared seed 1 should have a nominal
face-aligned cube; do not alter the test's target yaw or position using
ground truth. If sensor geometry or collision still rejects descent,
save full fresh observed AABB, point arrays, exact joint/TCP state and
collision snapshot. Do not skip collision. If scene has moved, identify
first movement from new trace. For rotated objects, orientation-aware
test motion would be a separate sensor-derived strategy; do not tune
the task to one hidden truth pose.

If descent succeeds, validate live decision log and bounded nonzero
contact target, correct tolerance and actual contact motion. Candidate
then short authored lift then verified hold. If the selection still
fails, save reasons and do not modify code. If a candidate is confirmed,
continue existing carry/release program. Preserve all failures.

## C — Remaining tests

After B passes, complete outstanding 003/008/009 gates: five SDK cycles,
jaw Stop, near-obstacle Octomap negative, centered/offset/miss tests,
A/B/C, D/E/F/G, 3 predeclared seeds, fresh technical preflight and UI
admission with no paid requests. A test not executed is NOT TESTED.
No production edits or changing acceptance thresholds.

Commit evidence only under artifacts/pgc-controlled-transfer-validation/.
Include REPORT.md/result.json with A/B/C verdicts, tested SHA, deployment
identity and first blocker. No merge to main. Restore safe ready/open
if possible without bypassing checks. The reviewer owns next code fix.
