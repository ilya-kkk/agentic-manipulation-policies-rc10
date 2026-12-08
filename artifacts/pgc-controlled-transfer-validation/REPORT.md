# Controlled transfer validation

Tested commit `9055c2b` on `review/pgc-measured-motion-6bb2807`. Production code was not changed. The existing effort simulator was reused.

## A

`physical_trials.py` and `bin_transfer_program.py` compile. `test_composite` and `test_gripper` exited 0.

Seed 1 did not start the scored transfer. Preparation itself succeeded:

- `reset-robot.log`: open, home, and hold passed.
- `robot-before-scene-reset.log` and `robot-before-trial.log`: arm at the ready pose, both jaws open (`ready_open: true`).
- `reset-scene.log`: cubes already matched the nominal seed, including red at `[0.59, -0.23, 0.32]`.

The runner then failed with `reset could not be verified: Expecting value: line 1 column 1 (char 0)`. `robot-before-trial.log` is one JSON object followed by a second line, `The following exception was never retrieved: cannot use Destroyable because destruction was requested`. That trailing line is not JSON. The scored program never ran, so the first scored motion was not a home.

`/tmp/rc10-grasp-targets.jsonl` was not created. Jaw telemetry during preparation is `jaw_010.jsonl`.

## B and C

NOT TESTED.
