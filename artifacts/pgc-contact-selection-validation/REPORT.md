# Contact selection validation

Tested commit `da532f8` on `review/pgc-measured-motion-6bb2807`. Production code was not changed. The bridge was recreated. The gripper stayed effort-only, P=2000, clamp 20 N, goal tolerance 0.001 m.

## P0

`test_composite`, `test_gripper`, `test_pgc_geometry`, `test_gripper_motion`, `test_pgc_model`, and `test_collision` all exited 0.

## P1

Seed 1 stopped before the close. Approach and yaw alignment ran. The descent preview was rejected:

`Collision on planned trajectory: col:obj8-left_finger_pad, col:obj8-right_finger_pad (arm, waypoint 0, t=1.900s)`

`ep.gripper(True)` was not called, so `/tmp/rc10-grasp-targets.jsonl` was never created. That absence is recorded in `p1/grasp-targets-absent.txt`. The SDK log is `p1/sdk.log`. Jaw telemetry is `p1/jaw_contact.jsonl`.

The independent evaluator reported the cube 55.3 mm from its position at the start of the trial. No lift was attempted.

## P2

NOT TESTED.
