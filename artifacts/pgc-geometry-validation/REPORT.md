# PGC geometry validation

Tested commit `216e9fc` on `review/pgc-measured-motion-6bb2807`. Production code was not modified. The project simulator was rebuilt and recreated in `sim`.

## A

Offline: geometry 2, gripper motion 9, model 5, gripper 31, collision 13, composite 5. All OK. DART suite was not run on this host. Changed Python files compiled.

Loaded `/robot_state_publisher` description has both pad collision origins at `xyz="-0.00510 -0.01320 0.02929"`. Gripper goal tolerance is 0.001 m. MoveIt octomap resolution is 0.025 m.

## B

SDK live failed again on `ep.gripper(True)`: `Controller status 6, code -5`.

The raw MoveIt plan and the outgoing goal both command both jaws from 0.025 m to about 0.00009 m over 0.916 s, with goal tolerance 0.001 m. This is not a one-jaw plan.

`b/jaw_trace.jsonl` has 2277 joint samples and 2275 controller samples. During the close:

- `reference` and `output` for `pgc_finger_mimic` reach about 0.000093 m.
- `feedback` and `/joint_states` for `pgc_finger_mimic` stay at 0.025000 m for the whole trace.
- `pgc_finger` does travel between about 0.025 m and 0.000083 m.
- Mimic error reaches about -0.0249 m while its feedback does not move.

No Gazebo contact-pair topic was available, so a stuck jaw is not evidence of contact. Effort is present on `/joint_states` but was not a separate contact signal.

## C

Not tested. Empty jaw motion did not pass.

Stopped state: left jaw near closed, right jaw fully open, after the rejected close.
