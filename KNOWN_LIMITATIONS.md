# Known limitations

These are open after the 2026-12-07 contract run. They are not hidden by a passing test.

## Episode stop

Agent `stop()` and dashboard `POST /_episode/cancel` are different. The second one is not callable with the episode token. A cancel that cannot be confirmed from joint samples becomes `STOP_UNCONFIRMED` and blocks the next episode. This is a software stop in simulation, not a certified hardware stop.

The pending-goal race is handled in `RC10.execute_plan` by keeping the goal future until the handle arrives, then cancelling it if Stop won the race. That path was not driven by a delayed test action server.

Automated tests in this gate used the simulator that was already running. A second Gazebo project was not started.

## Motion

Cartesian waypoints are followed by numerical IK seeded from the previous sample, then checked by MoveIt. This is not Apple's original controller-step sampler. `free_space` is an RC10 extension: one goal, and MoveIt chooses the route.

A gripper value on a waypoint changes when that waypoint time is reached, as its own finger motion. It is not a simultaneous finger trajectory. Values above 0.5 count as closed. `min_clearance_m` is null because MoveIt state validity does not return a general clearance here.

`check(held=...)` and `check(ignore=...)` are refused. They would describe a hypothetical collision scene, and execution collision checking cannot be disabled.

## Perception

Objects still come from the RC10 depth clustering, not Apple's full perception stack. OBB yaw is a horizontal principal axis, not a mesh. Robot points are removed with conservative collision solids. Cross-camera duplicate points are not merged. The lag of the wrist and j1 cameras during fast motion was not measured.

`forget_object` removes the semantic object and suppresses that box on the next clustering pass. It does not delete a MoveIt collision object by itself.

## Holding

Closing the fingers records a candidate when the gap and nearby points suggest contact. The public state stays unconfirmed. No lift test is run automatically, and Gazebo poses are not copied into the agent observation.

The default tool is the PGC-140-50. Gazebo Harmonic does not build an SDF mimic constraint, so ros2_control commands both physical finger joints to the same target with the catalog 140 N effort limit on each joint. Their measured positions remain independent under centered or off-center contact; no coupling plugin or object attachment synchronizes them. The pads meet at the collision-model closed stop, so `left_finger` and `right_finger` are an allowed pair. The stock CAD fingertips are the moving jaws; no extra pad shape was added. `set_force` is stored for a future RS-485 backend and does not change the simulation effort limits. Full-stack loaded carry evidence must be regenerated after rebuilding and restarting the simulator with this controller model.

## Isolation

Episode routes require a per-episode token. Dashboard and control routes require a separate credential in `.secrets/rc10_control_key`, which is gitignored. On this kernel bubblewrap still needs `SYS_ADMIN`, `SETFCAP`, unconfined AppArmor and unconfined seccomp, and it still runs as uid 0. `NET_ADMIN` was not required in the smoke test. The already running `rc10_amp` agent was not recreated with that smaller set. This is not complete isolation.

## Evaluation

Runtime completion and an independent evaluation result are separate fields. `rc10_evals` can score a measured transfer, but the five physical slots on this branch are `not_evaluated`. The original Gemini trial was not repeated, so no new success rate is claimed.

## Process

`amp-bridge` uses the existing `rc10_amp-rc10` image and the simulator's network namespace. Rebuilding that image was avoided because it would restart Gazebo. A second simulator that Compose also labels as service `rc10` makes `network_mode: service:rc10` ambiguous; the contract simulator used for the suite was removed after the tests.
