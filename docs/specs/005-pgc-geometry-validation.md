# 005 — Validate PGC geometry correction and capture controller evidence

Status: TEST ONLY. Reviewer supplies code; tester supplies measurements.
Branch: review/pgc-measured-motion-6bb2807.
Parent evidence commit: 0156067c91e25d6a7439e87b9e943b3387bf6cbb.
Gazebo simulation only. No hardware, no paid calls.

## Baseline and changes

004 validation passed 7 gripper motion, 31 gripper manager and 5 composite unit tests. MoveIt resolution 25 mm, padding 17.5 mm and goal tolerances 1 mm loaded. At zero pose map 198070 bytes and collision-free. SDK home, preview selection and short arm movement passed. Empty close failed with status 6 / code -5; left position 0.09973 mm, right 25 mm. All subsequent trials not tested. See artifacts/pgc-patch-validation.

Both carriage and pad boxes incorrectly used local x=+5.10 mm, although local +X points inward on both joints. At closed, signed gap is -18.7 mm, actual y interval intersection about 4.3 mm. At symmetric q=3.6 mm their y intervals coincide; at symmetric q=9.35 mm their inner faces touch. Fix center to -5.10 mm without changing box dimensions or CAD visual. Intended modeled gap +1.7 mm closed, +51.7 mm open. The original distal STL x bounds [-10, +1.5] mm; existing residual is an approximation, not newly measured CAD clearance. Python collision boxes are aligned to the URDF. DART runner now checks the current gap instead of stale zero-gap assertion. New endpoint guard rejects a plan leaving a jaw at a different target; raw plan and actual outgoing trajectory/tolerances are logged.

Geometry defect proven by coordinate calculation, NOT yet the proven cause of stuck jaw. Independent drives, physics and ACM unchanged. No claim that physical grasp or Octomap is solved.

## A — Offline regression and runtime identity

1. Fetch latest branch without overwriting local work. Record exact SHA. Run python3 tests/manipulation/test_pgc_geometry.py, test_gripper_motion.py, test_pgc_model.py, test_gripper.py, test_collision.py, test_composite.py (same directory), existing motion suite, DART suite per tests/manipulation/dart/README.md, and syntax/compile/import checks on changed Python.
2. Safe stop of intended simulator only (no active goal/held object), rebuild/recreate the project simulator. technical-preflight.sh does not recreate a running simulator. Save actual expanded robot_description, Gazebo model SDF, joint origins/axes, both pad/carriage collision origins, effective controller and move_group config. Save runtime hash/image IDs. Do not reuse stale installed URDF or old PASS.
3. Save actual physics engine, gz_ros2_control package version, ros2 control list_hardware_interfaces (both commanded and claimed), ros2 control list_controllers, controller_state topic type and live state. Confirm geometry in every stack.

## B — Reproduce empty jaw failure WITH COMPLETE traces

Before the first empty close start read-only time-aligned capture of /clock, /joint_states and /gripper_controller/controller_state (discover actual topic and type; if unavailable use FollowJointTrajectory feedback). Include both per-jaw desired/reference, actual/feedback, error/output and velocity fields available in deployed message, action status/result and effort if available. Capture until terminal result and 2 s settle, not just final sample. Save /tmp/rc10-gripper-plans.jsonl and /tmp/rc10-controller-goals.jsonl from actual bridge container, restricted by timestamps. First is raw MoveIt plan plus requested target; second outgoing trajectory/tolerances. Save bridge, move_group, gz/ros2_control logs and contact data if accessible. Do not infer nonexistent contact signals.

Run original SDK live contract and empty open/close in verified empty collision-free pose. Required final error <=1 mm each, successful action and fresh samples. On failure classify evidence:
- raw MoveIt target mismatch: planner/constraints;
- raw plan correct but outgoing goal wrong: adapter;
- outgoing correct but reference/output for right jaw missing or stationary: controller/interface;
- both references command close, right actual stays open: inspect simulator joint command, physics/contact and collision shapes. Save actual contact pairs/positions or explicitly state no accessible contact telemetry. A stationary jaw alone is not contact proof.
- map/state collision: save actual collision snapshot; do not clear occupancy to pass.

If necessary, on separate fresh isolated SIM ONLY trial, capture read-only diagnostics of joint/link pose and physics contact. Any direct controller test requires verified empty collision-free pose, single controller owner, same bounded trajectory, explicit tolerances and recorded reset; label diagnostic only, never SDK acceptance. Do not bypass SDK for manipulation. Do not change runtime code, coupling, gains, tolerances, effort or geometry. Stop dependent tests at first failure and return evidence. Do not merely report final joint positions again.

## C — Continue 004 only when empty jaw motion passes

Run 10 actual empty cycles, 5 SDK home/open/hold/move/empty-close/open/home cycles and negative near-obstacle Octomap test. Continue V3–V5 from docs/specs/004-pgc-patch-validation.md only when basic motion and collision safety pass. Preserve exact planned/actual jaw trajectories and contacts for centered grasp, co-motion and later failures. No changes to success criteria, no paid trial.

## Deliverables

Commit validation evidence ONLY to same branch under artifacts/pgc-geometry-validation/. Include REPORT.md, result.json, tested SHA, runtime manifest, command/exit logs, effective URDF/SDF and complete B time series. Link existing live logs. Each test PASS/FAIL/NOT TESTED. No hidden production changes, no merge to main. Restore safe ready/open scene if possible without bypassing checks; otherwise document stopped state.

The tester's job is diagnosis and measurement. Reviewer owns next production fix.
