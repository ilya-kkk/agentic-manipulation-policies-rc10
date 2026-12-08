# 008 — Validate stock-DART effort-only PGC actuation

Status: TEST ONLY. Simulation candidate on review/pgc-measured-motion-6bb2807.
Evidence parent: db9dbfc84f607de881d27745d5c4225199540f61.
No physical hardware, no paid calls, no production edits by tester.

## Decision and patch

006 stock and v1 failed 8/8 loaded servo recovery cases. 007 stock with zero and 1e-10 diagnostic allowance also failed the same 8/8; v1 unavailable, v2 never built. Neither roundoff alone nor the previous backport solved the observed problem. Do not spend this cycle rebuilding DART. Use the actual stock library.

Switch ONLY PGC in sim bringup to effort-only ros2_control JointTrajectoryController. GazeboSimSystem effort interface writes JointForceCmd instead of the position interface's JointVelocityCmd. Standard Jazzy JTC maps position and velocity tracking error to effort via PID; no SDK or trajectory API change. Source references:
- https://github.com/ros-controls/gz_ros2_control/blob/jazzy/gz_ros2_control/src/gz_system.cpp
- https://github.com/ros-controls/ros2_controllers/blob/jazzy/joint_trajectory_controller/doc/userdoc.rst

Candidate YAML uses P=2000 N/m, D=2 N*s/m, I=0, zero velocity feedforward, per-jaw PID output cap +/-20 N. These are provisional gains, NOT calibrated grip force and NOT evidence of a true PGC force controller or mechanical coupling. Fixed per-jaw cap is deliberately conservative; do not infer actual total grip force. Actual effort is measured, not inferred from requested force. Client rejects nonzero trajectory effort feedforward for gripper paths. Existing physical limits, geometry, target position, velocity limits, endpoint tolerances, contact permissions and evaluator are unchanged. Arm and mock remain position-controlled; primitive remains unchanged. The stock position YAML remains for mock and reference. Sim PGC launch selects controllers_pgc_effort.yaml and matching explicit xacro mapping. Standalone xacro defaults to position unless the mapping and matching config are provided.

## T0 — Cheap offline checks first

Record actual git SHA, stock DART library hash, controller and gz_ros2_control package versions. No DART patch, no new physics engine. Read artifacts/dart-roundoff-validation/REPORT.md and prior 005 traces.

Run the model/geometry/gripper/motion/composite regression suite and syntax checks. Expand xacro for actual sim PGC, mock PGC and primitive via the real launch mappings. Verify both PGC sim effort interfaces and corresponding controller YAML; confirm arm, mock and primitive are unchanged. Inspect installed JTC parameter schema / implementation (not only current upstream) for effort-only support and actual u_clamp_min/max. Confirm the installed version clamps PID output and that no nonzero feedforward bypasses the cap. If unsupported, stop with exact evidence rather than silently dropping clamps.

Build standalone DART tests against the exact stock library in fresh scratch, per tests/manipulation/dart/README.md. Run ctest -V -R '^pgc_effort_trajectory$' and pgc_follower separately. The new fixture uses actual YAML gains, 100 Hz sample-and-hold, 2 ms physics step, physical mass, friction, damping, joint limits and a bounded cubic reference. Six scenarios (open/close from stops with 0, 0.13712, 1 N opposing diagnostic load). Require all six endpoints within 1 mm, velocity and position bounds, and bounded effort. Old pgc_servo_recovery remains a known failing diagnostic, not falsely marked PASS. Save actual six rows, ldd, stdout/stderr/exit codes. If new force fixture fails, do not deploy, do not tune gains yourself; return traces.

## T1 — Full Gazebo only after T0 passes

One intended simulator, safe stop/rebuild/recreate with no active goals/held object. Preserve user work and other containers. Confirm actual expanded robot_description, Gazebo SDF, stock libdart in /proc/PID/maps, gripper_controller active, both effort command interfaces claimed and no position/velocity command ownership for jaws. Save effective gains and clamps from ROS params, full controller state including output.effort, feedback and reference, raw MoveIt and outgoing action trajectories. Verify actual controller package accepts existing SDK trajectories (zero/no effort fields) and startup initial pose. No second simulator.

Repeat 005 B first, both jaw positions and actual measured velocity throughout, action result, physical and commanded effort if available. Require measured endpoint <=1 mm each and peak speed within catalog 0.0357 m/s (+ numerical 1e-5); controller output <=20 N each. Record all samples, not only final. Distinguish effort command from measured contact force. Check 10 empty open/close cycles, 5 SDK home/open/hold/move/empty-close/open/home cycles, no drift during hold. Test Stop during opening and closing; require actual settling and no subsequent dispatch, including effort-controller hold behavior. If any fail, stop dependent trials and return exact telemetry, effective settings and cause. Do not raise gains/effort, loosen tolerances or fake state.

## T2 — Actual contact and remaining gates

Only after T1 passes and negative near-obstacle Octomap test proves safety, continue 004/005 C and 003 remaining acceptance gates. Centered and offset object, real two-sided contact, fresh perception, lift/carry/release, no artificial attachment or hidden motion, composite A-G, seeds 1/4/5, final preflight. If contact PD cannot provide enough holding force, report measured jaw errors, force outputs, contacts, slip/co-motion; do not claim dynamic set_force/set_speed are implemented, and do not increase gains or force cap without reviewer decision. Real physical holding is not proven by a successful empty-close action. Validate contact state and stop after confirmed grasp independently. Exact saved trajectories and original Apple semantics remain.

## Handoff

Commit evidence ONLY under artifacts/pgc-effort-validation/ on same branch. REPORT.md, result.json, tested SHA, T0-T2 PASS/FAIL/NOT TESTED, actual configuration/runtime identity, stock DART hashes, fixture rows, action/reference/feedback/effort traces, measured speed and endpoint metrics, first blocker. No merge to main, no hidden production changes, no paid experiment. Restore safe ready/open if possible without bypassing checks; document if not. Reviewer owns next code fix.
