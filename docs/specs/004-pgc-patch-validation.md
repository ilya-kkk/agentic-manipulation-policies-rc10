# 004 — Live validation of the measured PGC motion patch

Status: TEST ONLY — code supplied by the reviewing assistant.
Base: 6bb28078ea5b79e0ce08c8e555ac22bf696be048.
Branch: review/pgc-measured-motion-6bb2807.
Scope: Gazebo simulation only. Do not connect real RC10 or call a paid model.

## What changed

- Single implicit gripper knot is normalized to an explicit cubic from the actual planned state; its peak speed is bounded. Multi-knot paths are not replaced with shortcuts.
- Position-only open/empty close have 1 mm tolerance per jaw, not the original full 25 mm stroke. Target contact uses a separate 4.5 mm candidate tolerance (3 mm existing contact overtravel + 1.5 mm existing face estimate allowance), not evidence of physical holding. The 4.5 mm value is a provisional testable bound, not a catalog-certified force/contact model.
- The controller goal receives the explicit tolerance. Both jaws must reach a positional endpoint in five fresh samples. A summed gap cannot certify open/empty close. A stalled close is not silently described as a successful grasp; candidate and measured hold stay distinct.
- Live gripper paths are checked at 1 mm joint-space sampling and for catalog velocity. Existing collision and isolation requirements remain.
- Octomap padding 17.5 mm from base is left unchanged pending measurements. Mechanical coupling, force regulation and occlusion root causes have not yet been fixed.
- Seven pure helper tests passed locally using Python fixtures with the unchanged catalog constants; ROS/Gazebo, full manager regression suite and action integration have NOT been executed by the author.

## Rules for the testing agent

This is a test assignment, not a request for another broad refactor. Do not modify production code, controller tolerances, physical constants, URDF, collision rules, SDK, preflight conditions or evaluator to turn a failure into PASS. If a failure requires a new patch, return the raw evidence and proposed isolated fix. Do not fabricate success. Do not delete failed logs. Do not merge the branch into main before review of the test report. Retain the old spec 003 as the complete eventual acceptance scope; this document specifies the next validation cycle.

## V0 — Establish the exact runtime

- Fetch the named branch without overwriting local work. Record exact checked-out commit and clean/dirty status, source/SDK hashes, PGC URDF/SRDF, runtime manifests and Docker image IDs. Check no active simulation operation and no held object before shutdown or reset. Use existing simulator lock; no second Gazebo or changes to unrelated containers.
- Controller YAML and sensors.yaml are read by nodes at startup. The existing technical-preflight.sh only recreates bridge/agent when rc10 is already running. Explicitly redeploy the project simulator with the branch's configuration (using the project's documented safe shutdown/restart), then inspect the actual loaded parameters, not merely files on disk.
- Record effective move_group octomap_resolution, camera_cloud.padding_offset and gripper_controller constraints for both joints, active joint interfaces, physics engine and plugin versions. Confirm all components use PGC, same TCP and same model.
- Run the existing unit/regression suites, including:
  - python3 tests/manipulation/test_gripper_motion.py
  - python3 tests/manipulation/test_gripper.py
  - python3 tests/manipulation/test_composite.py
  - python3 tests/motion/run_motion_tests.py (follow repository instructions for ROS-dependent fixtures)
  - existing offline Octomap and SDK/protocol/isolation tests.
- Run syntax/compile/import checks on the actual changed Python files. Retain stdout, stderr and command exit codes. A mocked ROS fixture is not a live action test.

## V1 — Verify Octomap and reset

Before moving, save the full live PlanningScene snapshot, occupied map metadata, relevant raw/filtered clouds and timestamp-aligned JointState/TF. Reproduce the original <octomap>-link_3 veto or show its absence in the actual 17.5 mm configuration. If it persists, save conflicting occupied voxels, link geometry and camera frame coordinates. Verify a nonempty map with visible real obstacles; ensure a real obstacle near the robot is not erased by padding. Use the existing negative collision fixtures with real obstacles. Check motion after the obstacle is moved only when fresh evidence allows it. Empty map alone or a cleared map is not a pass.

In free space, perform 5 identical SDK sequences: home, open, hold 0.5 s, short allowed move_to, empty close, open, home. Verify fresh telemetry, endpoint errors and absence of physical movement during hold. If MoveIt 99999 persists, report exact planning/action error, stage and scene snapshot rather than retrying endlessly. Stop subsequent motion tests if reset or collision safety fails.

## V2 — Verify jaw trajectory and positional completion

Run 10 actual empty open/close cycles through original amp1_basic SDK in the sandbox. For each command record:
- pre-plan raw MoveIt knots, normalized controller goal knots, joint names, positions, velocities and times;
- actual transmitted per-jaw goal tolerance (read the action request, not just YAML);
- action status and code, measured q(t), qdot(t), effort if available, actual final position and settling timestamps.

Single-point full-stroke move must have explicit start/end, zero endpoint velocity and duration >= 1.05 s at the configured speed; no truncation of multi-knot trajectories. The exact controller interpolation must stay within the velocity bound. Test both directions. Each jaw should finish within 1 mm of the endpoint; no premature success with one jaw stationary or 7 mm short. Record max asymmetry.

Use offline/mock negative fixtures for a single stuck jaw and stale/incomplete telemetry. They must not be accepted as successful position completion; no real controller fault injection outside an isolated safe fixture. Verify Stop during open/close and no later dispatch. If the action server rejects the new goal tolerance or physical travel does not settle, retain the exact error and trace.

## V3 — Verify load behavior and perception (diagnostics, not implementation)

With collision/reset checks passing, replay the previous separate SDK approach/descend/close on a centered 40 mm object using only observed data. Confirm the goal tolerance for the selected target is 4.5 mm and goal position corresponds to bounded measured-face overtravel. Check real two-sided contact, symmetry and force if measured. Record contact/body positions and both jaws independently, before, during and after closure. Repeat 3 times on the same baseline. Test an off-center object and deliberate miss separately. For contact failure, distinguish action abort, JAMMED, false target selection, actual asymmetric mechanics and perception occlusion; keep the prior 190341 log for comparison.

If centered close produces a candidate, perform a user/test-authored short lift, then allowed carry, open and retreat; no hidden automatic action. Measure object co-motion independently. Record point coverage/AABBs and geometry identity across approach/close/lift/release. If a partial observed face causes candidate loss, save exact perception revision, point cloud, full pre-close geometry and resulting attachment. Do not compensate by adjusting grasp thresholds or injecting Gazebo truth. If no force regulation or mechanical coupling is present, report that explicitly, not as a tested implementation.

## V4 — Existing composite/evaluator suite

Only after V1–V3 pass, execute existing tests/amp_contract/composite_trials.py as documented in composite_run.md. A/B must use comparable measured geometry. B/C must execute actual saved preview with confirmed grasp. Run D/E/F and G seeds 1,4,5. Require all expected negative cases to reject for the intended reason and no hidden dispatch. No false grasp, no fake attachment, no seed substitution, no changing thresholds. Preserve every result. An unstarted test is NOT TESTED.

## V5 — Preflight and handoff

After running actual branch runtime, execute scripts/technical-preflight.sh per existing project procedure. Confirm the loaded simulator configuration remains the tested one and preflight identity matches. Record sandbox_sdk, isolation, OpenRouter protocol, sensors, collision and transfer verdicts. Do not bypass readiness. Check free/benchmark UI setup and admission without sending a paid request. Restore a safe ready/open scene.

Commit only testing evidence on the validation branch, under artifacts/pgc-patch-validation/. Include REPORT.md and result.json with tested commit, actual deployment identity, V0–V5 PASS/FAIL/NOT TESTED, command logs, raw action/tolerance/trajectory/measurement files, exact blockers and links to composite/eval results. Keep full prior evidence. No fabricated PASS.

Return the branch and tested SHA, a short verdict and the first unresolved physical cause. If a production patch is required, do not implement it silently: hand the evidence back to the reviewer. The reviewer will make the next code change. Do not merge to main yourself. 
