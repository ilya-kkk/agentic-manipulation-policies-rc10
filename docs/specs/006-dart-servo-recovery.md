# 006 — Isolate DART servo hard-stop failure and validate upstream recovery

Status: TEST ONLY, with an explicit reviewer-authored candidate dependency patch.
Branch: review/pgc-measured-motion-6bb2807.
Evidence parent: 2b1c59a1ff039c5351c9495f9bcd3c370c7f6a2b.
Simulation only. No physical hardware, no paid LLM calls.

## Why this iteration is different

005 passed all 65 executed unit tests and loaded the corrected URDF. In two live closes the raw MoveIt plan and outgoing FollowJointTrajectory goal contain BOTH jaws, and the controller's reference/output for the right jaw reaches 0.000093 m. Its feedback and JointState remain at 0.0250000000000127 m. The left reaches 0.000084 m. Status 6, code -5. See artifacts/pgc-geometry-validation/b. The prior 0.025 m goal tolerance hid this failure. Keep the 1 mm tolerance and original geometry/velocity/effort constraints.

The suspected fault is now BELOW the trajectory controller. Current gz_ros2_control Jazzy converts position error to a velocity command; inspect the actual installed version. DART upstream fixed a defect where outward residual velocity at a joint stop prevents an inward SERVO command, including finite velocity limits:
- https://github.com/gazebosim/gz-sim/issues/1684
- https://github.com/dartsim/dart/pull/2086
- https://github.com/dartsim/dart/pull/2421
- https://github.com/dartsim/dart/pull/2424
- https://github.com/gazebo-release/gz_dartsim_vendor/blob/db3f3931c5448171208ceb6e8a3dd3946ede5d17/package.xml (vendor source describes 6.13.2, NOT proof of what our running process loaded).

No proof yet that this is the live cause. Do not change contact friction, geometry, controller gains, stop tolerances, physical range, or planning semantics to force a pass.

## S0 — Actual runtime dependency identity

Record the branch commit, current installed package versions (dpkg-query for ros-jazzy-gz-dartsim-vendor, gz-physics-vendor, gz-sim-vendor, gz-ros2-control and relevant libraries), actual simulation server PID and mapped libdart/libgz-physics-dartsim paths in /proc/PID/maps, SONAMEs, sha256, physics engine, actual gazebo SDF and claimed command interfaces. No secrets in artifacts. A vendor package version is not a DART version. Verify installed DART headers/config and loaded ELF library match. Save logs under artifacts/dart-servo-recovery/.

## S1 — Unmodified dependency reproducer

Run the new standalone fixture against EXACTLY the DART library used by Gazebo, in the intended sim image/container. This does not start a second Gazebo. Use the existing DART CMake instructions in tests/manipulation/dart/README.md. Build in a fresh /tmp directory, select the actual DART_DIR, record CMake output and ldd/readelf of pgc_servo_recovery and pgc_follower. Run ctest -V -R pgc_servo_recovery; save all 12 rows and exit. Run pgc_follower separately. Use same fixture and arguments for all comparisons.

The new fixture covers upper/lower stop, 0/0.13712/1 N outward diagnostic load, bounded velocity and position-gain command. Load values are test inputs, not measured contact force. PASS requires inward motion >=1 mm in 0.5 s, physical position/velocity limits retained. If the stock library passes every case, do NOT assume the patch fixes the live robot. Collect Gazebo joint entity actual JointVelocityCmd, position, velocity, contact and controller/interface ownership as the next evidence instead. Report non-reproduction; do not install candidate as a blind fix.

## S2 — Test candidate only if old servo fails

Reviewer supplied tests/manipulation/dart/patches/0001-servo-stop-recovery-v6.13.2.patch. It adapts the upstream rule to EXACT v6.13.2 (commit a51e08c210d7892605c6dc0b9ae96fce4446d9fe; JointConstraint.cpp blob bf032f0ffb2a14f1f201c1d73a3d89c19198d402). At an enforced position stop and an inward servo command, velocity constraints no longer preempt the servo constraint. The servo still clips desired velocity against BOTH limits, and effort limits remain. Position violation handling is unchanged. Not an official 6.13 backport release, not compiled by reviewer.

If S0 confirms 6.13.2 and S1 reproduces the failure, build it in a disposable copy of the exact simulation image, never on host OS or in the active runtime. Use bash tests/manipulation/dart/build_recovery_candidate.sh /tmp/new-dart-candidate. Install required build dependencies ONLY in that disposable environment if missing; use the vendor's build options and compatible compiler/dependencies. Use limited build parallelism. Keep exact source and diff logs. If existing vendor source has additional ABI-affecting patches, do not mix libraries; report that mismatch. Do not apply to a different DART version. If an official compatible vendor update already contains the fix, prefer testing that as a separate identified candidate and record version, package and loaded libraries.

Build the same fixture in a new directory using the candidate install's DARTConfig.cmake, with DART_DIR explicitly set. Ensure ldd resolves the intended same-version candidate libraries (and not a mix with unrelated DART versions); select the candidate library directory explicitly for the disposable test process. Compare all 12 rows and the existing force regression. If stock failed but candidate passes, preserve exact commands and traces. Also check no exceeded physical velocity or position limits. If build fails or results fail, report and stop rather than change the patch.

## S3 — Confirm in one full simulation (only after S2 PASS)

Use a separately named disposable derivative image/container of the original project simulator, with candidate dependency isolated from the stock image. Do not replace system files or use LD_PRELOAD hacks. No production Dockerfile/compose edits, no unrelated containers. First stop the intended Gazebo safely, no active goal/held object, use sim lock. No second heavy Gazebo. Before starting verify same ABI and dependencies with ldd; once started prove actual gz-sim process maps the intended candidate libdart, not just changed DART_DIR. Keep all other inputs identical. Restore stock deployment if candidate cannot load coherently. Record exact deployment and hashes. Do not make candidate default or merge until independent review.

Run the existing SDK live contract and repeat 005 B, saving full jaw time series, raw plans and outgoing action goals. Required: both jaws actually close to within 1 mm, open again; strict tolerance succeeds, no false state. Repeat 10 empty cycles, 5 SDK cycles, test upper/lower recovery and Stop. Verify actual motion and no bypass of collision checks. Only if empty cycles pass continue 004/005 C (Octomap real-obstacle negative, centered physical grasp/lift/carry, composite A-G, preflight). Candidate library must be the one tested for any claimed PASS, including after scripts recreate containers. Stop at first new blocker and save exact evidence. No paid trials.

## Deliverables

Commit evidence only to this branch under artifacts/dart-servo-recovery/: REPORT.md, result.json, tested SHA, S0 actual package/library hashes, S1 stock and S2 candidate fixture rows and exit codes, exact build/loader evidence, S3 jaw/controller traces and outcomes if executed. Mark each PASS/FAIL/NOT TESTED. If S1 does not reproduce or candidate fails, clearly report that. Do not modify production or merge. Preserve all prior evidence.

The reviewer owns the next code/deployment change. The tester validates and measures; do not spend another iteration rewriting robot semantics.
