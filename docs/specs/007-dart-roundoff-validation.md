# 007 — Validate numerical hard-stop recovery without weakening joint limits

Status: TEST ONLY. Reviewer supplies code; tester supplies measurements.
Branch: review/pgc-measured-motion-6bb2807.
Evidence parent: c7667ac2eedc47bd89ee7181e3b33446360b3cef.
Gazebo simulation only. No hardware, no paid calls, no production edits.

## Exact evidence and diagnosis

006 validated the actually loaded DART 6.13.2 (stock sha256 cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426). Both stock and v1 candidate: 4/4 unloaded inward recovery PASS, 0/8 loaded inward recovery FAIL; follower PASS. Candidate compiled and ldd selected the candidate. Never deployed to Gazebo.

Read artifacts/dart-servo-recovery/REPORT.md, s1-stock.log, s2-servo.log and s2-build.log. Under 0.13712 N outward load, the lower joint starts at -1.12935e-14 m; with 1 N it starts at -8.23621e-14 m. Upper q printed at insufficient precision. Actual prior live right q was 0.0250000000000127 m (005 jaw_trace). These are diagnostic loads, not contact-force measurements.

In exact DART v6.13.2 JointConstraint.cpp, DART_ERROR_ALLOWANCE=0.0. If B1<0 or B2>0 the position-correction path continues before velocity and servo checks. Patch 0001 only changes the later velocity checks. Numerically outside a stop, it can therefore never reach the recovery branch. This is a precise source-supported explanation to test, not yet a verified complete cause.

Patch 0002 adds a directional, 1e-10 joint-unit roundoff guard on top of 0001. Only a servo requesting inward motion at the corresponding stop, with a feasible intersection of position/velocity limits, can bypass that early position-correction branch. Final velocity/position clipping and effort bounds stay active. Material position violations, outward commands, non-servo modes and global error allowance are unchanged. No URDF, physics parameters, controller tolerance, SDK, AMP policy, ACM or production deployment changes.

## R0 — Cheap diagnostic FIRST; no library rebuild

Record exact commit, actual stock libdart hash and DART_DIR. Rebuild only the updated standalone C++ fixtures (seconds, no Gazebo) against the loaded stock library, in disposable scratch. Save compiler output and ldd. If the previous disposable v1 candidate still exists, verify its source diff, version, library hash, actual loader path and rebuild only fixtures against it; do not silently reuse stale binaries.

For each available stock/v1 executable run the same runner twice:
- python3 tests/manipulation/dart/run_servo_recovery.py EXECUTABLE
- python3 tests/manipulation/dart/run_servo_recovery.py EXECUTABLE --diagnostic-roundoff

Save full stdout/stderr and exit codes. Use separate clean processes. Verify actual loaded library with LD_DEBUG=libs (fixture only) or equivalent; no LD_PRELOAD or production modifications. The optional flag only sets JointConstraint::setErrorAllowance(1e-10) INSIDE the standalone process. Never set global allowance in Gazebo. Default run must retain zero allowance.

There are now 12 original inward cases plus 6 outward-limit safety cases. Check 17-digit initial position, initial_minus_stop_m, allowance, measured motion, max speed and each verdict. Compare original inward rows to 006, not merely aggregate ctest. Label diagnostic results separately; a diagnostic PASS is NOT candidate acceptance.

If available v1 + diagnostic still fails loaded inward cases, STOP and return traces. Do not spend another long build on the same hypothesis. If v1 is unavailable, state that and use the exact source explanation plus stock comparison as basis for one v2 build; do not rebuild v1 from scratch just for this diagnostic. If stock + diagnostic passes, record that too; it supports the early position-check mechanism.

## R1 — Build and verify v2 only after R0

In a disposable copy of the exact simulation image, never on host or active simulator, use:
```bash
bash tests/manipulation/dart/build_recovery_candidate.sh /tmp/new-dart-v2 v2
```
The script verifies upstream commit/blob and applies 0001 then 0002. Preserve exact diff, source hash, build flags, compiler/dependencies and logs. If a verified old v1 scratch build still exists, an incremental rebuild in that disposable environment is acceptable after applying 0002 --check and recording the exact diff, with a separate candidate install path. Never overwrite stock. Use limited parallelism.

Build the current fixtures in a fresh directory against v2's DARTConfig.cmake. Verify actual library loader paths and hashes. Run standard runner with NO diagnostic flag; error_allowance must equal zero. Require 12/12 inward and 6/6 outward cases, with original position/speed bounds. Run pgc_follower separately. If fails, preserve precise rows and stop; do not change the patch or thresholds. If diagnostic flag was needed to pass, R1 FAIL.

## R2 — Full simulation only after R1 PASS

Follow safe isolated candidate deployment in 006 S3. One intended Gazebo, no hardware, no overwriting active stock system libraries. Prove actual loaded v2 libdart in /proc/PID/maps (not only ldd), matching tested hash. Confirm compatible dependent libraries and all existing robot/controller parameters unchanged. If candidate cannot load coherently, restore stock and report.

Repeat 005 B, saving both jaw controller goals, reference/output/feedback and measured JointState including exact precision. Then 10 empty cycles, 5 SDK cycles, Stop and negative Octomap test. Both joints must physically move and settle within 1 mm; no acceptance of false state. If passed, continue 004/005 C and 003 remaining acceptance gates (centered grasp, lift/carry, release, composite A-G, seeds 1/4/5, preflight). Verify preflight uses this same candidate library and deployment. Do not launch paid LLM calls. Stop dependent tests at first failure.

## Handoff

Commit evidence ONLY to this branch under artifacts/dart-roundoff-validation/: REPORT.md, result.json, tested SHA, actual stock/v1/v2 identities, default/diagnostic rows and exit codes, build/loader logs, actual Gazebo traces if reached. R0–R2 PASS/FAIL/NOT TESTED with first blocker. No merge to main, no hidden production changes, no weakened tolerances. Preserve 006 failures. If v2 does not fix the fixture, return evidence; reviewer will evaluate a force-controlled actuator alternative rather than repeatedly guessing at DART internals.
