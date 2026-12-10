# 012 — Validate a pad-only test pinch above the carriage interference

Status: TEST ONLY; review/pgc-measured-motion-6bb2807.
Evidence parent 056eef151fec51d9e31e77cce29bec25fda0e541.
Gazebo simulation only. No hardware, paid LLM requests, production changes or merge.

## Evidence and decision

011: 87 unit tests passed, offline bounds negatives 6/6, live collision
queries block table/housing/neighbor. Full composite D-table scenario
did NOT pass (earlier retiming failure). Both seed-1 runs passed descent
and contact selection, but MoveIt failed planning the close before dispatch.
The live snapshot at tcp z=324.695 mm shows carriage begins at world
z=337.415 mm, observed cube top 339.721 mm; overlap 2.306 mm.
Scoped pad ACM is correct. At q=16 mm and 14.37 mm the snapshot reports
both carriage links in collision with col:obj3. Do NOT allow carriage
contacts, reduce collision bodies, alter target overtravel or loosen limits.
See artifacts/pgc-occlusion-validation/REPORT.md and b/carriage-collision-analysis.json.

The test program used the object point center or low bound +16 mm for
grasp height, not the actual non-contact carriage face. This is a
test-authored pose issue, not a reason to modify AMP or auto-correct
the agent's instructions. Reviewer changes ONLY bin_transfer_program.py
and adds a numerical regression. For top-down orientation the carriage
starts 12.72 mm above TCP; pad lower face is 10.005 mm below TCP.
Use the FULL observed AABB (not point percentiles) to choose height:
max(observed center z, observed top -12.72 mm +1 mm clearance,
table z +10.005 mm +1 mm clearance). Require observed center within
pad window with 0.5 mm margin; refuse if infeasible. XY remains the
previous sensor-derived robust center. Recompute at hover. The new
private preview includes descent and close before separately dispatching
the original SDK descent and gripper. This is a test-authored program,
not a new production skill. No hidden truth or physical attachment.

Archived example: observed top 340.818 mm -> TCP 329.098 mm, about
4.4 mm higher than the last failed grasp. This is not a fixed world
coordinate or proof of a physical hold. Later fresh geometry can differ.
There is a further possible contact error: prior selected target 14.37 mm
versus observed 19.15 mm actual stop in 008 would exceed 4.5 mm contact
tolerance. Do not tune it blindly; obtain actual target/feedback.

## A — Offline
Fetch branch, record SHA, ensure actual stock DART effort controller and
runtime unchanged. Run python3 tests/amp_contract/test_contact_height.py,
syntax checks and relevant existing regression suites. Preserve exit
codes. Check geometric constants against deployed URDF and actual top_down
quaternion. If source/fixture fails, report it, no production edit.
No rebuild of DART. Do not run during a user task.

## B — Controlled seed 1
Use 010 controlled runner with fresh safe open/home BEFORE reset.
Record exact runtime identity, all SDK logs, full truth trace, grasp
target decision log, raw plans and outgoing action goals, actual jaw
feedback and effort. Preserve observed full and percentile AABBs and
TCP pose before and after descent. Verify the new pinch_height event and
contact_probe. If preview fails, save phase, target-selection details and
specific contact; no dispatch, no bypass. If actual fresh geometry differs
and causes close refusal, save live scene/ACM and compare with probe.
If close succeeds, require candidate then measured lift, hold and
carry/release through existing SDK. Record actual co-motion and independent
object trajectory. Stop at first unresolved failure. No manual pose tuning,
no changing thresholds, no invented success.

## C — Preserve working Run
Run fresh technical preflight for actually deployed runtime, record all
seven results and admission separately. Restore safe ready/open and leave
dashboard running, verify require_preflight without a paid request.
If B succeeds, document remaining composite pose authoring work separately:
the existing composite_program.py still uses the old height and the
D-table approach retiming issue is unresolved. Do not count unexecuted
tests as PASS. Complete remaining prior acceptance only when prerequisites
are met. No production changes or merge.

Commit evidence ONLY under artifacts/pgc-pad-height-validation/ on this
branch: REPORT.md, result.json, tested SHA, A/B/C verdicts, exact logs,
world snapshots, object trace and first blocker. No changing code or test
parameters to force PASS.
