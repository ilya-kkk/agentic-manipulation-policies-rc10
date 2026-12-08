# 009 — Validate contact-target geometry and actual loaded grasp

Status: TEST ONLY. Simulation branch review/pgc-measured-motion-6bb2807.
Evidence parent a22f69901fff2b187b8a52ce91dbbd2b155b6229.
No real hardware, paid LLM calls, production edits by tester or merge.

## Evidence and patch

008: stock DART effort fixture 6/6, SDK live PASS, ten empty cycles PASS.
First seed-1 transfer reached cube; q_left=0.01914038843 and
q_right=0.01915960973 m, gap=0.039999998 m, asymmetry 0.0192 mm.
Controller status 6 / code -5. Independent cube displacement 0.704 mm
and no lift. This is a symmetric obstruction consistent with the cube,
NOT a confirmed hold. The raw plan target was 0, not the existing
bounded contact target; goal tolerance 1 mm. In server.gripper this
means _grasp_target selected no object. The archive has no fresh
post-descend target geometry/rejection reasons, so exact selection
failure remains unknown.

The previous selector used the 2–98 percentile visible-point extent
while MoveIt registered the full observed AABB. With partial views these
can give different center/width, particularly against the 8.8 mm pad
half-width and narrow pad Z window. New contact_geometry derives center
and size from the same fresh AABB used for the world box, preserving
old point-percentile measurements for post-close/lift verification.
Both hypothetical and actual selection use it. It keeps existing
pad center, aperture and unique target requirements, 3 mm overtravel,
4.5 mm contact tolerance, 1 mm positional tolerance and scoped ACM.
A geometrically eligible but unregistered object is now an explicit
refusal, never a permitted contact or empty-close fallback. No new
geometry is invented; _sync_collision size filter is unchanged.
Every live selection writes /tmp/rc10-grasp-targets.jsonl with TCP,
fingers, observation revision, world IDs, fresh AABBs, point counts,
old visible extents, local center, width, faces and rejection reasons.
Preview has target_selection diagnostics. This is a candidate correction
of inconsistent geometry, not proof of the particular missing target.

## P0 — Prepare and validate offline

Fetch latest branch, preserve local work, record SHA and stock DART
identity. Rebuild/redeploy bridge and agent using correct source; verify
sim PGC effort-only controller P=2000 D=2, fixed 20 N cap, unchanged
position/contact tolerances. No DART rebuild or controller gain tuning.
Run test_composite.py, test_gripper.py, test_pgc_geometry.py,
test_gripper_motion.py, test_pgc_model.py and existing collision/motion
tests; capture actual output and exit. New archive fixture replays the
earlier observed AABB at the recorded descend TCP; it is not the missing
live post-descend observation.

## P1 — Reproduce seed 1 with fresh diagnostics

Use existing sensor-only bin_transfer program and nominal scene reset.
Safe ready/open, one simulator, no active previous operation. Record
full /tmp/rc10-grasp-targets.jsonl, /tmp/rc10-gripper-plans.jsonl,
controller-goals.jsonl and synchronized joint/controller telemetry,
including output.effort and measured gap, from before approach until
close/lift result. Preserve sensor observations near descend and close:
object IDs, AABB, point percentile bounds, actual point arrays and
camera frames where feasible through existing diagnostic interfaces.
Independent evaluator truth is for evaluation only.

At actual close inspect selection before declaring success:
- same semantic object selected, matching registered world box,
  only pad/target contact permission;
- target follows measured faces minus 3 mm, not zero for 40 mm
  centered object (expected ~16 mm, not a hardcoded test requirement);
- transmitted goal tolerance 4.5 mm for the contact close only;
- position/velocity and effort bounds still active; action succeeds
  or exact failure recorded, no blanket acceptance of code -5;
- post-close fresh measurements must show GRASP_CANDIDATE for the
  selected object, not HOLDING_CONFIRMED or synthetic attachment.
  Then actual user/test-authored short lift may verify co-motion.
If no target, report each reason and whether object vanished, is
unregistered (including AABB size cutoff), is outside pad center/window,
or violates aperture. If target selected but candidate fails, capture
fresh post-close and pre-close extents and actual grasp state.
If close or lift fails stop dependent tests, preserve exact evidence,
do not tweak thresholds, gains, perception, test pose or collision rules.

## P2 — Complete outstanding acceptance only when P1 passes

Perform 5 SDK cycles, explicit Stop during jaw motion, near-obstacle
Octomap negative check, 3 centered grasps and offset/miss negatives,
actual lift/carry/release, A/B/C and remaining D/E/F/G as in 003/008.
Independent evaluator must verify transport and released cube; preserve
all failures. Run fresh technical preflight and confirm actual runtime
identity and UI admission without paid LLM. No untested step is PASS.

Commit evidence only to same branch under artifacts/pgc-contact-selection-validation/.
REPORT.md, result.json, tested SHA, deployment identity, P0–P2 results,
new decision log, full telemetry, sensor observations, exact blockers,
independent evaluation. No hidden production changes. No merge.
