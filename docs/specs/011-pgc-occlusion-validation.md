# 011 — Validate collision geometry retention at partial occlusion

Status: TEST ONLY. Branch review/pgc-measured-motion-6bb2807.
Evidence parent 4a30cfa19187be0caa466c75bbd67ef34e694ba2.
Simulation only. No real hardware, paid LLM calls, production edits or merge.

## Evidence

Fresh preflight on c71d5c68: SDK, isolation, OpenRouter, transport,
collision and scene reset PASS; bin_transfer FAIL. This satisfies the
existing three admission checks on that exact runtime, not physical
manipulation acceptance. Do not bypass identity or change the gate.

Controlled seed 1 completed open/home before scene reset, approach,
yaw align and descent; independent evaluator recorded 0 object
displacement. At revision 21 the same red obj3 was observed as
33.495 x 28.230 x 39.999 mm with 318 points. It was geometrically
eligible for contact but absent from world_ids. The 30 mm minimum
dimension filter in _sync_collision deleted its previously registered
world box. See artifacts/amp-fidelity/transfers/
bin-transfer-seed-1-20261208-223722/rc10-grasp-targets.jsonl.
A separate fragment obj8 (5.571 mm in Y) was outside the pad center.
No physical close dispatched.

The patch retains the previous registered same-ID AABB only when a
fresh partial observation is spatially contained within it (+1 mm
numerical allowance). Use the conservative union, never reduce the
box to the fragment. Cache is updated from successive observations,
cleared at episode begin and invalidated on attachment/release.
No new cross-ID association or unseen object reconstruction. Normal
filtering for other observations, collision checker, ACM scope, contact
tolerances, effort controller and Apple perception stay unchanged.
Both preview/live selection use registered bounds. Raw RGB-D points
and fresh AABB remain unchanged and used for lift/co-motion checks.
Retained geometry is a hypothesis conditioned on the fresh subset,
not a measured complete shape or proof of holding. Inconsistent or
unseen fragments are not promoted; general dynamic-scene tracking
and truly thin-object support are outside this patch.

The runner also parses exactly one expected JSON measurement record
instead of assuming the last line is JSON. It still requires a successful
command and all semantic/reset checks; teardown messages stay in logs.
The ROS destruction warning itself is not fixed.

## A — Offline and controlled setup

Run syntax/import checks and all existing relevant regression suites:
test_composite.py, test_gripper.py, test_pgc_geometry.py,
test_gripper_motion.py, test_pgc_model.py, test_collision.py,
and tests/amp_contract/test_fixture_json.py. The new archive test
uses two actual sensor AABBs (earlier and later), not a claim that the
immediately previous live frame is identical. Verify that exact previous
live registered geometry supports retention, otherwise report refusal.
Verify runtime identity, stock DART, same effort controller and unchanged
physical limits. Recreate bridge/agent as appropriate, not a second sim.
Ensure no active job; safe preparation before resetting objects.

## B — Reproduce actual contact

Run controlled physical_trials.py --seed 1 per 010. Collect new decision
log with bounds_provenance, fresh_aabb, visible_extent, registered world
box, actual camera points and revisions before/after descend and close.
For a retained partial box prove the same ID, immediate previous
registered box, fresh subset, no evidence of displacement, matching
MoveIt world geometry. Do not inject a known cube size, merge obj8
by color, or grant contact to unregistered or ambiguous objects.
The actual close target must be derived from registered geometry and
actual jaw positions. Require only scoped pads/target permission, a
checked path, actual controller result and fresh grasp candidate.
No confirmation of hold before measured short lift. If actual fresh
observations disagree, collision or candidate verification fails, stop
and capture exact evidence. Preserve both raw perception and retained
geometry; verify no change to raw lift/co-motion data.

Negative fixtures: partial object with no prior must not obtain
contact permissions; inconsistent displaced fragment must not reuse
prior geometry; episode reset/attachment/release cannot carry old cache
into new contact; neighboring object and housing/table collisions remain
blocked. If any safety issue appears, stop and report.

## C — Remaining acceptance and Run

Only after B passes proceed with 003/008/009/010 remaining physical,
composite, negative and Stop tests. Run fresh technical preflight for
the actual updated runtime (the previous PASS is not valid for modified
bridge source). Record all results; no paid LLM request. Restore safe
ready/open and confirm UI admission. Even if transfer fails, report
admission checks separately; do not mark physical transfer PASS.

Commit evidence only under artifacts/pgc-occlusion-validation/:
REPORT.md, result.json, tested SHA, runtime identity, A/B/C results,
full SDK and contact decision logs, world snapshots, raw observation
evidence, telemetry and first unresolved failure. No merge to main.
