# 012 — PGC pad-only test pinch height validation

- **Tested commit:** `5fd07b5523c37c136eb35f4529f94c6b05a44008`
- **Branch:** `review/pgc-measured-motion-6bb2807`
- **Scope:** TEST ONLY (Gazebo simulation only, zero production code edits, zero paid LLM calls, no merge to `main`)

## Summary verdicts

| Gate | Verdict | Notes |
| --- | --- | --- |
| **A — Offline regressions & URDF/quaternion check** | **PASS** | `py_compile` and 9/9 unit suites (90 tests, including `test_contact_height.py`) exited `0`; URDF constants (`0.01272`, `0.012425`, `0.010005 m`) and `top_down` quaternion (`tool +Z -> [0,0,-1]`) verified; stock DART and effort-only controller unchanged. |
| **B — Controlled seed 1: `pinch_height`, `contact_probe`, `descend`, `ep.gripper(True)`** | **PASS (close executed without `MoveIt error 99999`)** | Both controlled runs (`b/runs/bin-transfer-seed-1-20261210-215855` and clean-boot `b/physical-pinch-run/run`) passed `pinch_height`, `contact_probe`, `descend`, and `ep.gripper(True)` with scoped pad-only ACM (`left_finger_pad`, `right_finger_pad` vs `col:obj3`) and reached `GRASP_CANDIDATE`. In `b/physical-pinch-run`, the jaws achieved real symmetric two-sided physical contact on the 40 mm red cube (`finger_gap_m = 39.9997 mm`, steady holding effort `[-2.335, -2.115] N`, `object_displacement_m = 1.009 mm`). |
| **B — Controlled seed 1: `first_lift`, hold, carry & release** | **FAIL (`first_lift` preview refused; carry/release `NOT TESTED`)** | **First unresolved blocker:** `preview` for `first_lift` (`role: "verification_lift"`, `held: "col:obj3"`) failed at `t = 0.000 s` in both runs with `Collision on planned trajectory: table-col:obj3` (`moveit_depth_m = 0.255 mm` in `215855`, `0.453 mm` in `221002`), because the observed `col:obj3` AABB `lo_z` (`0.299745 m` / `0.299547 m`) dips sub-millimeter below MoveIt's nominal `table` top (`0.300000 m`). |
| **C — Fresh technical preflight (`5fd07b5`)** | **5/7 PASS (`collision_live` & `bin_transfer` FAIL in final run)** | Final `c/preflight.json`: `openrouter_protocol`, `sandbox_sdk`, `sandbox_isolation`, `sensor_transport`, `scene_reset`: **PASS**; `collision_live` & `bin_transfer`: **FAIL** due to residual `<octomap>` voxel on `link_2` after `sdk-live` (`<octomap>-link_2`, depth `0.016 mm`). In the earlier `5fd07b5` preflight run (`c/preflight-octomap-race.json`), `collision_live` was **PASS** and `bin_transfer` reached `GRASP_CANDIDATE` + `No checked first lift`. |
| **C — UI admission, safe ready/open & dashboard** | **PASS (admission only)** | `require_preflight` `admission_ok: true` for `sandbox_sdk`, `sandbox_isolation`, `openrouter_protocol` on `5fd07b5`; robot confirmed `ready_open: true`; simulation and dashboard left running at `http://127.0.0.1:8080`. Physical transfer remains **FAIL**. |
| **C — Dependent prior acceptance (composite A–G, seeds 4/5, etc.)** | **NOT TESTED** | Blocked by Section B `first_lift` failure. Note also `composite_program.py` still uses the old pinch height (`+16 mm`) and its D-table `approach_rows` retiming cap remains unresolved. |

## Section A — Offline and runtime verification

- `py_compile` and all 9 suites exited `0` (`a/exits.txt`):
  - `test_contact_height` (3/3), `test_fixture_json` (2/2), `test_composite` (10/10), `test_gripper` (31/31), `test_pgc_geometry` (2/2), `test_gripper_motion` (9/9), `test_pgc_model` (6/6), `test_collision` (13/13), `test_planning_scene` (14/14).
- Deployed URDF geometry check (`a/urdf-geometry-check.json`):
  - `tcp_z_in_tool0_m = 0.1235`, `pgc_finger_z_in_tool0_m = 0.093`, carriage span `[0.07700, 0.11078]`, pad span `[0.111075, 0.133505]`.
  - Exact match to `bin_transfer_program.py`: `carriage_face_above_tcp_m = 0.01272`, `pad_above_tcp_m = 0.012425`, `pad_below_tcp_m = 0.010005`.
- `top_down` quaternion check (`a/top-down-check.json`): maps `tool +Z` to `[0, 0, -1]` for all tested yaws (`0, 90, -90, 180, -45`).
- Stock DART unchanged: `libdart.so.6.13.2` sha256 `cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426` (`a/stock-dart.txt`).
- `gripper_controller` unchanged (`a/gripper-controller-params.txt`): effort-only, `p=2000.0`, `d=2.0`, `i=0.0`, `u_clamp=±20.0 N`, `goal=0.001 m`, `stopped_velocity_tolerance=0.01`.
- No active user task (`a/active-task.json`: `{"task": null}`).

## Section B — Controlled seed 1 & findings

### 1. Controlled run with full ROS telemetry (`b/runs/bin-transfer-seed-1-20261210-215855`)

- **Preparation:** checked open/home/hold + scene reset verified (`ready_open: true`, `reset_confirmed: true`).
- **`pinch_height` (initial & hover):** `tcp_z = 0.329099 m`, `carriage_clearance_m = +0.001000 m` above `observed_aabb hi_z = 0.340819 m`.
- **`contact_probe`:** `ok: true` (`plan_id: "d9397da05821"`), predicted `target: "col:obj3"`, `predicted_fingers_m: [0.017262, 0.017262]`, `target_finger_pairs: [["col:obj3", "left_finger_pad"], ["col:obj3", "right_finger_pad"]]`, `predicted_held_after: "col:obj3"`.
- **`descend` & `ep.gripper(True)`:**
  - `descend` completed to `tcp = [0.589274, -0.231482, 0.329142]`, `truth_max_obj_disp_mm = 0.0`.
  - `_grasp_target` (`b/rc10-grasp-targets.jsonl`, rev 33): selected `col:obj3`, `bounds_provenance: "observed"`, `point_count: 40733`, `mode: "contact_close"`, `target_m: 0.020797 m`.
  - Live `planning_scene.jsonl` confirmed scoped ACM contained **only** `[["col:obj3", "left_finger_pad"], ["col:obj3", "right_finger_pad"]]` and `attached_seen = []`.
  - `rc10-gripper-plans.jsonl`: 4-point trajectory (`0.2346 s`).
  - Full controller telemetry (`b/telemetry.jsonl`, summarized in `b/telemetry-summary.json`):
    - `peak_abs_fb_vel_m_s = [0.035700, 0.035700]` (at catalog limit `0.0357 m/s`).
    - `peak_abs_out_eff_n = [2.732, 2.411] N` (well within `±20 N` cap).
    - `steady_fb_pos_m = [0.020969, 0.020983] m`, `steady_gap_m = 43.652 mm`, `steady_out_eff_n = [-0.422, -0.265] N` (static friction only).
    - **Key physical observation:** In this run, post-descend `fresh_aabb` inflated to `46.243 × 50.968 × 41.023 mm` (`left_face_m = 24.647 mm`), yielding `target_m = 20.797 mm` -> `finger_gap_m = 43.652 mm` (`3.65 mm` wider than the physical `40 mm` cube, zero physical contact, `object_displacement_m = 0.001 mm`), yet `43.652 mm < 43.700 mm` (`HELD_BELOW`) still produced `GRASP_CANDIDATE`.

### 2. Second controlled run achieving real two-sided physical pinch (`b/physical-pinch-run/`)

- In the clean-boot run (`bin-transfer-seed-1-20261210-221002`), post-descend `col:obj3` (`42827` points) had `fresh_aabb` `42.981 × 46.015 × 41.253 mm` (`left_face_m = 21.889 mm`, `right_face_m = 21.091 mm`), giving `target_m = 0.018039 m` (`b/physical-pinch-run/rc10-grasp-targets.jsonl`, `rc10-gripper-plans.jsonl`).
- **Real symmetric two-sided physical contact succeeded:**
  - `fb_pos = [0.019132, 0.019167] m` (`finger_gap_m = 0.03999965 m = 39.9997 mm` — exact 40 mm cube width, asymmetry `0.035 mm`).
  - `err_pos = [-1.168, -1.058] mm` (within `4.5 mm` contact tolerance; effort controller succeeded cleanly without `code -5`).
  - Steady holding commanded effort (`b/physical-pinch-run/live-pinch-state.json`): **`out_eff = [-2.335, -2.115] N`** (`fb_vel ~ 2e-11 m/s`).
  - Independent cube displacement: `1.009 mm` (self-centering from `x=0.5900` to `0.5890`, aligning with `tcp.x=0.5890`); state `GRASP_CANDIDATE`.

### 3. First unresolved blocker: `first_lift` start-state `table-col:obj3` collision

- In **both** runs (`215855` and `221002`), `ep.preview` for `first_lift` (`+55 mm`, `role: "verification_lift"`, `held: "col:obj3"`) failed at **`waypoint 0, t = 0.000 s`**:
  - `215855`: `Collision on planned trajectory: table-col:obj3`, `moveit_depth_m = 0.00025507 m` (`0.255 mm`; `col:obj3 lo_z = 0.299745 m` vs MoveIt `table` top `0.300000 m`).
  - `221002`: `Collision on planned trajectory: table-col:obj3`, `moveit_depth_m = 0.00045307 m` (`0.453 mm`; `col:obj3 lo_z = 0.299547 m` vs MoveIt `table` top `0.300000 m`).
- Because `first_lift` was refused before dispatch, physical lift co-motion, `HOLDING_CONFIRMED`, carry, and release were never executed (`NOT TESTED`).

### 4. Additional recovery blocker observed after interrupted pinch

- After an episode terminates in `GRASP_CANDIDATE` with pads inside the observed `col:obj3` box, `_end_grasp_episode` clears pad ACM entries. Calling `ep.gripper(False)` in a subsequent episode (`c/post-pinch-reset-attempt.log`, `c/preflight-post-close-blocked/`) then fails with `MoveIt error 99999: [400 api/gripper]` because the start state has `left_finger_pad` intersecting `col:obj3` (`2.83 mm`) without ACM, requiring a clean simulation restart to recover to nominal open/home.

## Section C — Fresh technical preflight, UI admission, and live stack

- **Final fresh preflight (`c/preflight.json`, `c/preflight-run.log`, commit `5fd07b5`):**
  - `openrouter_protocol`: **PASS**
  - `sandbox_sdk`: **PASS**
  - `sandbox_isolation`: **PASS**
  - `sensor_transport`: **PASS**
  - `scene_reset`: **PASS**
  - `collision_live`: **FAIL** (`AssertionError: all candidate narrow-passage empty-gripper poses collided` due to residual `<octomap>` voxel near `link_2` after `sdk-live`; note `collision_live` was **PASS** in `c/preflight-octomap-race.json`).
  - `bin_transfer`: **FAIL** (`No checked approach to the perceived cube`, `<octomap>-link_2` depth `0.016 mm` after `sdk-live`; in clean-start `b/physical-pinch-run/run` it reached `GRASP_CANDIDATE` and stopped at `No checked first lift`).
- **UI admission & safe ready/open:**
  - `require_preflight(Path("/artifacts"), BRIDGE)` returned `admission_ok: true` for all three admission checks (`sandbox_sdk`, `sandbox_isolation`, `openrouter_protocol`) on `5fd07b5` (`c/ui-admission.json`). Physical transfer acceptance remains **FAIL**.
  - Robot restored and independently verified `ready_open: true` (`c/safe-home.log`).
  - Simulation (`rc10_amp-rc10-1`, `amp-bridge`, `amp-agent`) and dashboard (`amp-dashboard`, `http://127.0.0.1:8080`) left running and healthy (`c/dashboard-health.json`, `c/docker-ps-final.txt`), with no active task.
- **Remaining test authoring work (not edited here):**
  - `tests/amp_contract/composite_program.py` still uses the old pinch height (`+16 mm`) rather than `top_down_contact_height`, and its `approach_rows` retiming cap (`minimum <= 2*seconds`) still blocks `D:table`.
