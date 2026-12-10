# 011 — PGC occlusion collision-geometry retention validation

- **Tested commit:** `a0ab09c70ebdcda7ca190406bb49a55b6bd6c71c`
- **Branch:** `review/pgc-measured-motion-6bb2807`
- **Scope:** TEST ONLY (simulation only, no production code edits, no paid LLM calls, no merge to `main`)

## Summary verdicts

| Gate | Verdict | Notes |
| --- | --- | --- |
| **A — Offline checks & controlled setup** | **PASS** | `py_compile`, imports, and 8/8 unit suites exited `0`; single `rc10` sim, stock DART verified, effort-only `gripper_controller` verified, capture-time TF healthy. |
| **B — Reproduce actual contact (seed 1)** | **FAIL** | Approach, align, descend (`0.0 mm` cube displacement), and `_grasp_target` contact selection (`col:obj3`, `target_m=0.014370 m`, `mode=contact_close`) succeeded; `ep.gripper(True)` failed in MoveIt planning with `MoveIt error 99999: [400 api/gripper]` due to `col:obj3` vs `left_finger`/`right_finger` carriage link collision (outside `PAD_LINKS` ACM). Lift/carry/release did not execute. |
| **B — Negative fixtures** | **PASS** | 6/6 offline `Bridge` bounds-cache negative fixtures passed; live MoveIt collision blocking for `table`, `tool0` housing vs `col:obj3`, and neighbor `col:obj5` verified. |
| **C — Dependent acceptance (003/008/009/010)** | **NOT TESTED** | Blocked by Section B contact-close planning failure (`MoveIt error 99999`). |
| **C — Fresh technical preflight (`a0ab09c`)** | **6/7 PASS, `bin_transfer` FAIL** | `openrouter_protocol`, `sandbox_sdk`, `sandbox_isolation`, `sensor_transport`, `collision_live`, `scene_reset`: **PASS**; `bin_transfer`: **FAIL** (`MoveIt error 99999: [400 api/gripper]`). |
| **C — UI admission & safe ready/open** | **PASS (admission only)** | `require_preflight` `admission_ok: true` for `sandbox_sdk`, `sandbox_isolation`, `openrouter_protocol` on `a0ab09c`; robot restored to `ready_open: true`; dashboard running at `http://127.0.0.1:8080`. Physical transfer remains **FAIL**. |

## Runtime identity

- `commit_sha` / `mounted_git_sha_at_deployment` / all 4 `baked_sha`: `a0ab09c70ebdcda7ca190406bb49a55b6bd6c71c`
- `source_sha256` = `mounted_sha256` = `77bd58f0f8212f7673b17d44d68bfa848d344167312d52b51fac13fd268152a5`
- `apple_sha` = `bridge_apple_sha` = `d887c5f2accb258a633cd6d3db308adc677a7a27`
- `sdk_sha256` = `5376e509a9b25e8d5f5762c9f36ae2afc0638723f30526633bc46e2628d42963`
- Stock DART in `/proc/348/maps`: `/opt/ros/jazzy/opt/gz_dartsim_vendor/lib/libdart.so.6.13.2`, sha256 `cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426` (`a/stock-dart.txt`)
- Active controllers (`a/controllers.txt`):
  - `gripper_controller` (`active`, 100 Hz): claims `pgc_finger/effort`, `pgc_finger_mimic/effort`; `p=2000.0`, `d=2.0`, `i=0.0`, `u_clamp_min=-20.0`, `u_clamp_max=20.0`, default goal tolerance `0.001 m`, `stopped_velocity_tolerance=0.01`.
  - `arm_controller` (`active`, 100 Hz): claims `joint_1..6/position`.
- Full identity manifests: `a/runtime-identity.json`, `a/deployment-identity.json`, `c/preflight.json`.

## Section A — Offline and controlled setup

- `py_compile`, module imports, and all 8 regression suites exited `0` (`a/exits.txt`):
  - `test_composite` (10/10), `test_gripper` (31/31), `test_pgc_geometry` (2/2), `test_gripper_motion` (9/9), `test_pgc_model` (6/6), `test_collision` (13/13), `test_fixture_json` (2/2), `test_planning_scene` (14/14).
- Single simulator container `rc10_amp-rc10-1` (`RC10_MODE=sim`, `RC10_GUI=false`) with `amp-bridge`, `amp-agent`, `amp-dashboard`; bridge capture-time TF health returned `{"ok": true, "missing_tf": {}}` (`a/bridge-health.json`).

## Section B — Controlled seed 1 & first unresolved failure

### 1. Preparation, descent, and contact selection

- Controlled run: `b/runs/bin-transfer-seed-1-20261210-212635/`.
- Preparation (`reset-robot.log`, `robot-before-scene-reset.log`, `reset-scene.log`, `robot-before-trial.log`) succeeded with `fixture_json.read_record` cleanly ignoring ROS teardown noise: `reset_confirmed: true`, `ready_open: true`, `cube_red` at `[0.59, -0.23, 0.319999]`.
- Scored program executed `approach` (`yaw=-45`), `align` (`-30 -> -15 -> 0`), and `descend` to `tcp = [0.589225, -0.229736, 0.324707]`. Independent evaluator (`truth.jsonl`, 702 samples) recorded `object_displacement_m = 0.0` (`max_obj_disp_mm = 0.0000`).
- Contact decision log (`b/rc10-grasp-targets.jsonl`, revision 9):
  - `world_ids`: `["col:obj3", "col:obj4", "col:obj5"]` (matching MoveIt `/get_planning_scene` snapshot `b/world-snapshot-post-descend.json`).
  - `col:obj3`: `registered: true`, `reason: "candidate"`, `bounds_provenance: "observed"`, `point_count: 317`, `fresh_aabb: [[0.571005, -0.240324, 0.299722], [0.606987, -0.210200, 0.339721]]`, `size: [35.982, 30.123, 39.999] mm`, `visible_extent` preserved separately (`[26.364, 15.670, 34.361] mm`).
  - Fragment `obj7` (`[42.646, 4.807, 39.971] mm`, `40796` points) remained `unregistered_observation` and `outside_pad_geometry` — not promoted or merged by color.
  - Selected `"col:obj3"`, `mode: "contact_close"`, `target_m: 0.014370 m` (`left_face_m = 0.018220 m` minus `GAP_CLOSED/2 = 0.00085 m` minus `3.0 mm` overtravel).
- **Note on `retained_partial` live occurrence:** In both live seed-1 runs (`b/rc10-grasp-targets.jsonl` with `min_extent = 30.123 mm` and `c/preflight-rc10-grasp-targets.jsonl` with `44.567 x 49.183 x 40.002 mm`, `30691` points), `obj3`'s fresh AABB stayed `>= 30 mm`, so `bounds_provenance` was `"observed"` rather than `"retained_partial"`. Cross-checking our rev-9 `fresh_aabb` against the archived 010 rev-6 prior AABB shows `now[0][2] - old[0][2] = -0.774 mm`, which stays within `SUBSET_TOLERANCE_M = 1.0 mm` (margin `0.226 mm`).

### 2. First unresolved failure: `MoveIt error 99999: [400 api/gripper]`

- Immediately after `_grasp_target` selected `col:obj3` and `_finger_permissions("obj3")` enabled pad ACM entries, `ep.gripper(True)` returned `HarnessError: MoveIt error 99999: [400 api/gripper]` (`b/runs/bin-transfer-seed-1-20261210-212635/sdk.log`).
- No gripper plan or controller goal was dispatched (`b/gripper-plans-absent.txt`; `finger_gap_m` remained `51.663 mm`; `object_displacement_m = 0.0`).
- **Root cause proven by `move_group` log (`b/rc10.log`) and independent `/rc10/check_snapshot` (`b/carriage-collision-analysis.json`):**
  - `move_group` reported:
    `Found a contact between 'col:obj3' (type 'Object') and 'left_finger' (type 'Robot link'), which constitutes a collision.`
    followed by `gripper/gripper[RRTConnect]: Unable to sample any valid states for goal tree` and `Planner 'OMPL' failed with error code FAILURE`.
  - From live `robot_description`: `tool_center` (`tool0 -> tcp`) is at `z = 0.1235 m`, and `pgc_finger` (`tool0 -> left_finger`) is at `z = 0.093 m`. The carriage links `left_finger` / `right_finger` have collision boxes (`origin xyz="-0.00510 -0.00730 0.00089"`, `size="0.01150 0.02940 0.03378"`) whose lower face sits at `z_tool = 0.11078 m` (`+12.72 mm` above TCP) with the **exact same inward X plane** (`0.00085 m + q`) as `left_finger_pad` / `right_finger_pad`.
  - At the descend pose `tcp.z = 0.324695 m`, the carriage links start at world `z = 0.337415 m`, overlapping the top **`2.306 mm`** of `col:obj3` (`hi_z = 0.339721 m`; true cube top `0.340 m`).
  - `_finger_permissions` restricts ACM contact permission exclusively to `PAD_LINKS = ("left_finger_pad", "right_finger_pad")`. When MoveIt plans a contact close with `3.0 mm` overtravel (`q = 0.014370 m`, or `q = 0.018620 m` in the preflight run), the inner face of both `left_finger` and `right_finger` penetrates the upper `2.31 mm` of `col:obj3`, which is forbidden by the ACM.
  - Independent `/rc10/check_snapshot` at the exact descend pose with `left_finger_pad`/`right_finger_pad` ACM enabled for `col:obj3` (`b/carriage-collision-analysis.json`):
    - `q ∈ {0.025, 0.020, 0.0185, 0.0180, 0.0175} m`: `collision_free = [true]`
    - `q ∈ {0.0160, 0.01437} m`: `collision_free = [false]`, `contacts = [["col:obj3", "left_finger"], ["col:obj3", "right_finger"]]`.
- The exact same failure reproduced in the fresh technical preflight `bin_transfer` run (`c/preflight-transfer/`, `target_m = 0.018620 m`, `MoveIt error 99999: [400 api/gripper]`).

### 3. Negative fixtures

- **Offline `Bridge` bounds-cache checks (`b/negative-fixtures-offline.json`) — 6/6 PASS:**
  1. Partial object with no prior: excluded from `_seen_collision`/`_world_bounds`; `select_target` refuses with `missing_world_box`.
  2. Displaced partial fragment: does not reuse prior bounds; removed from `_seen_collision`/`_world_bounds`.
  3. Episode reset (`_end_grasp_episode("episode_begin")`): clears `_world_bounds`; subsequent partial observation cannot retain prior box.
  4. Attachment / release invalidation: pops `_world_bounds` entry; subsequent partial observation cannot retain old box.
  5. Cross-ID fragment (`obj8` alongside `obj3`): `obj3` retains `retained_partial`; `obj8` stays unregistered.
  6. Non-perception source: refused retention.
- **Live MoveIt collision blocking (`b/live-safety-negatives.log`) — PASS:**
  - `table_contact`: `collision_free: false` (`table <-> left_finger_pad`, `right_finger_pad`).
  - `housing_vs_red`: `collision_free: false` (`obj3 <-> tool0`).
  - `neighbor_blue_hit`: `collision_free: false` (`obj5 <-> left_finger_pad`, `left_finger`).
  - Note: `composite_trials.py --cases D --variant table` (`b/negatives/20261210-213201-qgjbk265/`) failed earlier in `approach_rows` before evaluating the table contact because `approach-check` required `min_duration = 40.045 s > 2 * 17 s` (retimer cap in `composite_program.py`).

## Section C — Remaining acceptance, technical preflight, and dashboard

- Dependent 003/008/009/010 physical, composite (`A/B/C/E/F/G`), 5 SDK cycles, jaw Stop, centered/offset/miss, and seeds 4/5 tests: **NOT TESTED** because Section B failed at contact-close planning.
- **Fresh technical preflight (`scripts/technical-preflight.sh`, `c/preflight.json`, `c/preflight-run.log`):**
  - `openrouter_protocol`: **PASS**
  - `sandbox_sdk`: **PASS**
  - `sandbox_isolation`: **PASS**
  - `sensor_transport`: **PASS**
  - `collision_live`: **PASS**
  - `scene_reset`: **PASS**
  - `bin_transfer`: **FAIL** (`robolab_harness.client.HarnessError: MoveIt error 99999: [400 api/gripper]`)
- **Safe ready/open & UI admission:**
  - Robot restored via checked open/home/hold (`c/safe-home.log`, `ready_open: true`).
  - `require_preflight(Path("/artifacts"), BRIDGE)` returned `admission_ok: true` for the three admission checks (`sandbox_sdk`, `sandbox_isolation`, `openrouter_protocol`) on `a0ab09c` (`c/ui-admission.json`). Physical manipulation acceptance remains **FAIL**.
  - Dashboard left running and verified healthy at `http://127.0.0.1:8080` (`c/dashboard-health.json`, `c/dashboard-run-options.json`, `c/dashboard-active-task.json`, `c/docker-ps-final.txt`), with no active task and no paid LLM requests made.
