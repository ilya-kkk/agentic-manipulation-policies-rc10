# Verification

Baseline commit `fd165059c2eecb8600b185b399212d2f3af3e4cc`. Apple AMP `d887c5f2accb258a633cd6d3db308adc677a7a27`. Measurements are from Gazebo on 2026-12-07. A paid model was not run again.

## Gate 2 — episode stop

`EpisodeManager` in `src/amp_ros_bridge/amp_ros_bridge/episode.py` is the lifecycle. `POST /api/stop` stops the current operation and leaves the episode running. `POST /_episode/cancel` is the dashboard stop: it is not on the agent token allowlist. A stop is `motion_stopped` only after five arm samples stay within 0.004 rad. Otherwise the episode becomes `STOP_UNCONFIRMED` and a new episode is refused.

Requests smaller than 2 mm or 0.02 rad, and larger than numerical noise, are refused with `below_resolution`. They are not turned into a successful hold.

Live results are in `artifacts/gate-02/result.json`. STOP-001 moved 15.3 mm of an 84 mm remainder and the controller returned status 5. STOP-002 stopped after the first arm phase: one arm goal, no gripper goal. A gripper preview made at A was refused after the arm had moved. These tests ran on the already running simulator, not a separate Compose project.

## Contract suite

Command, inside the AMP image, against an isolated simulator:

```bash
PYTHONPATH=/opt/ml-amp/src/amp/harnesses/_sdk_amp1_basic \
AMP_CONTRACT_ROOT=http://rc10-contract-sim:8710 \
python tests/amp_contract/live.py
```

`AMP_CONTROL_KEY` is the bridge control credential. The test opens one episode and then uses only that episode token.

| Check | Result | Evidence |
|---|---|---|
| Original SDK import and 10 live calls | PASS | `Ran 10 tests in 12.699s`, `OK` |
| FK versus MoveIt on 20 configurations | PASS | worst TCP position error below 0.001 mm |
| `fk`, `robot` spheres, finger and joint dependence | PASS | `test_fk_and_geometry` |
| `check()` with no arguments, `check(q)`, `check_batch` | PASS | `test_state_validity` |
| `check(held=False)` refused | PASS | HarnessError, message contains `unsupported` |
| `ik` of the current TCP and an unreachable pose | PASS | reachable solution under 5 mm and 3 deg; far pose not reachable |
| `define_object` / `object_points` / `forget_object` | PASS | `test_semantic_edit` |
| RGB, depth, `camera`, cloud `crop=False` and `max_depth` | PASS | `test_cameras` |
| `budget()` at the start of an episode | PASS | `motion_s_left` above 60 s, `steps_left == max_steps` |
| Multi-waypoint Cartesian preview does not move the arm | PASS | joint change under 0.001 rad during preview |
| Preview returns the sampled trajectory | PASS | `n_steps >= 3`, `q` is 6-vectors, TCP rises by more than 5 mm, `pos_err_mm` under 5 |
| Too-fast preview is rejected | PASS | `ok` is false |
| `execute(preview)` runs the checked plan | PASS | response `reused` is true |
| Episode token cannot read dashboard telemetry | PASS | HTTP 403 |
| Anonymous observation is refused | PASS | HTTP 403 |
| Dashboard credential does not receive Gazebo world poses | PASS | telemetry JSON has no `world` |
| `finish()` then `observe()` and `home()` | PASS | SDK `EpisodeOver` |

Host-only checks, no ROS:

```bash
PYTHONPATH=src/amp_ros_bridge python3 -m unittest tests.amp_contract.test_schedule
```

PASS, 4 tests: gripper change times, request fingerprint, and a 30-degree rectangle OBB.

## Lab

After the bridge, dashboard, and agent were restarted on the existing simulator:

| Check | Result |
|---|---|
| `GET /health` on port 8710 | PASS |
| Dashboard `GET /api/health` | PASS, bridge and agent both ok |
| Three cameras fresh | PASS, wrist, j1_mount, and scene each reporting frames |
| Browser page at `http://127.0.0.1:8080/` | PASS, online, three camera views, 3D scene, Run and Stop |
| History list | PASS, older runs show `not_evaluated` rather than a success mark |

## Not tested

Physical robot, a repeat of the Gemini cube trial, evaluation suites, browser automation of Run, obstacle avoidance, grasp lift with ground truth, dynamic-camera lag, and sandbox privilege reduction. Those are listed in `KNOWN_LIMITATIONS.md`.
