# PGC patch validation

Branch `review/pgc-measured-motion-6bb2807`, tested commit `018e15d`.
Not merged to main. Production code was not changed during this run.

## Runtime

Simulator recreated with `RC10_MODE=sim`. Loaded MoveIt parameters: octomap resolution 0.025 m, `camera_cloud.padding_offset` 0.0175 m. Loaded `gripper_controller` joints are `pgc_finger` and `pgc_finger_mimic`, goal tolerance 0.001 m on both.

At the zero pose the planning scene was valid, contacts empty, Octomap 198070 bytes, resolution 0.025 m. The original `<octomap>-link_3` veto was absent at that pose.

## Tests

| Gate | Result |
|---|---|
| `test_gripper_motion.py` | PASS, 7 tests |
| `test_gripper.py` | PASS, 31 tests |
| `test_composite.py` | PASS, 5 tests |
| motion suite, 5 SDK cycles, 10 jaw cycles | NOT TESTED |
| SDK live | FAIL on empty close |
| V3 grasp, V4 composite, V5 preflight | NOT TESTED, stopped after the jaw failure |

Home, preview selection and a short arm move passed before the gripper call. Log: `v1/sdk-live.log`.

## Blocker

`ep.gripper(True)` returned `Controller status 6, code -5` on `409 api/gripper`. That is a goal-tolerance violation under the new 1 mm limit.

After the failed close:

- `pgc_finger` = 0.000100 m (within 1 mm of closed)
- `pgc_finger_mimic` = 0.025000 m (still fully open)

Asymmetry is 24.9 mm. One jaw reached the closed stop and the other did not move. The stricter tolerance reported that instead of accepting it. No force coupling is present in this measurement. The next code change belongs to the reviewer; this run did not patch the controller or the URDF.
