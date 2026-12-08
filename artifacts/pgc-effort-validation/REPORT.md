# PGC effort-only validation

Tested commit `fab08af` on `review/pgc-measured-motion-6bb2807`. Production code and gains were not changed. DART was not rebuilt. Stock library sha256 `cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426`.

## T0

Unit regressions passed: model, geometry, gripper, gripper motion, composite. Installed JTC exposes `gains.*.u_clamp_max`.

The stock-DART effort fixture passed all six rows. Worst close under 1 N opposing load finished at 0.812 mm, under the 1 mm limit. Peak speed stayed at the catalog 0.0357 m/s. Peak commanded effort was 1.84 N. `pgc_follower` passed.

## T1

The simulator was recreated. Loaded gripper command interface is `effort`. PID is P=2000, D=2, clamp 20 N. Arm joints remain position-controlled.

SDK live exited 0, including empty close, hold, composed motion, home, and stop during motion. Across 4926 samples both jaws reached the closed stop within 1 mm (`pgc_finger` about 0, `pgc_finger_mimic` 0.443 mm) and both returned to 0.025 m. Peak speed 0.0357 m/s. Peak PID output 4.81 N. This is commanded effort, not a measured contact force.

Ten repeated empty cycles, five full SDK cycles, contact trials, and preflight were not run.

## T2

NOT TESTED.
