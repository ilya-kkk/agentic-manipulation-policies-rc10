# Next Hypotheses & Remaining Issues

## High-Priority Next Fixes (Ready to Implement)
1. **`_after_arm_phase` ordering bug (discovered in Exp 013, held-out seed 2):**
   - In `src/amp_ros_bridge/amp_ros_bridge/server.py` (`_after_arm_phase`), `self._record_grasp_samples()` is called *before* `manager.observe_lift()`. When a freshly lifted cube (`+50.2 mm`, zero slip!) is partially occluded by the jaws, `_record_grasp_samples()` can flip `GRASP_CANDIDATE -> JAMMED` before `observe_lift()` runs, preventing `HOLDING_CONFIRMED`.
   - **Fix:** When `was_candidate and requested_z >= LIFT_CLEAR_M`, evaluate `observe_lift()` using the fresh post-lift point cloud *before* letting `_record_grasp_samples()` demote `GRASP_CANDIDATE` to `JAMMED` (still checking `lost = session.grip_lost_step(measurements)` first so a genuinely dropped cube is immediately caught).
2. **OpenRouter stream read timeout (`agent/rc10_amp/openrouter.py`):**
   - In Exp 001 (Turn 3: 138.6 s), Exp 002 (Turn 17: 143.6 s), Exp 008 (Turn 6: 143.5 s), and Exp 012 (final `submit_report`: 137 s stall that stole the official `PASS` verdict after 233 s physical completion!), stalled OpenRouter requests waited ~135–145 s before timing out and retrying.
   - **Fix:** Set a bounded first-token / chunk read timeout (e.g. 60 s) with immediate retry so a single network hiccup never burns 140 s of wall budget.
3. **Deterministic `bin_transfer_program.py` MoveJ carry:**
   - Now that `ep.move_joints("arm", q, duration)` is natively supported, updating `tests/amp_contract/bin_transfer_program.py` to allow MoveJ or yaw re-alignment during carry (instead of fixed `yaw=0` straight-line Cartesian across `y = -0.23 -> +0.28`) will turn `preflight.py` from `6/7 PASS` to `7/7 PASS`.
4. **Opt-in Transferable Experience Memory & Multi-Task Benchmark:**
   - Once items 1–2 are fixed, evaluate an opt-in, bounded (`<= 1 KB`) transferable experience memory (separate from pure AMP baseline) across seeds 1–5 and new multi-object / obstacle tasks.
5. **Sim-to-Real RC10 Adapter:**
   - `ep.move_joints("arm", q, duration)` now maps 1-to-1 to RoboPro Python API 1.4.2 `motion.advanced.add_movej_waypoint()`, and Cartesian `ep.preview()` / `ep.move_to()` maps to `motion.advanced.add_movel_waypoint()`. Next step for real hardware is implementing the `RealGripperBackend` and `RoboProMotionAdapter` behind the hardware-independent execution boundary.
