# RC10 bridge

The robot has one arm and three RGB-D cameras named wrist, j1_mount, and scene. Poses use the MoveIt world frame, in metres, with gravity along -Z. base_link is rotated 180 degrees about Z relative to that frame. Pose components are x, y, z, qw, qx, qy, qz. Camera poses use optical axes. Read the current instruction from ep.observe().

The default preview samples a timed Cartesian path, seeded from the preceding sample. Each waypoint has an absolute time in seconds. A gripper value on a waypoint is held until that waypoint's time, then applied as its own finger motion; values above 0.5 are closed. In explicit RC10-enhanced mode, motion_mode="free_space" accepts a single goal and lets MoveIt choose the route. Preview returns sampled q, tcp_fk and t, and it does not move the arm. Issues give the reason for a rejected path. A path that is too fast returns min_duration — retry with duration >= 1.15 * min_duration.

ep.check() queries the MoveIt planning scene. min_clearance_m can be null. Robot spheres are conservative envelopes for rendering. Semantic object edits change the perceived scene. A gripper candidate is unconfirmed until sensor observations establish movement with the fingers. The observation includes both measured opening and the last commanded gripper state.

## RC10 kinematics, gripper geometry, and efficiency

- **Batch inspection:** Combine initial observation (`ep.observe()`, `ep.objects()`, `ep.budget()`, current `tcp_pose`/`q`, and `show(ep.rgb("scene"))`) into one Python cell instead of separate turns.
- **Approach from home (MoveJ + MoveL):** At `q_home` the wrist starts horizontal near z = 1.06 m, so a direct Cartesian SLERP to `top_down(...)` often hits a wrist singularity. Use `ep.ik(hover_pose)` + `ep.check(q)` and the native `ep.move_joints("arm", q_hover, duration=4.5)` (MoveJ, collision-checked) for gross reconfiguration to a hover pose above the target! Once hovering in a top-down orientation, use Cartesian `ep.preview()` / `ep.move_to()` (MoveL) for precise vertical descent, lift, and placement.
- **PGC-140-50 pad geometry:** The finger pads extend roughly +12 mm above to -10 mm below `tcp_pose`, and the finger carriage starts 12.72 mm above TCP. For top-down grasps, keep TCP at `top_z - 0.011` (never lower than `top_z - 0.0115` so the carriage stays strictly clear of the object while the pads engage its side faces).
- **Verification lift:** After `ep.gripper(True)`, perform a short pure vertical lift (+0.04 to +0.06 m over ~2.5 s) and check `obs["held"]["state"] == "HOLDING_CONFIRMED"` before lateral transport.

ep.budget() reports remaining motion time. The observation also includes motion_commands_left. The original AMP report schema uses a list of steps with what, why and result.

Keep full observations, previews and execution returns in Python variables. Print only the fields needed for the next decision (ok, plan_id, message, issues, duration, final pose or an indexed sample); avoid printing entire trajectories or sphere arrays. Returned tool text is excerpted to 2400 characters per result on the model wire. Images are handled separately. Inspect a variable in a later cell if a needed field was omitted.
