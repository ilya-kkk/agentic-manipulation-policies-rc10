# RC10 bridge

The robot has one arm and three RGB-D cameras named wrist, j1_mount, and scene. Poses use the MoveIt world frame, in metres, with gravity along -Z. base_link is rotated 180 degrees about Z relative to that frame. Pose components are x, y, z, qw, qx, qy, qz. Camera poses use optical axes. Read the current instruction from ep.observe().

The default preview samples a timed Cartesian path, seeded from the preceding sample. Each waypoint has an absolute time in seconds. A gripper value on a waypoint is held until that waypoint's time, then applied as its own finger motion; values above 0.5 are closed. The RC10 extension motion_mode="free_space" accepts a single goal in a Plan JSON and lets MoveIt choose the route. Preview returns sampled q, tcp_fk and t, and it does not move the arm. Issues give the reason for a rejected path. A path that is too fast returns min_duration.

ep.check() queries the MoveIt planning scene. min_clearance_m can be null. Robot spheres are conservative envelopes for rendering. Semantic object edits change the perceived scene. A gripper candidate is unconfirmed until sensor observations establish movement with the fingers. The observation includes both measured opening and the last commanded gripper state.

ep.budget() reports remaining motion time. The observation also includes motion_commands_left. The original AMP report schema uses a list of steps with what, why and result.
