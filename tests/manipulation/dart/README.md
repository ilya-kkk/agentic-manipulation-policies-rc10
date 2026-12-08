# PGC follower dynamics, without Gazebo

This regression links DART directly and steps one prismatic joint. It reads
the timestep, finger mass, joint limits, friction and damping from the checked-in
workcell and tool descriptions. No ROS graph, controller or Gazebo server is used.

```bash
source /opt/ros/jazzy/setup.bash
cmake -S tests/manipulation/dart -B /tmp/pgc-offline-dart \
  -DDART_DIR=/opt/ros/jazzy/opt/gz_dartsim_vendor/share/dart/cmake
cmake --build /tmp/pgc-offline-dart
ctest --test-dir /tmp/pgc-offline-dart -V
```

In the failed live stop the controller returned status 5, but the follower
alone reached its 0.0357 m/s speed limit. Its 71.4 µm position span equals
exactly one 2 ms step at that velocity. The old plugin sampled `-80*v`
before the physics step: the resulting velocity correction alone is
`80 * 0.002 / 0.038566 = 4.15` times the measured velocity before accounting
for passive damping. Near a stationary target the drive can reverse the
velocity from one limit to the other at every physics step.

For the same stationary master and an unconstrained follower, the corrected
DART solve instead satisfies `(m + h*85) * v_next = m*v + h*k*(leader - follower)`.
The 85 N·s/m is the existing 5 N·s/m passive damping plus the former 80 N·s/m
feedback. The drive remains a 40 N/mm spring capped at ±140 N; friction,
stiffness, mass, travel, velocity limits and the stop gate are unchanged.

The old/new regression includes rest just inside the open stop, closing and
opening at catalog speed, stopping, and driving against a fixed travel constraint.
This tests solver stability, not grasp success. For full-stack verification,
rebuild the plugin and reload the robot description in the **one** intended
simulator (an agent/bridge-only reload cannot change the active physics).
Repeat the SDK moving-arm stop with the jaw open. Inspect the terminal action
status and per-joint velocities in `sdk-live.log`; the existing stop rules
must pass unchanged. Then repeat the existing PGC cycle and loaded carry tests.
