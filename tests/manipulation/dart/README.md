# PGC dual-jaw actuation, without Gazebo

This regression links DART directly and steps both prismatic joints. It reads
the timestep, finger mass, joint limits, friction and damping from the checked-in
workcell and tool descriptions. No ROS graph, controller or Gazebo server is used.

```bash
source /opt/ros/jazzy/setup.bash
cmake -S tests/manipulation/dart -B /tmp/pgc-offline-dart \
  -DDART_DIR=/opt/ros/jazzy/opt/gz_dartsim_vendor/share/dart/cmake
cmake --build /tmp/pgc-offline-dart
ctest --test-dir /tmp/pgc-offline-dart -V
```

Both physical joints receive the same position target and each drive is capped
at the catalog 140 N effort. Joint positions remain independent measurements;
there is no mimic rewrite or coupling plugin.

The regression checks that an empty close reaches both zero targets, a centered
rigid object blocks both pad faces symmetrically, and an off-center rigid object
stops each independently driven jaw at its own contact. Reopening must release
both jaws. The runner also derives the inner pad faces from the checked-in URDF
and requires the modeled inner faces at tool y=+/-0.85 mm at closed,
with 25 mm physical travel per jaw. It checks both independent joint coordinates
and both collision solids before running the simplified DART rig.

This tests solver and blocked-contact behavior, not grasp success. For full-stack verification,
rebuild the plugin and reload the robot description in the **one** intended
simulator (an agent/bridge-only reload cannot change the active physics), then
repeat the PGC cycle, centered/off-center contact, and loaded carry tests.
