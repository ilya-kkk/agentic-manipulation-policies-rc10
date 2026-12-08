# PGC mechanical coupling, without Gazebo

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

The coupling is a 40 N/mm spring capped at the catalog 140 N grip force.
It applies equal-and-opposite generalized forces: the follower drive has a
matching reaction on the actuated jaw. Both 38.566 g jaws use the same
85 N s/m damping, integrated implicitly by DART.

The regression checks free close/open symmetry, a centered rigid object that
blocks both pad faces, and an off-center rigid object that blocks one pad first.
In the off-center case the actuator stops within the spring's 3.5 mm maximum
elastic deflection; neither joint is overwritten and reopening releases both
jaws. The runner also derives the inner pad faces from the checked-in URDF and
requires both to be at tool y=0 at the closed position.

This tests solver and blocked-contact behavior, not grasp success. For full-stack verification,
rebuild the plugin and reload the robot description in the **one** intended
simulator (an agent/bridge-only reload cannot change the active physics), then
repeat the PGC cycle, centered/off-center contact, and loaded carry tests.
