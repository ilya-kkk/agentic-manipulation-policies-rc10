# DART servo recovery validation

Tested commit `c2ced69` on `review/pgc-measured-motion-6bb2807`. Production code was not changed. The candidate library was not loaded into Gazebo.

## S0

The running `gz sim` process (pid 335) maps `/opt/ros/jazzy/opt/gz_dartsim_vendor/lib/libdart.so.6.13.2`. Header `DART_VERSION` is `6.13.2`. sha256 `cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426`. Packages: gz-dartsim-vendor 0.0.3, gz-physics-vendor 0.0.10, gz-sim-vendor 0.0.13, gz-ros2-control 1.2.20. Physics plugin is `libgz-physics7-dartsim-plugin.so.7.9.0`.

## S1

The fixture linked that same stock library. Unloaded inward motion passes at both stops. Every case with an outward load of 0.13712 N or 1 N stays at the stop (`pass: false`). `pgc_follower` passes. Servo ctest exit 8. Log: `s1-stock.log`.

## S2

The v6.13.2 candidate built in a disposable container of the simulation image (`BUILD:0`). `ldd` resolves `libdart.so.6.13` to `/tmp/new-dart-candidate/install/lib/libdart.so.6.13`. The 12 servo rows are the same failures as stock. Follower passes. Servo ctest exit 8. The patch does not recover inward motion under the fixture's outward load. It was not installed into the live simulator.

## S3

NOT TESTED. The candidate did not pass S2.
