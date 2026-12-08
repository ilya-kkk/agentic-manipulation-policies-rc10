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

## Servo hard-stop recovery (spec 006)

The original pgc_follower fixture uses force control; it does not test the
velocity-servo path used by gz_ros2_control for position commands. The
pgc_servo_recovery fixture tests both limits, unloaded and outward-loaded,
with bounded velocity and a position-error velocity reference. It uses
production mass, travel, velocity and force limits and physics timestep.
It is intentionally a regression: a failing old DART build is evidence, not
a reason to weaken the checks.

Candidate backport for exact DART v6.13.2 (commit
a51e08c210d7892605c6dc0b9ae96fce4446d9fe) adapts the directional servo recovery
rule from upstream DART PRs 2086, 2421, 2424 to the original 6.13.2
JointConstraint.cpp. Position checks, final servo velocity clipping, effort
limits and contact physics are retained. The candidate is NOT automatically
built or loaded by project startup. See docs/specs/006-dart-servo-recovery.md
for the baseline/patched comparison and deployment requirements.

## Roundoff recovery follow-up (spec 007)

The spec 006 stock and v1 candidate both failed all eight loaded recovery
cases. At a stop, the solver can leave a position roughly 1e-14 outside the
bound. DART's default error allowance is zero. Its position-correction branch
continues before either the old or v1 velocity-bound checks can execute.

The fixture now prints 17 significant digits, the exact offset from the
stop, the effective error allowance and six additional outward-limit safety
cases. It preserves all twelve original inward cases and criteria.

The optional `--diagnostic-roundoff` applies a 1e-10 allowance to the
standalone fixture process ONLY. It is not a production configuration.
Use this cheap comparison first:

```bash
python3 tests/manipulation/dart/run_servo_recovery.py /tmp/pgc-offline-dart/pgc_servo_recovery
python3 tests/manipulation/dart/run_servo_recovery.py /tmp/pgc-offline-dart/pgc_servo_recovery --diagnostic-roundoff
```

If indicated, explicitly build candidate v2 in a disposable environment:
```bash
bash tests/manipulation/dart/build_recovery_candidate.sh /tmp/new-dart-v2 v2
```

The second patch is applied on top of v1. It only permits inward SERVO
recovery from numerical overshoot (1e-10 in joint units) when the velocity
constraints have a feasible intersection. Outward commands, non-servo
joints, material position violations, final servo clipping and effort
limits keep the existing behavior. The default global error allowance is
unchanged. This is a reviewer candidate, not an official DART release.

See docs/specs/007-dart-roundoff-validation.md. Neither candidate is
automatically deployed. The C++ changes require real compilation and tests.
