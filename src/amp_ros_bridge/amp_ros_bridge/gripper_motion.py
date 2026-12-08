"""PGC position/trajectory checks independent of ROS and grasp inference."""
from math import ceil, isfinite

from .gripper_model import FINGER_JOINTS, FINGER_OPEN, FINGER_VELOCITY_M_S

# Same per-jaw endpoint tolerance as the benchmark reset. Contact is separate:
# the preview commands 3 mm beyond the observed face with 1.5 mm face tolerance.
POSITION_TOLERANCE_M = 0.001
CONTACT_TOLERANCE_M = 0.0045


def endpoint_reached(fingers, target):
    values = tuple(float(v) for v in fingers)
    target = float(target)
    return (len(values) == 2 and isfinite(target)
            and all(isfinite(v) and abs(v - target) <= POSITION_TOLERANCE_M + 1e-9
                    for v in values))


def require_gripper_target(path, target):
    """Check both planned endpoints against MoveIt's 0.1 mm goal constraint.

    Controller settling/contact tolerance does not excuse a different plan.
    """
    names = tuple(path.joint_names)
    target = float(target)
    if (len(names) != 2 or set(names) != set(FINGER_JOINTS)
            or not path.points or not isfinite(target)
            or not 0.0 <= target <= FINGER_OPEN):
        raise ValueError("invalid two-jaw position goal")
    positions = tuple(float(v) for v in path.points[-1].positions)
    if (len(positions) != 2 or not all(isfinite(v) and
            abs(v - target) <= 0.0001 + 1e-8 for v in positions)):
        raise ValueError(
            f"MoveIt gripper endpoint differs from requested {target:.6f} m: "
            f"{dict(zip(names, positions))}")
    return dict(zip(names, positions))


def span_single_point(path, initial, point_type):
    """Materialize an implicit one-knot jaw motion; never discard intermediate knots.

    Use a zero-velocity cubic with a duration bounding its 1.5x peak speed.
    Operates on a freshly deserialized trajectory, never the saved source plan.
    """
    names = tuple(path.joint_names)
    if len(names) != 2 or set(names) != set(FINGER_JOINTS) or not path.points:
        raise ValueError("expected a nonempty two-jaw trajectory")
    start = [float(initial[n]) for n in names]
    if not all(isfinite(v) for v in start):
        raise ValueError("nonfinite gripper start")
    if len(path.points) != 1:
        first = path.points[0]
        if first.time_from_start.sec or first.time_from_start.nanosec:
            raise ValueError("gripper trajectory has no explicit initial knot")
        if not all(abs(a - b) <= POSITION_TOLERANCE_M + 1e-9
                   for a, b in zip(start, first.positions)) or len(first.positions) != 2:
            raise ValueError("gripper path start differs from planned measurement")
        return False
    last = path.points[0]
    end = [float(v) for v in last.positions]
    if len(end) != 2 or not all(isfinite(v) and -1e-8 <= v <= FINGER_OPEN + 1e-8 for v in end):
        raise ValueError("invalid gripper endpoint")
    if any(v != 0.0 for v in (*last.velocities, *last.accelerations)):
        raise ValueError("cannot reconstruct single gripper knot with nonzero derivatives")
    ns = last.time_from_start.sec * 1_000_000_000 + last.time_from_start.nanosec
    if ns < 0:
        raise ValueError("negative gripper duration")
    travel = max(abs(a - b) for a, b in zip(start, end))
    if travel < 1e-4 and ns == 0:
        return False
    ns = max(ns, 200_000_000, ceil(1.5 * travel / FINGER_VELOCITY_M_S * 1e9))
    first = point_type(positions=start, velocities=[0.0, 0.0])
    final = point_type(positions=end, velocities=[0.0, 0.0])
    final.time_from_start.sec, final.time_from_start.nanosec = divmod(ns, 1_000_000_000)
    path.points = [first, final]
    return True
