"""Sample the agent's timed Cartesian path. Angles on the wire use wxyz."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp


def sample_path(geometry, joints, arm, waypoints, interp, velocity, acceleration, dt=.1):
    if interp not in ("minjerk", "linear") or not waypoints:
        raise ValueError("expected minjerk or linear interpolation and at least one waypoint")
    lower, upper = np.array([geometry.limits[n][:2] for n in arm]).T
    q = np.array([joints[n] for n in arm])
    def tcp(row):
        return geometry.transforms({**joints, **dict(zip(arm, row))})["tcp"]
    tf = tcp(q)
    start, rotation = tf[:3, 3], Rotation.from_matrix(tf[:3, :3])
    times, qs, targets = [0.0], [q], [[*start, *rotation.as_quat()[[3,0,1,2]]]]
    for index, wp in enumerate(waypoints):
        end, target = float(wp["t"]), np.asarray(wp["pos"], float)
        quat = np.asarray(wp["quat"], float)
        if (target.shape != (3,) or not np.isfinite(target).all() or quat.shape != (4,)
                or not np.isclose(np.linalg.norm(quat), 1, atol=.001)):
            raise ValueError(f"invalid pose at waypoint {index}")
        begin = times[-1]
        if not np.isfinite(end) or not begin < end <= 120:
            raise ValueError(f"invalid absolute time at waypoint {index}")
        dest = Rotation.from_quat(quat[[1,2,3,0]])
        slerp = Slerp([0,1], Rotation.concatenate([rotation, dest]))
        count = max(1, int(np.ceil(max((end-begin)/dt, np.linalg.norm(target-start)/.01,
                                       (dest*rotation.inv()).magnitude()/.08))))
        for f in np.linspace(0, 1, count+1)[1:]:
            u = f if interp == "linear" else f**3*(10+f*(-15+6*f))
            pos, rot = start+(target-start)*u, slerp(u)
            def error(row):
                actual = tcp(row)
                orientation = Rotation.from_matrix(actual[:3, :3])
                return np.r_[actual[:3, 3]-pos, (orientation*rot.inv()).as_rotvec()]
            solution = least_squares(error, np.clip(q, lower, upper), bounds=(lower, upper),
                                     max_nfev=60, gtol=1e-10)
            delta = error(solution.x)
            pos_err = float(np.linalg.norm(delta[:3]))
            rot_err = float(np.linalg.norm(delta[3:]))
            if pos_err > .001 or rot_err > .01:
                raise ValueError(
                    f"unreachable Cartesian sample at waypoint {index}, fraction {f:.3f} "
                    f"(pos_err={pos_err*1000:.1f}mm, rot_err={np.degrees(rot_err):.1f}deg; "
                    f"try a different tool yaw or intermediate waypoint)")
            step_dq = solution.x - q
            max_j = int(np.argmax(np.abs(step_dq)))
            if abs(step_dq[max_j]) > .25:
                raise ValueError(
                    f"joint jump at waypoint {index}, fraction {f:.3f} "
                    f"({arm[max_j]} {step_dq[max_j]:+.2f}rad; try a different tool yaw or intermediate waypoint)")
            q = solution.x
            times.append(begin+(end-begin)*f)
            qs.append(q)
            targets.append([*pos, *rot.as_quat()[[3,0,1,2]]])
        start, rotation = target, dest
    intervals = np.diff(times)
    speed = np.diff(qs, axis=0)/intervals[:,None]
    padded = np.vstack([np.zeros(len(arm)), speed, np.zeros(len(arm))])
    accel = np.diff(padded, axis=0) / ((np.r_[0,intervals]+np.r_[intervals,0])[:,None]/2)
    ratio = max(np.max(abs(speed)/velocity), np.sqrt(np.max(abs(accel)/acceleration)))
    return times, np.asarray(qs), targets, float(times[-1]*ratio)


def gripper_bit(value, default):
    """Apple stores a continuous command and treats values above 0.5 as closed."""
    if value is None:
        value = default
    number = float(value)
    if isinstance(value, (bool, np.bool_)) or not np.isfinite(number) or not 0.0 <= number <= 1.0:
        raise ValueError("gripper must be a number in [0,1]")
    return 1 if number > 0.5 else 0


def gripper_changes(command, waypoints):
    """Step changes at waypoint times. The arm keeps the previous command until that time."""
    current = gripper_bit(command, 0)
    changes = []
    for index, wp in enumerate(waypoints):
        nxt = gripper_bit(wp.get("gripper", current), current)
        if nxt != current:
            changes.append((float(wp["t"]), nxt, index))
            current = nxt
    return changes


def gripper_track(times, command, waypoints):
    changes = gripper_changes(command, waypoints)
    values = []
    for stamp in times:
        current = gripper_bit(command, 0)
        for when, nxt, _index in changes:
            if when <= float(stamp) + 1e-9:
                current = nxt
        values.append(current)
    return values


def motion_slices(times, command, waypoints):
    """Arm intervals at a constant gripper, then the finger command that applies at the boundary."""
    changes = gripper_changes(command, waypoints)
    end = float(times[-1])
    bounds = [0.0]
    for when, _nxt, _index in changes:
        if when > bounds[-1] + 1e-9:
            bounds.append(when)
    if end > bounds[-1] + 1e-9:
        bounds.append(end)
    grip = gripper_bit(command, 0)
    pending = list(changes)
    phases = []
    for start, stop in zip(bounds, bounds[1:]):
        phases.append(("arm", start, stop, grip))
        while pending and pending[0][0] <= stop + 1e-9:
            _when, grip, _index = pending.pop(0)
            phases.append(("gripper", grip))
    return phases


def slice_samples(times, qs, start, stop):
    times = np.asarray(times, float)
    qs = np.asarray(qs, float)
    keep = (times >= start - 1e-9) & (times <= stop + 1e-9)
    chosen_t, chosen_q = times[keep], qs[keep]
    if len(chosen_t) < 2 or chosen_t[-1] - chosen_t[0] < 1e-6:
        return None
    return chosen_t - chosen_t[0], chosen_q


def point_derivatives(times, positions):
    """Finite-difference velocity and acceleration aligned with the sample rows.

    Point 0 is zero. Later points use the interval that arrives at that point:
    v[i] = (q[i] - q[i-1]) / dt[i], a[i] = (v[i] - v[i-1]) / dt[i].
    This is the derivative this module can justify. It is not a claim about how
    JointTrajectoryController interpolates an empty velocity field.
    """
    times = np.asarray(times, float)
    positions = np.asarray(positions, float)
    if positions.ndim != 2:
        raise ValueError("positions must be samples by joints")
    if len(times) != len(positions):
        raise ValueError("times and positions must have the same length")
    velocity = np.zeros_like(positions)
    acceleration = np.zeros_like(positions)
    if len(times) < 2:
        return velocity, acceleration
    dt = np.diff(times)
    if np.any(dt <= 0) or not np.isfinite(dt).all() or not np.isfinite(positions).all():
        raise ValueError("times must increase and positions must be finite")
    velocity[1:] = np.diff(positions, axis=0) / dt[:, None]
    acceleration[1:] = np.diff(velocity, axis=0) / dt[:, None]
    return velocity, acceleration


def request_key(waypoints, interp, speed_scale, motion_mode):
    packed = []
    for wp in waypoints:
        grip = wp.get("gripper")
        packed.append((
            round(float(wp["t"]), 6),
            tuple(round(float(v), 6) for v in wp["pos"]),
            tuple(round(float(v), 6) for v in wp["quat"]),
            None if grip is None else gripper_bit(grip, 0),
        ))
    scale = None if speed_scale is None else round(float(speed_scale), 6)
    return (tuple(packed), str(interp), scale, str(motion_mode))
