"""Motion decisions that do not need a live controller."""
from bisect import bisect_right
import math

from .episode import LifecycleError, arm_drift

# action_msgs/GoalStatus integer codes. Compared as integers, never as text.
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6
TERMINAL_STATUSES = frozenset({STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED})

# A requested translation at or above 0.5 mm is a real arm motion. The previous
# server cutoff was 2 mm: anything smaller became below_resolution so it would
# not turn into a silent hold. That refusal stays for the open interval above
# numerical noise and below 0.5 mm. Noise at or below 0.1 mm / 0.001 rad is
# not an arm command.
EXECUTE_M = 0.0005
EXECUTE_RAD = 0.005
NOISE_M = 1e-4
NOISE_RAD = 1e-3

# Start-state refusal. Do not widen this. Tracking error is measured separately.
ARM_START_TOLERANCE_RAD = 0.01

# Five arm samples inside 0.004 rad. The historical collector waits 0.12 s
# between samples, so five samples span 0.48 s. The tolerance is not widened.
STILL_SAMPLES = 5
STILL_TOLERANCE_RAD = 0.004
STILL_INTERVAL_S = 0.12
STILL_WINDOW_S = STILL_INTERVAL_S * (STILL_SAMPLES - 1)
JOINT_STATE_MAX_AGE_S = 0.5
# A sample that barely moved can still carry a large finite-difference velocity
# if the window is wrong. When velocity is present, this bound has to hold too.
STILL_VELOCITY_RAD_S = 0.01

# What collision checking actually does today. Agent 3's PlanningSceneSnapshot
# is not in this branch. This is not a continuous-safety claim.
COLLISION_CHECK_NOW = (
    "Discrete GetStateValidity samples inside validate_path. "
    "The call copies RobotState and the trajectory before walking the samples. "
    "PlanningSceneSnapshot is not integrated (integrated: false). "
    "Continuous collision safety is not claimed."
)

ARM = tuple(f"joint_{i}" for i in range(1, 7))


class PreflightError(ValueError):
    def __init__(self, kind, message):
        super().__init__(message)
        self.kind = kind


def classify_motion(moved_m, turned_rad):
    """move, too_small, or hold.

    too_small is an explicit below_resolution refusal. It is not a hold.
    """
    moved = abs(float(moved_m))
    turned = abs(float(turned_rad))
    if not math.isfinite(moved) or not math.isfinite(turned):
        raise ValueError("motion magnitude must be finite")
    # 1 nm covers binary rounding of a 0.5 mm literal. It does not admit the noise band.
    if moved + 1e-9 >= EXECUTE_M or turned + 1e-9 >= EXECUTE_RAD:
        return "move"
    if moved > NOISE_M or turned > NOISE_RAD:
        return "too_small"
    return "hold"


def below_resolution_message():
    return (
        "requested motion is below 0.5 mm or 0.005 rad and was not executed"
    )


def select_phases(motion, raw_phases, duration):
    """Drop arm phases that are not a real move. Never replace too_small with a hold."""
    if motion == "too_small":
        raise PreflightError("below_resolution", below_resolution_message())
    if motion not in ("move", "hold"):
        raise PreflightError("motion", f"unknown motion class {motion}")
    phases = list(raw_phases)
    grips = any(phase[0] == "gripper" for phase in phases)
    if motion != "move":
        phases = [phase for phase in phases if phase[0] != "arm"]
    if motion != "move" and not grips:
        phases = [("hold", float(duration))] if float(duration) >= 0.05 else []
    if not phases:
        raise PreflightError("empty", "trajectory has no motion")
    return phases


def preflight(record, *, episode_id, gripper_command, positions, now, arm=ARM,
              fingerprint=None, cancellation_event=None, deadline=None, scene_revision=None):
    """Checks shared by cartesian, free-space, gripper-only, and hold plans."""
    if cancellation_event is not None and cancellation_event.is_set():
        raise PreflightError("cancelled", "cancelled")
    if deadline is not None and now > deadline:
        raise PreflightError("deadline", "episode deadline exceeded")
    if record.episode_id != episode_id:
        raise PreflightError("episode", "plan belongs to another episode")
    if fingerprint is not None and fingerprint != record.request_fingerprint:
        raise PreflightError("stale_request", "stale plan: the request does not match this preview")
    if int(record.initial_gripper_state) != int(gripper_command):
        raise PreflightError("stale_gripper", "gripper changed since planning")
    if scene_revision is not None and tuple(scene_revision) != tuple(record.scene_revision):
        raise PreflightError("stale_scene", "Scene changed since planning")
    try:
        drift = arm_drift(record.initial_robot_state, positions, arm, tolerance=ARM_START_TOLERANCE_RAD)
    except ValueError as exc:
        raise PreflightError("incomplete_joint_state", str(exc)) from exc
    if drift:
        name, amount = drift
        raise PreflightError("stale_state", f"Robot state changed since planning: {name} {amount:+.5f}")
    return {
        "ok": True,
        "checked": ("episode", "fingerprint", "gripper", "arm_joints", "scene", "cancellation", "deadline"),
        "start_tolerance_rad": ARM_START_TOLERANCE_RAD,
    }


def prepare_execution(record, *, episode_id, gripper_command, positions, now, motion,
                      raw_phases, duration, arm=ARM, fingerprint=None, cancellation_event=None,
                      deadline=None, scene_revision=None):
    """Preflight, then phase selection. A refusal dispatches nothing."""
    preflight(
        record, episode_id=episode_id, gripper_command=gripper_command, positions=positions,
        now=now, arm=arm, fingerprint=fingerprint, cancellation_event=cancellation_event,
        deadline=deadline, scene_revision=scene_revision,
    )
    return select_phases(motion, raw_phases, duration)


def plan_if_current(episodes, operation, build):
    """Build a plan only while this operation is still admitted. A stop during build is not stored."""
    if not episodes.current(operation):
        raise LifecycleError(episodes.snapshot()["status"], "episode is not running this operation")
    value = build()
    if not episodes.current(operation):
        raise LifecycleError(episodes.snapshot()["status"], "cancelled during planning")
    return value


def run_phases(phases, *, operation, episodes, dispatch):
    """Dispatch phases in order. A cancel between phases does not start the next one."""
    sent = []
    for phase in phases:
        if not episodes.current(operation):
            break
        sent.append(dispatch(phase))
    return sent


def episode_token_route_allowed(parts):
    """Routes the episode token may call. Dashboard cancel is not one of them.

    Mirrors Bridge handler authorization: the token opens the episode, its
    finish, and /api except /api/dashboard. POST /_episode/cancel stays on the
    control credential. Agent stop is POST /api/stop and is allowed.
    """
    route = tuple(parts)
    if route in (("_episode",), ("_episode", "finish")):
        return True
    if route[:1] == ("api",) and route[1:2] != ("dashboard",):
        return True
    return False


def fresh_joint_window(records, after=None):
    """Keep one sample per JointState stamp.

    A cached message read five times is still one sample. The monotonic time is
    the arrival time of that message, not a clock reading invented later.
    """
    samples = []
    times = []
    seen = set()
    for row in records:
        stamp = row.get("stamp_ns")
        if not stamp or stamp in seen or (after is not None and row["monotonic"] < after):
            continue
        seen.add(stamp)
        position = row.get("position") or {}
        sample = {"position": position}
        if row.get("velocity"):
            sample["velocity"] = row["velocity"]
        samples.append(sample)
        times.append(float(row["monotonic"]))
    return samples, times


def activity_after_stop(confirmed):
    """Idle only after the stop is confirmed. An unconfirmed stop stays stopping."""
    return "idle" if confirmed else "stopping"


def confirm_stop(*, terminal_status, samples, sample_times, now, goal_dispatched, arm=ARM):
    """Whether a stop is confirmed. A cancel acknowledgement is not an input.

    When a goal was dispatched, a numeric terminal status (4, 5, or 6) is
    required. When nothing was dispatched, the arm still has to be measured
    still; there is no controller result to wait for.
    """
    reasons = []
    measurements = {
        "goal_dispatched": bool(goal_dispatched),
        "terminal_status": None,
        "position_span_rad": None,
        "max_velocity_rad_s": None,
        "sample_count": len(samples),
        "window_s": None,
        "last_sample_age_s": None,
        "tolerance_rad": STILL_TOLERANCE_RAD,
        "required_samples": STILL_SAMPLES,
        "required_window_s": STILL_WINDOW_S,
    }
    if goal_dispatched:
        if isinstance(terminal_status, bool) or not isinstance(terminal_status, int):
            reasons.append("no_terminal_result")
        elif int(terminal_status) not in TERMINAL_STATUSES:
            reasons.append("no_terminal_result")
        else:
            measurements["terminal_status"] = int(terminal_status)
    else:
        measurements["terminal_status"] = None
    if len(samples) < STILL_SAMPLES or len(sample_times) < STILL_SAMPLES:
        reasons.append("too_few_samples")
        return _confirmation(False, reasons, measurements)
    stamps = [float(t) for t in sample_times]
    boundary = bisect_right(stamps, stamps[-1] - STILL_WINDOW_S + 1e-9) - 1
    start = min(max(boundary, 0), len(samples) - STILL_SAMPLES)
    window = samples[start:]
    times = stamps[start:]
    measurements["window_s"] = times[-1] - times[0]
    measurements["last_sample_age_s"] = float(now) - times[-1]
    if measurements["window_s"] + 1e-9 < STILL_WINDOW_S:
        reasons.append("window_too_short")
    if measurements["last_sample_age_s"] < 0 or measurements["last_sample_age_s"] > JOINT_STATE_MAX_AGE_S:
        reasons.append("stale_joint_state")
    positions = []
    velocities = []
    for sample in window:
        position = sample.get("position") if isinstance(sample, dict) and "position" in sample else sample
        missing = [name for name in arm if name not in position]
        if missing:
            reasons.append("incomplete_joint_state")
            return _confirmation(False, reasons, measurements)
        positions.append([float(position[name]) for name in arm])
        velocity = sample.get("velocity") if isinstance(sample, dict) else None
        velocities.append(velocity)
    if any(not math.isfinite(value) for position in positions for value in position):
        reasons.append("invalid_joint_position")
        return _confirmation(False, reasons, measurements)
    # Keep joint-native measurements as well as the historical aggregate
    # fields: arm joints are radians and the PGC slides are metres.
    spans = {name: max(values) - min(values) for name, values in zip(arm, zip(*positions))}
    measurements["position_span_by_joint"] = spans
    span = max(spans.values())
    measurements["position_span_rad"] = span
    if span >= STILL_TOLERANCE_RAD:
        reasons.append("not_still")
    have_velocity = all(
        isinstance(velocity, dict) and all(name in velocity for name in arm) for velocity in velocities)
    if have_velocity:
        speeds = [abs(float(velocity[name])) for velocity in velocities for name in arm]
        if not all(math.isfinite(speed) for speed in speeds):
            reasons.append("invalid_joint_velocity")
        else:
            speed = max(speeds)
            measurements["max_abs_velocity_by_joint"] = {
                name: max(abs(float(v[name])) for v in velocities) for name in arm}
            measurements["max_velocity_rad_s"] = speed
            if speed > STILL_VELOCITY_RAD_S:
                reasons.append("velocity_not_settled")
    elif measurements["position_span_rad"] is None:
        reasons.append("no_velocity_or_position")
    return _confirmation(not reasons, reasons, measurements)


def _confirmation(confirmed, reasons, measurements):
    return {
        "confirmed": bool(confirmed) and not reasons,
        "reasons": list(reasons),
        "activity": activity_after_stop(bool(confirmed) and not reasons),
        "measurements": measurements,
    }


def tracking_error(commanded_positions, measured_positions):
    """Absolute joint error between aligned commanded and measured samples.

    This does not refuse a start-state mismatch; preflight does that at 0.01 rad.
    Missing pairs are an error, not a filled-in zero.
    """
    if not commanded_positions or len(commanded_positions) != len(measured_positions):
        raise ValueError("commanded and measured samples must be aligned and non-empty")
    rows = []
    for commanded, measured in zip(commanded_positions, measured_positions):
        if len(commanded) != len(measured):
            raise ValueError("joint width mismatch")
        rows.append([abs(float(a) - float(b)) for a, b in zip(commanded, measured)])
    width = len(rows[0])
    per_joint = [max(row[index] for row in rows) for index in range(width)]
    flat = [value for row in rows for value in row]
    mean_square = sum(value * value for value in flat) / len(flat)
    return {
        "max_abs_rad": max(flat),
        "rms_rad": math.sqrt(mean_square),
        "per_joint_max_rad": per_joint,
        "samples": len(rows),
    }


def trajectory_consistency(times, positions, velocities=None, accelerations=None, atol=1e-9):
    """Check derivatives only for fields that were actually filled.

    Empty velocity or acceleration is reported as not filled. Nothing is invented
    to make the check pass, and controller interpolation is not described.
    """
    times = [float(value) for value in times]
    positions = [[float(value) for value in row] for row in positions]
    if len(times) != len(positions) or not positions:
        raise ValueError("times and positions must be aligned and non-empty")
    report = {
        "positions_filled": True,
        "velocities_filled": False,
        "accelerations_filled": False,
        "velocity_consistent": None,
        "acceleration_consistent": None,
        "max_velocity_step_error": None,
        "max_acceleration_step_error": None,
    }
    if velocities is not None and any(len(row) for row in velocities):
        report["velocities_filled"] = True
        if len(velocities) != len(positions):
            raise ValueError("velocities must align with positions")
        worst = 0.0
        for index in range(1, len(positions)):
            dt = times[index] - times[index - 1]
            if dt <= 0:
                raise ValueError("times must increase")
            for got, prev, vel in zip(positions[index], positions[index - 1], velocities[index]):
                worst = max(worst, abs((got - prev) - float(vel) * dt))
        report["max_velocity_step_error"] = worst
        report["velocity_consistent"] = worst <= atol
    if accelerations is not None and any(len(row) for row in accelerations):
        report["accelerations_filled"] = True
        if not report["velocities_filled"]:
            report["acceleration_consistent"] = False
            report["max_acceleration_step_error"] = None
            return report
        if len(accelerations) != len(positions):
            raise ValueError("accelerations must align with positions")
        worst = 0.0
        for index in range(1, len(positions)):
            dt = times[index] - times[index - 1]
            for got, prev, acc in zip(velocities[index], velocities[index - 1], accelerations[index]):
                worst = max(worst, abs((float(got) - float(prev)) - float(acc) * dt))
        report["max_acceleration_step_error"] = worst
        report["acceleration_consistent"] = worst <= atol
    return report


def describe_trajectory(names, points):
    """Copy the fields present on each point. Missing derivatives stay empty."""
    described = {
        "names": list(names),
        "positions": [],
        "velocities": [],
        "accelerations": [],
        "time_from_start": [],
    }
    for point in points:
        described["positions"].append([float(value) for value in _field(point, "positions")])
        described["velocities"].append([float(value) for value in _field(point, "velocities")])
        described["accelerations"].append([float(value) for value in _field(point, "accelerations")])
        described["time_from_start"].append(_time_of(point))
    described["velocities_filled"] = any(described["velocities"])
    described["accelerations_filled"] = any(described["accelerations"])
    return described


def _field(point, name):
    if isinstance(point, dict):
        return point.get(name) or []
    return getattr(point, name) or []


def _time_of(point):
    if isinstance(point, dict):
        return float(point["time_from_start"])
    stamp = point.time_from_start
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def phase_durations(phases):
    """Planned seconds carried by the phase tuple. Gripper phases have no duration here."""
    arm_s = 0.0
    hold_s = 0.0
    saw_arm = False
    saw_hold = False
    gripper_phases = 0
    for phase in phases:
        kind = phase[0]
        if kind == "arm" and len(phase) >= 3 and isinstance(phase[1], (int, float)) and isinstance(phase[2], (int, float)):
            arm_s += float(phase[2]) - float(phase[1])
            saw_arm = True
        elif kind == "hold":
            hold_s += float(phase[1])
            saw_hold = True
        elif kind == "gripper":
            gripper_phases += 1
    return {
        "planned_arm_s": arm_s if saw_arm else None,
        "planned_gripper_s": None,
        "planned_hold_s": hold_s if saw_hold else None,
        "gripper_phases": gripper_phases,
    }


def trajectory_bundle(*, requested_tcp, planned_tcp, dispatched, measured_joints, measured_tcp,
                      phases, wall_time_s, simulation_time_s, simulation_time_source):
    """The five paths named in the motion task, plus separate time measurements.

    simulation_time_s stays None when no simulation clock was read. The source
    string names that gap instead of a guessed number.
    """
    durations = phase_durations(phases)
    return {
        "requested_tcp": requested_tcp,
        "planned_tcp": planned_tcp,
        "dispatched_joint_trajectory": dispatched,
        "measured_joint_state": measured_joints,
        "measured_tcp": measured_tcp,
        "planned_arm_s": durations["planned_arm_s"],
        "planned_gripper_s": durations["planned_gripper_s"],
        "planned_hold_s": durations["planned_hold_s"],
        "measured_arm_s": None,
        "measured_gripper_s": None,
        "measured_hold_s": None,
        "wall_time_s": wall_time_s,
        "simulation_time_s": simulation_time_s,
        "simulation_time_source": simulation_time_source,
        "collision_check": COLLISION_CHECK_NOW,
        "integrated_planning_scene_snapshot": False,
    }
