"""Score the ordered, measured phases of the fixed lift/transfer/release task."""
import math

from .metrics import container_deviation
from .thresholds import geometry
from .types import ObjectPose, OutcomeMeasurement, empty_outcome


def finite_vec(value, n):
    return (isinstance(value, (tuple, list)) and len(value) == n
            and all(type(v) in (float, int) and math.isfinite(v) for v in value))


def pose7(value):
    if not finite_vec(value, 7) or abs(math.hypot(*value[3:]) - 1) > .005:
        raise ValueError("invalid measured object pose")
    return ObjectPose(tuple(value[:3]), tuple(value[3:]))


def score_phases(rows, target, initial, now_t, finger_names, gap_of, start_t):
    """All phase times must come from advancing, time-aligned samples.

    An incomplete stream cannot prove that a phase did not happen. A positive
    witness must span distinct samples; a single spike never proves a grasp.
    """
    scene = geometry()
    marks = {"lift": None, "transfer": None, "release": None}
    previous = None
    consecutive = settled = None
    stable_center = None
    grasp_offset = None
    complete = True
    count = 0
    end = empty_outcome()
    last_t = None
    for row in rows:
        t = row.get("t")
        if not isinstance(t, (float, int)) or not math.isfinite(t) or t < start_t:
            continue
        try:
            cube = pose7(row["objects"][target])
            tcp = row["tcp"][:3]
            gap = gap_of(tuple(row["joints"][name] for name in finger_names))
            stamps = [row["object_stamps"][target], row["tcp_stamp"], row["joint_stamp"]]
            age = row["object_ages_s"][target]
            if (not finite_vec(tcp, 3) or not finite_vec([gap, age], 2) or not 0 <= age <= .4
                    or not 0 <= gap <= .06 or not finite_vec(stamps, 3)
                    or max(stamps) - min(stamps) > .25):
                raise ValueError
            stamp = stamps[0]
            if previous is not None and stamp == previous:
                continue
            if previous is not None and (stamp < previous or stamp - previous > .5 or t - last_t > 1):
                complete = False
                consecutive = settled = None
                if marks["transfer"] is None:
                    marks["lift"] = None
                    grasp_offset = None
        except (ValueError, KeyError, TypeError, IndexError):
            complete = False
            consecutive = settled = None
            marks["release"] = None
            if marks["transfer"] is None:
                marks["lift"] = None
                grasp_offset = None
            continue
        if last_t is None and t - start_t > 1:
            complete = False
        previous, last_t = stamp, t
        count += 1
        end = OutcomeMeasurement(cube.position, cube.orientation, tuple(tcp), gap)
        p = cube.position
        travel = math.dist(p[:2], initial[:2])
        pinching = scene.pinch_gap_min_m <= gap <= scene.pinch_gap_max_m and math.dist(tcp, p) <= .045
        offset = tuple(a - b for a, b in zip(tcp, p))
        if pinching and travel <= .04 and abs(p[2] - initial[2]) <= .015:
            grasp_offset = offset
        if not pinching or (grasp_offset is not None and math.dist(offset, grasp_offset) > .025):
            grasp_offset = None
        carried = (pinching and grasp_offset is not None
                   and p[2] >= initial[2] + .03)
        above_bin = all(scene.container_lo[i] <= p[i] <= scene.container_hi[i] for i in (0, 1))
        if not carried and marks["transfer"] is None:
            marks["lift"] = None
        stage = "lift" if marks["lift"] is None else "transfer" if marks["transfer"] is None else None
        if carried and ((stage == "lift" and travel <= .06) or
                        (stage == "transfer" and above_bin and travel >= .06)):
            if consecutive is None:
                consecutive = stamp
            elif stamp - consecutive >= .1:
                marks[stage] = t
                consecutive = None
        else:
            consecutive = None
        # A release requires an open measured jaw and a withdrawn TCP, not just
        # the object's being in the bin or a model claim that it opened.
        released = (marks["transfer"] is not None and gap >= .048
                    and math.dist(tcp, p) > .045 and container_deviation(end, scene)[1])
        if released:
            if settled is None or math.dist(stable_center, p) > .0015:
                settled, stable_center = stamp, p
            marks["release"] = t if stamp - settled >= .6 else None
        else:
            settled = marks["release"] = None
    fresh = last_t is not None and now_t - last_t <= .6
    evidence = {"phase_times_s": marks, "fresh_final": fresh, "samples": count,
                "complete_stream": complete and fresh and count >= 2,
                "lift_min_m": .03, "settle_s": .6, "settle_radius_m": .0015}
    if fresh and all(v is not None for v in marks.values()):
        return "pass", evidence, end
    return ("fail" if evidence["complete_stream"] else "not_evaluated"), evidence, end if fresh else empty_outcome()
