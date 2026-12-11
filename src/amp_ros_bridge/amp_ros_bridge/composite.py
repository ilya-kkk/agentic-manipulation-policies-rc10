"""Numerical helpers for conditional Cartesian contact previews; no robot commands."""
import numpy as np
from math import ceil, comb
from scipy.spatial.transform import Rotation
from scipy.interpolate import BPoly, PPoly

from .collision import PAD_HALF_X, PAD_Z, between_fingers, pose_parts
from .gripper_model import GAP_CLOSED

PAD_CONTACT_OVERTRAVEL_M = .0055


def contact_geometry(obj):
    """Use the same fresh AABB as the registered world collision box.

    Point percentiles measure visible surfaces for lift/co-motion; their
    centroid is not the center of the whole collision body after occlusion.
    This function does not reconstruct missing geometry or grant permissions.
    """
    bounds = np.asarray(obj["aabb"], dtype=float)
    if bounds.shape != (2, 3) or not np.isfinite(bounds).all():
        raise ValueError("invalid observed contact bounds")
    size = bounds[1] - bounds[0]
    if np.any(size <= 0):
        raise ValueError("observed contact bounds have no volume")
    return {"id": obj["id"], "centroid": ((bounds[0]+bounds[1])/2).tolist(),
            "size": size.tolist()}


def select_target(rows, tcp, fingers, world_ids, *, diagnostics=None,
                  require_registered=False):
    """Return one measured pad target and its bounded close command.

    The command passes the measured faces by only the pad contact allowance.
    Contact may stop the real joints earlier; it is never evidence of a hold.
    No unregistered body is granted contact permission. In execution/preview,
    fail explicitly rather than treating an admissible unregistered target as
    empty space.
    """
    origin, rotation = pose_parts(tcp)
    candidates = []
    missing = []
    for row in rows:
        oid = "col:" + row["id"]
        local = rotation.T @ (np.asarray(row["centroid"], dtype=float) - origin)
        width = float(np.abs(rotation[:, 1]) @ row["size"])
        center = float(local[1])
        left, right = center + width/2, -center + width/2
        registered = oid in world_ids
        inside = between_fingers(tcp, fingers, row["centroid"], row["size"])
        faces = (left > 0 and right > 0
                 and left <= GAP_CLOSED/2 + fingers[0] + .0015
                 and right <= GAP_CLOSED/2 + fingers[1] + .0015)
        reason = ("outside_pad_geometry" if not inside else
                  "faces_outside_aperture" if not faces else
                  "missing_world_box" if not registered else "candidate")
        if diagnostics is not None:
            diagnostics.append({
                "id": oid, "registered": bool(registered), "reason": reason,
                "centroid": list(row["centroid"]), "size": list(row["size"]),
                "center_tcp_m": local.tolist(), "width_m": width,
                "left_face_m": float(left), "right_face_m": float(right),
                "pad_half_x_m": PAD_HALF_X, "pad_z_m": list(PAD_Z),
                "aperture_faces_m": [GAP_CLOSED/2 + float(fingers[0]),
                                      GAP_CLOSED/2 + float(fingers[1])],
                "visible_extent": row.get("visible_extent"),
                "point_count": row.get("point_count"),
                "bounds_provenance": row.get("bounds_provenance"),
                "fresh_aabb": row.get("fresh_aabb"),
            })
        if not inside or not faces:
            continue
        if not registered:
            missing.append(oid)
            continue
        # Symmetric parallel jaws center a free object on first contact, so two-sided
        # pinch occurs at the object's half-width 0.5 * (left + right), not max(left, right).
        face_stop = max(0., 0.5 * (left + right) - GAP_CLOSED/2)
        contact_target = max(0., face_stop - PAD_CONTACT_OVERTRAVEL_M)
        candidates.append((oid, min(contact_target, max(fingers))))
    if require_registered and missing:
        raise ValueError("observed contact target has no registered world box: " + ", ".join(missing))
    if len(candidates) > 1:
        raise ValueError("ambiguous measured objects between the open pads")
    return candidates[0] if candidates else (None, 0.)


def verification_boundary(poses):
    """First short upward excursion at which co-motion can be measured, before transport."""
    origin = np.asarray(poses[0][:3])
    q0 = Rotation.from_quat(np.roll(poses[0][3:], -1))
    for i, pose in enumerate(poses):
        delta = np.asarray(pose[:3]) - origin
        angle = (Rotation.from_quat(np.roll(pose[3:], -1)) * q0.inv()).magnitude()
        if np.linalg.norm(delta[:2]) > .01 or delta[2] < -.002 or angle > .10:
            raise ValueError("unconfirmed grasp: verify with a short upward lift before transport")
        if delta[2] >= .025:
            if delta[2] > .05:
                raise ValueError("verification lift has no bounded intermediate sample")
            return i
    return None


def timing_violation(times, qs, velocity, acceleration, joints):
    dt = np.diff(times)
    speed = np.diff(qs, axis=0) / dt[:, None]
    padded = np.vstack([np.zeros(len(joints)), speed, np.zeros(len(joints))])
    accel = np.diff(padded, axis=0) / ((np.r_[0, dt] + np.r_[dt, 0])[:, None]/2)
    violations = []
    peaks = {}
    for label, values, limits, stamps in (("velocity", speed, velocity, times[1:]),
                                           ("acceleration", accel, acceleration, times)):
        limits = np.broadcast_to(limits, values.shape)
        ratio = np.abs(values) / limits
        i, j = np.unravel_index(np.argmax(ratio), ratio.shape)
        peaks[label] = {"t": float(stamps[i]), "joint": joints[j],
                        "value": float(values[i, j]), "limit": float(limits[i, j]),
                        "ratio": float(ratio[i, j])}
        for i, j in zip(*np.where(np.abs(values) > limits)):
            violations.append((float(stamps[i]), label, joints[j], float(values[i, j]), float(limits[i, j])))
    if not violations:
        return {}
    t, quantity, joint, value, limit = min(violations)
    factor = max(np.max(np.abs(speed)/velocity), np.sqrt(np.max(np.abs(accel)/acceleration)))
    return {"t": t, "quantity": quantity, "joint": joint, "value": value, "limit": limit,
            "duration_scale": float(factor), "peaks": peaks}


class PhaseTimingError(ValueError):
    def __init__(self, detail):
        super().__init__("phase stop exceeds joint speed or acceleration limits")
        self.detail = detail


def controller_samples(trajectory, names, origin=0., step=.01, limits=None):
    """Sample ros2_control's splines on the exact transmitted joint trajectory.

    Position-only knots interpolate linearly, position/velocity cubically, and
    position/velocity/acceleration quintically. The Bezier derivative hull
    bounds joint travel between samples, including excursions beyond both knots.
    """
    path = trajectory.joint_trajectory
    indices = [path.joint_names.index(n) for n in names]
    points = path.points
    if not points:
        raise ValueError("empty controller trajectory")
    def stamp(pt):
        return origin + pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9
    times = [stamp(points[0])]
    rows = [np.asarray(points[0].positions)[indices]]
    violations = {}
    for prev, pt in zip(points, points[1:]):
        start, stop = stamp(prev), stamp(pt)
        h = stop - start
        if h <= 0:
            raise ValueError("non-increasing controller knots")
        x, y = rows[-1], np.asarray(pt.positions)[indices]
        controls = [x, y]
        if prev.velocities and pt.velocities:
            v, w = np.asarray(prev.velocities)[indices], np.asarray(pt.velocities)[indices]
            if prev.accelerations and pt.accelerations:
                a, b = np.asarray(prev.accelerations)[indices], np.asarray(pt.accelerations)[indices]
                controls = [x, x+h*v/5, x+2*h*v/5+h*h*a/20,
                            y-2*h*w/5+h*h*b/20, y-h*w/5, y]
            else:
                controls = [x, x+h*v/3, y-h*w/3, y]
        degree = len(controls)-1
        if limits is not None:
            derivative = np.asarray(controls)
            for order, (quantity, bounds) in enumerate(zip(("velocity", "acceleration"), limits), start=1):
                if len(derivative) <= 1:
                    break
                derivative = (len(derivative)-1)*np.diff(derivative, axis=0)/h
                bounds = np.broadcast_to(bounds, (len(names),))
                # The convex hull is a cheap safe pass. When the hull exceeds
                # the limit, use true interior extrema, not the hull as a veto.
                for j in np.flatnonzero(np.max(np.abs(derivative), axis=0) > bounds*(1+1e-8)):
                    p = PPoly.from_bernstein_basis(BPoly(derivative[:, j:j+1], [0., 1.]))
                    roots = p.derivative().roots(extrapolate=False)
                    u0 = np.r_[0., roots[np.isfinite(roots)], 1.]
                    values = p(u0)
                    k = np.argmax(np.abs(values))
                    ratio = float(abs(values[k]) / bounds[j])
                    if ratio > max(1.+1e-8, violations.get(quantity, {}).get("ratio", 0.)):
                        violations[quantity] = {"t": float(start+h*u0[k]), "joint": names[j],
                                                "value": float(values[k]), "limit": float(bounds[j]),
                                                "ratio": ratio}
        n = max(1, ceil(degree * np.max(np.abs(np.diff(controls, axis=0))) / step))
        u = np.arange(1, n+1) / n
        weights = np.array([comb(degree,k)*u**k*(1-u)**(degree-k) for k in range(degree+1)]).T
        # Always include the midpoint of a curved interval. Equal knots need
        # not imply a stationary path if velocities are present.
        if degree > 1 and n == 1 and np.any(np.diff(controls, axis=0)):
            times.append(start + h/2)
            rows.append(np.array([comb(degree, k) for k in range(degree+1)]) @ controls / 2**degree)
        times.extend(start+h*u)
        rows.extend(weights @ controls)
    if violations:
        quantity, peak = min(violations.items(), key=lambda item: item[1]["t"])
        raise PhaseTimingError({**peak, "quantity": quantity, "peaks": violations,
                                "interpolation": "controller_spline",
                                "duration_scale": max(p["ratio"]**(1. if key == "velocity" else .5)
                                                      for key, p in violations.items())})
    return times, np.asarray(rows)
