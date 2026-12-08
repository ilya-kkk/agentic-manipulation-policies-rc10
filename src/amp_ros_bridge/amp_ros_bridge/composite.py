"""Numerical helpers for conditional Cartesian contact previews; no robot commands."""
import numpy as np
from scipy.spatial.transform import Rotation

from .collision import between_fingers, pose_parts
from .gripper_model import GAP_CLOSED


def select_target(rows, tcp, fingers, world_ids):
    """Pad occupancy using only named, measured RGB-D candidates present in MoveIt."""
    origin, rotation = pose_parts(tcp)
    candidates = []
    for row in rows:
        oid = "col:" + row["id"]
        if oid not in world_ids or not between_fingers(tcp, fingers, row["centroid"], row["size"]):
            continue
        # Both faces must lie within the open aperture: width alone is insufficient
        # for an offset body. No tolerance beyond perception's 1.5 mm per face.
        center = (rotation.T @ (np.asarray(row["centroid"]) - origin))[1]
        width = np.abs(rotation[:, 1]) @ row["size"]
        left, right = center + width/2, -center + width/2
        if left <= 0 or right <= 0 or left > GAP_CLOSED/2 + fingers[0] + .0015 or right > GAP_CLOSED/2 + fingers[1] + .0015:
            continue
        stop = max(0., max(left, right) - GAP_CLOSED/2)
        candidates.append((oid, min(stop, max(fingers))))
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
    for label, values, limits, stamps in (("velocity", speed, velocity, times[1:]),
                                           ("acceleration", accel, acceleration, times)):
        limits = np.broadcast_to(limits, values.shape)
        for i, j in zip(*np.where(np.abs(values) > limits)):
            violations.append((float(stamps[i]), label, joints[j], float(values[i, j]), float(limits[i, j])))
    if not violations:
        return {}
    t, quantity, joint, value, limit = min(violations)
    factor = max(np.max(np.abs(speed)/velocity), np.sqrt(np.max(np.abs(accel)/acceleration)))
    return {"t": t, "quantity": quantity, "joint": joint, "value": value, "limit": limit,
            "duration_scale": float(factor)}


class PhaseTimingError(ValueError):
    def __init__(self, detail):
        super().__init__("phase stop exceeds joint speed or acceleration limits")
        self.detail = detail
