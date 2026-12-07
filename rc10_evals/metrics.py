"""Physical measurements. None means the quantity was not measured."""

from __future__ import annotations

import math

from rc10_evals.thresholds import SceneGeometry, geometry
from rc10_evals.types import ObjectPose, OutcomeMeasurement


def rotate(quaternion: tuple[float, float, float, float], vector: tuple[float, float, float]):
    qx, qy, qz, w = quaternion
    tx = 2 * (qy * vector[2] - qz * vector[1])
    ty = 2 * (qz * vector[0] - qx * vector[2])
    tz = 2 * (qx * vector[1] - qy * vector[0])
    return (
        vector[0] + w * tx + (qy * tz - qz * ty),
        vector[1] + w * ty + (qz * tx - qx * tz),
        vector[2] + w * tz + (qx * ty - qy * tx),
    )


def orientation_error(left, right) -> float:
    dot = abs(sum(a * b for a, b in zip(left, right)))
    dot = min(1.0, max(0.0, dot))
    return 2 * math.acos(dot)


def outside_aabb(point, low, high) -> float:
    squares = 0.0
    for value, lower, upper in zip(point, low, high):
        if value < lower:
            delta = lower - value
        elif value > upper:
            delta = value - upper
        else:
            delta = 0.0
        squares += delta * delta
    return math.sqrt(squares)


def cube_corners(position, orientation, half: float):
    corners = []
    for sx in (-half, half):
        for sy in (-half, half):
            for sz in (-half, half):
                rotated = rotate(orientation, (sx, sy, sz))
                corners.append(tuple(origin + offset for origin, offset in zip(position, rotated)))
    return corners


def container_deviation(outcome: OutcomeMeasurement, scene: SceneGeometry | None = None):
    """Return (meters outside the inner bin, in_container).

    in_container is None when the object pose was not measured.
    """

    scene = scene or geometry()
    position = outcome.object_position_m
    orientation = outcome.object_orientation_xyzw
    if position is None or orientation is None:
        return None, None
    half = scene.cube_size_m / 2
    outside = max(
        outside_aabb(corner, scene.container_lo, scene.container_hi)
        for corner in cube_corners(position, orientation, half)
    )
    return outside, outside <= scene.max_outside_m


def still_held(outcome: OutcomeMeasurement, scene: SceneGeometry | None = None):
    """Whether this object is still in the gripper.

    An open or empty-closed gap is enough to say the 4 cm cube is not held.
    A gap inside the pinch band also needs the TCP distance. Missing inputs
    stay None so a pass cannot assume the object was released.
    """

    scene = scene or geometry()
    gap = outcome.finger_gap_m
    if gap is None:
        return None
    if gap < scene.pinch_gap_min_m or gap > scene.pinch_gap_max_m:
        return False
    if outcome.object_position_m is None or outcome.tcp_position_m is None:
        return None
    distance = math.dist(outcome.object_position_m, outcome.tcp_position_m)
    return distance <= scene.still_held_tcp_distance_m


def pose_errors(expected: dict[str, ObjectPose], measured: dict[str, ObjectPose | None]):
    position_error = {}
    orientation_error_rad = {}
    for name, pose in expected.items():
        got = measured.get(name)
        if got is None:
            position_error[name] = None
            orientation_error_rad[name] = None
            continue
        position_error[name] = math.dist(pose.position, got.position)
        orientation_error_rad[name] = orientation_error(pose.orientation, got.orientation)
    return position_error, orientation_error_rad


def within_reset_tolerance(position_error, orientation_error, scene: SceneGeometry | None = None) -> bool:
    scene = scene or geometry()
    if not position_error or not orientation_error:
        return False
    for name, error in position_error.items():
        angle = orientation_error.get(name)
        if error is None or angle is None:
            return False
        if error > scene.reset_position_tolerance_m or angle > scene.reset_orientation_tolerance_rad:
            return False
    return True
