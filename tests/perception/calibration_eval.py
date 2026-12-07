"""Independent calibration math. Perception does not import this module.

Gazebo /truth and model poses are read only by ``live``, and only when that
command is explicitly requested. A synthetic round trip is not a robot
calibration and does not satisfy the 5 mm / 10 mm criteria.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

STATIC_CRITERION_MM = 5.0
DYNAMIC_CRITERION_MM = 10.0


def _pose(eye, forward):
    forward = np.asarray(forward, np.float64)
    forward = forward / np.linalg.norm(forward)
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(forward, up)
    right = right / np.linalg.norm(right)
    down = np.cross(forward, right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack((right, down, forward))
    pose[:3, 3] = np.asarray(eye, np.float64)
    return pose


def project(points, pose, k):
    local = (np.asarray(points, np.float64) - pose[:3, 3]) @ pose[:3, :3]
    pixels = local @ k.T
    return pixels[:, :2] / pixels[:, 2:3], local[:, 2]


def backproject(pixels, depth, pose, k):
    pixels = np.asarray(pixels, np.float64)
    depth = np.asarray(depth, np.float64)
    rays = np.column_stack((
        (pixels[:, 0] - k[0, 2]) / k[0, 0] * depth,
        (pixels[:, 1] - k[1, 2]) / k[1, 1] * depth,
        depth))
    return rays @ pose[:3, :3].T + pose[:3, 3]


def _distribution(errors_mm):
    errors = np.asarray(errors_mm, np.float64)
    return {
        "count": int(errors.size),
        "mean_mm": float(errors.mean()),
        "p50_mm": float(np.percentile(errors, 50)),
        "p95_mm": float(np.percentile(errors, 95)),
        "max_mm": float(errors.max()),
    }


def synthetic():
    """Numerical project/back-project round trip. Not a measurement of the robot."""
    k = np.array([[400.0, 0.0, 320.0], [0.0, 400.0, 240.0], [0.0, 0.0, 1.0]])
    pose = _pose((1.2, -0.2, 0.9), (-0.5, 0.2, -0.6))
    grid = np.array([[x, y, 0.30] for x in np.linspace(0.5, 0.9, 8) for y in np.linspace(-0.2, 0.2, 5)])
    pixels, depth = project(grid, pose, k)
    restored = backproject(pixels, depth, pose, k)
    errors = np.linalg.norm(restored - grid, axis=1) * 1000.0
    cloud_a = restored
    cloud_b = backproject(pixels + 0.0, depth, pose, k)
    cloud_delta = np.linalg.norm(cloud_a - cloud_b, axis=1) * 1000.0
    return {
        "kind": "synthetic_roundtrip",
        "not_a_robot_calibration": True,
        "criteria_unchanged": {"static_mm": STATIC_CRITERION_MM, "dynamic_mm": DYNAMIC_CRITERION_MM},
        "threshold_adjusted_after_measurement": False,
        "within_static_criterion": None,
        "within_dynamic_criterion": None,
        "reason": "no physical or Gazebo camera was observed; the round trip only checks the evaluator's own pinhole math",
        "suggested_threshold_mm": None,
        "pixel_from_3d_and_back_mm": _distribution(errors),
        "repeated_cloud_mm": _distribution(cloud_delta),
        "tcp_mm": None,
        "control_object_mm": None,
        "wrist_motion_mm": None,
        "j1_motion_mm": None,
    }


def live():
    """Placeholder invoked only by the live command. The implementation is added when a lock is held."""
    return {
        "kind": "live",
        "status": "NOT RUN",
        "reason": "live() was not given a running measurement; the caller records why",
        "criteria_unchanged": {"static_mm": STATIC_CRITERION_MM, "dynamic_mm": DYNAMIC_CRITERION_MM},
        "threshold_adjusted_after_measurement": False,
        "within_static_criterion": None,
        "within_dynamic_criterion": None,
        "suggested_threshold_mm": None,
    }


def main(argv):
    mode = argv[1] if len(argv) > 1 else "synthetic"
    if mode != "synthetic":
        print("live Gazebo calibration is a separate command and was not started", file=sys.stderr)
        return 2
    payload = synthetic()
    out = Path("artifacts/spatial-perception/calibration")
    out.mkdir(parents=True, exist_ok=True)
    (out / "synthetic.json").write_text(json.dumps(payload, indent=2) + "\n")
    print(json.dumps({"max_mm": payload["pixel_from_3d_and_back_mm"]["max_mm"],
                      "within_static_criterion": payload["within_static_criterion"]}))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
