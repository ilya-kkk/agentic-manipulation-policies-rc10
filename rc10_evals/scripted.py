"""Sensor-driven transfer used only inside this package.

Waypoints are motion offsets. They are not the pass threshold, and this
function does not return an evaluation result.
"""

from __future__ import annotations

from rc10_evals.thresholds import geometry


APPROACH_CLEARANCE_M = 0.18
DESCEND_CLEARANCE_M = 0.014
LIFT_CLEARANCE_M = 0.16
RIM_CLEARANCE_M = 0.12
WRIST_DOWN_XYZW = (1.0, 0.0, 0.0, 0.0)


def run_scripted_transfer(object_id: str, detections, client) -> dict:
    report = {
        "executor": "scripted-sdk",
        "note": "runtime record only; not an evaluation result",
    }
    if client is None:
        return {
            "runtime_status": "failed",
            "termination_reason": "no motion client",
            "agent_report": report,
        }
    detection = _detection(object_id, detections)
    if detection is None:
        return {
            "runtime_status": "failed",
            "termination_reason": "no sensor detection",
            "agent_report": report,
        }
    position = detection
    drop = _drop_above_container()
    client.open_gripper()
    client.move_tcp(
        (position[0], position[1], position[2] + APPROACH_CLEARANCE_M), WRIST_DOWN_XYZW,
    )
    client.move_tcp(
        (position[0], position[1], position[2] + DESCEND_CLEARANCE_M), WRIST_DOWN_XYZW,
    )
    client.close_gripper()
    client.move_tcp(
        (position[0], position[1], position[2] + LIFT_CLEARANCE_M), WRIST_DOWN_XYZW,
    )
    client.move_tcp(drop, WRIST_DOWN_XYZW)
    client.open_gripper()
    report["sensor_position_m"] = position
    return {
        "runtime_status": "completed",
        "termination_reason": "executor_finished",
        "agent_report": report,
    }


def _detection(object_id, detections):
    if not detections:
        return None
    for item in detections:
        if not isinstance(item, dict) or item.get("object_id") != object_id:
            continue
        position = item.get("position_m")
        if not isinstance(position, (list, tuple)) or len(position) != 3:
            continue
        numbers = []
        for value in position:
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                return None
            numbers.append(float(value))
        return tuple(numbers)
    return None


def _drop_above_container():
    scene = geometry()
    center_x = (scene.container_lo[0] + scene.container_hi[0]) / 2
    center_y = (scene.container_lo[1] + scene.container_hi[1]) / 2
    return (center_x, center_y, scene.container_hi[2] + RIM_CLEARANCE_M)
