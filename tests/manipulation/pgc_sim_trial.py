#!/usr/bin/env python3
"""Gazebo checks for the PGC-140-50 jaw. Oracle poses are for this trial only."""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from tf2_ros import Buffer, TransformListener

from rc10_examples.client import ARM, FINGERS, RC10, box
from amp_ros_bridge.gripper_model import jaw_gap

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "artifacts" / "pgc-140-50"
FRAMES = (
    "base_link", "flange", "tool0", "tcp", "left_finger", "right_finger",
    "wrist_camera_optical_frame", "j1_camera_optical_frame", "camera_optical_frame",
)
CAMERAS = {
    "wrist": "/wrist_camera/color/image_raw",
    "j1_mount": "/j1_camera/color/image_raw",
    "scene": "/camera/color/image_raw",
}


class Probe(Node):
    def __init__(self):
        super().__init__("pgc_trial")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.joints = None
        self.images = {}
        self.cubes = {}
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        for name, topic in CAMERAS.items():
            self.create_subscription(Image, topic, lambda msg, name=name: self._image(name, msg), 10)
        for color in ("red", "green", "blue"):
            self.create_subscription(
                PoseStamped, f"/truth/cube_{color}",
                lambda msg, color=color: self._cube(color, msg), 10)

    def _joints(self, msg):
        self.joints = msg

    def _image(self, name, msg):
        self.images[name] = msg

    def _cube(self, color, msg):
        self.cubes[color] = msg


def spin_until(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def positions(msg):
    return dict(zip(msg.name, msg.position))


def efforts(msg):
    if not msg.effort or len(msg.effort) != len(msg.name):
        return {}
    return dict(zip(msg.name, msg.effort))


def sample_fingers(robot):
    state = robot.get_robot_state().joint_state
    pos = positions(state)
    effort = efforts(state)
    gap, total = jaw_gap(tuple(pos[name] for name in FINGERS))
    return {
        "pgc_finger": pos[FINGERS[0]],
        "pgc_finger_mimic": pos[FINGERS[1]],
        "symmetry_error_m": abs(pos[FINGERS[0]] - pos[FINGERS[1]]),
        "gap_m": gap,
        "joint_sum_m": total,
        "effort_n": {name: effort.get(name) for name in FINGERS},
    }


def save_image(name, msg):
    import cv2
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if data.shape[2] == 4:
        data = data[:, :, :3]
    path = OUT / f"camera_{name}.png"
    if msg.encoding.lower() in ("rgb8", "rgba8"):
        data = cv2.cvtColor(data, cv2.COLOR_RGB2BGR)
    cv2.imwrite(str(path), data)
    return {"path": str(path.relative_to(ROOT)), "std": float(data.std()),
            "width": int(msg.width), "height": int(msg.height), "encoding": msg.encoding}


def downward(x, y, z):
    pose = PoseStamped()
    pose.header.frame_id = "world"
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = float(z)
    pose.pose.orientation.x = 1.0
    pose.pose.orientation.w = 0.0
    return pose


def move_tcp(robot, x, y, z):
    seed = dict(zip(ARM, [2.5, 0.1, 1.7, 0.1, -1.57, 1.0]))
    robot.execute_plan(robot.plan_joints(robot.ik(downward(x, y, z), seed)))
    actual = robot.get_tcp_pose().pose.position
    error = float(np.linalg.norm([actual.x - x, actual.y - y, actual.z - z]))
    return {"target": [x, y, z], "actual": [actual.x, actual.y, actual.z], "error_m": error}


def cube_xyz(node, color):
    pose = node.cubes[color].pose.position
    return [pose.x, pose.y, pose.z]


def cube_stamp(node, color):
    stamp = node.cubes[color].header.stamp
    return (stamp.sec, stamp.nanosec)


def fresh_cube(node, color, previous, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if cube_stamp(node, color) != previous:
            return cube_xyz(node, color), cube_stamp(node, color)
    return cube_xyz(node, color), cube_stamp(node, color)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    robot = RC10(use_sim_time=True)
    node = Probe()
    buffer = Buffer()
    TransformListener(buffer, node)
    report = {"sections": {}}
    try:
        if not spin_until(node, lambda: node.joints is not None and set(FINGERS).issubset(node.joints.name), 60):
            raise TimeoutError("gripper joints were not published")
        frames = {}
        for frame in FRAMES:
            deadline = time.monotonic() + 15
            got = None
            while time.monotonic() < deadline and got is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                try:
                    got = buffer.lookup_transform("world", frame, rclpy.time.Time())
                except Exception:
                    got = None
            if got is None:
                frames[frame] = None
            else:
                t = got.transform.translation
                frames[frame] = [t.x, t.y, t.z]
        tcp = frames.get("tcp")
        tool = frames.get("tool0")
        tcp_offset = None if tcp is None or tool is None else float(np.linalg.norm(np.subtract(tcp, tool)))
        images = {}
        if spin_until(node, lambda: set(CAMERAS).issubset(node.images), 30):
            for name in CAMERAS:
                images[name] = save_image(name, node.images[name])
        report["sections"]["geometry"] = {
            "frames": frames,
            "tcp_to_tool_m": tcp_offset,
            "cameras": images,
            "status": "PASS" if all(frames.values()) and tcp_offset and abs(tcp_offset - 0.1235) < 0.01
            and all(item.get("std", 0) > 2 for item in images.values()) else "FAIL",
        }

        cycles = []
        for index in range(10):
            started = time.monotonic()
            robot.close_gripper(0.0)
            time.sleep(0.4)
            closed = sample_fingers(robot)
            robot.open_gripper()
            time.sleep(0.4)
            opened = sample_fingers(robot)
            cycles.append({"index": index, "closed": closed, "opened": opened,
                           "seconds": time.monotonic() - started})
        symmetry = [max(row["closed"]["symmetry_error_m"], row["opened"]["symmetry_error_m"]) for row in cycles]
        report["sections"]["cycles"] = {
            "cycles": cycles,
            "max_symmetry_error_m": max(symmetry),
            "open_gap_m": [row["opened"]["gap_m"] for row in cycles],
            "closed_gap_m": [row["closed"]["gap_m"] for row in cycles],
            "status": "PASS" if max(symmetry) <= 0.001 and min(row["opened"]["gap_m"] for row in cycles) > 0.045
            and max(row["closed"]["gap_m"] for row in cycles) < 0.008 else "FAIL",
        }
        plot_cycles(cycles)

        hold = grasp_and_carry(robot, node)
        report["sections"]["hold_and_transfer"] = hold
        report["sections"]["empty_close"] = empty_and_miss(robot, node)
    except Exception as exc:
        report["error"] = repr(exc)
    finally:
        robot.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    (OUT / "sim_trial.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({key: value.get("status") if isinstance(value, dict) else value
                      for key, value in report.get("sections", {}).items()}, indent=2))
    if report.get("error"):
        print(report["error"])
        raise SystemExit(1)


def plot_cycles(cycles):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axis = plt.subplots(figsize=(8, 3.5))
    closed = [row["closed"]["gap_m"] * 1000 for row in cycles]
    opened = [row["opened"]["gap_m"] * 1000 for row in cycles]
    error = [row["closed"]["symmetry_error_m"] * 1000 for row in cycles]
    axis.plot(closed, label="closed gap mm")
    axis.plot(opened, label="open gap mm")
    axis.plot(error, label="closed symmetry error mm")
    axis.set_xlabel("cycle")
    axis.legend()
    figure.tight_layout()
    figure.savefig(OUT / "cycles.png")
    plt.close(figure)


def allow_finger_contact(robot, name, allow):
    from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    request = GetPlanningScene.Request()
    request.components.components = 128
    acm = robot.call(GetPlanningScene, "/get_planning_scene", request).scene.allowed_collision_matrix
    for entry in (name, "left_finger", "right_finger", "tool0", "wrist_camera_link", "<octomap>"):
        if entry not in acm.entry_names:
            acm.entry_names.append(entry)
            for row in acm.entry_values:
                row.enabled.append(False)
            acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
    fingers = ("left_finger", "right_finger")
    for finger in fingers:
        j = acm.entry_names.index(finger)
        for other in (name, "<octomap>"):
            i = acm.entry_names.index(other)
            acm.entry_values[i].enabled[j] = allow
            acm.entry_values[j].enabled[i] = allow
    camera = acm.entry_names.index("wrist_camera_link")
    cloud = acm.entry_names.index("<octomap>")
    acm.entry_values[camera].enabled[cloud] = allow
    acm.entry_values[cloud].enabled[camera] = allow
    scene = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
    scene.robot_state.is_diff = True
    if not robot.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=scene)).success:
        raise RuntimeError("finger contact update failed")


def grasp_and_carry(robot, node):
    if "red" not in node.cubes:
        spin_until(node, lambda: "red" in node.cubes, 10)
    start = cube_xyz(node, "red")
    pose = node.cubes["red"].pose
    robot.apply([box("cube_red", [0.04, 0.04, 0.04], pose)])
    robot.open_gripper()
    hover = move_tcp(robot, start[0], start[1], start[2] + 0.14)
    allow_finger_contact(robot, "cube_red", True)
    pinch = move_tcp(robot, start[0], start[1], start[2] + 0.02)
    shifted = cube_xyz(node, "red")
    if float(np.hypot(shifted[0] - start[0], shifted[1] - start[1])) > 0.008:
        pinch = move_tcp(robot, shifted[0], shifted[1], shifted[2] + 0.02)
        start = shifted
    robot.close_gripper(0.0)
    time.sleep(0.5)
    closed = sample_fingers(robot)
    lift = move_tcp(robot, start[0], start[1], start[2] + 0.12)
    held_samples = []
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        held_samples.append({**sample_fingers(robot), "cube": cube_xyz(node, "red")})
    after_hold = cube_xyz(node, "red")
    hold_stamp = cube_stamp(node, "red")
    target = [start[0] + 0.35, start[1], start[2] + 0.12]
    carried = move_tcp(robot, *target)
    after_move, move_stamp = fresh_cube(node, "red", hold_stamp)
    travel = float(np.linalg.norm(np.subtract(after_move[:2], start[:2])))
    robot.open_gripper()
    time.sleep(1.0)
    released, _stamp = fresh_cube(node, "red", move_stamp, timeout=2.0)
    fingers_after = sample_fingers(robot)
    lifted = after_hold[2] - start[2] > 0.08
    stayed = abs(after_hold[0] - start[0]) < 0.03 and abs(after_hold[1] - start[1]) < 0.03
    synced = max(row["symmetry_error_m"] for row in held_samples) <= 0.001
    moved = travel >= 0.30 and abs(after_move[2] - after_hold[2]) < 0.04
    dropped = released[2] < after_move[2] - 0.03
    return {
        "start_cube": start,
        "hover": hover,
        "pinch": pinch,
        "closed": closed,
        "lift": lift,
        "after_hold": after_hold,
        "carried_tcp": carried,
        "after_move": after_move,
        "released": released,
        "fingers_open": fingers_after,
        "horizontal_travel_m": travel,
        "max_symmetry_during_hold_m": max(row["symmetry_error_m"] for row in held_samples),
        "status": "PASS" if lifted and stayed and synced and moved and dropped else "FAIL",
        "checks": {"lifted": lifted, "stayed": stayed, "synced": synced, "moved": moved, "dropped": dropped},
    }


def empty_and_miss(robot, node):
    before = cube_xyz(node, "red")
    move_tcp(robot, before[0] + 0.22, before[1] + 0.12, before[2] + 0.18)
    robot.close_gripper(0.0)
    empty = sample_fingers(robot)
    after = cube_xyz(node, "red")
    robot.open_gripper()
    cube_still = float(np.linalg.norm(np.subtract(before, after))) < 0.01
    closed_empty = empty["gap_m"] < 0.008 and empty["symmetry_error_m"] <= 0.001
    return {
        "empty": empty,
        "cube_before": before,
        "cube_after": after,
        "status": "PASS" if closed_empty and cube_still else "FAIL",
    }


if __name__ == "__main__":
    main()
