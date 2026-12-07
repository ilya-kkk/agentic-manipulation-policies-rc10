"""Read-only camera check against Gazebo poses and /truth.

This file is the calibration evaluator. The perception package does not import it.
It does not command the arm. A still arm is not a dynamic measurement.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

CAMERAS = {
    "wrist": ("/wrist_camera", "wrist_camera_link", "wrist_camera_optical_frame", "wrist_camera"),
    "j1_mount": ("/j1_camera", "j1_camera_link", "j1_camera_optical_frame", "j1_camera"),
    "scene": ("/camera", "camera_link", "camera_optical_frame", "camera"),
}
TRUTH = ("cube_red", "cube_green", "cube_blue")
GZ = "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
STATIC_MM = 5.0
DYNAMIC_MM = 10.0


def quat_angle_deg(a, b):
    dot = abs(float(np.dot(np.asarray(a, np.float64), np.asarray(b, np.float64))))
    dot = min(1.0, dot)
    return math.degrees(2.0 * math.acos(dot))


def parse_poses(text):
    poses = {}
    current = None
    section = None
    for line in text.splitlines():
        stripped = line.strip()
        if stripped == "pose {":
            current = {"position": {}, "orientation": {}}
            section = None
            continue
        if current is None:
            continue
        if stripped.startswith("name:"):
            current["name"] = stripped.split(":", 1)[1].strip().strip('"')
        elif stripped == "position {":
            section = "position"
        elif stripped == "orientation {":
            section = "orientation"
        elif stripped == "}":
            if section is not None:
                section = None
            else:
                if current.get("name"):
                    poses[current["name"]] = current
                current = None
        elif section and ":" in stripped:
            key, value = stripped.split(":", 1)
            current[section][key.strip()] = float(value)
    return poses


def pose_vector(pose):
    pos = pose["position"]
    ori = pose["orientation"]
    return (np.array([pos.get("x", 0.0), pos.get("y", 0.0), pos.get("z", 0.0)]),
            np.array([ori.get("x", 0.0), ori.get("y", 0.0), ori.get("z", 0.0), ori.get("w", 1.0)]))


def gz_poses():
    env = os.environ.copy()
    env["GZ_PARTITION"] = "rc10"
    out = subprocess.check_output(
        [GZ, "topic", "-e", "-t", "/world/workcell/pose/info", "-n", "1"],
        env=env, text=True, timeout=8)
    return parse_poses(out)


def matrix_from_tf(transform):
    t = transform.translation
    q = transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = (t.x, t.y, t.z)
    return pose, np.array([x, y, z, w])


class Probe(Node):
    def __init__(self):
        super().__init__("perception_calibration_probe")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.depth = {}
        self.info = {}
        self.truth = {}
        self.joints = None
        for name, (prefix, _link, _optical, _model) in CAMERAS.items():
            self.create_subscription(Image, f"{prefix}/depth/image_raw",
                                     lambda msg, name=name: self.depth.__setitem__(name, msg),
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, f"{prefix}/color/camera_info",
                                     lambda msg, name=name: self.info.__setitem__(name, msg),
                                     qos_profile_sensor_data)
        for name in TRUTH:
            self.create_subscription(PoseStamped, f"/truth/{name}",
                                     lambda msg, name=name: self.truth.__setitem__(name, msg), 10)
        from sensor_msgs.msg import JointState
        self.create_subscription(JointState, "/joint_states",
                                 lambda msg: setattr(self, "joints", msg), qos_profile_sensor_data)

    def lookup(self, frame):
        got = self.buffer.lookup_transform("world", frame, rclpy.time.Time())
        return matrix_from_tf(got.transform)


def depth_array(msg):
    if msg.encoding == "32FC1":
        values = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    elif msg.encoding == "16UC1":
        values = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width).astype(np.float32) / 1000.0
    else:
        raise ValueError(msg.encoding)
    return np.array(values, copy=True)


def surface_error_mm(point, center, half=0.02):
    delta = np.abs(np.asarray(point) - np.asarray(center)) - half
    outside = float(np.linalg.norm(np.maximum(delta, 0.0)))
    if np.all(delta <= 0):
        return float(-delta.max() * 1000.0)
    return outside * 1000.0


def main():
    rclpy.init()
    node = Probe()
    deadline = time.time() + 8.0
    while time.time() < deadline and (len(node.depth) < 3 or len(node.info) < 3 or len(node.truth) < 1):
        rclpy.spin_once(node, timeout_sec=0.1)
    samples = []
    joint_samples = []
    for _ in range(4):
        end = time.time() + 0.4
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        poses = gz_poses()
        row = {}
        for name, (_prefix, link, _optical, model) in CAMERAS.items():
            try:
                tf_pose, quat = node.lookup(link)
            except Exception as exc:
                row[name] = {"status": "NOT RUN", "reason": f"tf {link}: {exc}"}
                continue
            gz = poses.get(model)
            if gz is None:
                row[name] = {"status": "NOT RUN", "reason": f"no gazebo pose {model}"}
                continue
            position, orientation = pose_vector(gz)
            row[name] = {
                "position_error_mm": float(np.linalg.norm(tf_pose[:3, 3] - position) * 1000.0),
                "rotation_error_deg": quat_angle_deg(quat, orientation),
                "tf_m": tf_pose[:3, 3].tolist(),
                "gazebo_m": position.tolist(),
            }
        samples.append(row)
        if node.joints is not None:
            joint_samples.append([float(v) for v in node.joints.position])
    objects = []
    for camera, (_prefix, _link, optical, _model) in CAMERAS.items():
        if camera not in node.depth or camera not in node.info:
            objects.append({"camera": camera, "status": "NOT RUN", "reason": "no depth or camera_info"})
            continue
        try:
            pose, _quat = node.lookup(optical)
        except Exception as exc:
            objects.append({"camera": camera, "status": "NOT RUN", "reason": str(exc)})
            continue
        depth = depth_array(node.depth[camera])
        k = np.asarray(node.info[camera].k, np.float64).reshape(3, 3)
        for name in TRUTH:
            msg = node.truth.get(name)
            if msg is None:
                objects.append({"camera": camera, "object": name, "status": "NOT RUN", "reason": "no truth pose"})
                continue
            center = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            local = (center - pose[:3, 3]) @ pose[:3, :3]
            if local[2] <= 0.05:
                objects.append({"camera": camera, "object": name, "status": "not_visible", "reason": "behind camera"})
                continue
            u = k[0, 0] * local[0] / local[2] + k[0, 2]
            v = k[1, 1] * local[1] / local[2] + k[1, 2]
            ui, vi = int(round(u)), int(round(v))
            if not (0 <= ui < depth.shape[1] and 0 <= vi < depth.shape[0]):
                objects.append({"camera": camera, "object": name, "status": "not_visible", "reason": "outside image"})
                continue
            z = float(depth[vi, ui])
            if not math.isfinite(z) or z <= 0.04:
                objects.append({"camera": camera, "object": name, "status": "not_visible",
                                "reason": "no depth at the projected pixel", "pixel": [ui, vi]})
                continue
            ray = np.array([(u - k[0, 2]) / k[0, 0] * z, (v - k[1, 2]) / k[1, 1] * z, z])
            point = pose[:3, :3] @ ray + pose[:3, 3]
            objects.append({
                "camera": camera, "object": name, "status": "measured",
                "surface_error_mm": surface_error_mm(point, center),
                "center_distance_mm": float(np.linalg.norm(point - center) * 1000.0),
                "pixel": [ui, vi], "depth_m": z,
            })
    motion_mm = None
    if len(joint_samples) >= 2:
        delta = np.max(np.abs(np.asarray(joint_samples[-1]) - np.asarray(joint_samples[0])))
        motion_mm = float(delta)
    measured = [item for item in objects if item.get("status") == "measured"]
    errors = [item["surface_error_mm"] for item in measured]
    pose_errors = [sample[name]["position_error_mm"]
                   for sample in samples for name in sample
                   if "position_error_mm" in sample[name]]
    result = {
        "kind": "live_read_only",
        "commanded_motion": False,
        "joint_position_max_abs_delta_rad": motion_mm,
        "dynamic": "NOT RUN" if motion_mm is None or motion_mm < 0.01 else "arm moved during the sample; see pose samples",
        "static_criterion_mm": STATIC_MM,
        "dynamic_criterion_mm": DYNAMIC_MM,
        "threshold_adjusted_after_measurement": False,
        "suggested_threshold_mm": None,
        "within_static_criterion": None,
        "within_dynamic_criterion": None,
        "camera_follow_pose_error_mm": {
            "samples": samples,
            "max_mm": None if not pose_errors else max(pose_errors),
            "mean_mm": None if not pose_errors else float(np.mean(pose_errors)),
        },
        "control_object_surface_mm": {
            "count": len(errors),
            "max_mm": None if not errors else max(errors),
            "mean_mm": None if not errors else float(np.mean(errors)),
            "values_mm": errors,
        },
        "objects": objects,
        "note": ("Camera follow error compares Gazebo model pose with the ROS camera-link TF "
                 "that follow_cameras copies. It is not an optical-frame error. "
                 "Control-object error is the distance from a back-projected depth pixel to the "
                 "surface of the 40 mm truth cube. The perception package does not read /truth."),
    }
    if pose_errors:
        result["within_static_criterion"] = bool(max(pose_errors) <= STATIC_MM)
    print(json.dumps(result))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
