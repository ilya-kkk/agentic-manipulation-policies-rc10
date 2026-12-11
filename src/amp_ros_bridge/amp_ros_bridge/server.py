"""HTTP server that speaks the Apple AMP episode routes and drives RC10 through MoveIt.

The agent never receives a ROS node, a controller topic, or a Gazebo handle. Planning
uses the same services as rc10_examples.client.RC10, including its stale-plan checks.
Cartesian requests are sampled at the specified times and validated by MoveIt.
The RC10 free_space extension uses the MoveIt planner. Preview does not actuate.
"""
import io
import json
import os
import re
import threading
import traceback
import time
import uuid
import zlib
import struct
import secrets
import tempfile
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, DisplayTrajectory, PlanningScene, PlanningSceneComponents, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformException, TransformListener

from rc10_examples.client import (
    ARM, COMMAND_JOINTS, FINGER_OPEN, FINGERS, MASTER_JOINT, OCTOMAP_INDEX, MotionResult, Plan, RC10, box,
)

from . import ik as agent_ik
from .cartesian import gripper_bit, gripper_changes, gripper_track, motion_slices, point_derivatives, request_key, sample_path, slice_samples
from .collision_snapshot import CollisionAt, PredictedScene, check_configurations
from .composite import (PhaseTimingError, contact_geometry, controller_samples, select_target,
                        timing_violation, verification_boundary)
from .episode import EpisodeManager, LifecycleError, arm_drift
from .collision import between_fingers, finger_opening
from .gripper import (
    CLOSED_EMPTY, GRASP_CANDIDATE, GRASP_LOST, GRIP_WINDOW, HOLDING_CONFIRMED,
    LIFT_CLEAR_M, GripperManager, GripperSample,
)
from .gripper_backend import SimGripperBackend
from .gripper_motion import (
    CONTACT_TOLERANCE_M, POSITION_TOLERANCE_M, endpoint_reached,
    require_gripper_target, span_single_point,
)
from rc10_examples.goals import trajectory_goal_record
from .gripper_model import (
    CLOSED_EMPTY_READING, DEFAULT_FORCE_N, FINGER_VELOCITY_M_S, HELD_BELOW, PAD_LINKS, STROKE_M, normalized_reading,
)
from .motion import activity_after_stop, below_resolution_message, classify_motion, confirm_stop, fresh_joint_window
from .observed_bounds import resolve_observed_bounds
from .planning_scene import PlanningSceneSynchronizer, UNSET
from .plans import CONSUMED, CANCELLED, FAILED, INVALIDATED, PlanRecord, PlanRegistry
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.serialization import serialize_message
import yaml
from collections import deque
from pathlib import Path
from xml.etree import ElementTree
from scipy.spatial.transform import Rotation

from .geometry import Geometry
from .perception import select_definition
from .record import SessionRecorder
from .runtime_identity import source_digest, source_identity
from .wire import encode

CAMERAS = {
    "wrist": ("/wrist_camera", "wrist_camera_optical_frame", "wrist"),
    "j1_mount": ("/j1_camera", "j1_camera_optical_frame", "scene"),
    "scene": ("/camera", "camera_optical_frame", "scene"),
}
OPEN = FINGER_OPEN
CONTROL_KEY = Path(os.environ.get("RC10_CONTROL_KEY_FILE", "/run/rc10-control/key"))
MAX_MOTIONS = int(os.environ.get("AMP_MAX_MOTION_COMMANDS", "50"))


def optional_duration(body):
    """Duration bounds follow Apple's stationary motion routes."""
    duration = body.get("duration")
    if duration is None:
        return None
    if (isinstance(duration, bool) or not isinstance(duration, (int, float))
            or not np.isfinite(duration) or not 1e-6 <= duration <= 60):
        raise ValueError("duration must be a finite number in [1e-6, 60] seconds")
    return float(duration)


def png(rgb):
    height, width = rgb.shape[:2]
    raw = b"".join(b"\x00" + np.ascontiguousarray(rgb[y]).tobytes() for y in range(height))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 1)) + chunk(b"IEND", b"")


def jpeg(rgb, quality=70):
    import cv2
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                           [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("jpeg encode failed")
    return buf.tobytes()


def depth_png(values):
    small = values[::2, ::2]
    span = np.clip(small, 0.05, 2.0)
    tone = (span - 0.05) / 1.95
    red = np.clip(1.5 - np.abs(tone - 0.75) * 2.2, 0, 1)
    green = np.clip(1.5 - np.abs(tone - 0.45) * 2.2, 0, 1)
    blue = np.clip(1.5 - np.abs(tone - 0.15) * 2.2, 0, 1)
    rgb = (np.stack([red, green, blue], axis=-1) * 255).astype(np.uint8)
    rgb[small <= 0.04] = 12
    return png(np.ascontiguousarray(rgb))


def quat_matrix(x, y, z, w):
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
        [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
    ], float)


def pose7_of(pose):
    q = pose.orientation
    p = pose.position
    return [p.x, p.y, p.z, q.w, q.x, q.y, q.z]


def pose_of(values):
    x, y, z, qw, qx, qy, qz = (float(v) for v in values)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
    return pose


def issue(kind, message):
    return {"severity": "error", "kind": kind, "message": message}


def ros_time(stamp):
    if getattr(stamp, "sec", 0) or getattr(stamp, "nanosec", 0):
        return rclpy.time.Time(seconds=int(stamp.sec), nanoseconds=int(stamp.nanosec))
    return rclpy.time.Time()


class Bridge:
    def __init__(self):
        self.robot = RC10(use_sim_time=True)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.robot, spin_thread=False)
        self.frames = {}
        self.infos = {}
        self.image_pairs = {}
        self.pair_buffers = {n: {} for n in CAMERAS}
        self.pair_history = {n: deque(maxlen=10) for n in CAMERAS}
        self.joint_history = deque(maxlen=400)
        self.joint_arrivals = deque(maxlen=400)
        self.observations = {}
        self.capture_after_ns = 0
        self.perception_lock = threading.RLock()
        self.frame_lock = threading.Lock()
        self.joints = None
        self.lifecycle_lock = threading.Lock()
        self.registry = PlanRegistry(ttl=float(os.environ.get("AMP_PLAN_TTL_S", "60")))
        self.episodes = EpisodeManager()
        self.motion_epoch = 0
        self.attached_id = None
        self._held_geometry = None
        self._grasp_reference = None
        self._grasp_readings = deque(maxlen=32)
        self._seen_collision = set()
        # Sensor-derived world boxes; separate from current visible points.
        self._world_bounds = {}
        self._kept_collision = set()
        self._static_table_top_z = None
        self._collision_swept = False
        self._spatial_session = None
        self._scenes = None
        self._grippers = None
        self.gripper_backend = SimGripperBackend()
        self.gripper_backend.initialize()
        self.perception_error = None
        self.motions = 0
        self.instruction = os.environ.get("AMP_INSTRUCTION", "")
        self.mode = "ready"
        self.planning_mode = os.environ.get("AMP_PLANNING_MODE", "AMP-compatible")
        if self.planning_mode not in ("AMP-compatible", "RC10-enhanced"):
            raise ValueError("AMP_PLANNING_MODE must be AMP-compatible or RC10-enhanced")
        self.runtime_identity = source_identity(Path("/ws"), self.planning_mode)
        self.last = {"kind": None, "status": "done", "n_steps": 0, "message": ""}
        self.objects = []
        self.agent_objects = []
        self.seq = 0
        self.held = None
        self.last_preview = None
        for name, (prefix, _frame, _role) in CAMERAS.items():
            self.robot.create_subscription(Image, f"{prefix}/color/image_raw",
                                           lambda msg, name=name: self._image(name, "rgb", msg),
                                           qos_profile_sensor_data)
            self.robot.create_subscription(Image, f"{prefix}/depth/image_raw",
                                           lambda msg, name=name: self._image(name, "depth", msg),
                                           qos_profile_sensor_data)
            for kind, stream in (("rgb", "color"), ("depth", "depth")):
                self.robot.create_subscription(
                    CameraInfo, f"{prefix}/{stream}/camera_info",
                    lambda msg, name=name, kind=kind: self.infos.__setitem__((name, kind), msg),
                    qos_profile_sensor_data)
        self.robot.create_subscription(JointState, "/joint_states", self._joints, qos_profile_sensor_data)
        self.robot.create_subscription(DisplayTrajectory, "/display_planned_path", self._display_topic, 10)
        self.activity = "idle"
        self.display = None
        self._urdf = None
        self.geometry = Geometry(self.description_xml(), "/ws/src/rc10_description")
        with open("/ws/src/rc10_moveit_config/config/joint_limits.yaml") as handle:
            limits = yaml.safe_load(handle)["joint_limits"]
        self.velocity = np.array([limits[n]["max_velocity"] for n in ARM])
        self.acceleration = np.array([limits[n]["max_acceleration"] for n in ARM])
        srdf = ElementTree.parse("/ws/src/rc10_moveit_config/config/rc10.srdf")
        ready = srdf.find(".//group_state[@name='ready'][@group='arm']")
        ready_values = {j.attrib["name"]: float(j.attrib["value"]) for j in ready.findall("joint")}
        self.ready = [ready_values[n] for n in ARM]
        self.arm_description = {"name": "arm", "joints": list(ARM),
                                "q_min": [self.geometry.limits[n][0] for n in ARM],
                                "q_max": [self.geometry.limits[n][1] for n in ARM],
                                "q_home": self.ready}
        self.started_mono = time.monotonic()
        self.episode_timeout = None
        self.episode_token = None
        self.scene_lock = threading.RLock()
        self.next_object_id = 1
        self.workspace_box = json.loads(os.environ.get("AMP_WORKSPACE_BOX", "[0.38,1.05,-0.48,0.48,0.30,0.70]"))
        self.perceived = False
        self.exclusions = []
        self.gripper_command = 0.0
        self.motion_lock = threading.Lock()
        self.motion_seconds = 0.
        self.max_motion_seconds = float(os.environ.get("AMP_MOTION_SECONDS", "120"))
        self.runtime_identity["bridge_configuration"] = {
            "max_motion_commands": MAX_MOTIONS, "max_motion_seconds": self.max_motion_seconds,
            "workspace_box": self.workspace_box, "plan_ttl_s": self.registry.ttl}
        self._png = {}
        self._png_token = {}
        self._cam_times = {}
        self._cam_size = {}
        self._seen_camera = {}
        self._depth_until = {}
        self._encoder = threading.Thread(target=self._encode_loop, daemon=True)
        self._encoder.start()
        self.recorder = SessionRecorder(self)

    def _joints(self, msg):
        stamp = ros_time(msg.header.stamp).nanoseconds
        with self.frame_lock:
            if self.joint_history and stamp < self.joint_history[-1][0]:
                self.joint_history.clear()
                self.observations.clear()
                self.image_pairs.clear()
                self.capture_after_ns = stamp
                self.perceived = False
                for pending in (*self.pair_buffers.values(), *self.pair_history.values()):
                    pending.clear()
            self.joint_history.append((stamp, dict(zip(msg.name, msg.position))))
            velocity = {}
            if msg.velocity and len(msg.velocity) == len(msg.name):
                velocity = {name: float(value) for name, value in zip(msg.name, msg.velocity)}
            effort = None
            if msg.effort and len(msg.effort) == len(msg.name):
                effort = {name: float(value) for name, value in zip(msg.name, msg.effort)}
            self.joint_arrivals.append({
                "stamp_ns": stamp,
                "monotonic": time.monotonic(),
                "position": {name: float(value) for name, value in zip(msg.name, msg.position)},
                "velocity": velocity or None,
                "effort": effort,
            })
            self.joints = msg

    def seen_camera(self, name):
        self._seen_camera[name] = time.time()

    def want_depth(self, name):
        self._depth_until[name] = time.time() + 2.0

    def _image(self, name, kind, msg):
        stamp = ros_time(msg.header.stamp).nanoseconds
        with self.frame_lock:
            self.frames.setdefault(name, {})[kind] = msg
            pending = self.pair_buffers[name]
            pair = pending.setdefault(stamp, {})
            pair[kind] = msg
            if len(pair) == 2:
                previous = self.image_pairs.get(name)
                if previous is None or stamp > ros_time(previous["rgb"].header.stamp).nanoseconds:
                    self.image_pairs[name] = pair
                    self.seq += 1
                    self.pair_history[name].append((stamp, self.seq, pair))
                del pending[stamp]
            while len(pending) > 4:
                del pending[min(pending)]

    def bundle(self, name, seq=None):
        with self.frame_lock:
            bundles = self.image_pairs if seq is None else self.observations.get(seq, {})
            pair = bundles.get(name)
            if pair is None:
                raise ValueError(f"stale observation: no synchronized frames for {name} at {seq}")
            return pair

    def frame_joint_sample(self, stamp):
        ns = ros_time(stamp).nanoseconds
        with self.frame_lock:
            if not self.joint_history:
                raise ValueError("no stamped joint state")
            t, joints = min(self.joint_history, key=lambda row: abs(row[0]-ns))
        if abs(t-ns) > 50_000_000:
            raise ValueError("stale observation: joint state outside 50 ms tolerance")
        return t, joints

    def frame_joints(self, stamp):
        return self.frame_joint_sample(stamp)[1]

    def q(self):
        msg = self.joints or self.robot.sample(JointState, "/joint_states", timeout=5)
        pos = dict(zip(msg.name, msg.position))
        return [float(pos[name]) for name in ARM], pos

    def gripper_state(self, pos):
        gap, _joint_sum = finger_opening(tuple(pos[name] for name in FINGERS))
        return self.gripper_command, normalized_reading(gap), gap

    def camera_pose(self, name, stamp, *, include_stamp=False):
        frame = CAMERAS[name][1]
        when = ros_time(stamp)
        if when.nanoseconds == 0:
            raise ValueError("stale observation: no frame timestamp")
        got = self.tf.lookup_transform("world", frame, when, timeout=rclpy.duration.Duration(seconds=1.0))
        t = got.transform.translation
        r = got.transform.rotation
        rot = quat_matrix(r.x, r.y, r.z, r.w)
        out = np.eye(4)
        out[:3, :3] = rot
        out[:3, 3] = (t.x, t.y, t.z)
        return (out, ros_time(got.header.stamp).nanoseconds) if include_stamp else out

    def rgb(self, name, pair=None):
        self.seen_camera(name)
        msg = (pair or self.bundle(name))["rgb"]
        if msg is None:
            raise TimeoutError(f"no frame from camera {name!r} yet")
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        return image, msg

    def depth(self, name, pair=None):
        self.seen_camera(name)
        msg = (pair or self.bundle(name))["depth"]
        if msg is None:
            raise TimeoutError(f"no depth from camera {name!r} yet")
        if msg.encoding == "32FC1":
            values = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        elif msg.encoding == "16UC1":
            values = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width).astype(np.float32) / 1000.0
        else:
            raise ValueError(f"unsupported depth encoding {msg.encoding}")
        values = np.nan_to_num(values, nan=0.0, posinf=0.0, neginf=0.0)
        return values, msg

    def cloud(self, names, stride, max_depth=3.0, crop=False):
        """Back-project each camera's depth. The Gazebo point topic is not required.

        A best-effort subscription never sees optical_cloud's reliable publisher,
        and that publisher was silent in this run, so the depth image is the source.
        """
        xyz, rgb, counts = [], [], {}
        stride = max(1, int(stride))
        for name in names:
            pair = self.bundle(name)
            depth, msg = self.depth(name, pair)
            image, _ = self.rgb(name, pair)
            info = self.infos[(name, "rgb")]
            if depth.shape != image.shape[:2] or depth.shape != (info.height, info.width):
                raise ValueError("unaligned RGB-D calibration")
            k = np.array(info.k, float).reshape(3, 3)
            vs, us = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
            z = depth[vs, us]
            good = (z > 0.04) & (z < max_depth)
            if not np.any(good):
                continue
            z = z[good]
            u = us[good].astype(np.float64)
            v = vs[good].astype(np.float64)
            local = np.column_stack(((u - k[0, 2]) * z / k[0, 0],
                                     (v - k[1, 2]) * z / k[1, 1], z))
            transform = self.camera_pose(name, msg.header.stamp)
            world = local @ transform[:3, :3].T + transform[:3, 3]
            colors = image[v.astype(int), u.astype(int), :3]
            keep = self.geometry.outside_robot(world, self.frame_joints(msg.header.stamp))
            world, colors = world[keep], colors[keep]
            if crop:
                x0, x1, y0, y1, z0, z1 = self.workspace_box
                keep = ((world >= [x0, y0, z0]) & (world <= [x1, y1, z1])).all(axis=1)
                world, colors = world[keep], colors[keep]
            xyz.append(world.astype(np.float32))
            rgb.append(np.ascontiguousarray(colors))
            counts[name] = int(len(world))
        if not xyz:
            return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8), {}
        return np.concatenate(xyz), np.concatenate(rgb), counts

    def observe(self, after_seq=None):
        with self.perception_lock:
            session = self._spatial()
            if not self.perceived or (after_seq is not None and session.lease.frame_seq <= after_seq):
                self.refresh(after_seq=after_seq)
            group = session.last_group
            seq = group.frame_seq
            cameras = {
                item.camera_id: {
                    "width": int(item.rgb.shape[1]), "height": int(item.rgb.shape[0]),
                    "depth_width": int(item.depth.shape[1]), "depth_height": int(item.depth.shape[0]),
                    "stamp_ns": item.rgb_timestamp, "depth_stamp_ns": item.depth_timestamp,
                    "pose_stamp_ns": item.pose_timestamp, "joint_stamp_ns": item.joint_timestamp,
                    "frame_seq": seq, "K": item.rgb_intrinsics.tolist(),
                    "K_depth": item.depth_intrinsics.tolist(), "T_world_cam": item.camera_pose.tolist(),
                } for item in group.cameras
            }
            positions = group.by_id()["scene"].joint_state_at_capture
            q = [positions[name] for name in ARM]
            cmd, measured, gap = self.gripper_state(positions)
            poses = self.geometry.query(positions, ARM)
            objects = [public(o) for o in self.visible_objects()]
            notes = self._perception_notes()
            held = self.held
            grasp = {**self._grippers_for().view(), "integrated": True}
            revision, table_z = session.lease.revision, session.lease.table_z
        used_steps, total_steps, steps_left = self.budget_steps()
        return {
            "instruction": self.instruction,
            "mode": "episode_over" if self.mode == "over" else "awaiting_plan",
            "step": used_steps, "max_steps": total_steps,
            "steps_left": steps_left,
            "motion_commands_left": MAX_MOTIONS - self.motions, "control_dt": 0.05, "frame_seq": seq,
            "perception_seq": revision, "perception_frame_seq": seq,
            "table_z": table_z,
            "embodiment": embodiment(self.arm_description, self.workspace_box),
            "robot": {"q": q, "gripper_cmd": cmd, "gripper_measured": measured,
                      "gripper_gap_m": gap, "gripper_fingers_m": [positions[name] for name in FINGERS],
                      "grasp": grasp, "ee_pose": poses["ee_pose"], "tcp_pose": poses["tcp_pose"],
                      **{k: self.arm_description[k] for k in ("q_min", "q_max", "q_home")}},
            "cameras": cameras, "held": held, "last_chunk": self.last,
            "objects": objects, "perception_notes": notes,
        }

    def visible_objects(self):
        forgotten = {o["id"] for o in self.agent_objects if o.get("forgotten")}
        return [o for o in [*self.objects, *self.agent_objects] if o["id"] not in forgotten and not o.get("forgotten")]

    def _perception_notes(self):
        if self.perception_error:
            return [self.perception_error]
        session = self._spatial_session
        if session is None:
            return ["Apple perception has not run yet."]
        snap = session.read()
        notes = list(snap.get("notes") or [])
        notes.append(
            f"Apple perception revision {snap.get('revision')} freshness {snap.get('freshness')} "
            f"pin {session.apple_pin}."
        )
        return notes

    def _spatial(self):
        if self._spatial_session is not None:
            return self._spatial_session
        from amp_ros_bridge.apple_perception.robot import embodiment_from_urdf
        from amp_ros_bridge.apple_perception.session import SpatialPerception
        package = Path("/ws/src/rc10_description")
        if not package.is_dir():
            package = Path("src/rc10_description").resolve()
        robot = embodiment_from_urdf(self.description_xml(), package)
        self._spatial_session = SpatialPerception(robot)
        return self._spatial_session

    def _scenes_for(self):
        if self._scenes is None:
            self._scenes = PlanningSceneSynchronizer(publisher=self._publish_finger_acm)
        return self._scenes

    def _grippers_for(self):
        if self._grippers is None:
            self._grippers = GripperManager(self._scenes_for(), clock=time.monotonic)
        return self._grippers

    def _capture_group(self, after_seq=None):
        from amp_ros_bridge.sensors import CaptureGroup, assemble_observation, select_capture_group

        # Same sync rules (shared stamp, calibration, TF, still joints). The
        # simulator clock can fall behind for longer than 8 s after a move.
        deadline = time.monotonic() + 20.0
        reason = "waiting for post-motion synchronized RGB-D"
        while time.monotonic() < deadline:
            with self.frame_lock:
                history = {name: tuple(rows) for name, rows in self.pair_history.items()}
                after_ns = self.capture_after_ns
            selected = select_capture_group(history, after_ns, after_seq)
            if selected is None:
                time.sleep(0.02)
                continue
            seq = max(row[1] for row in selected.values())
            bundles = {name: row[2] for name, row in selected.items()}
            items = []
            try:
                for name, pair in bundles.items():
                    rgb_info = self.infos[(name, "rgb")]
                    depth_info = self.infos[(name, "depth")]
                    image, rgb_msg = self.rgb(name, pair)
                    depth, depth_msg = self.depth(name, pair)
                    if image.shape[:2] != (rgb_info.height, rgb_info.width) or depth.shape != (
                            depth_info.height, depth_info.width):
                        raise ValueError(f"{name}: frame size disagrees with camera calibration")
                    stamp = rgb_msg.header.stamp
                    pose, pose_ns = self.camera_pose(name, stamp, include_stamp=True)
                    joint_ns, joints = self.frame_joint_sample(stamp)
                    if not set((*ARM, *FINGERS)).issubset(joints):
                        raise ValueError(f"{name}: capture joint state is incomplete")
                    items.append(assemble_observation(
                        name, seq, image, depth, np.array(rgb_info.k).reshape(3, 3),
                        np.array(depth_info.k).reshape(3, 3), ros_time(stamp).nanoseconds,
                        ros_time(depth_msg.header.stamp).nanoseconds, pose, pose_ns, joints, joint_ns))
            except (KeyError, ValueError, TransformException) as exc:
                reason = str(exc)
                time.sleep(0.02)
                continue
            invalid = [item for item in items if item.validity != "ok"]
            if invalid:
                reason = "; ".join(f"{item.camera_id}: {item.reason}" for item in invalid)
                time.sleep(0.02)
                continue
            arm_spread = np.ptp([[item.joint_state_at_capture[n] for n in ARM] for item in items], axis=0)
            finger_spread = np.ptp([[item.joint_state_at_capture[n] for n in FINGERS] for item in items], axis=0)
            if np.max(arm_spread) > 0.003 or np.max(finger_spread) > 0.001:
                reason = "camera captures span moving joints"
                time.sleep(0.02)
                continue
            with self.frame_lock:
                self.observations[seq] = bundles
                while len(self.observations) > 12:
                    del self.observations[min(self.observations)]
            return CaptureGroup(seq, tuple(items), "ok")
        raise ValueError(f"fresh RGB-D unavailable: {reason}")

    def capture_tf_status(self):
        from .sensors import capture_tf_status
        with self.frame_lock:
            history = {name: tuple(rows) for name, rows in self.pair_history.items()}
            after_ns = self.capture_after_ns

        def available(name, stamp_ns):
            return self.tf.can_transform("world", CAMERAS[name][1],
                                         rclpy.time.Time(nanoseconds=stamp_ns),
                                         return_debug_tuple=True)[:2]

        return capture_tf_status(history, after_ns, available)

    def _invalidate_perception(self, reason):
        with self.perception_lock, self.frame_lock:
            if self.joint_history:
                self.capture_after_ns = self.joint_history[-1][0]
            self.perceived = False
            self.perception_error = None
            self.objects = []
            if self._spatial_session is not None:
                self._spatial_session.invalidate(reason)

    def _sync_collision(self, objects):
        """Push observed boxes into MoveIt. forget_object does not remove one."""
        if self._static_table_top_z is None:
            request = GetPlanningScene.Request()
            request.components.components = 16
            scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
            for item in scene.world.collision_objects:
                if item.id == "table" and item.primitives and item.primitives[0].type == item.primitives[0].BOX:
                    z = float(item.pose.position.z)
                    if item.primitive_poses:
                        z += float(item.primitive_poses[0].position.z)
                    self._static_table_top_z = z + float(item.primitives[0].dimensions[2]) / 2.0
                    break
        wanted = {}
        resolved = {}
        for obj in objects:
            collision_id = f"col:{obj['id']}"
            if obj.get("forgotten"):
                self._kept_collision.add(collision_id)
            if collision_id in self._kept_collision or collision_id == self.attached_id:
                continue
            previous = self._world_bounds.get(collision_id)
            prior = previous["aabb"] if (previous is not None and
                     collision_id in self._seen_collision and
                     obj.get("source") == "perception") else None
            aabb, provenance = resolve_observed_bounds(obj.get("aabb"), prior)
            if aabb is None:
                continue
            lo, hi = [float(v) for v in aabb[0]], [float(v) for v in aabb[1]]
            # A resting object cannot penetrate the static table surface; clamp sub-mm
            # RGB-D bottom noise above the known static table top so attaching on lift
            # does not report a spurious t=0 table penetration while preserving downward
            # collision checks against the table.
            if (self._static_table_top_z is not None
                    and self._static_table_top_z - 0.005 <= lo[2] < self._static_table_top_z + 0.0005
                    and hi[2] > self._static_table_top_z + 0.005):
                lo[2] = self._static_table_top_z + 0.0005
                aabb = [lo, hi]
            resolved[collision_id] = {"aabb": aabb, "provenance": provenance}
            size = [float(hi[i]) - float(lo[i]) for i in range(3)]
            pose = Pose()
            pose.orientation.w = 1.0
            pose.position.x = (float(lo[0]) + float(hi[0])) / 2
            pose.position.y = (float(lo[1]) + float(hi[1])) / 2
            pose.position.z = (float(lo[2]) + float(hi[2])) / 2
            wanted[collision_id] = (size, pose)
        protected = self._kept_collision | {self.attached_id}
        if self._grippers is not None and self._grippers.target_id is not None:
            protected.add(f"col:{self._grippers.target_id}")
        remove = [CollisionObject(id=name, operation=CollisionObject.REMOVE)
                  for name in self._seen_collision - set(wanted) - protected]
        if not self._collision_swept:
            request = GetPlanningScene.Request()
            request.components.components = 16
            scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
            known = {item.id for item in remove}
            for obj in scene.world.collision_objects:
                if obj.id.startswith("col:") and obj.id not in wanted and obj.id not in protected and obj.id not in known:
                    remove.append(CollisionObject(id=obj.id, operation=CollisionObject.REMOVE))
            self._collision_swept = True
        add = []
        for name, (size, pose) in wanted.items():
            item = box(name, size, pose)
            item.operation = CollisionObject.ADD
            add.append(item)
        if remove or add:
            self.robot.apply([*remove, *add])
        self._seen_collision = set(wanted) | (self._seen_collision & protected)
        self._world_bounds = resolved
        for obj in remove:
            if any(row.collision_id == obj.id for row in self._scenes_for().snapshot().observed_dynamic_geometry):
                self._scenes_for().remove_collision(obj.id, "observation_replaced")
        self._scenes_for().ingest_perception({
            "revision": None if self._spatial_session is None else self._spatial_session.lease.revision,
            "objects": [
                {**obj, "aabb": resolved["col:" + obj["id"]]["aabb"]}
                if "col:" + obj["id"] in resolved else obj
                for obj in objects],
        })

    def _publish_finger_acm(self, pairs):
        pairs = [(left, right, allowed) for left, right, allowed in pairs
                 if ((left in PAD_LINKS and right.startswith("col:")) or
                     (right in PAD_LINKS and left.startswith("col:")))]
        request = GetPlanningScene.Request()
        request.components.components = 128
        acm = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene.allowed_collision_matrix
        names = list(acm.entry_names)
        for left, right, allowed in pairs:
            for entry in (left, right):
                if entry not in names:
                    names.append(entry)
                    for row in acm.entry_values:
                        row.enabled.append(False)
                    acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
            i = names.index(left)
            j = names.index(right)
            acm.entry_names = names
            acm.entry_values[i].enabled[j] = bool(allowed)
            acm.entry_values[j].enabled[i] = bool(allowed)
        diff = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
        diff.robot_state.is_diff = True
        self.robot.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=diff))
        # ApplyPlanningScene can report failure after the matrix is already updated.
        # The readback is the permission that later motion is allowed to trust.
        actual = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene.allowed_collision_matrix
        positions = {name: index for index, name in enumerate(actual.entry_names)}

        def enabled(left, right):
            # A pair that is not in the matrix is checked, which is allowed=False.
            if left not in positions or right not in positions:
                return False
            return bool(actual.entry_values[positions[left]].enabled[positions[right]])

        return all(
            enabled(left, right) == bool(allowed) and enabled(right, left) == bool(allowed)
            for left, right, allowed in pairs)

    @staticmethod
    def _grasp_object(obj):
        # The Apple scene mesh can extrude to the table even when its observed
        # points are suspended. Only the RGB-D point extent measures the lift.
        points = np.asarray(obj["points"], dtype=float)
        if len(points) >= 20:
            # A few RGB-D outliers stretch the axis-aligned extent past the body
            # the fingers actually close on. The outer 2% does not define the grasp.
            lo = np.percentile(points, 2, axis=0)
            hi = np.percentile(points, 98, axis=0)
        elif len(points):
            lo, hi = points.min(axis=0), points.max(axis=0)
        else:
            lo, hi = obj["aabb"]
        size = np.maximum(np.subtract(hi, lo), 0.006)
        center = (np.asarray(lo) + hi) / 2
        return {"id": obj["id"], "centroid": tuple(center), "size": tuple(size)}

    def _finger_samples(self, after):
        """Five distinct JointState stamps, the newest arrival still under 0.3 s.

        Gazebo can republish one stamp and can step the sim clock backward.
        Repeated stamps are one sample. Freshness follows arrival time, not the
        highest stamp, or a clock step makes a live stream look stale.
        """
        deadline = time.monotonic() + 8.0
        needed = (*ARM, *FINGERS)
        while time.monotonic() < deadline:
            with self.frame_lock:
                recent = {}
                for row in self.joint_arrivals:
                    if row["monotonic"] <= after or any(name not in row["position"] for name in needed):
                        continue
                    previous = recent.get(row["stamp_ns"])
                    if previous is None or row["monotonic"] >= previous["monotonic"]:
                        recent[row["stamp_ns"]] = row
            rows = sorted(recent.values(), key=lambda row: row["monotonic"])
            if len(rows) >= GRIP_WINDOW and time.monotonic() - rows[-1]["monotonic"] < 0.3:
                return rows[-GRIP_WINDOW:]
            time.sleep(0.02)
        raise RuntimeError("fresh finger telemetry unavailable")

    def _record_grasp_samples(self, operation, rows, objects):
        manager = self._grippers_for()
        observed = tuple(self._grasp_object(o) for o in objects
                         if o.get("source") == "perception" and o.get("aabb"))
        for row in rows:
            pos = row["position"]
            effort = None if not row.get("effort") else tuple(
                row["effort"].get(name, 0.0) for name in FINGERS)
            manager.ingest(operation, GripperSample(
                timestamp=row["monotonic"], fingers=tuple(pos[name] for name in FINGERS),
                tcp_pose=tuple(self.geometry.query(pos, ARM)["tcp_pose"]), objects=observed,
                effort=effort))
            if manager.commanded == 1:
                self._grasp_readings.append(manager.reading)
        self._sync_attachment()
        self._update_held()

    def _finger_permissions(self, oid):
        scene = self._scenes_for()
        collision_id = scene.collision_id_for(oid)
        request = GetPlanningScene.Request()
        request.components.components = 128
        acm = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene.allowed_collision_matrix
        existing = dict(zip(acm.default_entry_names, acm.default_entry_values))

        def previous(finger):
            names = acm.entry_names
            if collision_id in names and finger in names:
                return acm.entry_values[names.index(collision_id)].enabled[names.index(finger)]
            return existing.get(collision_id, existing.get(finger, False))

        scene.observe_finger_permissions(collision_id, ((link, previous(link))
                                         for link in PAD_LINKS))

    @staticmethod
    def _tcp_matrix(pose):
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat([*pose[4:7], pose[3]]).as_matrix()
        matrix[:3, 3] = pose[:3]
        return matrix

    def _sync_attachment(self):
        scene = self._scenes_for()
        snapshot = scene.snapshot()
        attached = next(iter(snapshot.attached_objects), None)
        desired = None if attached is None else attached.collision_id
        if desired == self.attached_id:
            return

        def collision_box(row):
            pose = Pose()
            x, y, z, w, qx, qy, qz = row.box.pose
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = w, qx, qy, qz
            return box(row.collision_id, row.box.size, pose, row.box.frame)

        def canonical_pose(obj):
            # MoveIt keeps the box on CollisionObject.pose and returns an identity
            # primitive pose. A default message pose has a zero quaternion.
            def rotation_of(pose):
                quat = np.array([pose.orientation.x, pose.orientation.y,
                                 pose.orientation.z, pose.orientation.w], dtype=float)
                norm = np.linalg.norm(quat)
                if norm < 1e-8:
                    quat = np.array([0.0, 0.0, 0.0, 1.0])
                    norm = 1.0
                return Rotation.from_quat(quat / norm)

            parent = rotation_of(obj.pose)
            origin = np.array([obj.pose.position.x, obj.pose.position.y, obj.pose.position.z], dtype=float)
            if not obj.primitive_poses:
                return origin, parent
            local_pose = obj.primitive_poses[0]
            local = np.array([local_pose.position.x, local_pose.position.y, local_pose.position.z], dtype=float)
            return origin + parent.apply(local), parent * rotation_of(local_pose)

        def apply_verified(objects, changes, attached_id, world_id=None):
            try:
                self.robot.apply(objects=objects, attached=changes)
            except RuntimeError as error:
                if str(error) != "Planning scene update failed":
                    raise
                request = GetPlanningScene.Request(components=PlanningSceneComponents(
                    components=(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)))
                scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
                world = {item.id for item in scene.world.collision_objects}
                attached_now = {item.object.id: item for item in scene.robot_state.attached_collision_objects}
                if attached_id is not None and attached_id in attached_now:
                    actual = attached_now[attached_id]
                    expected = changes[0].object
                    same_size = (len(actual.object.primitives) == len(expected.primitives) == 1 and
                                 np.allclose(actual.object.primitives[0].dimensions,
                                             expected.primitives[0].dimensions, atol=1e-4, rtol=0))
                    actual_position, actual_rotation = canonical_pose(actual.object)
                    expected_position, expected_rotation = canonical_pose(expected)
                    same_pose = (np.allclose(actual_position, expected_position, atol=0.005, rtol=0) and
                                 (actual_rotation.inv() * expected_rotation).magnitude() < 0.02 and
                                 actual.object.header.frame_id == expected.header.frame_id)
                    if (actual.link_name == "tcp" and set(actual.touch_links) - {"tcp"} == set(changes[0].touch_links)
                            and attached_id not in world and
                            same_size and same_pose):
                        return
                if (attached_id is None and previous not in attached_now and
                        (world_id is None or world_id in world)):
                    return
                raise

        try:
            if attached is not None:
                obj = collision_box(attached)
                # Attaching this id already removes its world copy. An extra REMOVE
                # of an object that is not in the world makes ApplyPlanningScene
                # return success=false after the attachment is in the scene.
                apply_verified((),
                               (AttachedCollisionObject(link_name="tcp", object=obj,
                                touch_links=list(PAD_LINKS)),), desired)
                self._seen_collision.discard(desired)
                self._world_bounds.pop(desired, None)
            else:
                previous = self.attached_id
                released = next((row for row in snapshot.observed_dynamic_geometry
                                 if row.collision_id == previous), None)
                objects = () if released is None else (collision_box(released),)
                apply_verified(objects, (AttachedCollisionObject(
                    link_name="tcp", object=CollisionObject(id=previous, operation=CollisionObject.REMOVE)),),
                    None, previous if released is not None else None)
                if released is not None:
                    self._seen_collision.add(previous)
                self._world_bounds.pop(previous, None)
                self._held_geometry = None
            self.attached_id = desired
        except Exception as exc:
            scene.motion_allowed = False
            scene.motion_block_reason = f"collision attachment update failed: {exc}"
            raise

    def _update_held(self):
        view = self._grippers_for().view()
        confirmed = view["confirmed"] if self.attached_id is not None else None
        candidate = view["candidate"] if confirmed is None else None
        self.held = {
            "object": None if confirmed is None else confirmed["semantic_id"],
            "candidate": None if candidate is None else candidate["semantic_id"],
            "state": view["state"],
            "reason": (view["grasp_loss"] or {}).get("reason") or view["state"],
        }

    def _end_grasp_episode(self, reason):
        with self.perception_lock:
            if self._grippers is not None:
                self._grippers.abort(reason)
                self._update_held()
            self._grasp_reference = None
            if reason == "episode_begin":
                if self._spatial_session is not None:
                    self._spatial_session.reset_episode((self.held or {}).get("object"))
                if self._scenes is not None:
                    self._scenes.reset_semantics()
                self._kept_collision.clear()
                self._world_bounds.clear()
            self._invalidate_perception(reason)

    def _adopt_perception(self):
        snap = self._spatial().read()
        if snap.get("freshness") != "ok":
            raise RuntimeError(snap.get("reason") or "perception is not fresh")
        self.objects = list(snap.get("objects") or [])
        self.perceived = True
        self.perception_error = None
        self._sync_collision(self.objects)
        return self.objects

    def refresh(self, *, after_seq=None, wanted=(), held=None):
        """Apple perception from a single stopped observation group."""
        with self.perception_lock:
            return self._refresh(after_seq, wanted, held)

    def _refresh(self, after_seq, wanted, held):
        self.objects = []
        self.perceived = False
        try:
            session = self._spatial()
            group = self._capture_group(after_seq)
            positions = group.by_id()["scene"].joint_state_at_capture
            q = [positions[name] for name in ARM]
            pose = self.geometry.query(positions, ARM)["tcp_pose"]
            tcp = self._tcp_matrix(pose)
            if held is False:
                held = None
            elif held is None and self.gripper_command and self.attached_id is not None:
                held = self._held_geometry
            _cmd, measured, _gap = self.gripper_state(positions)
            snapshot = session.reperceive(
                group, q=q, T_world_tcp=tcp, gripper_cmd=1 if self.gripper_command else 0,
                gripper_measured=(measured,), wanted=wanted, held=held,
                fingers=tuple(positions[name] for name in FINGERS))
        except Exception as exc:
            self.perception_error = f"Apple perception failed: {type(exc).__name__}: {exc}"
            if self._spatial_session is not None:
                self._spatial_session.invalidate(self.perception_error)
            raise RuntimeError(self.perception_error) from exc
        if snapshot.get("freshness") != "ok":
            self.perception_error = snapshot.get("reason") or f"perception is {snapshot.get('freshness')}"
            self.perception_snapshot_payload = {
                "available": False, "source": "perception", "revision": snapshot.get("revision"),
                "freshness": snapshot.get("freshness"), "objects": [],
            }
            raise RuntimeError(self.perception_error)
        objects = list(snapshot["objects"] or [])
        self.objects = objects
        self.perceived = True
        self.perception_error = None
        self.perception_snapshot_payload = {
            "available": True,
            "source": "perception",
            "revision": snapshot.get("revision"),
            "freshness": snapshot.get("freshness"),
            "objects": [{"id": obj["id"], "label": obj.get("label"), "semantic_id": obj["id"],
                         "uncertainty": None} for obj in objects],
        }
        self._sync_collision(objects)
        return objects

    def stamped(self, values):
        goal = PoseStamped()
        goal.header.frame_id = "world"
        goal.pose = pose_of(values)
        return goal

    def solve_ik(self, values, seed=None):
        goal = self.stamped(values)
        errors = []
        seeds = [seed] if seed else [None, dict(zip(ARM, (2.5, 0.1, 1.7, 0.1, -1.57, 1.0)))]
        for item in seeds:
            try:
                return self.robot.ik(goal, item)
            except ValueError as exc:
                errors.append(str(exc))
        raise ValueError(errors[-1] if errors else "IK failed")

    def ik_result(self, tcp, seed, limit=4):
        embodiment = self._spatial().embodiment
        joints = self.joint_values(seed)
        return agent_ik.solve(tcp, [joints[n] for n in ARM], limit, embodiment)

    def ik_batch(self, tcps, seed, limit=1):
        embodiment = self._spatial().embodiment
        joints = self.joint_values(seed)
        return agent_ik.solve_batch(tcps, [joints[n] for n in ARM], limit, embodiment)

    def _pose_error(self, pose, q):
        joints = self.joint_values(q)
        actual = np.asarray(self.geometry.query(joints, ARM)["tcp_pose"], float)
        position = float(1000 * np.linalg.norm(actual[:3] - pose[:3]))
        rotation = float(np.degrees(2 * np.arccos(np.clip(abs(actual[3:] @ pose[3:]), 0, 1))))
        return {"pos_err_mm": position, "rot_err_deg": rotation}

    def budget_steps(self):
        """SDK multiplies steps by control_dt. One step stands for 50 ms of trajectory time."""
        total = int(round(self.max_motion_seconds / 0.05))
        used = int(round(self.motion_seconds / 0.05))
        return used, total, max(0, total - used)

    def _encode_loop(self):
        while True:
            time.sleep(0.02)
            now = time.time()
            for name in CAMERAS:
                msg = self.frames.get(name, {}).get("rgb")
                if msg is not None:
                    token = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec), int(msg.width))
                    if self._png_token.get(("rgb", name)) != token:
                        try:
                            image = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
                            blob = jpeg(np.ascontiguousarray(image))
                        except Exception:
                            blob = None
                        if blob is not None:
                            self._png[("rgb", name)] = blob
                            self._png_token[("rgb", name)] = token
                            self._cam_size[name] = (int(msg.width), int(msg.height))
                            times = self._cam_times.setdefault(name, [])
                            times.append(now)
                            self._cam_times[name] = [item for item in times if now - item < 2.0]
                if now < self._depth_until.get(name, 0):
                    depth_msg = self.frames.get(name, {}).get("depth")
                    if depth_msg is None:
                        continue
                    dtoken = (int(depth_msg.header.stamp.sec), int(depth_msg.header.stamp.nanosec), "d")
                    if self._png_token.get(("depth", name)) == dtoken:
                        continue
                    try:
                        if depth_msg.encoding == "32FC1":
                            values = np.frombuffer(bytes(depth_msg.data), np.float32).reshape(depth_msg.height, depth_msg.width)
                        elif depth_msg.encoding == "16UC1":
                            values = np.frombuffer(bytes(depth_msg.data), np.uint16).reshape(depth_msg.height, depth_msg.width).astype(np.float32) / 1000.0
                        else:
                            continue
                        colored = depth_png(np.nan_to_num(values, nan=0.0, posinf=0.0, neginf=0.0))
                        # depth_png returns a PNG; recolor is already an image, keep it.
                        self._png[("depth", name)] = colored
                        self._png_token[("depth", name)] = dtoken
                    except Exception:
                        continue

    def latest_image(self, name, kind):
        if kind == "depth":
            self.want_depth(name)
        return self._png.get((kind, name)), self._png_token.get((kind, name))

    def _tcp_xyzq(self):
        return self._tcp_sample()[0]

    def _tcp_sample(self):
        try:
            got = self.tf.lookup_transform("world", "tcp", rclpy.time.Time(),
                                           timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return None, None
        t, r = got.transform.translation, got.transform.rotation
        stamp = got.header.stamp
        return [t.x, t.y, t.z, r.x, r.y, r.z, r.w], stamp.sec + stamp.nanosec * 1e-9

    def _link_pose(self, frame):
        try:
            got = self.tf.lookup_transform("world", frame, rclpy.time.Time(),
                                           timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return None
        t, r = got.transform.translation, got.transform.rotation
        return [t.x, t.y, t.z, r.x, r.y, r.z, r.w]

    def description_xml(self):
        if self._urdf:
            return self._urdf
        import subprocess
        text = subprocess.check_output(
            ["xacro", "/ws/src/rc10_description/urdf/rc10.urdf.xacro", "mode:=sim"],
            text=True, timeout=60)
        self._urdf = text
        return text

    def perception_snapshot(self):
        """Read-only identities for the lab page. Poses and simulator state stay out."""
        raw = getattr(self, "perception_snapshot_payload", None)
        refused = {"gazebo", "ground_truth", "ground-truth", "world", "world-file", "world_file", "simulator", "planning_scene"}
        if not isinstance(raw, dict) or raw.get("available") is not True:
            return {
                "available": False,
                "reason": "perception snapshot absent",
                "source": None,
                "revision": None,
                "freshness": None,
                "objects": [],
            }
        if str(raw.get("source") or "").lower() in refused:
            return {
                "available": False,
                "reason": "perception snapshot absent",
                "source": None,
                "revision": None,
                "freshness": None,
                "objects": [],
            }
        objects = []
        for item in raw.get("objects") or []:
            if not isinstance(item, dict):
                continue
            objects.append({
                "id": item.get("id"),
                "label": item.get("label"),
                "semantic_id": item.get("semantic_id"),
                "uncertainty": item.get("uncertainty"),
            })
        return {
            "available": True,
            "reason": None,
            "source": "perception",
            "revision": raw.get("revision"),
            "freshness": raw.get("freshness"),
            "objects": objects,
        }

    def telemetry(self, live_world=False):
        msg = self.joints
        joints = {} if msg is None else {name: float(pos) for name, pos in zip(msg.name, msg.position)}
        cmd, measured, gap = self.gripper_state(joints) if joints else (None, None, None)
        now = time.time()
        cameras = {}
        highlight = None
        for name in CAMERAS:
            times = self._cam_times.get(name) or []
            seen = self._seen_camera.get(name)
            width, height = self._cam_size.get(name, (None, None))
            fresh = bool(times) and now - times[-1] < 2.0
            cameras[name] = {
                "fps": round(len(times) / 2.0, 2) if times else 0.0,
                "width": width, "height": height,
                "fresh": fresh, "has_depth": ("depth", name) in self._png or name in self.frames and "depth" in self.frames.get(name, {}),
                "age_s": None if not times else round(now - times[-1], 3),
            }
            if seen is not None and now - seen < 1.5 and (highlight is None or seen > self._seen_camera.get(highlight, 0)):
                highlight = name
        payload = {
            "ok": True, "mode": self.mode, "activity": self.activity,
            "motions": self.motions, "last": self.last,
            "joints": joints,
            "tcp": self._tcp_xyzq(),
            "gripper": {"cmd": cmd, "measured": measured, "gap_m": gap},
            "cameras": cameras, "highlight": highlight,
            "recording": self.recorder.active(),
            "episode": self.episodes.snapshot(),
            "stamp": now,
        }
        # Cube poses are for the lab view only. The agent routes never receive them.
        if live_world:
            payload["world"] = {name: list(pose) for name, pose in self.recorder.poses.items()}
        return payload

    def _remember(self, plan_id, plan, goal_q, tcp_goal):
        traj = deserialize_message(plan.payload, RobotTrajectory)
        path = traj.joint_trajectory
        points = list(path.points)
        if len(points) > 40:
            pick = [round(i * (len(points) - 1) / 39) for i in range(40)]
            points = [points[i] for i in pick]
        self.display = {
            "id": plan_id,
            "at": time.time(),
            "names": list(path.joint_names),
            "joints": [[float(v) for v in pt.positions] for pt in points],
            "goal_q": [float(v) for v in goal_q] if goal_q is not None else None,
            "tcp_goal": tcp_goal,
            "tcp": None,
        }

    def _display_topic(self, msg):
        if not msg.trajectory:
            return
        path = msg.trajectory[-1].joint_trajectory
        points = list(path.points)
        if not points:
            return
        if len(points) > 40:
            pick = [round(i * (len(points) - 1) / 39) for i in range(40)]
            points = [points[i] for i in pick]
        self.display = {
            "id": "display_planned_path",
            "at": time.time(),
            "names": list(path.joint_names),
            "joints": [[float(v) for v in pt.positions] for pt in points],
            "goal_q": [float(v) for v in points[-1].positions],
            "tcp_goal": None,
            "tcp": None,
        }

    def _trajectory_tcp(self):
        disp = self.display
        if not disp:
            return []
        if disp.get("tcp") is not None:
            return disp["tcp"]
        joints = disp["joints"]
        if not joints:
            disp["tcp"] = []
            return []
        step = max(1, len(joints) // 12)
        chosen = joints[::step]
        if chosen[-1] is not joints[-1]:
            chosen = chosen + [joints[-1]]
        tcp = []
        names = disp["names"]
        for values in chosen:
            try:
                pose = self.robot.get_tcp_pose(dict(zip(names, values))).pose
            except Exception:
                continue
            p, q = pose.position, pose.orientation
            tcp.append([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        disp["tcp"] = tcp
        return tcp

    def scene_view(self):
        request = GetPlanningScene.Request()
        request.components.components = 4 | 16
        scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
        objects, attached = [], []

        def as_int(value):
            if isinstance(value, (bytes, bytearray)):
                return value[0] if value else 0
            return int(value)

        def prims(obj):
            found = []
            for prim, pose in zip(obj.primitives, obj.primitive_poses):
                found.append({
                    "type": as_int(prim.type),
                    "dimensions": [float(v) for v in prim.dimensions],
                    "pose": [pose.position.x, pose.position.y, pose.position.z,
                             pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                })
            return found

        for obj in scene.world.collision_objects:
            if as_int(obj.operation) == 1:
                continue
            shapes = prims(obj)
            if shapes:
                objects.append({"id": obj.id, "shapes": shapes})
        for item in scene.robot_state.attached_collision_objects:
            shapes = prims(item.object)
            if shapes:
                attached.append({"id": item.object.id, "link": item.link_name, "shapes": shapes})
        disp = self.display
        cameras = {name: self._link_pose(frame) for name, (_prefix, frame, _role) in CAMERAS.items()}
        return {
            "source": "planning_scene",
            "objects": objects,
            "attached": attached,
            "trajectory": None if disp is None else {
                "id": disp["id"], "age_s": round(time.time() - disp["at"], 3),
                "names": disp["names"], "joints": disp["joints"],
                "goal_q": disp["goal_q"], "tcp": self._trajectory_tcp(),
            },
            "cameras": cameras,
        }

    def _departure(self, start_pose, waypoints, planned):
        """Largest translation in metres and rotation in radians along the request."""
        origin = np.asarray(start_pose[:3], float)
        start_q = np.asarray(start_pose[3:], float)
        moved, turned = 0.0, 0.0

        def measure(pos, quat):
            nonlocal moved, turned
            moved = max(moved, float(np.linalg.norm(np.asarray(pos, float) - origin)))
            quat = np.asarray(quat, float)
            delta = Rotation.from_quat(quat[[1, 2, 3, 0]]) * Rotation.from_quat(start_q[[1, 2, 3, 0]]).inv()
            turned = max(turned, float(delta.magnitude()))

        for wp in waypoints:
            measure(wp["pos"], wp["quat"])
        for row in planned or []:
            measure(row[:3], row[3:7])
        return moved, turned

    def _motion_class(self, start_pose, waypoints, planned):
        """move, too_small, or hold. too_small is below_resolution, not a hold."""
        moved, turned = self._departure(start_pose, waypoints, planned)
        return classify_motion(moved, turned)

    def _arm_drift(self, expected, joint_state):
        positions = dict(zip(joint_state.name, joint_state.position))
        return arm_drift(expected, positions, ARM)

    def _joints_settled(self, after):
        """Confirm a stop from distinct JointState messages, including the fingers.

        Reading one cached message five times does not count. Without five fresh
        messages the stop stays unconfirmed.
        """
        names = (*ARM, *FINGERS)
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            with self.frame_lock:
                records = list(self.joint_arrivals)
            samples, times = fresh_joint_window(records, after=after)
            goals = self.robot._goals
            verdict = confirm_stop(
                terminal_status=goals.last_terminal_status,
                samples=samples, sample_times=times, now=time.monotonic(),
                goal_dispatched=goals.goal_dispatched, arm=names,
            )
            if verdict["confirmed"]:
                return verdict
            time.sleep(0.05)
        return verdict

    def _phase_gate(self, label):
        path = Path("/tmp/rc10-phase-gate")
        if not path.exists():
            return
        path.write_text(label)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if self.motion_epoch != getattr(self, "_epoch", self.motion_epoch):
                raise RuntimeError("cancelled")
            if path.read_text().strip() == "go":
                path.write_text("")
                return
            time.sleep(0.02)
        raise RuntimeError("phase gate timed out")

    def _arm_plan(self, times, rows, positions, scene):
        trajectory = RobotTrajectory()
        path = trajectory.joint_trajectory
        path.joint_names = list(ARM)
        velocity, acceleration = point_derivatives(times, rows)
        # JointTrajectoryController requires a stopped final waypoint. The
        # finite difference over the last sampling interval is not the
        # endpoint derivative of the requested minjerk segment.
        velocity[-1] = 0.0
        acceleration[-1] = 0.0
        for index, (stamp, row) in enumerate(zip(times, rows)):
            sec, ns = divmod(int(round(float(stamp) * 1e9)), 10**9)
            path.points.append(JointTrajectoryPoint(
                positions=np.asarray(row, float).tolist(),
                velocities=np.asarray(velocity[index], float).tolist(),
                accelerations=np.asarray(acceleration[index], float).tolist(),
                time_from_start=Duration(sec=int(sec), nanosec=int(ns))))
        plan = Plan(serialize_message(trajectory), time.monotonic(), tuple(positions.items()), scene)
        return plan, trajectory

    def _path_report(self, times, qs):
        _, positions = self.q()
        samples = []
        for row in qs:
            positions.update(zip(ARM, np.asarray(row, float).tolist()))
            samples.append(self.geometry.query(positions, ARM))
        return [float(t) for t in times], [np.asarray(row, float).tolist() for row in qs], samples

    def _trajectory_rows(self, plan):
        path = deserialize_message(plan.payload, RobotTrajectory).joint_trajectory
        indices = [path.joint_names.index(n) for n in ARM]
        rows = [[float(pt.positions[i]) for i in indices] for pt in path.points]
        times = [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in path.points]
        return times, rows

    def _contact_rows(self):
        if not self.perceived:
            return []
        rows = []
        for obj in self.visible_objects():
            if (obj.get("source") != "perception" or not obj.get("aabb")
                    or obj.get("kind") == "bin" or not len(obj.get("points", ()))
                    or obj.get("forgotten")):
                continue
            registered = self._world_bounds.get("col:" + obj["id"])
            row = contact_geometry(
                {**obj, "aabb": registered["aabb"]} if registered else obj)
            row["bounds_provenance"] = registered["provenance"] if registered else "unregistered_observation"
            row["fresh_aabb"] = obj["aabb"]
            # Raw observations remain the only lift/co-motion evidence.
            row["visible_extent"] = self._grasp_object(obj)
            row["point_count"] = int(len(obj["points"]))
            rows.append(row)
        return rows

    def _predict_cartesian(self, times, qs, positions, scene_key, schedule, stage_groups, scale):
        """Check each slice on one private scene; the saved phases contain conditions, not permissions."""
        predicted = PredictedScene(self.robot)
        if self._grippers and self._grippers.uncertain_release:
            raise ValueError("release unresolved; open and reobserve before planning arm motion")
        if predicted.held != self.attached_id:
            raise ValueError("measured attachment disagrees with MoveIt")
        observed = self._contact_rows()
        working = dict(positions)
        fingers = [working[n] for n in FINGERS]
        # Use FK of the dispatchable joint samples, not the desired TCP (IK has a tolerance).
        def tcp_at(i):
            tf = self.geometry.transforms({**working, **dict(zip(ARM, qs[i]))})["tcp"]
            q = Rotation.from_matrix(tf[:3, :3]).as_quat()
            return [*tf[:3, 3], q[3], *q[:3]]
        candidate = None
        unlifted = None
        if self._grippers and self._grippers.state == GRASP_CANDIDATE:
            candidate = "col:" + self._grippers.target_id
            unlifted = predicted.fork()
            predicted.attach(candidate, self._tcp_matrix(tcp_at(0)))
        phases = []
        t = times[0]
        index = 0
        released = None
        pending_envelope = None
        for phase, group in zip(schedule, stage_groups):
            if phase[0] == "arm":
                start = index
                index = int(np.argmin(np.abs(np.asarray(times) - phase[2])))
                t = times[index]
                stops = [index]
                probe_end = None
                if candidate:
                    group[0].update(status="FAIL", held=candidate, role="verification_lift")
                    poses = [tcp_at(i) for i in range(start, index+1)]
                    offset = verification_boundary(poses)
                    if offset is not None:
                        # If the entire arm segment is already a pure short vertical lift
                        # (no horizontal transport or rotation), verify at its smooth stop
                        # rather than chopping a minjerk profile at peak velocity.
                        p0 = np.asarray(poses[0][:3])
                        q0 = Rotation.from_quat(np.roll(poses[0][3:], -1))
                        pure_short_lift = (
                            poses[-1][2] - poses[0][2] <= 0.08
                            and all(
                                np.linalg.norm(np.asarray(p[:3])[:2] - p0[:2]) <= 0.01
                                and (p[2] - p0[2]) >= -0.002
                                and (Rotation.from_quat(np.roll(p[3:], -1)) * q0.inv()).magnitude() <= 0.10
                                for p in poses
                            )
                        )
                        probe_end = index if pure_short_lift else (start + offset)
                        if probe_end < index:
                            stops.insert(0, probe_end)
                    elif poses[-1][2] - poses[0][2] >= LIFT_CLEAR_M:
                        probe_end = index
                    elif np.max(np.abs(qs[index] - qs[start])) > .001:
                        raise ValueError("unconfirmed grasp: verification lift is too short")
                for stage in group:
                    first = int(np.argmin(np.abs(np.asarray(times) - stage["start_t"])))
                    last = int(np.argmin(np.abs(np.asarray(times) - stage["end_t"])))
                    probing = candidate and (probe_end is None or first < probe_end)
                    role = "verification_lift" if probing else (
                        "carry" if predicted.held else ("retreat" if released else "approach"))
                    stage.update(status="FAIL", held=predicted.held, fingers_m=list(fingers), role=role)
                    if pending_envelope:
                        stage["release_drop_bound_m"] = predicted.add_release_envelope(pending_envelope)
                        stage["release_settled_pose"] = "NOT CHECKED"
                        pending_envelope = None
                    projected = np.column_stack((qs[first:last+1], np.tile(fingers, (last-first+1, 1))))
                    predicted.validate(times[first:last+1], projected)
                    if probing:
                        # The target may stay behind. Dispatch also checks this stationary world.
                        end = min(last, probe_end if probe_end is not None else index)
                        unlifted.validate(times[first:end+1], projected[:end-first+1])
                        stage["verification_t"] = None if probe_end is None else times[probe_end]
                        stage["verification_delta_z_m"] = None if probe_end is None else (
                            poses[probe_end-start][2] - poses[0][2])
                    stage["status"] = "PASS"
                for end in stops:
                    piece = slice_samples(times, qs, times[start], times[end])
                    if piece is None:
                        continue
                    detail = timing_violation(times[start:end+1], qs[start:end+1], self.velocity*scale,
                                              self.acceleration*scale, ARM)
                    if detail and detail["duration_scale"] > 1 + .001/(times[end]-times[start]):
                        raise PhaseTimingError(detail)
                    plan, trajectory = self._arm_plan(*piece, working, scene_key)
                    actual_t, actual_q = controller_samples(trajectory, ARM, origin=times[start],
                                                            limits=(self.velocity*scale, self.acceleration*scale))
                    def check_spline(snapshot):
                        snapshot.validate(actual_t, [[*row, *fingers] for row in actual_q])
                    try:
                        check_spline(predicted)
                        if candidate:
                            check_spline(unlifted)
                    except CollisionAt as exc:
                        failed = next(s for s in group if s["end_t"] >= exc.stamp-1e-8)
                        failed.update(status="FAIL", interpolation="controller_spline")
                        raise
                    phases.append(("arm", plan, predicted.held, bool(candidate), end == probe_end))
                    working.update(zip(ARM, qs[end]))
                    start = end
                    if end == probe_end:
                        candidate = None
            else:
                stage = group[0]
                stage.update(status="FAIL", held=predicted.held, fingers_m=list(fingers))
                close = bool(phase[1])
                tcp_pose = tcp_at(index)
                tcp = self._tcp_matrix(tcp_pose)
                if close:
                    stage["target_selection"] = []
                    oid, stop = select_target(
                        observed, tcp_pose, fingers, predicted.world_ids(),
                        diagnostics=stage["target_selection"], require_registered=True)
                else:
                    oid, stop = predicted.held, OPEN
                stage["target"] = oid
                stage["role"] = ("candidate_close" if oid else "empty_close") if close else "release"
                stage["predicted_fingers_m"] = [stop, stop]
                stage["target_finger_pairs"] = [] if oid is None else [
                    [oid, link] for link in PAD_LINKS]
                if close and oid:
                    measured = next(r for r in observed if "col:" + r["id"] == oid)
                    predicted.require_measured_box(oid, measured["centroid"])
                    predicted.finger_contact(oid, True)
                release_candidate = not close and candidate is not None
                # A measured target bounds closing travel. Only an empty close
                # is allowed to reach the mechanical stop.
                destination = stop if close and oid else (0. if close else OPEN)
                predicted.validate([t, t], [[*qs[index], *fingers], [*qs[index], destination, destination]], step=.001)
                if close and oid:
                    unlifted = predicted.fork()
                    predicted.attach(oid, tcp)
                    candidate = oid
                if not close and oid:
                    predicted.release(tcp)
                    released = oid
                    pending_envelope = oid
                    stage["release_settled_pose"] = "NOT CHECKED"
                    stage["release_model"] = "world pose at opening; subsequent motion needs a new measurement"
                    candidate = None
                    observed = [r for r in observed if "col:" + r["id"] != oid]
                fingers = [stop, stop]
                predicted.validate([t], [[*qs[index], *fingers]])
                working.update(zip(FINGERS, fingers))
                phases.append(("gripper", int(close), oid, release_candidate))
                stage.update(status="PASS", predicted_held_after=predicted.held)
        return phases

    def preview(self, waypoints, interp="minjerk", speed_scale=None, motion_mode="cartesian",
                joints=None, duration=None):
        try:
            result = self._preview(waypoints, interp, speed_scale, motion_mode,
                                   joints=joints, duration=duration)
        except Exception as exc:
            self.recorder.diagnostic("planning", ok=False, error_type=type(exc).__name__)
            raise
        self.recorder.diagnostic("planning", **{k: result.get(k) for k in (
            "ok", "plan_id", "issues", "min_duration", "message", "diagnostics")})
        return result

    def _preview(self, waypoints, interp, speed_scale, motion_mode, joints=None, duration=None):
        if self.mode == "over":
            raise RuntimeError("the episode is over")
        try:
            operation = self.episodes.operation("preview")
        except LifecycleError as exc:
            raise RuntimeError(str(exc)) from exc
        state = self.robot.get_robot_state()
        positions = dict(zip(state.joint_state.name, state.joint_state.position))
        q_now = [positions[n] for n in ARM]
        self.activity = "planning"
        stages = []
        timing = {"status": "NOT CHECKED"}
        kinematics = {"status": "NOT CHECKED"}
        diagnostics = {"kinematics": kinematics, "timing": timing, "stages": stages,
                       "contact_model": "local MoveIt prediction; grasp and release require measured evidence"}
        def locate(t):
            return next((i for i, w in enumerate(waypoints) if w["t"] >= t - 1e-8), len(waypoints)-1)
        try:
            if joints is not None:
                if not isinstance(joints, dict):
                    raise ValueError("joints must be an object with group and q")
                group = str(joints.get("group") or "")
                if group not in ("arm", "gripper"):
                    raise ValueError(f"unsupported joint group: {group!r} (expected 'arm')")
                if group != "arm":
                    raise ValueError("use ep.gripper() for gripper control; move_joints supports 'arm'")
                q_target = np.asarray(joints.get("q"), dtype=float)
                if q_target.shape != (len(ARM),) or not np.isfinite(q_target).all():
                    raise ValueError(f"joints.q must be {len(ARM)} finite joint angles")
                lower, upper = np.array([self.geometry.limits[n][:2] for n in ARM]).T
                if np.any(q_target < lower - 1e-6) or np.any(q_target > upper + 1e-6):
                    raise ValueError("joints.q exceeds joint limits")
                q_target = np.clip(q_target, lower, upper)
                dur = float(duration if duration is not None else 2.0)
                if not np.isfinite(dur) or not 0 < dur <= 120:
                    raise ValueError("duration must be in (0, 120] seconds")
                tcp_end = self.geometry.query({**positions, **dict(zip(ARM, q_target.tolist()))}, ARM)["tcp_pose"]
                waypoints = [{"t": dur, "pos": list(tcp_end[:3]), "quat": list(tcp_end[3:])}]
                motion_mode = "joints"
            if not waypoints:
                raise ValueError("empty waypoints")
            if motion_mode not in ("cartesian", "joints") and self.planning_mode != "RC10-enhanced":
                raise ValueError("AMP-compatible uses agent-authored Cartesian or joint trajectories")
            cmd = gripper_bit(self.gripper_command, 0)
            scale = 1. if speed_scale is None else float(speed_scale)
            if not 0 < scale <= 1:
                raise ValueError("speed_scale must be in (0,1]")
            wp = waypoints[-1]
            scene = self.robot._scene_key()
            planned = None
            if motion_mode == "joints":
                q0 = np.asarray(q_now, dtype=float)
                dq = q_target - q0
                count = max(2, int(np.ceil(max(dur / 0.1, float(np.max(np.abs(dq))) / 0.05))))
                fs = np.linspace(0.0, 1.0, count + 1)
                us = fs**3 * (10.0 + fs * (-15.0 + 6.0 * fs))
                times = (fs * dur).tolist()
                qs = q0[None, :] + us[:, None] * dq[None, :]
                schedule = [("arm", 0.0, dur, cmd)]
                arm_stage = {"phase": "arm", "start_t": 0.0, "end_t": dur, "waypoint": 0, "status": "NOT CHECKED"}
                stage_groups = [[arm_stage]]
                stages.extend([arm_stage])
                kinematics["status"] = "PASS"
                detail = timing_violation(times, qs, self.velocity * scale, self.acceleration * scale, ARM)
                minimum = dur * detail["duration_scale"] if detail else dur
                if detail and minimum > dur + .001:
                    timing.update(status="FAIL", **detail)
                    timing["waypoint"] = 0
                    for peak in timing["peaks"].values():
                        peak["waypoint"] = 0
                    refused = self._refuse(
                        "velocity",
                        f"path exceeds joint speed or acceleration limits (min_duration={minimum:.2f}s; retry with duration >= {minimum*1.15:.2f}s)",
                        q_now)
                    refused["issues"][0].update(timing)
                    return {**refused, "min_duration": minimum, "diagnostics": diagnostics}
                timing["status"] = "PASS"
                phases = self._predict_cartesian(times, qs, positions, scene, schedule, stage_groups, scale)
                display_source = (times, qs)
            elif motion_mode == "cartesian":
                schedule = motion_slices([0., waypoints[-1]["t"]], cmd, waypoints)
                end = 0.
                stage_groups = []
                for phase in schedule:
                    start = end
                    group = []
                    if phase[0] == "arm":
                        end = phase[2]
                        for i, wp in enumerate(waypoints):
                            stamp = float(wp["t"])
                            if start < stamp <= end:
                                group.append({"phase": "arm", "start_t": start, "end_t": stamp,
                                              "waypoint": i, "status": "NOT CHECKED"})
                                start = stamp
                    else:
                        group.append({"phase": "close" if phase[1] else "open", "start_t": start,
                                      "end_t": end, "waypoint": locate(end), "status": "NOT CHECKED"})
                    stage_groups.append(group)
                    stages.extend(group)
                kinematics["status"] = "FAIL"
                times, qs, planned, minimum = sample_path(
                    self.geometry, positions, ARM, waypoints, interp,
                    self.velocity * scale, self.acceleration * scale)
                kinematics["status"] = "PASS"
                if minimum > times[-1] + .001:
                    timing.update(status="FAIL", **timing_violation(times, qs, self.velocity*scale,
                                  self.acceleration*scale, ARM))
                    timing["waypoint"] = locate(timing["t"])
                    for peak in timing["peaks"].values():
                        peak["waypoint"] = locate(peak["t"])
                    refused = self._refuse(
                        "velocity",
                        f"path exceeds joint speed or acceleration limits (min_duration={minimum:.2f}s; retry with duration >= {minimum*1.15:.2f}s)",
                        q_now)
                    refused["issues"][0].update(timing)
                    return {**refused, "min_duration": minimum, "diagnostics": diagnostics}
                timing["status"] = "PASS"
                phases = self._predict_cartesian(times, qs, positions, scene, schedule, stage_groups, scale)
                display_source = (times, qs)
            elif motion_mode == "free_space" and len(waypoints) == 1:
                arm_stage = {"phase": "arm", "waypoint": 0, "start_t": 0.,
                             "end_t": float(wp["t"]), "status": "FAIL", "role": "free_space"}
                stages.append(arm_stage)
                if self._grippers and self._grippers.state == GRASP_CANDIDATE:
                    raise ValueError("use a Cartesian verification lift before free-space transport")
                plan = self.robot.plan_pose(self.stamped(list(wp["pos"]) + list(wp["quat"])))
                trajectory = deserialize_message(plan.payload, RobotTrajectory)
                self.robot.validate_path(trajectory, state, step=.01)
                spline_t, spline_q = controller_samples(trajectory, ARM)
                PredictedScene(self.robot).validate(spline_t, [
                    [*row, *(positions[n] for n in FINGERS)] for row in spline_q])
                arm_stage.update(status="PASS", end_t=spline_t[-1])
                phases = [("arm", plan, self.attached_id, False, False)]
                times, qs = self._trajectory_rows(plan)
                final = gripper_bit(wp.get("gripper", cmd), cmd)
                if final != cmd:
                    end_positions = {**positions, **dict(zip(ARM, qs[-1]))}
                    stage = {"phase": "close" if final else "open", "waypoint": 0,
                             "start_t": times[-1], "end_t": times[-1], "status": "NOT CHECKED"}
                    stages.append(stage)
                    phases.extend(self._predict_cartesian([times[-1]], np.asarray([qs[-1]]),
                                  end_positions, scene, [("gripper", final)], [[stage]], scale))
                minimum = None
                display_source = None
            else:
                raise ValueError("expected cartesian path or single free_space goal")
            start_pose = np.asarray(self.geometry.query(positions, ARM)["tcp_pose"], float)
            motion = self._motion_class(start_pose, waypoints, planned)
            if motion_mode == "joints" and float(np.max(np.abs(np.asarray(qs[-1]) - np.asarray(qs[0])))) > 1e-4:
                motion = "move"
            if motion == "too_small":
                refused = self._refuse(
                    "below_resolution",
                    below_resolution_message(),
                    q_now)
                return {**refused, "diagnostics": diagnostics}
            grips = bool(gripper_changes(cmd, waypoints))
            departs = motion == "move"
            if not departs:
                phases = [item for item in phases if item[0] != "arm"]
            if not departs and not grips:
                duration = float(times[-1])
                phases = [("hold", duration)] if duration >= 0.05 else []
            if not phases:
                raise ValueError("trajectory has no motion")
            if not self.episodes.current(operation):
                raise RuntimeError("cancelled during planning")
            stationary = motion == "hold"
            times, qs, samples = self._path_report(times, qs)
            plan_id = uuid.uuid4().hex[:12]
            scene = scene if scene is not None else ()
            phases = tuple(phases)
            payload = b""
            for item in phases:
                if item[0] == "arm":
                    payload = item[1].payload
                    break
            self.registry.add(PlanRecord(
                plan_id=plan_id, episode_id=self.episode_token or "",
                created_monotonic=0, expires_monotonic=0,
                request_fingerprint=request_key(waypoints, interp, speed_scale, motion_mode),
                requested_waypoints=tuple(waypoints), interpolation=str(interp),
                speed_scale=None if speed_scale is None else float(speed_scale),
                motion_mode=str(motion_mode),
                initial_robot_state=tuple(positions.items()), initial_gripper_state=int(cmd),
                scene_revision=scene, attached_objects=scene[1] if len(scene) > 1 else (),
                trajectory_payload=payload, execution_phases=phases,
                duration=float(times[-1]), stationary=stationary,
            ))
            self.last_preview = plan_id
            goal = qs[-1]
            quat = list(wp["quat"])
            tcp_goal = [float(wp["pos"][0]), float(wp["pos"][1]), float(wp["pos"][2]),
                        float(quat[1]), float(quat[2]), float(quat[3]), float(quat[0])]
            arm_phase = next((item[1] for item in phases if item[0] == "arm"), None)
            if display_source is None and arm_phase is not None:
                display = arm_phase
            else:
                display = self._arm_plan(times, qs, positions, scene)[0]
            self._remember(plan_id, display, goal, tcp_goal)
            tracked = gripper_track(times, cmd, waypoints)
            pose_errors = []
            if planned is not None:
                for target, sample in zip(planned, samples):
                    pose_errors.append(self._pose_error(np.asarray(target, float), sample["q"]))
            return {"ok": True, "issues": [], "plan_id": plan_id, "duration": times[-1], "diagnostics": diagnostics,
                    "min_duration": minimum, "t": times, "kind": motion_mode,
                    "tcp_planned": None if planned is None else [list(map(float, row)) for row in planned],
                    "gripper": tracked,
                    "pos_err_mm": None if not pose_errors else [item["pos_err_mm"] for item in pose_errors],
                    "rot_err_deg": None if not pose_errors else [item["rot_err_deg"] for item in pose_errors],
                    "start": {"q": qs[0], "pos": samples[0]["tcp_pose"][:3],
                              "quat": samples[0]["tcp_pose"][3:], "gripper": cmd},
                    "q": qs, "tcp_fk": [sample["tcp_pose"] for sample in samples],
                    "links": [sample["links"] for sample in samples], "n_steps": len(times),
                    "message": "MoveIt accepted the trajectory. The arm did not move."}
        except Exception as exc:
            stage = next((s for s in stages if s["status"] == "FAIL"), {})
            if kinematics["status"] == "FAIL":
                match = re.search(r"waypoint (\d+)(?:, fraction ([0-9.]+))?", str(exc))
                if match:
                    i = int(match[1])
                    kinematics.update(waypoint=i, phase="kinematics")
                    if match[2]:
                        start = float(waypoints[i-1]["t"]) if i else 0.
                        kinematics["t"] = start + float(match[2]) * (float(waypoints[i]["t"]) - start)
            if isinstance(exc, PhaseTimingError):
                timing.update(status="FAIL", **exc.detail, waypoint=locate(exc.detail["t"]))
                for peak in timing["peaks"].values():
                    peak["waypoint"] = locate(peak["t"])
                result = self._refuse("velocity", str(exc), q_now)
                result["issues"][0].update(timing)
                return {**result, "diagnostics": diagnostics, "min_duration": times[-1]*timing["duration_scale"]}
            if isinstance(exc, CollisionAt):
                state = dict(zip([*ARM, *FINGERS], exc.configuration))
                stage.update(t=exc.stamp, contacts=exc.contacts, q=list(exc.configuration[:len(ARM)]),
                             fingers_m=list(exc.configuration[len(ARM):]),
                             tcp=self.geometry.query(state, ARM)["tcp_pose"])
            message = str(exc)
            if stage:
                message += (f" ({stage['phase']}, waypoint {stage['waypoint']}, "
                            f"t={stage.get('t', stage['end_t']):.3f}s)")
            result = self._refuse("collision" if isinstance(exc, CollisionAt) else "planning_error", message, q_now)
            result["issues"][0].update(kinematics if kinematics["status"] == "FAIL" else stage)
            return {**result, "diagnostics": diagnostics}
        finally:
            self.activity = "idle"

    def _refuse(self, kind, message, q_now):
        # A rejected preview must not discard a trajectory the caller already checked.
        self.robot.pending = None
        self.activity = "idle"
        return {"ok": False, "issues": [issue(kind, message)], "plan_id": None,
                "duration": None, "min_duration": None, "q": q_now, "tcp_fk": [], "message": message}

    def execute(self, plan_id=None, waypoints=None, interp="minjerk", speed_scale=None,
                motion_mode="cartesian", joints=None, duration=None):
        """Run a stored preview when plan_id is set. Raw waypoints plan a new checked path.

        There is no fallback to the most recent preview. A missing id is a new request.
        """
        waypoints = waypoints or []
        if not self._scenes_for().motion_allowed:
            raise RuntimeError(self._scenes_for().motion_block_reason)
        try:
            operation = self.episodes.operation("execute")
        except LifecycleError as exc:
            raise RuntimeError(str(exc)) from exc
        if not plan_id:
            preview = self.preview(waypoints, interp, speed_scale, motion_mode,
                                   joints=joints, duration=duration)
            if not preview["ok"]:
                raise ValueError(preview["message"])
            plan_id = preview["plan_id"]
        peek = self.registry.get(plan_id)
        if peek is None:
            raise ValueError("unknown plan")
        if waypoints:
            key = request_key(waypoints, interp, speed_scale, motion_mode)
            if key != peek.request_fingerprint:
                raise ValueError("stale plan: the request does not match this preview")
        if peek.initial_gripper_state != gripper_bit(self.gripper_command, 0):
            self.registry.finish(plan_id, INVALIDATED)
            raise ValueError("gripper changed since planning")
        entry = self.registry.claim(plan_id, self.episode_token or "")
        before, _ = self.q()
        epoch = self.motion_epoch
        self._epoch = epoch
        self.activity = "executing"
        dispatched = []
        revalidated = False
        outcome = FAILED
        active_phase = None
        try:
            if self.episodes.snapshot()["status"] in (
                    "CANCELLING", "CANCELLED", "FINISHED", "STOP_UNCONFIRMED", "FAILED", "FINISHING"):
                raise RuntimeError("the episode is over")
            state = self.robot.get_robot_state()
            drift = self._arm_drift(entry.initial_robot_state, state.joint_state)
            if drift:
                name, amount = drift
                raise ValueError(f"Robot state changed since planning: {name} {amount:+.5f}")
            if self.motion_epoch != epoch or self.mode == "over":
                raise RuntimeError("cancelled" if self.motion_epoch != epoch else "the episode is over")
            for index, phase in enumerate(entry.execution_phases):
                if not self._scenes_for().motion_allowed:
                    raise ValueError(self._scenes_for().motion_block_reason)
                if phase[0] == "arm" and self._grippers and self._grippers.uncertain_release:
                    raise ValueError("unobserved release; arm was not dispatched")
                active_phase = {"plan_id": plan_id, "index": index, "kind": phase[0]}
                if phase[0] == "gripper":
                    active_phase["closed"] = bool(phase[1])
                self.recorder.diagnostic("phases", event="begin", **active_phase)
                if not self.episodes.current(operation):
                    raise RuntimeError("cancelled")
                if self.motion_epoch != epoch:
                    raise RuntimeError("cancelled")
                if self.mode == "over":
                    raise RuntimeError("the episode is over")
                if phase[0] == "hold":
                    drift = self._arm_drift(entry.initial_robot_state, self.robot.get_robot_state().joint_state)
                    if drift:
                        name, amount = drift
                        raise ValueError(f"Robot state changed since planning: {name} {amount:+.5f}")
                    self._budget(float(phase[1]))
                    deadline = time.monotonic() + float(phase[1])
                    while time.monotonic() < deadline:
                        if self.motion_epoch != epoch:
                            raise RuntimeError("cancelled")
                        if self.mode == "over":
                            raise RuntimeError("the episode is over")
                        time.sleep(0.05)
                    dispatched.append({"kind": "hold", "duration_s": float(phase[1])})
                elif phase[0] == "gripper":
                    expected = phase[2] if len(phase) > 2 else UNSET
                    if not phase[1] and expected is not UNSET:
                        measured = self.attached_id
                        manager = self._grippers_for()
                        if len(phase) > 3 and phase[3] and manager.state == GRASP_CANDIDATE:
                            measured = "col:" + str(manager.target_id)
                        if measured != expected:
                            raise ValueError("release target no longer matches the measured grasp")
                    if gripper_bit(self.gripper_command, 0) != phase[1]:
                        self.gripper(bool(phase[1]), manage_activity=False, expected=expected)
                    if expected is not UNSET:
                        manager = self._grippers_for()
                        if phase[1] and expected:
                            if manager.state != GRASP_CANDIDATE or "col:" + str(manager.target_id) != expected:
                                raise ValueError("predicted close did not produce the measured grasp candidate")
                        if phase[1] and expected is None and manager.state != CLOSED_EMPTY:
                            raise ValueError("expected an empty close but measured unexpected finger contact")
                        if not phase[1] and (self.attached_id or manager.candidate or
                                             manager.state not in ("OPEN", "RELEASED")):
                            raise ValueError("release was not confirmed; retreat was not dispatched")
                    dispatched.append({"kind": "gripper", "closed": bool(phase[1])})
                else:
                    _, positions = self.q()
                    tcp_before = self.geometry.query(positions, ARM)["tcp_pose"]
                    trajectory = deserialize_message(phase[1].payload, RobotTrajectory).joint_trajectory
                    final = {**positions, **dict(zip(trajectory.joint_names, trajectory.points[-1].positions))}
                    requested_z = self.geometry.query(final, ARM)["tcp_pose"][2] - tcp_before[2]
                    contact = None
                    if len(phase) > 2:
                        expected, candidate, verify = phase[2:]
                        if candidate:
                            manager = self._grippers_for()
                            if manager.state != GRASP_CANDIDATE or "col:" + str(manager.target_id) != expected:
                                raise ValueError("missing measured candidate before verification lift")
                        elif self.attached_id != expected:
                            raise ValueError("measured attachment changed before transport")
                        contact = (expected, candidate)
                    sent = self._dispatch(phase[1], epoch, contact)
                    self._after_arm_phase(operation, tcp_before, requested_z)
                    if len(phase) > 2 and (verify or (expected and not candidate)) and self.attached_id != expected:
                        raise ValueError("lift or transport did not retain the confirmed object")
                    revalidated = revalidated or sent["revalidated"]
                    dispatched.append(sent)
                self.recorder.diagnostic("phases", event="complete", held=self.held, **active_phase)
                active_phase = None
                self._phase_gate(f"after-{index}-{phase[0]}")
            outcome = CONSUMED
        except Exception as exc:
            cancelled = (self.motion_epoch != epoch or getattr(exc, "kind", "") == "cancelled"
                         or str(exc) == "cancelled")
            outcome = CANCELLED if cancelled else FAILED
            if active_phase is not None:
                self.recorder.diagnostic("phases", event="cancelled" if cancelled else "failed",
                                         held=self.held, **active_phase)
            tcp = self._tcp_xyzq()
            where = f"; arm stopped at tcp [{tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}]" if tcp else ""
            message = ("cancelled: " if cancelled else "") + str(exc) + where
            self.last = {"kind": "execute", "status": "stopped", "n_steps": 0, "message": message}
            raise RuntimeError(message) from exc
        finally:
            self.registry.finish(plan_id, outcome)
            if self.last_preview == plan_id:
                self.last_preview = None
            if self.motion_epoch == epoch:
                self.activity = "idle"
            if outcome != CONSUMED:
                self._end_grasp_episode("execute interrupted")
        after, _ = self.q()
        moved = max(abs(a - b) for a, b in zip(before, after))
        if any(phase[0] in ("arm", "hold") for phase in entry.execution_phases):
            self._invalidate_perception("trajectory or hold completed")
        self.last = {"kind": "execute", "status": "done", "n_steps": 1,
                     "message": f"executed {plan_id}; max joint change {moved:.4f} rad"}
        return {"ok": True, "plan_id": plan_id, "reused": False, "revalidated": revalidated,
                "dispatched": dispatched, "message": self.last["message"], "observation": self.observe()}

    def _execute_checked(self, plan, epoch, contact=None, *, goal_position_tolerance=None):
        def cancellation_guard():
            if self.motion_epoch != epoch:
                raise RuntimeError("cancelled")

        def verify(scene, trajectory, state):
            local = PredictedScene(self.robot, captured=scene)
            measured = dict(zip(state.joint_state.name, state.joint_state.position))
            names = list(trajectory.joint_trajectory.joint_names)
            first = trajectory.joint_trajectory.points[0]
            if ((first.time_from_start.sec or first.time_from_start.nanosec)
                    and (first.velocities or first.accelerations)):
                # The controller constructs this leading spline from its own
                # unrecorded derivative state. A straight-line check is not proof.
                raise ValueError("cannot validate derivative spline before first controller knot")
            if set(names) == set(ARM) and len(names) == len(ARM):
                stamps, samples = controller_samples(trajectory, ARM)
                rows = [[*r, *(measured[n] for n in FINGERS)] for r in samples]
            elif set(names) == set(COMMAND_JOINTS) and len(names) == len(COMMAND_JOINTS):
                stamps, samples = controller_samples(
                    trajectory, FINGERS, step=.001, limits=(FINGER_VELOCITY_M_S,))
                rows = [[*(measured[n] for n in ARM), *r] for r in samples]
            else:
                raise ValueError("unsupported controller joints in saved trajectory")
            rows.insert(0, [measured[n] for n in [*ARM, *FINGERS]])
            stamps = [0., *stamps]
            def guard():
                cancellation_guard()
                if local.held != self.attached_id:
                    raise ValueError("live MoveIt attachment changed before dispatch")
                if contact is not None:
                    expected, candidate = contact
                    if candidate:
                        manager = self._grippers_for()
                        if manager.state != GRASP_CANDIDATE or "col:" + str(manager.target_id) != expected:
                            raise ValueError("missing measured candidate before verification lift")
                    elif local.held != expected:
                        raise ValueError("measured attachment changed before transport")
            guard()
            local.validate(stamps, rows)
            if contact and contact[1]:
                carried = local.fork()
                tcp = self.geometry.query(measured, ARM)["tcp_pose"]
                carried.attach(contact[0], self._tcp_matrix(tcp))
                carried.validate(stamps, rows)
            guard()

        options = {} if goal_position_tolerance is None else {
            "goal_position_tolerance": goal_position_tolerance}
        return self.robot._execute_plan(
            plan, validate_snapshot=verify, dispatch_guard=cancellation_guard, **options)

    def _dispatch(self, plan, epoch, contact=None):
        """Run the checked joint trajectory.

        The start snapshot is taken before validation and is the preview's start,
        not whatever pose validate_path walked through. A scene change rechecks
        this same trajectory. It does not grow a new one, and it does not refresh
        the plan's creation time.
        """
        trajectory = deserialize_message(plan.payload, RobotTrajectory)
        state = self.robot.get_robot_state()
        drift = self._arm_drift(plan.start, state.joint_state)
        if drift:
            name, amount = drift
            raise ValueError(f"Robot state changed since planning: {name} {amount:+.5f}")
        current = self.robot._scene_key()
        self.robot.validate_path(trajectory, state)
        revalidated = current != plan.scene
        if self.motion_epoch != epoch:
            raise RuntimeError("cancelled")
        measured = dict(zip(state.joint_state.name, [float(v) for v in state.joint_state.position]))
        # Finger opening after a grasp is measured, not the value assumed while planning.
        # The arm joints stay the ones this phase was built from.
        start = tuple((name, value if name in ARM else measured.get(name, value)) for name, value in plan.start)
        # A previous composite phase may have deliberately changed attachments
        # or pad permissions. Bind those to the measured phase boundary, but
        # never bless a replacement octomap just by rebinding this record.
        phase_scene = (*current[:OCTOMAP_INDEX], plan.scene[OCTOMAP_INDEX], *current[OCTOMAP_INDEX+1:])
        rebound = Plan(plan.payload, plan.created, start, phase_scene, time.monotonic() + 120.0)
        self._charge_plan(rebound)
        self.robot.pending = rebound
        if self.motion_epoch != epoch:
            self.robot.pending = None
            raise RuntimeError("cancelled")
        map_revalidated = self._execute_checked(rebound, epoch, contact)
        path = trajectory.joint_trajectory
        return {
            "kind": "arm", "revalidated": revalidated or bool(map_revalidated), "names": list(path.joint_names),
            "positions": [[float(v) for v in pt.positions] for pt in path.points],
            "times": [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in path.points],
        }

    @staticmethod
    def _trajectory_duration(plan):
        points = deserialize_message(plan.payload, RobotTrajectory).joint_trajectory.points
        last = points[-1].time_from_start
        return float(last.sec + last.nanosec * 1e-9)

    def _charge_plan(self, plan):
        self._budget(self._trajectory_duration(plan))

    def _span_gripper_motion(self, plan, target):
        """Normalize an implicit single jaw knot before final path validation."""
        trajectory = deserialize_message(plan.payload, RobotTrajectory)
        try:
            raw = trajectory_goal_record(trajectory.joint_trajectory)
            # SDK smoke tests do not always enable episode recording.
            with open("/tmp/rc10-gripper-plans.jsonl", "a") as handle:
                handle.write(json.dumps({"t": time.time(), "requested_target_m": target,
                                         "trajectory": raw}) + "\n")
            require_gripper_target(trajectory.joint_trajectory, target)
            changed = span_single_point(
                trajectory.joint_trajectory, dict(plan.start), JointTrajectoryPoint)
            controller_samples(trajectory, FINGERS, step=.001,
                               limits=(FINGER_VELOCITY_M_S,))
        except Exception:
            self.robot.pending = None
            raise
        if not changed:
            return plan
        updated = replace(plan, payload=serialize_message(trajectory))
        self.robot.pending = updated
        return updated

    def _stretch_home(self, plan, duration):
        """Keep the MoveIt path and stretch time, so derivative limits remain satisfied."""
        minimum = self._trajectory_duration(plan)
        if duration is None or minimum == 0.0 or duration <= minimum:
            return plan
        trajectory = deserialize_message(plan.payload, RobotTrajectory)
        scale = duration / minimum
        for point in trajectory.joint_trajectory.points:
            old = point.time_from_start
            ns = round((old.sec * 1_000_000_000 + old.nanosec) * scale)
            old.sec, old.nanosec = divmod(ns, 1_000_000_000)
            point.velocities = [value / scale for value in point.velocities]
            point.accelerations = [value / scale**2 for value in point.accelerations]
        stretched = replace(plan, payload=serialize_message(trajectory))
        self.robot.pending = stretched
        return stretched

    def _settle_window(self, duration, started, operation, epoch):
        """Keep the requested hold time while retaining cancellation across phases."""
        deadline = started + duration
        while self.episodes.current(operation) and self.motion_epoch == epoch:
            left = deadline - time.monotonic()
            if left <= 0.0:
                return
            operation.cancellation_event.wait(min(left, 0.05))
        raise RuntimeError("cancelled")
    def _budget(self, seconds=0.):
        if self.motions >= MAX_MOTIONS:
            raise RuntimeError(f"motion budget exhausted ({MAX_MOTIONS})")
        if self.motion_seconds + seconds > self.max_motion_seconds:
            raise RuntimeError("motion time budget exhausted")
        self.motion_seconds += seconds
        self.motions += 1

    def gripper(self, closed, manage_activity=True, duration=None, expected=UNSET):
        try:
            operation = self.episodes.operation("gripper")
        except LifecycleError as exc:
            raise RuntimeError(str(exc)) from exc
        epoch = self.motion_epoch
        manager = self._grippers_for()
        if closed and manager.state == HOLDING_CONFIRMED and manager.commanded == 1:
            return {"ok": True, "message": "already closed", "observation": self.observe()}
        if manage_activity:
            self.activity = "executing"
        open_lease = False
        try:
            if not self.episodes.current(operation):
                raise RuntimeError("cancelled")
            _, measured = self.q()
            measured_fingers = tuple(measured[name] for name in FINGERS)
            if not closed and endpoint_reached(measured_fingers, OPEN):
                # An already-open fast path must be based on fresh measurements,
                # not a summed aperture or a re-timestamped cached JointState.
                open_rows = self._finger_samples(time.monotonic())
                measured = open_rows[-1]["position"]
                measured_fingers = tuple(measured[name] for name in FINGERS)
                tcp = tuple(self.geometry.query(measured, ARM)["tcp_pose"])
                already_open = all(endpoint_reached(
                    (row["position"][name] for name in FINGERS), OPEN) for row in open_rows)
                already_open = already_open and manager.recognize_open(
                    operation, GripperSample(open_rows[-1]["monotonic"], measured_fingers, tcp))
                if already_open:
                    self.gripper_command = 0.0
                    self.gripper_backend.set_position(OPEN)
                    effort = getattr(self.joints, "effort", ()) if self.joints is not None else ()
                    effort_by_name = dict(zip(self.joints.name, effort)) if effort else {}
                    self.gripper_backend.observe(
                        measured_fingers[0], measured_fingers[1],
                        tuple(effort_by_name.get(name, 0.0) for name in FINGERS) if effort_by_name else None,
                        manager.state,
                    )
                    self.last = {"kind": "gripper", "status": "done", "n_steps": 0,
                                 "message": "already open"}
                    return {"ok": True, "message": "already open", "observation": self.observe(),
                            "duration": 0.0, "trajectory_duration": 0.0}
            if not self._scenes_for().motion_allowed:
                raise RuntimeError(self._scenes_for().motion_block_reason)
            contact_target = None
            if closed:
                if manager.candidate is not None:
                    manager.abort("reclose")
                if not self.perceived:
                    self.refresh()
                self._grasp_reference = None
                self._grasp_readings.clear()
                selected, contact_target = self._grasp_target()
                selected_id = None if selected is None else "col:" + selected["id"]
                if expected is not UNSET and selected_id != expected:
                    raise ValueError("measured close target does not match preview")
                if selected is not None:
                    session = self._spatial()
                    oid = selected["id"]
                    PredictedScene(self.robot).require_measured_box(
                        selected_id, contact_geometry(selected)["centroid"])
                    signature = session.pick_signature(oid)
                    self._finger_permissions(oid)
                    self._grasp_reference = (selected, signature, set(session.state.perception.objects))
                manager.begin_close(operation, None if selected is None else selected["id"])
            else:
                manager.begin_open(operation)
                if not endpoint_reached(measured_fingers, OPEN):
                    # Release must be possible while the pads still touch the object they
                    # hold (e.g. after a bridge restart lost the grasp record). Lease only
                    # the pad pair of the observed object between the jaws, for this open.
                    open_lease = self._release_contact_lease(operation, measured_fingers)
            target = self.gripper_backend.set_position(
                contact_target if closed and selected is not None else (0.0 if closed else OPEN))
            self.gripper_backend.set_force(DEFAULT_FORCE_N)
            self.gripper_backend.set_speed(FINGER_VELOCITY_M_S)
            positional = not closed or selected is None
            goal_tolerance = POSITION_TOLERANCE_M if positional else CONTACT_TOLERANCE_M
            plan = self._span_gripper_motion(
                self.robot.plan_joints(dict.fromkeys(COMMAND_JOINTS, target)), target)
            trajectory_duration = self._trajectory_duration(plan)
            effective_duration = max(duration or 0.0, trajectory_duration)
            self._budget(effective_duration)
            if not self.episodes.current(operation) or self.motion_epoch != epoch:
                raise RuntimeError("cancelled")
            self.gripper_command = float(closed)
            started = time.monotonic()
            self.recorder.diagnostic("phases", event="gripper_goal", target_m=target,
                                     position_tolerance_m=goal_tolerance, positional=positional,
                                     planned_duration_s=trajectory_duration)
            self._execute_checked(plan, epoch, goal_position_tolerance=goal_tolerance)
            self._settle_window(effective_duration, started, operation, epoch)
            rows = self._finger_samples(time.monotonic())
            self._invalidate_perception("gripper moved")
            wanted = (manager.target_id,) if manager.target_id else ()
            if not closed and self._held_geometry is not None:
                pos = rows[-1]["position"]
                if endpoint_reached((pos[n] for n in FINGERS), OPEN):
                    tcp = self.geometry.query(pos, ARM)["tcp_pose"]
                    self._spatial().release_estimate(self._held_geometry, self._tcp_matrix(tcp))
            objects = self.refresh(wanted=wanted)
            candidate = None if self._grasp_reference is None else self._grasp_reference[0]
            if closed and candidate is not None:
                # Before a lift, full or partial occlusion by the closing jaws may hide
                # or shift the visible fragment's centroid. Use the pre-close geometry
                # only for candidate establishment (never as lift evidence).
                fresh = next((o for o in objects if o["id"] == candidate["id"]), None)
                if fresh is None:
                    reg = self._world_bounds.get("col:" + candidate["id"])
                    fallback = {**candidate, "points": (), "aabb": reg["aabb"]} if reg else {**candidate, "points": ()}
                    objects = [*objects, fallback]
                elif rows:
                    last_pos = rows[-1]["position"]
                    last_tcp = tuple(self.geometry.query(last_pos, ARM)["tcp_pose"])
                    last_fingers = tuple(last_pos[n] for n in FINGERS)
                    gf = self._grasp_object(fresh)
                    if not between_fingers(last_tcp, last_fingers, gf["centroid"], gf["size"]):
                        reg = self._world_bounds.get("col:" + candidate["id"])
                        fallback = {**candidate, "points": (), "aabb": reg["aabb"]} if reg else {**candidate, "points": ()}
                        objects = [fallback if o["id"] == candidate["id"] else o for o in objects]
            self._record_grasp_samples(operation, rows, objects)
            if not self._scenes_for().motion_allowed:
                raise ValueError(self._scenes_for().motion_block_reason)
            if not closed and manager.uncertain_release:
                raise ValueError("released object not observed; open and reobserve before moving")
            if not closed and isinstance(expected, str) and not any(
                    "col:" + obj["id"] == expected and obj.get("source") == "perception"
                    and len(obj.get("points", ())) for obj in objects):
                # The last measured box may be kept conservatively in the world,
                # but an estimated release location is not evidence for a retreat.
                raise ValueError("released object not observed; retreat was not dispatched")
            pos = rows[-1]["position"]
            effort = rows[-1].get("effort") or {}
            self.gripper_backend.observe(
                pos.get(MASTER_JOINT), pos.get(FINGERS[1]),
                (effort.get(MASTER_JOINT), effort.get(FINGERS[1])) if effort else None,
                manager.state)
            if positional and not all(endpoint_reached(
                    (row["position"][name] for name in FINGERS), target) for row in rows):
                raise ValueError(
                    f"gripper endpoint not reached: target={target:.4f} m, "
                    f"measured={[pos[n] for n in FINGERS]}, tolerance={POSITION_TOLERANCE_M} m")
            if not closed and manager.state not in ("OPEN", "RELEASED"):
                raise ValueError(f"open not confirmed: {manager.state}")
            if closed and manager.state in ("CLOSING", "ERROR", "UNKNOWN"):
                raise ValueError(f"close not settled: {manager.state}")
            if closed and positional and manager.state != CLOSED_EMPTY:
                raise ValueError(f"empty close not confirmed: {manager.state}")
        except Exception:
            self._invalidate_perception("gripper operation interrupted")
            if self.episodes.current(operation):
                self.gripper_backend.fail("controller_error")
                manager.abort("controller_error")
            else:
                self.gripper_backend.cancel()
                manager.abort("cancel")
            self._update_held()
            raise
        finally:
            if open_lease:
                self._scenes_for().release_permissions("open_complete")
            if manage_activity and self.motion_epoch == epoch:
                self.activity = "idle"
        message = "closed" if closed else "opened"
        if closed and manager.state not in (CLOSED_EMPTY, GRASP_CANDIDATE, HOLDING_CONFIRMED):
            # A completed close command is not evidence that a grasp succeeded.
            message = f"close finished: {manager.state}"
        self.last = {"kind": "gripper", "status": "done", "n_steps": 1, "message": message}
        return {"ok": True, "message": message, "grasp_state": manager.state,
                "observation": self.observe(), "duration": effective_duration,
                "trajectory_duration": trajectory_duration}

    def _release_contact_lease(self, operation, fingers):
        """Lease pad contact for the one observed object held between the jaws while opening."""
        scene = self._scenes_for()
        if any(lease.status != "restored" for lease in scene.leases()):
            return False
        _, pos = self.q()
        tcp = np.asarray(self.geometry.query(pos, ARM)["tcp_pose"][:3], dtype=float)
        if not self.perceived:
            self.refresh()
        best = None
        for row in self._contact_rows():
            centre = np.asarray(row["centroid"], dtype=float)
            offset = centre - tcp
            if np.linalg.norm(offset[:2]) <= 0.03 and abs(offset[2]) <= 0.04:
                distance = float(np.linalg.norm(offset))
                if best is None or distance < best[0]:
                    best = (distance, row["id"])
        if best is None:
            return False
        self._finger_permissions(best[1])
        scene.grant_fingers(scene.collision_id_for(best[1]) or "col:" + best[1],
                            operation.episode_id, operation.operation_id,
                            getattr(operation, "deadline", None))
        self.recorder.diagnostic("phases", event="release_contact_lease", object=best[1],
                                 fingers_m=list(fingers))
        return True

    def _grasp_target(self):
        """Lease finger contact only for an observed object inside the open pads."""
        _, pos = self.q()
        tcp = self.geometry.query(pos, ARM)["tcp_pose"]
        fingers = tuple(pos[n] for n in FINGERS)
        diagnostics = []
        decision = {
            "t": time.time(), "tcp": list(tcp), "fingers_m": list(fingers),
            "revision": self.perception_snapshot_payload.get("revision"),
            "world_ids": sorted(self._seen_collision),
            "observations": [{"id": o["id"], "source": o.get("source"),
                              "kind": o.get("kind"), "aabb": o.get("aabb"),
                              "point_count": int(len(o.get("points", ())))}
                             for o in self.visible_objects()],
            "candidates": diagnostics,
        }
        try:
            oid, target = select_target(
                self._contact_rows(), tcp, fingers, self._seen_collision,
                diagnostics=diagnostics, require_registered=True)
            selected = next((o for o in self.visible_objects()
                             if "col:" + o["id"] == oid
                             and o.get("source") == "perception"), None)
            if oid is not None and selected is None:
                raise ValueError("selected contact target disappeared from observation")
            decision.update(selected=oid, target_m=target,
                            mode="contact_close" if selected is not None else "empty_close")
            return selected, target
        except Exception as exc:
            decision["error"] = str(exc)
            raise
        finally:
            # Log even in a technical SDK run with episode recording disabled.
            # Only sensor-derived summaries; no Gazebo truth.
            with open("/tmp/rc10-grasp-targets.jsonl", "a") as handle:
                handle.write(json.dumps(decision, default=lambda v: np.asarray(v).tolist()) + "\n")

    def _after_arm_phase(self, operation, tcp_before, requested_z):
        manager = self._grippers
        if manager is None or manager.state not in (GRASP_CANDIDATE, HOLDING_CONFIRMED):
            return
        rows = self._finger_samples(time.monotonic())
        self._invalidate_perception("arm moved")
        pos = rows[-1]["position"]
        tcp_after = self.geometry.query(pos, ARM)["tcp_pose"]
        measurements = [*self._grasp_readings, *(self.gripper_state(row["position"])[1] for row in rows)]
        session = self._spatial()
        target = manager.target_id
        lost = session.grip_lost_step(measurements) is not None
        was_candidate = manager.state == GRASP_CANDIDATE
        if lost and manager.state == HOLDING_CONFIRMED:
            # Remove the held mask so the next pass can recover the dropped geometry.
            if self._held_geometry is not None:
                session.release_estimate(self._held_geometry, self._tcp_matrix(tcp_after))
            self._held_geometry = None
        objects = self.refresh(wanted=(target,), held=False)
        self._record_grasp_samples(operation, rows, objects)
        current = next((obj for obj in objects if obj["id"] == target
                        and obj.get("source") == "perception"), None)
        if lost and was_candidate:
            manager.lose("finger gap collapsed during verification", None if current is None else self._grasp_object(current),
                         tcp_after)
            self._grasp_reference = None
            self._sync_attachment()
            self._update_held()
            return
        if lost and manager.state == HOLDING_CONFIRMED:
            manager.lose("finger gap collapsed", None if current is None else self._grasp_object(current),
                         tcp_after)
            self._sync_attachment()
            self._update_held()
        if requested_z < LIFT_CLEAR_M or manager.state != GRASP_CANDIDATE or self._grasp_reference is None:
            return
        before, signature, previous_ids = self._grasp_reference
        if current is not None and signature is not None:
            consistent, _reason = session.lift_verdict(target, signature, tcp_after, previous_ids)
            if consistent:
                manager.observe_lift(operation, self._grasp_object(before), self._grasp_object(current),
                                     tcp_before, tcp_after, signature["table_z"], requested_z)
        if manager.state == HOLDING_CONFIRMED:
            self._held_geometry = session.held_geometry(target, self._tcp_matrix(tcp_after))
            self._sync_attachment()
        else:
            manager.abort("lift_unconfirmed")
            self._grasp_reference = None
        self._update_held()

    def _check_attachment_identity(self):
        """A missing semantic record is not evidence that a physical load vanished."""
        request = GetPlanningScene.Request(components=PlanningSceneComponents(
            components=PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS))
        scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
        actual = {item.object.id for item in scene.robot_state.attached_collision_objects}
        expected = set() if self.attached_id is None else {self.attached_id}
        if actual != expected:
            raise RuntimeError("unreconciled MoveIt attachment; refusing motion")

    def home(self, duration=None):
        self._check_attachment_identity()
        if self._grippers and self._grippers.uncertain_release:
            raise ValueError("release unresolved; open and reobserve before home")
        if self._grippers and self._grippers.state == GRASP_CANDIDATE:
            raise ValueError("use a verification lift or open before home")
        if not self._scenes_for().motion_allowed:
            raise RuntimeError(self._scenes_for().motion_block_reason)
        try:
            operation = self.episodes.operation("home")
        except LifecycleError as exc:
            raise RuntimeError(str(exc)) from exc
        epoch = self.motion_epoch
        self.activity = "executing"
        try:
            plan = self._stretch_home(self.robot.plan_joints(dict(zip(ARM, self.ready))), duration)
            trajectory_duration = self._trajectory_duration(plan)
            effective_duration = max(duration or 0.0, trajectory_duration)
            self._budget(effective_duration)
            if not self.episodes.current(operation) or self.motion_epoch != epoch:
                raise RuntimeError("cancelled")
            self._remember("home", plan, self.ready, None)
            _, positions = self.q()
            tcp_before = self.geometry.query(positions, ARM)["tcp_pose"]
            started = time.monotonic()
            map_revalidated = self._execute_checked(plan, epoch)
            self._settle_window(effective_duration, started, operation, epoch)
            self._after_arm_phase(operation, tcp_before, 0.0)
            self._invalidate_perception("home moved arm")
            if gripper_bit(self.gripper_command, 0) != 0:
                self.gripper(False, manage_activity=False)
        finally:
            if self.motion_epoch == epoch:
                self.activity = "idle"
        self.last = {"kind": "home", "status": "done", "n_steps": 1, "message": "ready pose"}
        return {"ok": True, "message": "ready pose", "observation": self.observe(),
                "duration": effective_duration, "trajectory_duration": trajectory_duration,
                "revalidated": bool(map_revalidated)}

    def stop(self):
        """Agent stop. Ends the current operation and leaves the episode open once motion is still."""
        self.episodes.agent_stop()
        self.motion_epoch += 1
        self._epoch = -1
        self.activity = "stopping"
        self.gripper_backend.cancel()
        cancelled = self.robot.cancel()
        confirmation = self._joints_settled(time.monotonic())
        settled = confirmation["confirmed"]
        if settled:
            self._end_grasp_episode("agent_stop")
            self.episodes.resume_after_agent_stop()
            self.robot._cancel_flag.clear()
            status = "RUNNING"
        else:
            self.episodes.begin_dashboard_cancel()
            self.episodes.resolve_cancel(False)
            self._end_grasp_episode("stop_unconfirmed")
            self.mode = "over"
            status = "STOP_UNCONFIRMED"
        self.activity = activity_after_stop(settled)
        self.last = {"kind": "stop", "status": "stopped" if settled else "unconfirmed", "n_steps": 0,
                     "message": "motion stopped" if settled else "stop unconfirmed"}
        return {"ok": settled, "cancelled": bool(cancelled), "motion_stopped": settled,
                "status": status, "message": self.last["message"], "stop_confirmation": confirmation}

    def cancel_episode(self):
        """Dashboard stop. Closes the episode after the arm is measured still."""
        entered = self.episodes.begin_dashboard_cancel()
        if entered != "CANCELLING":
            return {"ok": entered in ("CANCELLED", "FINISHED"), "status": entered,
                    "motion_stopped": entered == "CANCELLED", "cancelled": False,
                    "message": f"episode is {entered}"}
        self.motion_epoch += 1
        self._epoch = -1
        self.activity = "stopping"
        self.gripper_backend.cancel()
        self.robot.cancel()
        self.registry.invalidate_all()
        confirmation = self._joints_settled(time.monotonic())
        settled = confirmation["confirmed"]
        final = self.episodes.resolve_cancel(settled)
        self._end_grasp_episode("dashboard_cancel" if settled else "stop_unconfirmed")
        self.mode = "over"
        self.activity = activity_after_stop(settled)
        self.last_preview = None
        message = "episode cancelled" if final == "CANCELLED" else "stop unconfirmed"
        self.last = {"kind": "cancel", "status": final, "n_steps": 0, "message": message}
        return {"ok": final == "CANCELLED", "status": final, "motion_stopped": settled,
                "cancelled": settled, "message": message, "stop_confirmation": confirmation}

    def pick(self, cam, u, v):
        with self.perception_lock:
            self.observe()
            session = self._spatial()
            observation = session.last_group.by_id()[cam]
            point = session.locate_pixel(observation, u, v)
            if point["point"] is None:
                raise ValueError("no depth at that pixel")
            return {**point, "cam": cam, "frame_seq": observation.frame_seq}

    def agent_cloud(self, names, stride, max_depth, crop):
        from amp_ros_bridge.sensors import CaptureGroup

        with self.perception_lock:
            self.observe()
            session = self._spatial()
            group = session.last_group
            cameras = group.by_id()
            selected = CaptureGroup(group.frame_seq, tuple(cameras[name] for name in names), "ok")
            xyz, rgb, counts = session.fuse(selected, stride=stride, max_depth=max_depth, crop=crop)
            return xyz, rgb, counts, group.frame_seq

    def joint_values(self, q):
        current, pos = self.q()
        values = np.asarray(current if q is None else q, dtype=float)
        if values.shape != (len(ARM),) or not np.isfinite(values).all():
            raise ValueError("q must contain six finite joint angles")
        pos.update(zip(ARM, values.tolist()))
        return pos

    def _checked_configurations(self, configurations, held, ignore):
        rows = []
        for q in configurations:
            if q is None:
                rows.append(None)
                continue
            values = np.asarray(q, dtype=float)
            if values.shape != (len(ARM),) or not np.isfinite(values).all():
                raise ValueError("q must contain six finite joint angles")
            rows.append(values.tolist())
        snapshot = self._scenes_for().snapshot()
        results = check_configurations(self.robot, snapshot, rows, held, ignore, pose_of)
        embodiment = self._spatial().embodiment
        out = []
        for q, free, contacts in results:
            in_limits = all(self.geometry.limits[n][0] <= v <= self.geometry.limits[n][1]
                            for n, v in zip(ARM, q))
            out.append({"q": q, "reachable": True, "in_limits": in_limits,
                        "singular": agent_ik.singular(q, embodiment),
                        "collision_free": bool(free and in_limits), "contacts": contacts,
                        "min_clearance_m": None, "arm_inside": {}})
        return out

    def check(self, q=None, tcp=None, held=UNSET, ignore=()):
        if q is not None and tcp is not None:
            raise ValueError("check takes q or tcp")
        if tcp is not None:
            solved = self.ik_result(tcp, None, 1)
            best = next(iter(solved["solutions"]), {})
            q = best.get("q")
            if not solved["reachable"]:
                return {"ok": True, "reachable": False, "collision_free": False,
                        "q": q, "in_limits": best.get("in_limits"), "singular": best.get("singular"),
                        "contacts": [], "min_clearance_m": None, "arm_inside": {}}
        return {"ok": True, **self._checked_configurations([q], held, ignore)[0]}

    def check_batch(self, qs, held=UNSET, ignore=()):
        if not isinstance(qs, list) or not 1 <= len(qs) <= 256 or any(q is None for q in qs):
            raise ValueError("expected 1..256 joint configurations")
        return {"ok": True, "results": self._checked_configurations(qs, held, ignore)}


def public(obj):
    return {k: v for k, v in obj.items() if k not in ("points", "colors")}


def embodiment(arm, workspace_box):
    return {
        "name": "rc10",
        "cameras": [{"name": name, "width": 1280, "height": 720, "depth": True, "role": role}
                    for name, (_p, _f, role) in CAMERAS.items()],
        "arms": [arm],
        "end_effectors": [{
            "name": "gripper", "arm": "arm", "closing_axis": "y", "approach_axis": "z",
            "gripper": {"kind": "parallel", "model": "pgc_140_50", "stroke_m": STROKE_M,
                        "max_width_m": STROKE_M, "closed_empty": CLOSED_EMPTY_READING, "held_below": HELD_BELOW,
                        "tip_reach_m": {"open": 0.011, "closing": 0.011}},
        }],
        "workspace": {"support": "table", "box": workspace_box},
    }


class Handler(BaseHTTPRequestHandler):
    bridge: Bridge

    def log_message(self, fmt, *args):
        # Episode URLs are bearer credentials. Log the operation and status only.
        if len(args) >= 2:
            path = urlparse(self.path).path.split("/")
            route = "/".join(path[3:] if path[1:2] == ["s"] else path[1:])
            print(f"[bridge] {self.command} {route} {args[1]}", flush=True)

    def _drop_motion_lock(self):
        # Release before the response bytes go out. Otherwise the client can
        # start the next motion while this handler is still between write and finally.
        if getattr(self, "_hold_motion", False):
            self._hold_motion = False
            self.bridge.motion_lock.release()

    def _json(self, code, payload):
        self._drop_motion_lock()
        body = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _bytes(self, data, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _stream(self, name, kind):
        if name not in CAMERAS:
            self._json(404, {"message": "unknown camera"})
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = None
        try:
            while True:
                blob, token = self.bridge.latest_image(name, kind)
                if blob is not None and token != last:
                    last = token
                    mime = "image/png" if blob.startswith(b"\x89PNG") else "image/jpeg"
                    header = f"--frame\r\nContent-Type: {mime}\r\nContent-Length: {len(blob)}\r\n\r\n".encode()
                    self.wfile.write(header + blob + b"\r\n")
                    self.wfile.flush()
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            return

    def _read(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n) or b"{}")

    def _path(self):
        parsed = urlparse(self.path)
        parts = [p for p in parsed.path.split("/") if p]
        return parts, parse_qs(parsed.query)

    def _same_secret(self, got, expected):
        if not got or not expected or len(got) != len(expected):
            return False
        return secrets.compare_digest(got, expected)

    def authorized(self, parts):
        if self.command == "GET" and parts == ["health"]:
            return parts
        if parts[:1] == ["s"] and len(parts) >= 3:
            token = self.bridge.episode_token or ""
            if self._same_secret(parts[1], token):
                route = parts[2:]
                if route in (["_episode"], ["_episode", "finish"]):
                    return route
                if self.bridge.mode == "over":
                    self._json(410, {"message": "the episode is over"})
                    return None
                if route[:1] == ["api"] and route[1:2] != ["dashboard"]:
                    return route
        elif self._same_secret(self.headers.get("Authorization", ""), "Bearer " + self.server.control_key):
            return parts
        self._json(403, {"message": "route or credential refused"})
        return None

    def do_GET(self):
        parts, query = self._path()
        parts = self.authorized(parts)
        if parts is None:
            return
        try:
            self._get(parts, query)
        except Exception as exc:
            self._json(410 if "episode is over" in str(exc) else 400, {"message": str(exc)})

    def do_POST(self):
        original, _ = self._path()
        parts = self.authorized(original)
        if parts is None:
            return
        try:
            body = self._read()
            if not isinstance(body, dict):
                raise ValueError("JSON object required")
        except ValueError as exc:
            self._json(400, {"message": str(exc)})
            return
        collision_queries = (["api", "agent", "check"], ["api", "agent", "check_batch"])
        if (body.get("disable_collision") or body.get("skip_check")
                or (parts not in collision_queries and {"held", "ignore"}.intersection(body))):
            self._json(403, {"message": "collision checking cannot be disabled"})
            return
        serialized = parts in (["api", "plan", "preview"], ["api", "plan", "execute"],
                               ["api", "gripper"], ["api", "home"], ["api", "hold"],
                               ["_benchmark", "reserve"], ["_benchmark", "prepare"], ["_benchmark", "start"],
                               ["_episode", "begin"], ["_episode", "finish"])
        self._hold_motion = False
        if serialized and not self.bridge.motion_lock.acquire(blocking=False):
            self._json(409, {"message": "motion operation in progress"})
            return
        self._hold_motion = serialized
        try:
            if parts in (["_episode", "begin"], ["_episode", "finish"], ["_episode", "cancel"], ["api", "stop"]):
                with self.bridge.lifecycle_lock:
                    if original[:1] == ["s"] and not self._same_secret(original[1], self.bridge.episode_token):
                        self._json(403, {"message": "episode changed"})
                        return
                    self._post(parts, body)
            else:
                if serialized and original[:1] == ["s"] and not self._same_secret(original[1], self.bridge.episode_token):
                    self._json(403, {"message": "episode changed"})
                    return
                self._post(parts, body)
        except Exception as exc:
            code = 410 if "episode is over" in str(exc) else 400 if isinstance(exc, ValueError) else 409
            self._json(code, {"ok": False, "message": str(exc), "issues": [issue("refused", str(exc))]})
        finally:
            self._drop_motion_lock()

    def _get(self, parts, query):
        b = self.bridge
        if parts == ["health"]:
            if "capture_tf" in query:
                status = b.capture_tf_status()
                self._json(200 if status["ok"] else 503, status)
                return
            runtime = b.runtime_identity
            if "identity" in query:
                runtime = {**runtime, "mounted_sha256": source_digest(Path("/ws"))}
            self._json(200, {"ok": True, "mode": b.mode, "runtime": runtime})
        elif parts == ["_episode"]:
            self._json(200, {"state": "over" if b.mode == "over" else "ready",
                             "instruction": b.instruction, "end": b.mode == "over",
                             "wall_s": time.monotonic() - b.started_mono, "episode_timeout_s": b.episode_timeout})
        elif parts == ["api", "agent", "observation"] or parts == ["api", "state"]:
            self._json(200, b.observe() if parts[-1] == "observation" else {"state": "ready", "robot": b.observe()["robot"]})
        elif parts[:2] == ["api", "frame"] and len(parts) in (3, 4):
            seq = int(parts[3]) if len(parts) == 4 else b.observe()["frame_seq"]
            image, _msg = b.rgb(parts[2], b.bundle(parts[2], seq))
            self._bytes(png(np.ascontiguousarray(image)), "image/png")
        elif parts[:3] == ["api", "agent", "depth"] and len(parts) in (4, 5):
            seq = int(parts[4]) if len(parts) == 5 else b.observe()["frame_seq"]
            values, _msg = b.depth(parts[3], b.bundle(parts[3], seq))
            buf = io.BytesIO()
            np.save(buf, values.astype(np.float32))
            self._bytes(buf.getvalue(), "application/octet-stream")
        elif parts == ["api", "dashboard", "telemetry"]:
            self._json(200, b.telemetry(self.headers.get("X-Lab-View") == "1"))
        elif parts == ["api", "dashboard", "perception"]:
            self._json(200, b.perception_snapshot())
        elif parts == ["api", "dashboard", "scene"]:
            self._json(200, b.scene_view())
        elif parts == ["api", "dashboard", "cloud"]:
            stride = int((query.get("stride") or ["12"])[0])
            xyz, cols, counts = b.cloud(("scene", "j1_mount", "wrist"), max(4, min(stride, 32)))
            if len(xyz) > 2500:
                step = int(len(xyz) / 2500) + 1
                xyz, cols = xyz[::step], cols[::step]
            self._json(200, {"counts": counts, "xyz": xyz.reshape(-1).tolist(), "rgb": cols.reshape(-1).tolist()})
        elif parts == ["api", "dashboard", "description"]:
            self._bytes(b.description_xml().encode(), "application/xml")
        elif parts[:3] == ["api", "dashboard", "stream"] and len(parts) == 4:
            kind = (query.get("kind") or ["rgb"])[0]
            if kind not in ("rgb", "depth"):
                raise ValueError("kind must be rgb or depth")
            self._stream(parts[3], kind)
        elif parts[:2] == ["api", "cloud"]:
            for option in parts[2:]:
                key, value = option.split("=", 1)
                if key in query or key not in {"cams", "stride", "crop", "max_depth"}:
                    raise ValueError("invalid cloud parameter")
                from urllib.parse import unquote
                query[key] = [unquote(value)]
            names = tuple(c for c in (query.get("cams") or [""])[0].split(",") if c) or tuple(CAMERAS)
            stride = int((query.get("stride") or ["2"])[0])
            cutoff = float((query.get("max_depth") or ["3.0"])[0])
            crop = (query.get("crop") or ["1"])[0]
            if (not set(names) <= CAMERAS.keys() or len(set(names)) != len(names)
                    or stride < 1 or not np.isfinite(cutoff) or cutoff <= 0 or crop not in {"0", "1"}):
                raise ValueError("invalid cloud parameters")
            xyz, cols, counts, seq = b.agent_cloud(names, stride, cutoff, crop == "1")
            self._bytes(encode({"per_cam": counts, "seq": seq},
                               {"xyz": xyz, "rgb": cols}), "application/x-teleop-frame")
        elif parts == ["api", "scene"]:
            objs = b.visible_objects()
            header = {"objects": {o["id"]: {"label": o["label"], "color": o["color"], "aabb": o["aabb"],
                                            "source": o["source"], "kind": o["kind"],
                                            "pose": [0, 0, 0, 1, 0, 0, 0]} for o in objs}}
            self._bytes(encode(header), "application/x-teleop-frame")
        elif parts[:3] == ["api", "agent", "object_points"]:
            found = next((o for o in b.visible_objects() if o["id"] == parts[3]), None)
            if found is None:
                raise ValueError(f"unknown object {parts[3]}")
            stacked = np.concatenate([found["points"], found["colors"].astype(np.float32) / 255.0], 1)
            buf = io.BytesIO()
            np.save(buf, stacked.astype(np.float32))
            self._bytes(buf.getvalue(), "application/octet-stream")
        else:
            self._json(404, {"message": "not found"})

    def _post(self, parts, body):
        b = self.bridge
        # authorized() does not admit this prefix through episode credentials.
        if parts[:1] == ["_benchmark"] and len(parts) == 2:
            from rc10_evals.live_benchmark import dispatch
            self._json(200, dispatch(b, parts[1], body))
            return
        if parts == ["api", "dashboard", "record", "start"]:
            self._json(200, b.recorder.start(str(body.get("id") or "")))
            return
        if parts == ["api", "dashboard", "record", "stop"]:
            self._json(200, b.recorder.stop())
            return
        if b.mode == "over" and parts not in (["_episode", "begin"], ["_episode", "finish"], ["api", "stop"]):
            raise RuntimeError("the episode is over")
        if parts == ["_episode", "begin"]:
            reservation = getattr(b, "_benchmark_attempt", None)
            if body.get("benchmark_session_id") != getattr(reservation, "session", None):
                raise RuntimeError("benchmark reservation mismatch")
            token = secrets.token_urlsafe(32)
            timeout = body.get("episode_timeout_s")
            b.episodes.open(token, timeout_s=timeout)
            b._end_grasp_episode("episode_begin")
            b.instruction = str(body.get("instruction") or "")
            b.mode = "ready"
            b.episode_token = token
            if reservation is not None:
                reservation.lifecycle_token = token
            b.agent_objects.clear()
            b.objects.clear()
            b.exclusions.clear()
            b.next_object_id = 1
            b.perceived = False
            b.started_mono = time.monotonic()
            b.episode_timeout = timeout
            b.last_preview = None
            b.motion_seconds = 0.
            b.motions = 0
            b.registry.invalidate_all()
            b.robot._cancel_flag.clear()
            b.recorder.diagnostic("phases", event="episode_begin")
            self._json(200, {"ok": True, "instruction": b.instruction, "token": b.episode_token,
                             "status": b.episodes.snapshot()["status"]})
        elif parts == ["_episode", "finish"]:
            try:
                status = b.episodes.finish()
            except LifecycleError as exc:
                raise RuntimeError(str(exc)) from exc
            b.mode = "over"
            b._end_grasp_episode("episode_finish")
            b.registry.invalidate_all()
            b.last_preview = None
            self._json(200, {"ok": True, "state": "over", "status": status})
        elif parts == ["_episode", "cancel"]:
            self._json(200, b.cancel_episode())
        elif parts == ["api", "agent", "wait"]:
            until = body.get("until", "idle")
            timeout = float(body.get("timeout_s", 120))
            if until not in ("idle", "frame") or not 0 <= timeout <= 120:
                raise ValueError("invalid wait condition or timeout")
            after = int(body.get("after_seq", b.seq))
            deadline = time.monotonic() + timeout
            while b.mode != "over":
                ready = b.seq > after if until == "frame" else b.activity == "idle" and not b.motion_lock.locked()
                if ready or time.monotonic() >= deadline:
                    break
                time.sleep(.015)
            if b.mode == "over":
                raise RuntimeError("the episode is over")
            self._json(200, {"observation": b.observe(after_seq=after if until == "frame" and ready else None),
                             "timed_out": not ready})
        elif parts == ["api", "plan", "preview"]:
            self._json(200, b.preview(body.get("waypoints") or [], body.get("interp", "minjerk"),
                                      body.get("speed_scale"), body.get("motion_mode", "cartesian"),
                                      joints=body.get("joints"), duration=body.get("duration")))
        elif parts == ["api", "plan", "execute"]:
            preview = body.get("preview") if isinstance(body.get("preview"), dict) else None
            plan_id = body.get("plan_id") or (preview or {}).get("plan_id")
            waypoints = body.get("waypoints")
            self._json(200, b.execute(plan_id, waypoints, body.get("interp", "minjerk"),
                                      body.get("speed_scale"), body.get("motion_mode", "cartesian"),
                                      joints=body.get("joints"), duration=body.get("duration")))
        elif parts == ["api", "gripper"]:
            self._json(200, b.gripper(bool(body.get("closed")), duration=optional_duration(body)))
        elif parts == ["api", "hold"]:
            seconds = float(body["duration"])
            if not np.isfinite(seconds) or not 0 < seconds <= 60:
                raise ValueError("duration must be in (0,60] seconds")
            pose = pose7_of(b.robot.get_tcp_pose().pose)
            self._json(200, b.execute(waypoints=[{"pos": pose[:3], "quat": pose[3:], "t": seconds}]))
        elif parts == ["api", "home"]:
            self._json(200, b.home(duration=optional_duration(body)))
        elif parts == ["api", "stop"]:
            self._json(200, b.stop())
        elif parts == ["api", "dashboard", "fk_check"]:
            joints = b.joint_values(body.get("q"))
            pose = b.robot.get_tcp_pose({n: joints[n] for n in ARM}).pose
            self._json(200, {"geometry": b.geometry.query(joints, ARM)["tcp_pose"], "moveit": pose7_of(pose)})
        elif parts == ["api", "agent", "fk"]:
            self._json(200, b.geometry.query(b.joint_values(body.get("q")), ARM))
        elif parts == ["api", "agent", "ik"]:
            self._json(200, b.ik_result(body["tcp"], body.get("seed"), body.get("max", 4)))
        elif parts == ["api", "agent", "ik_batch"]:
            self._json(200, b.ik_batch(body["tcps"], body.get("seed"), body.get("max", 1)))
        elif parts == ["api", "agent", "check"]:
            self._json(200, b.check(body.get("q"), body.get("tcp"),
                                    body.get("held", UNSET), body.get("ignore", ())))
        elif parts == ["api", "agent", "check_batch"]:
            self._json(200, b.check_batch(body.get("qs"), body.get("held", UNSET),
                                          body.get("ignore", ())))
        elif parts == ["api", "pick"]:
            self._json(200, b.pick(body["cam"], float(body["u"]), float(body["v"])))
        elif parts == ["api", "agent", "reperceive"]:
            b.refresh()
            self._json(200, {"objects": [public(o) for o in b.visible_objects()],
                             "freshness": b._spatial().read().get("freshness"),
                             "notes": b._spatial().lease.notes,
                             "perception_seq": b._spatial().lease.revision,
                             "perception_revision": b._spatial().lease.revision})
        elif parts == ["api", "agent", "define_object"]:
            replace = body.get("replace", [])
            visible = {o["id"]: o for o in b.visible_objects()}
            if not isinstance(replace, list) or any(i not in visible for i in replace):
                raise ValueError("replace contains unknown object")
            if not b.perceived:
                b.refresh()
            session = b._spatial()
            scan = session.last_scan
            xyz, rgb = session.clean(scan.xyz, scan.rgb, session.lease.table_z, scan.q)
            draft = select_definition(body, xyz, rgb)
            obj = b._spatial().define(points=draft["points"], label=body.get("label"),
                                      kind=body.get("kind"), replace=tuple(replace))
            for i in replace:
                b._kept_collision.add(f"col:{i}")
                b._scenes_for().forget_semantic(i)
            b._adopt_perception()
            self._json(200, {"object": public(obj), "replaced": replace})
        elif parts == ["api", "agent", "segment"]:
            if not b.perceived:
                b.refresh()
            picked = b.pick(body["cam"], float(body["u"]), float(body["v"]))
            obj = b._spatial().segment(
                picked["point"], radius=float(body.get("radius_mm", 11)) / 1000.0,
                color_tol=body.get("color_tol"))
            b._adopt_perception()
            self._json(200, {"object": public(obj)})
        elif parts == ["api", "assist", "object_at"]:
            if not b.perceived:
                b.refresh()
            point = np.asarray(body["point"], float)
            limit = float(body.get("max_dist", 0.03))
            found = b._spatial().locate(point, limit)
            self._json(200, {"id": found["id"], "distance_m": found["distance_m"]})
        elif parts == ["api", "agent", "forget_object"]:
            if not b.perceived:
                b.refresh()
            oid = body.get("id")
            if oid not in {o["id"] for o in b.visible_objects()}:
                raise ValueError(f"unknown object {oid}")
            result = b._spatial().forget(oid)
            b._kept_collision.add(f"col:{oid}")
            try:
                b._scenes_for().forget_semantic(oid)
            except Exception:
                pass
            b._adopt_perception()
            self._json(200, result)
        elif parts == ["api", "agent", "robot"]:
            joints = b.joint_values(body.get("q"))
            gripper = body.get("gripper")
            if gripper is not None:
                if isinstance(gripper, bool) or not 0 <= gripper <= 1:
                    raise ValueError("gripper must be a number in [0,1]")
                joints.update(dict.fromkeys(FINGERS, OPEN * (1 - gripper)))
            self._json(200, {**b.geometry.query(joints, ARM, spheres=True), "gripper": gripper})
        else:
            self._json(404, {"message": "not found: " + "/".join(parts)})


def main():
    rclpy.init()
    bridge = Bridge()
    Handler.bridge = bridge
    port = int(os.environ.get("AMP_BRIDGE_PORT", "8710"))
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    CONTROL_KEY.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=CONTROL_KEY.parent) as tmp:
        tmp.write(secrets.token_urlsafe(48))
        tmp.flush()
        try:
            os.link(tmp.name, CONTROL_KEY)
        except FileExistsError:
            pass
    server.control_key = CONTROL_KEY.read_text().strip()
    if len(server.control_key) < 32:
        raise RuntimeError("invalid bridge control credential")
    print(f"[bridge] listening on {port}", flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        bridge.robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
