"""HTTP server that speaks the Apple AMP episode routes and drives RC10 through MoveIt.

The agent never receives a ROS node, a controller topic, or a Gazebo handle. Planning
uses the same services as rc10_examples.client.RC10, including its stale-plan checks.
Waypoint timing is not Apple's min-jerk clock: each accepted TCP pose becomes a
collision-checked MoveIt trajectory, and `duration` is only a lower bound the
caller asked for. A preview stores that trajectory and does not move the arm.
"""
import io
import json
import os
import threading
import traceback
import time
import uuid
import zlib
import struct
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, DisplayTrajectory, PlanningScene, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from tf2_ros import Buffer, TransformListener

from rc10_examples.client import ARM, FINGERS, RC10

from .perception import cluster, color_name, region_grow
from .record import SessionRecorder
from .wire import encode

CAMERAS = {
    "wrist": ("/wrist_camera", "wrist_camera_optical_frame", "wrist"),
    "j1_mount": ("/j1_camera", "j1_camera_optical_frame", "scene"),
    "scene": ("/camera", "camera_optical_frame", "scene"),
}
READY = (0.0, -0.45, 0.75, 0.0, 0.4, 0.0)
LIMITS = (-3.1416, 3.1415)
OPEN = 0.036
PROTECTED = {"table", "container", "post", "route_probe", "camera"}
TOKEN = os.environ.get("AMP_TOKEN", "rc10")
MAX_MOTIONS = int(os.environ.get("AMP_MAX_MOTION_COMMANDS", "50"))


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
        self.clouds = {}
        self.joints = None
        self.lock = threading.Lock()
        self.plans = {}
        self.motions = 0
        self.instruction = os.environ.get("AMP_INSTRUCTION", "")
        self.mode = "ready"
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
            self.robot.create_subscription(CameraInfo, f"{prefix}/color/camera_info",
                                           lambda msg, name=name: self.infos.__setitem__(name, msg),
                                           qos_profile_sensor_data)
            # optical_cloud publishes reliable keep-last, which a best-effort sensor
            # subscription never receives.
            self.robot.create_subscription(PointCloud2, f"{prefix}/points",
                                           lambda msg, name=name: self.clouds.__setitem__(name, msg), 5)
        self.robot.create_subscription(JointState, "/joint_states", self._joints, qos_profile_sensor_data)
        self.robot.create_subscription(DisplayTrajectory, "/display_planned_path", self._display_topic, 10)
        self.activity = "idle"
        self.display = None
        self._urdf = None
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
        self.joints = msg

    def seen_camera(self, name):
        self._seen_camera[name] = time.time()

    def want_depth(self, name):
        self._depth_until[name] = time.time() + 2.0

    def _image(self, name, kind, msg):
        self.frames.setdefault(name, {})[kind] = msg
        if kind == "rgb":
            self.seq += 1

    def q(self):
        msg = self.joints or self.robot.sample(JointState, "/joint_states", timeout=5)
        pos = dict(zip(msg.name, msg.position))
        return [float(pos[name]) for name in ARM], pos

    def gripper_state(self, pos):
        gap = float(pos.get("left_slide", OPEN) + pos.get("right_slide", OPEN))
        measured = max(0.0, min(1.0, 1.0 - gap / (2 * OPEN)))
        return 1.0 if measured > 0.8 else 0.0, measured, gap

    def camera_pose(self, name, stamp):
        frame = CAMERAS[name][1]
        when = ros_time(stamp)
        try:
            got = self.tf.lookup_transform("world", frame, when, timeout=rclpy.duration.Duration(seconds=1.0))
        except Exception:
            got = self.tf.lookup_transform("world", frame, rclpy.time.Time(),
                                           timeout=rclpy.duration.Duration(seconds=2.0))
        t = got.transform.translation
        r = got.transform.rotation
        rot = quat_matrix(r.x, r.y, r.z, r.w)
        out = np.eye(4)
        out[:3, :3] = rot
        out[:3, 3] = (t.x, t.y, t.z)
        return out

    def rgb(self, name):
        self.seen_camera(name)
        msg = self.frames.get(name, {}).get("rgb")
        if msg is None:
            raise TimeoutError(f"no frame from camera {name!r} yet")
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        return image, msg

    def depth(self, name):
        self.seen_camera(name)
        msg = self.frames.get(name, {}).get("depth")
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

    def cloud(self, names, stride):
        """Back-project each camera's depth. The Gazebo point topic is not required.

        A best-effort subscription never sees optical_cloud's reliable publisher,
        and that publisher was silent in this run, so the depth image is the source.
        """
        xyz, rgb, counts = [], [], {}
        stride = max(1, int(stride))
        for name in names:
            try:
                depth, msg = self.depth(name)
                image, _rgb_msg = self.rgb(name)
                info = self.infos[name]
            except Exception:
                continue
            k = np.array(info.k, float).reshape(3, 3)
            vs, us = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
            z = depth[vs, us]
            good = (z > 0.04) & (z < 3.0)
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
            xyz.append(world.astype(np.float32))
            rgb.append(np.ascontiguousarray(colors))
            counts[name] = int(len(world))
        if not xyz:
            return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8), {}
        return np.concatenate(xyz), np.concatenate(rgb), counts

    def observe(self):
        q, pos = self.q()
        cmd, measured, gap = self.gripper_state(pos)
        tcp = self.robot.get_tcp_pose().pose
        cameras = {}
        for name in CAMERAS:
            info = self.infos.get(name)
            rgb = self.frames.get(name, {}).get("rgb")
            if info is None or rgb is None:
                continue
            k = np.array(info.k, float).reshape(3, 3)
            cameras[name] = {
                "width": int(rgb.width), "height": int(rgb.height),
                "depth_width": int(rgb.width), "depth_height": int(rgb.height),
                "K": k.tolist(), "K_depth": k.tolist(),
                "T_world_cam": self.camera_pose(name, rgb.header.stamp).tolist(),
            }
        return {
            "instruction": self.instruction,
            "mode": "episode_over" if self.mode == "over" else "awaiting_plan",
            "step": self.motions, "max_steps": MAX_MOTIONS,
            "steps_left": max(0, MAX_MOTIONS - self.motions),
            "control_dt": 0.05, "frame_seq": self.seq,
            "embodiment": embodiment(),
            "robot": {"q": q, "gripper_cmd": cmd, "gripper_measured": measured,
                      "gripper_gap_m": gap, "ee_pose": pose7_of(tcp), "tcp_pose": pose7_of(tcp),
                      "q_min": [LIMITS[0]] * 6, "q_max": [LIMITS[1]] * 6, "q_home": list(READY)},
            "cameras": cameras, "held": self.held, "last_chunk": self.last,
            "objects": [public(o) for o in self.visible_objects()],
            "perception_notes": ["Objects come from the depth clouds. The table plane is removed. "
                                 "Gazebo model poses are not in this observation."],
        }

    def visible_objects(self):
        forgotten = {o["id"] for o in self.agent_objects if o.get("forgotten")}
        return [o for o in [*self.objects, *self.agent_objects] if o["id"] not in forgotten and not o.get("forgotten")]

    def refresh(self):
        xyz, cols, _counts = self.cloud(("scene", "j1_mount", "wrist"), 4)
        self.objects = cluster(xyz, cols)
        return self.objects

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
            except Exception as exc:
                errors.append(str(exc))
        raise ValueError(errors[-1] if errors else "IK failed")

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
        try:
            got = self.tf.lookup_transform("world", "tcp", rclpy.time.Time(),
                                           timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return None
        t, r = got.transform.translation, got.transform.rotation
        return [t.x, t.y, t.z, r.x, r.y, r.z, r.w]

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

    def preview(self, waypoints):
        """Plan one TCP pose from the current state. The arm does not move.

        Apple's preview samples a timed min-jerk polyline. This bridge plans the
        first waypoint with MoveIt and refuses the rest, so a path cannot skip
        the collision check between poses. Call execute, then preview the next pose.
        """
        if self.mode == "over":
            raise RuntimeError("the episode is over")
        if not waypoints:
            raise ValueError("waypoints are empty")
        start = self.robot.get_robot_state().joint_state
        q_now = [dict(zip(start.name, start.position))[name] for name in ARM]
        self.activity = "planning"
        if len(waypoints) != 1:
            return self._refuse("refused",
                                "this bridge plans one TCP waypoint at a time; execute it, then send the next",
                                q_now)
        wp = waypoints[0]
        try:
            values = list(wp["pos"]) + list(wp["quat"])
            joints = self.solve_ik(values)
            if self.robot.check_collision(joints):
                return self._refuse("collision", "the target collides", q_now)
            plan = self.robot.plan_pose(self.stamped(values))
            self.robot.validate_path(deserialize_message(plan.payload, RobotTrajectory),
                                     self.robot.get_robot_state())
        except Exception as exc:
            self.robot.pending = None
            text = str(exc)
            kind = "collision" if "Collision" in text else "unreachable"
            return self._refuse(kind, text, q_now)
        plan_id = uuid.uuid4().hex[:12]
        self.plans = {plan_id: plan}
        self.robot.pending = plan
        self.last_preview = {"id": plan_id, "waypoints": waypoints}
        goal = [joints[name] for name in ARM]
        p, quat = list(wp["pos"]), list(wp["quat"])
        # SDK quaternions arrive as w, x, y, z. The viewport uses x, y, z, w.
        tcp_goal = [float(p[0]), float(p[1]), float(p[2]), float(quat[1]), float(quat[2]), float(quat[3]), float(quat[0])]
        try:
            self._remember(plan_id, plan, goal, tcp_goal)
        finally:
            self.activity = "idle"
        return {"ok": True, "issues": [], "plan_id": plan_id, "duration": 2.0, "min_duration": 0.5,
                "q": [joints[name] for name in ARM], "tcp_fk": [values],
                "message": "MoveIt accepted the trajectory. The arm did not move."}

    def _refuse(self, kind, message, q_now):
        self.robot.pending = None
        self.activity = "idle"
        return {"ok": False, "issues": [issue(kind, message)], "plan_id": None,
                "duration": None, "min_duration": None, "q": q_now, "tcp_fk": [], "message": message}

    def execute(self, plan_id=None, waypoints=None):
        # The AMP SDK posts the same waypoints again and does not send plan_id.
        # Reuse the preview when they match so execution is that checked trajectory.
        if plan_id is None and self.last_preview and self.last_preview["waypoints"] == waypoints:
            plan_id = self.last_preview["id"]
        if plan_id is None:
            preview = self.preview(waypoints or [])
            if not preview["ok"]:
                raise ValueError(preview["message"])
            plan_id = preview["plan_id"]
        plan = self.plans.get(plan_id)
        if plan is None:
            raise ValueError("unknown plan")
        self._budget()
        self.robot.pending = plan
        before, _ = self.q()
        self.activity = "executing"
        try:
            self.robot.execute_plan(plan)
        except Exception as exc:
            tcp = self._tcp_xyzq()
            where = ""
            if tcp:
                where = f"; arm stopped at tcp [{tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}]"
            message = str(exc) + where
            self.last = {"kind": "execute", "status": "stopped", "n_steps": 0, "message": message}
            raise RuntimeError(message) from exc
        finally:
            self.plans.pop(plan_id, None)
            self.activity = "idle"
        after, _ = self.q()
        moved = max(abs(a - b) for a, b in zip(before, after))
        self.last = {"kind": "execute", "status": "done", "n_steps": 1,
                     "message": f"executed {plan_id}; max joint change {moved:.4f} rad"}
        return {"ok": True, "plan_id": plan_id, "message": self.last["message"], "observation": self.observe()}

    def _budget(self):
        if self.motions >= MAX_MOTIONS:
            raise RuntimeError(f"motion budget exhausted ({MAX_MOTIONS})")
        self.motions += 1

    def gripper(self, closed):
        self._budget()
        self.activity = "executing"
        target = 0.0 if closed else OPEN
        try:
            if closed:
                self._allow_nearest_fingers(True)
            plan = self.robot.plan_joints(dict.fromkeys(FINGERS, target))
            self.robot.execute_plan(plan)
            if closed:
                self._attach_nearest()
                self.held = self._perceived_near_tcp()
            else:
                self._release()
        finally:
            self.activity = "idle"
        self.last = {"kind": "gripper", "status": "done", "n_steps": 1,
                     "message": "closed" if closed else "opened"}
        return {"ok": True, "message": self.last["message"], "observation": self.observe()}

    def home(self):
        self._budget()
        self.activity = "executing"
        try:
            plan = self.robot.plan_joints(dict(zip(ARM, READY)))
            self._remember("home", plan, list(READY), None)
            self.robot.execute_plan(plan)
        finally:
            self.activity = "idle"
        self.last = {"kind": "home", "status": "done", "n_steps": 1, "message": "ready pose"}
        return {"ok": True, "message": "ready pose", "observation": self.observe()}

    def stop(self):
        cancelled = self.robot.cancel()
        self.activity = "idle"
        self.last = {"kind": "stop", "status": "stopped", "n_steps": 0,
                     "message": "cancel requested" if cancelled else "idle"}
        return {"ok": True, "cancelled": cancelled, "message": self.last["message"]}

    def _nearest_scene_object(self):
        tcp = self.robot.get_tcp_pose().pose.position
        request = GetPlanningScene.Request()
        request.components.components = 16
        scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
        best, dist = None, 0.08
        for obj in scene.world.collision_objects:
            if obj.id in PROTECTED or not obj.primitive_poses:
                continue
            size = obj.primitives[0].dimensions if obj.primitives else []
            if size and max(size) > 0.2:
                continue
            pose = obj.primitive_poses[0]
            gap = ((pose.position.x - tcp.x) ** 2 + (pose.position.y - tcp.y) ** 2
                   + (pose.position.z - tcp.z) ** 2) ** 0.5
            if gap < dist:
                best, dist = obj, gap
        return best

    def _allow_nearest_fingers(self, allow):
        obj = self._nearest_scene_object()
        if obj is None:
            return
        request = GetPlanningScene.Request()
        request.components.components = 128
        acm = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene.allowed_collision_matrix
        for entry in (obj.id, "left_finger", "right_finger"):
            if entry not in acm.entry_names:
                acm.entry_names.append(entry)
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        i = acm.entry_names.index(obj.id)
        for finger in ("left_finger", "right_finger"):
            j = acm.entry_names.index(finger)
            acm.entry_values[i].enabled[j] = allow
            acm.entry_values[j].enabled[i] = allow
        diff = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
        diff.robot_state.is_diff = True
        self.robot.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=diff))

    def _attach_nearest(self):
        obj = self._nearest_scene_object()
        if obj is not None:
            self.robot.attach(obj)

    def _perceived_near_tcp(self):
        _, pos = self.q()
        finger_gap = float(pos.get("left_slide", OPEN) + pos.get("right_slide", OPEN))
        tcp = self.robot.get_tcp_pose().pose.position
        point = np.array([tcp.x, tcp.y, tcp.z])
        # A 4 cm cube leaves about a 4 cm gap. Fully open is 7.2 cm, empty-closed is 0.
        pinched = 0.015 <= finger_gap <= 0.055
        if not pinched:
            return {
                "object": None,
                "reason": (
                    f"gripper command finished, finger gap {finger_gap:.3f} m, "
                    "nothing is pinched between the fingers"
                ),
            }
        # The cloud before the close is stale, and the fingers hide the centroid.
        # Look again, and keep a small object whose box still touches the tool.
        self.refresh()
        best, dist = None, 0.06
        for obj in self.visible_objects():
            lo = np.asarray(obj["aabb"][0], float)
            hi = np.asarray(obj["aabb"][1], float)
            if float((hi - lo).max()) > 0.15:
                continue
            clamped = np.minimum(hi, np.maximum(lo, point))
            gap = float(np.linalg.norm(clamped - point))
            if gap < dist:
                best, dist = obj, gap
        if best is not None:
            return {
                "object": best["id"],
                "reason": f"fingers stopped at gap {finger_gap:.3f} m on {best['id']} ({best['label']})",
            }
        xyz, cols, _counts = self.cloud(("scene", "j1_mount", "wrist"), 2)
        if len(xyz):
            near = np.linalg.norm(xyz - point, axis=1) < 0.05
            colors = cols[near].astype(np.float32)
            if len(colors) >= 40:
                spread = colors.max(1) - colors.min(1)
                vivid = colors[spread > 40]
                if len(vivid) >= 40:
                    name = color_name(np.median(vivid, axis=0))
                    return {
                        "object": name,
                        "reason": (
                            f"fingers stopped at gap {finger_gap:.3f} m on a {name} object "
                            "between the fingers"
                        ),
                    }
        return {
            "object": None,
            "reason": (
                f"gripper command finished, finger gap {finger_gap:.3f} m, "
                "nothing is pinched between the fingers"
            ),
        }

    def _release(self):
        request = GetPlanningScene.Request()
        request.components.components = 4
        scene = self.robot.call(GetPlanningScene, "/get_planning_scene", request).scene
        for item in scene.robot_state.attached_collision_objects:
            if item.object.id in PROTECTED:
                continue
            self.robot.detach(item.object.id)
        self.held = None
        self._allow_nearest_fingers(False)

    def pick(self, cam, u, v):
        depth, msg = self.depth(cam)
        h, w = depth.shape
        ui, vi = int(round(u)), int(round(v))
        if not (0 <= ui < w and 0 <= vi < h) or depth[vi, ui] <= 0:
            raise ValueError("no depth at that pixel")
        info = self.infos[cam]
        k = np.array(info.k, float).reshape(3, 3)
        z = float(depth[vi, ui])
        local = np.array([(ui - k[0, 2]) * z / k[0, 0], (vi - k[1, 2]) * z / k[1, 1], z])
        transform = self.camera_pose(cam, msg.header.stamp)
        point = transform[:3, :3] @ local + transform[:3, 3]
        return {"point": point.tolist(), "depth": z, "normal": [0, 0, 1], "cam": cam}

    def check(self, q=None, tcp=None):
        try:
            if q is not None:
                joints = dict(zip(ARM, q))
            elif tcp is not None:
                joints = self.solve_ik(tcp)
            else:
                current, _ = self.q()
                joints = dict(zip(ARM, current))
            hit = self.robot.check_collision(joints)
        except Exception as exc:
            return {"ok": False, "issues": [issue("unreachable", str(exc))]}
        if hit:
            return {"ok": False, "issues": [issue("collision", "state is in collision")]}
        return {"ok": True, "issues": []}


def public(obj):
    return {k: v for k, v in obj.items() if k not in ("points", "colors")}


def embodiment():
    return {
        "name": "rc10",
        "cameras": [{"name": name, "width": 1280, "height": 720, "depth": True, "role": role}
                    for name, (_p, _f, role) in CAMERAS.items()],
        "arms": [{"name": "arm", "joints": list(ARM),
                  "q_min": [LIMITS[0]] * 6, "q_max": [LIMITS[1]] * 6, "q_home": list(READY)}],
        "end_effectors": [{
            "name": "gripper", "arm": "arm", "closing_axis": "y", "approach_axis": "z",
            "gripper": {"kind": "parallel", "model": "rc10_test_gripper", "stroke_m": 0.072,
                        "max_width_m": 0.06, "closed_empty": 1.0, "held_below": 0.85,
                        "tip_reach_m": {"open": 0.02, "closing": 0.02}},
        }],
        "workspace": {"support": "table", "box": [0.38, 1.05, -0.48, 0.48, 0.30, 0.70]},
    }


class Handler(BaseHTTPRequestHandler):
    bridge: Bridge

    def log_message(self, fmt, *args):
        print(f"[bridge] {self.address_string()} {fmt % args}", flush=True)

    def _json(self, code, payload):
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
        if parts[:2] == ["s", TOKEN]:
            parts = parts[2:]
        return parts, parse_qs(parsed.query)

    def do_GET(self):
        parts, query = self._path()
        try:
            self._get(parts, query)
        except Exception as exc:
            traceback.print_exc()
            self._json(409 if "episode is over" in str(exc) else 400, {"message": str(exc)})

    def do_POST(self):
        parts, _query = self._path()
        body = self._read()
        if body.get("disable_collision") or body.get("skip_check"):
            self._json(403, {"message": "collision checking cannot be disabled"})
            return
        try:
            self._post(parts, body)
        except Exception as exc:
            code = 410 if "episode is over" in str(exc) else 409
            self._json(code, {"ok": False, "message": str(exc), "issues": [issue("refused", str(exc))]})

    def _get(self, parts, query):
        b = self.bridge
        if parts == ["health"]:
            self._json(200, {"ok": True, "mode": b.mode})
        elif parts == ["_episode"]:
            self._json(200, {"state": "over" if b.mode == "over" else "ready",
                             "instruction": b.instruction, "end": b.mode == "over"})
        elif parts == ["api", "agent", "observation"] or parts == ["api", "state"]:
            self._json(200, b.observe() if parts[-1] == "observation" else {"state": "ready", "robot": b.observe()["robot"]})
        elif parts[:2] == ["api", "frame"] and len(parts) == 3:
            image, _msg = b.rgb(parts[2])
            self._bytes(png(np.ascontiguousarray(image)), "image/png")
        elif parts[:3] == ["api", "agent", "depth"] and len(parts) == 4:
            values, _msg = b.depth(parts[3])
            buf = io.BytesIO()
            np.save(buf, values.astype(np.float32))
            self._bytes(buf.getvalue(), "application/octet-stream")
        elif parts == ["api", "dashboard", "telemetry"]:
            self._json(200, b.telemetry(self.headers.get("X-Lab-View") == "1"))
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
        elif parts == ["api", "cloud"]:
            names = tuple(c for c in (query.get("cams") or [""])[0].split(",") if c) or tuple(CAMERAS)
            stride = int((query.get("stride") or ["2"])[0])
            xyz, cols, counts = b.cloud(names, max(1, stride))
            self._bytes(encode({"per_cam": counts, "seq": b.seq},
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
                raise KeyError(parts[3])
            stacked = np.concatenate([found["points"], found["colors"].astype(np.float32)], 1)
            buf = io.BytesIO()
            np.save(buf, stacked.astype(np.float32))
            self._bytes(buf.getvalue(), "application/octet-stream")
        else:
            self._json(404, {"message": "not found"})

    def _post(self, parts, body):
        b = self.bridge
        if parts == ["api", "dashboard", "record", "start"]:
            self._json(200, b.recorder.start(str(body.get("id") or "")))
            return
        if parts == ["api", "dashboard", "record", "stop"]:
            self._json(200, b.recorder.stop())
            return
        if b.mode == "over" and parts != ["_episode", "begin"]:
            raise RuntimeError("the episode is over")
        if parts == ["_episode", "begin"]:
            b.instruction = str(body.get("instruction") or "")
            b.mode = "ready"
            b.motions = 0
            b.plans.clear()
            self._json(200, {"ok": True, "instruction": b.instruction})
        elif parts == ["_episode", "finish"]:
            b.mode = "over"
            self._json(200, {"ok": True, "state": "over"})
        elif parts == ["api", "agent", "wait"]:
            self._json(200, {"observation": b.observe(), "mode": b.mode})
        elif parts == ["api", "plan", "preview"]:
            self._json(200, b.preview(body.get("waypoints") or []))
        elif parts == ["api", "plan", "execute"]:
            preview = body.get("preview") if isinstance(body.get("preview"), dict) else None
            plan_id = body.get("plan_id") or (preview or {}).get("plan_id")
            waypoints = body.get("waypoints")
            self._json(200, b.execute(plan_id, waypoints))
        elif parts == ["api", "gripper"]:
            self._json(200, b.gripper(bool(body.get("closed"))))
        elif parts == ["api", "home"]:
            self._json(200, b.home())
        elif parts == ["api", "stop"]:
            self._json(200, b.stop())
        elif parts == ["api", "agent", "fk"]:
            q = body.get("q")
            tcp = b.robot.get_tcp_pose(None if q is None else dict(zip(ARM, q))).pose
            current = q if q is not None else b.q()[0]
            self._json(200, {"q": list(map(float, current)), "ee_pose": pose7_of(tcp), "tcp_pose": pose7_of(tcp)})
        elif parts == ["api", "agent", "ik"]:
            try:
                joints = b.solve_ik(body["tcp"], dict(zip(ARM, body["seed"])) if body.get("seed") else None)
                self._json(200, {"reachable": True, "solutions": [{"q": [joints[n] for n in ARM],
                                                                   "pos_err_mm": 0.0, "rot_err_deg": 0.0}]})
            except Exception as exc:
                self._json(200, {"reachable": False, "solutions": [], "message": str(exc)})
        elif parts == ["api", "agent", "ik_batch"]:
            results = []
            for tcp in body.get("tcps") or []:
                try:
                    joints = b.solve_ik(tcp)
                    results.append({"reachable": True, "solutions": [{"q": [joints[n] for n in ARM]}]})
                except Exception as exc:
                    results.append({"reachable": False, "solutions": [], "message": str(exc)})
            self._json(200, {"results": results})
        elif parts == ["api", "agent", "check"]:
            self._json(200, b.check(body.get("q"), body.get("tcp")))
        elif parts == ["api", "agent", "check_batch"]:
            self._json(200, {"results": [b.check(q) for q in body.get("qs") or []]})
        elif parts == ["api", "pick"]:
            self._json(200, b.pick(body["cam"], float(body["u"]), float(body["v"])))
        elif parts == ["api", "agent", "reperceive"]:
            b.refresh()
            self._json(200, {"objects": [public(o) for o in b.visible_objects()]})
        elif parts == ["api", "agent", "segment"]:
            picked = b.pick(body["cam"], float(body["u"]), float(body["v"]))
            xyz, cols, _counts = b.cloud((body["cam"],), 2)
            grown = region_grow(xyz, cols, picked["point"],
                                radius=float(body.get("radius_mm", 11)) / 1000.0,
                                color_tol=body.get("color_tol"))
            if grown is None:
                raise ValueError("no object at that pixel")
            grown["id"] = f"agent{len(b.agent_objects) + 1}"
            b.agent_objects.append(grown)
            self._json(200, {"object": public(grown)})
        elif parts == ["api", "assist", "object_at"]:
            point = np.asarray(body["point"], float)
            limit = float(body.get("max_dist", 0.03))
            best, dist = None, limit
            for obj in b.visible_objects():
                gap = float(np.linalg.norm(np.asarray(obj["centroid"]) - point))
                if gap < dist:
                    best, dist = obj, gap
            self._json(200, {"id": None if best is None else best["id"], "distance_m": dist})
        elif parts == ["api", "agent", "forget_object"]:
            for obj in b.agent_objects:
                if obj["id"] == body.get("id"):
                    obj["forgotten"] = True
            self._json(200, {"ok": True})
        elif parts == ["api", "agent", "robot"]:
            self._json(200, {"ok": True, "spheres": [], "approximate": True})
        else:
            self._json(404, {"message": "not found: " + "/".join(parts)})


def main():
    rclpy.init()
    bridge = Bridge()
    Handler.bridge = bridge
    port = int(os.environ.get("AMP_BRIDGE_PORT", "8710"))
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print(f"[bridge] listening on {port}, token path /s/{TOKEN}/", flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        bridge.robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
