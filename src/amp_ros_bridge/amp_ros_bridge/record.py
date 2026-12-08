"""Session recorder for the lab replay.

Writes a rosbag2 MCAP of joint states, TF and cube poses, plus a seek index the
dashboard can read one sample at a time. Cube poses come from the test-only
/truth topics and are stored in the session directory. They are not added to
the observation the agent receives.
"""
import json
import os
import re
import shlex
import signal
import subprocess
import threading
import time
from pathlib import Path

from geometry_msgs.msg import PoseStamped

SESSION_ROOT = Path(os.environ.get("RC10_SESSIONS", "/ws/artifacts/sessions"))
SESSION_ID = re.compile(r"[0-9]{8}-[0-9]{6}")
CUBES = ("cube_red", "cube_green", "cube_blue")
BAG_TOPICS = (
    "/joint_states", "/tf", "/tf_static",
    "/truth/cube_red", "/truth/cube_green", "/truth/cube_blue",
)


class SessionRecorder:
    def __init__(self, bridge):
        self.bridge = bridge
        self.poses = {}
        self.pose_samples = {}  # One immutable-by-convention sample per callback.
        self.session_id = None
        self.root = None
        self.t0 = None
        self.error = None
        self.frames = {}
        self._stop = threading.Event()
        self._thread = None
        self._bag = None
        self._files = {}
        self._last_token = {}
        self._traj_key = None
        self._lock = threading.Lock()
        for name in CUBES:
            bridge.robot.create_subscription(
                PoseStamped, f"/truth/{name}",
                lambda msg, name=name: self._pose(name, msg), 10)

    def _pose(self, name, msg):
        position, orientation = msg.pose.position, msg.pose.orientation
        pose = [
            position.x, position.y, position.z,
            orientation.x, orientation.y, orientation.z, orientation.w,
        ]
        self.poses[name] = pose
        stamp = msg.header.stamp
        self.pose_samples[name] = (stamp.sec + stamp.nanosec * 1e-9, time.monotonic(), pose)

    def active(self):
        return self.session_id

    def start(self, session_id):
        if not SESSION_ID.fullmatch(session_id or ""):
            return {"ok": False, "message": "bad session id"}
        with self._lock:
            if self.session_id == session_id and self._thread is not None:
                return {"ok": True, "id": session_id, "recording": True}
            if self._thread is not None:
                self._stop_locked()
            root = SESSION_ROOT / session_id
            try:
                (root / "cameras").mkdir(parents=True, exist_ok=True)
            except OSError as exc:
                return {"ok": False, "message": str(exc)}
            self.session_id = session_id
            self.root = root
            self.t0 = time.time()
            self.error = None
            self.frames = {}
            self._last_token = {}
            self._traj_key = None
            self._stop = threading.Event()
            self._files = {
                "state": (root / "state.jsonl").open("a"),
                "traj": (root / "traj.jsonl").open("a"),
                "frames": (root / "frames.jsonl").open("a"),
                "planning": (root / "planning.jsonl").open("a"),
                "phases": (root / "phases.jsonl").open("a"),
            }
            self._write_record(False)
            self._start_bag(root)
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
            return {"ok": True, "id": session_id, "recording": True}

    def stop(self):
        with self._lock:
            if self._thread is None:
                return {"ok": True, "recording": False}
            info = self._stop_locked()
        return info

    def _stop_locked(self):
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2)
        self._thread = None
        self._close_files()
        self._stop_bag()
        info = self._write_record(True)
        self.session_id = None
        self.root = None
        return info

    def _start_bag(self, root):
        out = root / "bag"
        command = (
            "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
            "exec ros2 bag record -s mcap --disable-keyboard-controls "
            f"-o {shlex.quote(str(out))} " + " ".join(BAG_TOPICS)
        )
        try:
            self._bag = subprocess.Popen(
                ["bash", "-lc", command],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        except OSError as exc:
            self._bag = None
            self.error = str(exc)

    def _stop_bag(self):
        proc = self._bag
        self._bag = None
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except OSError:
            proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except OSError:
                proc.kill()

    def _close_files(self):
        for handle in self._files.values():
            try:
                handle.close()
            except OSError:
                pass
        self._files = {}

    def _write_record(self, stopped):
        if self.root is None:
            return {"ok": True, "recording": False}
        bag = self.root / "bag"
        info = {
            "ok": self.error is None,
            "id": self.session_id,
            "started": self.t0,
            "stopped": time.time() if stopped else None,
            "frames": dict(self.frames),
            "bag": "bag" if bag.exists() else None,
            "error": self.error,
        }
        try:
            (self.root / "record.json").write_text(json.dumps(info, indent=2) + "\n")
        except OSError as exc:
            info["error"] = str(exc)
        info["recording"] = not stopped
        return info

    def _append(self, name, payload):
        handle = self._files.get(name)
        if handle is None:
            return
        handle.write(json.dumps(payload, separators=(",", ":")) + "\n")
        handle.flush()

    def diagnostic(self, name, **detail):
        """Only bridge-generated fields; recording must never change execution outcome."""
        with self._lock:
            if name not in self._files:
                return
            try:
                self._append(name, {"t": round(time.time() - self.t0, 3), **detail})
            except (OSError, ValueError, TypeError) as exc:
                self.error = str(exc)

    def _loop(self):
        while not self._stop.wait(0.1):
            try:
                self._sample()
                self._frames()
                if self._bag is not None and self._bag.poll() not in (None, 0) and self.error is None:
                    self.error = f"rosbag exited {self._bag.returncode}"
            except Exception as exc:
                self.error = str(exc)

    def _sample(self):
        bridge = self.bridge
        now = time.time() - self.t0
        msg = bridge.joints
        joints = {} if msg is None else {name: float(pos) for name, pos in zip(msg.name, msg.position)}
        samples = dict(self.pose_samples)
        tcp, tcp_stamp = bridge._tcp_sample()
        self._append("state", {
            "t": round(now, 3),
            "joints": joints,
            "tcp": tcp, "tcp_stamp": tcp_stamp,
            "joint_stamp": None if msg is None else msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "objects": {k: v[2] for k, v in samples.items()},
            "object_stamps": {k: v[0] for k, v in samples.items()},
            "object_ages_s": {k: time.monotonic() - v[1] for k, v in samples.items()},
            "activity": bridge.activity,
            "perception_revision": (bridge._spatial_session.lease.revision
                                    if bridge._spatial_session is not None else None),
            "gripper_command": bridge.gripper_command,
            "held": bridge.held,
        })
        disp = bridge.display
        if not disp:
            return
        key = (disp.get("id"), disp.get("at"))
        if key == self._traj_key:
            return
        self._traj_key = key
        self._append("traj", {
            "t": round(now, 3),
            "id": disp.get("id"),
            "names": disp.get("names"),
            "joints": disp.get("joints"),
            "goal_q": disp.get("goal_q"),
            "tcp": disp.get("tcp"),
        })

    def _frames(self):
        now = time.time() - self.t0
        for name in ("wrist", "j1_mount", "scene"):
            blob, token = self.bridge.latest_image(name, "rgb")
            if blob is None or token == self._last_token.get(name):
                continue
            self._last_token[name] = token
            index = self.frames.get(name, 0) + 1
            self.frames[name] = index
            folder = self.root / "cameras" / name
            folder.mkdir(parents=True, exist_ok=True)
            rel = f"{name}/{index:06d}.jpg"
            try:
                (self.root / "cameras" / rel).write_bytes(blob)
            except OSError as exc:
                self.error = str(exc)
                continue
            self._append("frames", {"t": round(now, 3), "cam": name, "file": rel})
