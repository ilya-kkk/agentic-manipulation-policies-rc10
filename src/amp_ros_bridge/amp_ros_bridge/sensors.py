"""Synchronized camera bundles. One observation is one capture, never a later pose."""
from __future__ import annotations

from dataclasses import dataclass
from types import MappingProxyType

import numpy as np
from scipy.spatial.transform import Rotation

CAMERA_IDS = ("wrist", "j1_mount", "scene")
RGB_DEPTH_SYNC_NS = 20_000_000
POSE_SYNC_NS = 20_000_000
JOINT_SYNC_NS = 50_000_000
REGISTRATION_PX = 2.0
REGISTRATION_REL = 0.01
# URDF camera link looks along +X. The optical child frame is this fixed rotation.
LINK_TO_OPTICAL_RPY = (-1.570796327, 0.0, -1.570796327)


def link_to_optical(T_world_link):
    """Optical pose of a link whose +X axis is the Gazebo look direction."""
    local = np.eye(4)
    local[:3, :3] = Rotation.from_euler("xyz", LINK_TO_OPTICAL_RPY).as_matrix()
    return np.asarray(T_world_link, np.float64).reshape(4, 4) @ local


def _owned(value, dtype, shape):
    array = np.array(value, dtype=dtype, copy=True)
    if shape is not None and array.shape != shape:
        raise ValueError(f"expected shape {shape}, got {array.shape}")
    array.setflags(write=False)
    return array


@dataclass(frozen=True)
class CameraObservation:
    """One camera, one frame. Arrays are copies and are not writable."""

    camera_id: str
    frame_seq: int
    rgb: np.ndarray
    depth: np.ndarray
    rgb_intrinsics: np.ndarray
    depth_intrinsics: np.ndarray
    rgb_timestamp: int
    depth_timestamp: int
    camera_pose: np.ndarray
    joint_state_at_capture: MappingProxyType
    validity: str
    reason: str = ""
    pose_timestamp: int = 0
    joint_timestamp: int = 0

    def shifted_rgb(self, rgb_frame_seq):
        """Whether a newer RGB sequence must not be paired with this pose and cloud."""
        return rgb_frame_seq != self.frame_seq


@dataclass(frozen=True)
class CaptureGroup:
    frame_seq: int
    cameras: tuple
    validity: str
    reason: str = ""

    def by_id(self):
        return {item.camera_id: item for item in self.cameras}


def select_capture_group(histories, after_ns, after_seq=None):
    """Match neighboring camera arrivals by sim stamp, even if one camera is delayed.

    Records are (sensor stamp ns, bridge sequence, bundle). Use the scene
    camera as the anchor and keep the latest group within one 8 Hz period
    plus scheduling jitter. Each selected camera must clear the motion cut.
    """
    usable = {camera: [row for row in histories.get(camera, ()) if row[0] > after_ns]
              for camera in CAMERA_IDS}
    if not all(usable.values()):
        return None
    for anchor in reversed(usable["scene"]):
        selected = {camera: min(rows, key=lambda row: abs(row[0] - anchor[0]))
                    for camera, rows in usable.items()}
        selected["scene"] = anchor
        if after_seq is not None and max(row[1] for row in selected.values()) <= after_seq:
            continue
        stamps = [row[0] for row in selected.values()]
        if max(stamps) - min(stamps) <= 160_000_000:
            return selected
    return None


def capture_tf_status(histories, after_ns, can_transform):
    """Probe the bridge's own TF reader at the stamps observe() would select."""
    group = select_capture_group(histories, after_ns)
    if group is None:
        return {"ok": False, "reason": "waiting for synchronized RGB-D"}
    pending = {}
    for name, (stamp_ns, _, _) in group.items():
        available, reason = can_transform(name, stamp_ns)
        if not available:
            pending[name] = {"stamp_ns": stamp_ns, "reason": reason}
    return {"ok": not pending, "missing_tf": pending}


def _invalid(camera_id, frame_seq, reason):
    empty = np.zeros((0, 0, 3), np.uint8)
    empty.setflags(write=False)
    depth = np.zeros((0, 0), np.float32)
    depth.setflags(write=False)
    eye = np.eye(4)
    eye.setflags(write=False)
    k = np.eye(3)
    k.setflags(write=False)
    return CameraObservation(
        camera_id or "", int(frame_seq or 0), empty, depth, k, k, 0, 0, eye,
        MappingProxyType({}), "invalid", reason, 0, 0)


def assemble_observation(camera_id, frame_seq, rgb, depth, rgb_intrinsics, depth_intrinsics,
                         rgb_timestamp, depth_timestamp, camera_pose, pose_timestamp,
                         joint_state, joint_timestamp, *, pose_is_latest=False):
    """Build one bundle. A missing pose stays missing; the latest TF is not filled in."""
    problems_invalid = []
    problems_stale = []
    if camera_id not in CAMERA_IDS:
        return _invalid(str(camera_id), 0, f"unknown camera {camera_id!r}")
    try:
        seq = int(frame_seq)
    except (TypeError, ValueError):
        return _invalid(camera_id, 0, "frame_seq is not an integer")
    if seq < 0:
        return _invalid(camera_id, seq, "frame_seq is negative")
    if rgb is None or depth is None:
        return _invalid(camera_id, seq, "rgb and depth are both required")
    try:
        image = _owned(rgb, np.uint8, None)
        distances = _owned(depth, np.float32, None)
    except (TypeError, ValueError) as exc:
        return _invalid(camera_id, seq, f"rgb or depth is not an array: {exc}")
    if image.ndim != 3 or image.shape[2] < 3:
        problems_invalid.append("rgb is not HxWx3")
    if distances.ndim != 2:
        problems_invalid.append("depth is not HxW")
    if image.ndim == 3 and distances.ndim == 2 and image.shape[:2] != distances.shape:
        problems_invalid.append("unaligned RGB-D: rgb and depth shapes differ")
    try:
        k_rgb = _owned(rgb_intrinsics, np.float64, (3, 3))
        k_depth = _owned(depth_intrinsics, np.float64, (3, 3))
    except (TypeError, ValueError):
        problems_invalid.append("intrinsics must be 3x3")
        k_rgb = _owned(np.eye(3), np.float64, (3, 3))
        k_depth = k_rgb
    else:
        if not np.isfinite(k_rgb).all() or not np.isfinite(k_depth).all():
            problems_invalid.append("intrinsics are not finite")
        elif k_rgb[0, 0] <= 0 or k_rgb[1, 1] <= 0 or k_depth[0, 0] <= 0 or k_depth[1, 1] <= 0:
            problems_invalid.append("focal length must be positive")
        elif not _registered(k_rgb, k_depth):
            problems_stale.append("rgb and depth intrinsics disagree")
    try:
        rgb_ns = int(rgb_timestamp)
        depth_ns = int(depth_timestamp)
    except (TypeError, ValueError):
        problems_invalid.append("timestamps must be integer nanoseconds")
        rgb_ns = depth_ns = 0
    if rgb_ns <= 0 or depth_ns <= 0:
        problems_invalid.append("rgb and depth need a capture timestamp")
    elif abs(rgb_ns - depth_ns) > RGB_DEPTH_SYNC_NS:
        problems_stale.append("rgb and depth timestamps differ by more than 20 ms")
    if pose_is_latest:
        problems_invalid.append("latest transform is not a capture pose")
    pose = None
    pose_ns = 0
    if camera_pose is None:
        problems_invalid.append("camera pose was not captured with this frame")
    else:
        try:
            pose = _owned(camera_pose, np.float64, (4, 4))
        except (TypeError, ValueError):
            problems_invalid.append("camera pose must be a 4x4 matrix")
        else:
            if not np.isfinite(pose).all() or abs(np.linalg.det(pose[:3, :3])) < 1e-8:
                problems_invalid.append("camera pose is not a finite rigid transform")
            try:
                pose_ns = int(pose_timestamp)
            except (TypeError, ValueError):
                problems_stale.append("camera pose has no capture timestamp")
                pose_ns = 0
            if pose_ns <= 0:
                problems_stale.append("camera pose has no capture timestamp")
            elif rgb_ns > 0 and abs(pose_ns - rgb_ns) > POSE_SYNC_NS:
                problems_stale.append("camera pose timestamp is not the frame timestamp")
    joints = {}
    joint_ns = 0
    if not joint_state:
        problems_stale.append("joint state was not captured with this frame")
    else:
        try:
            joints = {str(name): float(value) for name, value in dict(joint_state).items()}
        except (TypeError, ValueError):
            problems_invalid.append("joint state values must be finite numbers")
            joints = {}
        else:
            if not all(np.isfinite(value) for value in joints.values()):
                problems_invalid.append("joint state values must be finite numbers")
            try:
                joint_ns = int(joint_timestamp)
            except (TypeError, ValueError):
                joint_ns = 0
            if joint_ns <= 0:
                problems_stale.append("joint state has no capture timestamp")
            elif rgb_ns > 0 and abs(joint_ns - rgb_ns) > JOINT_SYNC_NS:
                problems_stale.append("joint state is outside the 50 ms capture tolerance")
    if pose is None:
        pose = _owned(np.eye(4), np.float64, (4, 4))
    if problems_invalid:
        validity, reason = "invalid", "; ".join(problems_invalid + problems_stale)
    elif problems_stale:
        validity, reason = "stale", "; ".join(problems_stale)
    else:
        validity, reason = "ok", ""
    if image.ndim != 3:
        image = _owned(np.zeros((0, 0, 3), np.uint8), np.uint8, None)
    if distances.ndim != 2:
        distances = _owned(np.zeros((0, 0), np.float32), np.float32, None)
    return CameraObservation(
        camera_id, seq, image, distances, k_rgb, k_depth, rgb_ns, depth_ns, pose,
        MappingProxyType(joints), validity, reason, pose_ns, joint_ns)


def _registered(k_rgb, k_depth):
    if abs(k_rgb[0, 2] - k_depth[0, 2]) > REGISTRATION_PX:
        return False
    if abs(k_rgb[1, 2] - k_depth[1, 2]) > REGISTRATION_PX:
        return False
    for index in (0, 1):
        denom = max(abs(k_rgb[index, index]), 1e-9)
        if abs(k_rgb[index, index] - k_depth[index, index]) / denom > REGISTRATION_REL:
            return False
    return True


class ObservationStore:
    """Frames addressed by (camera, frame_seq). A missing seq is invalid, not the latest."""

    def __init__(self):
        self._frames = {}

    def add(self, observation):
        self._frames[(observation.camera_id, observation.frame_seq)] = observation
        return observation

    def get(self, camera_id, frame_seq):
        found = self._frames.get((camera_id, int(frame_seq)))
        if found is None:
            return _invalid(camera_id, frame_seq, f"no observation for {camera_id} at frame_seq {frame_seq}")
        return found

    def group(self, frame_seq, cameras=CAMERA_IDS):
        items = tuple(self.get(name, frame_seq) for name in cameras)
        invalid = [item for item in items if item.validity == "invalid"]
        stale = [item for item in items if item.validity == "stale"]
        if invalid:
            reason = "; ".join(f"{item.camera_id}: {item.reason}" for item in invalid)
            validity = "invalid"
        elif stale:
            reason = "; ".join(f"{item.camera_id}: {item.reason}" for item in stale)
            validity = "stale"
        else:
            reason, validity = "", "ok"
        return CaptureGroup(int(frame_seq), items, validity, reason)


class PerceptionLease:
    """Which perception revision may be served with a given RGB frame."""

    def __init__(self):
        self.revision = 0
        self.frame_seq = None
        self.status = "invalid"
        self.reason = "no perception yet"
        self.timestamp = None
        self.cameras = {}
        self._objects = None
        self._held = None
        self.notes = []
        self.table_z = None
        self.table_source = None
        self.uncertainty = None
        self.uncertainty_source = "Apple PerceivedObject has no covariance field"

    def invalidate(self, reason):
        self.status = "stale"
        self.reason = str(reason)
        self._objects = None
        self._held = None

    def begin_update(self):
        self.status = "updating"
        self.reason = "perception update in progress"
        self._objects = None
        self._held = None

    def publish(self, frame_seq, objects, held, notes, table_z, table_source, cameras, timestamp):
        self.revision += 1
        self.frame_seq = int(frame_seq)
        self.status = "ok"
        self.reason = ""
        self._objects = objects
        self._held = held
        self.notes = list(notes)
        self.table_z = table_z
        self.table_source = table_source
        self.cameras = dict(cameras)
        self.timestamp = float(timestamp)

    def read(self, rgb_frame_seq=None):
        freshness = self.status
        reason = self.reason
        if self.status == "ok" and rgb_frame_seq is not None and int(rgb_frame_seq) != self.frame_seq:
            freshness = "stale"
            reason = "rgb frame_seq does not match the perception revision"
        show = freshness == "ok"
        return {
            "revision": self.revision,
            "timestamp": self.timestamp,
            "frame_seq": self.frame_seq if show else self.frame_seq,
            "freshness": freshness,
            "cameras": dict(self.cameras),
            "status": freshness,
            "reason": reason,
            "objects": self._objects if show else None,
            "held": self._held if show else None,
            "notes": list(self.notes) if show else [],
            "table_z": self.table_z if show else None,
            "table_source": self.table_source if show else None,
            "uncertainty": self.uncertainty,
            "uncertainty_source": self.uncertainty_source,
        }
