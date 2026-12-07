"""Gripper state for RC10. Command, measurement, contact, candidate, and hold are separate.

Apple's grip_state / pick_verdict shape is followed only as far as the RC10 finger
travel allows. The normalized reading is 0 open .. 1 closed over the 72 mm stroke
(two 36 mm finger joints). An empty close is a reading past held_below, which is
1 - 8 mm / 72 mm. Eight millimetres is above the 4 mm empty-close residual and
below a 4 cm cube. DROID's 0.85 threshold is not used.

Proximity to the TCP does not produce HOLDING_CONFIRMED. Confirmation also needs
a finger stall or an explicit contact, the object center inside the opening, the
object moving with the requested lift, and the object leaving its support.
Nothing here reads Gazebo ground truth.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .collision import between_fingers, finger_opening, pose_parts
from .planning_scene import INTEGRATED, Box, MotionBlocked, OperationCancelled, SceneError

STROKE_M = 0.072
OPEN_JOINT_M = 0.036
MIN_OBJECT_JOINT_SUM_M = 0.008
HELD_BELOW = 1.0 - MIN_OBJECT_JOINT_SUM_M / STROKE_M
GRIP_WINDOW = 5
# 0.02 of the normalized reading is 1.44 mm of the 72 mm stroke.
GRIP_SETTLED = 0.02
LIFT_CLEAR_M = 0.01
COMOTION_M = 0.015
SPOT_XY_M = 0.015
SPOT_Z_M = 0.010
OPEN_JOINT_SUM_M = STROKE_M - MIN_OBJECT_JOINT_SUM_M

UNKNOWN = "UNKNOWN"
OPEN = "OPEN"
CLOSING = "CLOSING"
CLOSED_EMPTY = "CLOSED_EMPTY"
CONTACT = "CONTACT"
GRASP_CANDIDATE = "GRASP_CANDIDATE"
HOLDING_CONFIRMED = "HOLDING_CONFIRMED"
GRASP_LOST = "GRASP_LOST"
JAMMED = "JAMMED"
OPENING = "OPENING"
RELEASED = "RELEASED"
ERROR = "ERROR"

STATES = (
    UNKNOWN, OPEN, CLOSING, CLOSED_EMPTY, CONTACT, GRASP_CANDIDATE, HOLDING_CONFIRMED,
    GRASP_LOST, JAMMED, OPENING, RELEASED, ERROR,
)


@dataclass(frozen=True)
class GripperSample:
    timestamp: float
    fingers: tuple
    tcp_pose: tuple
    contacts: tuple = ()
    objects: tuple = ()
    controller: str = "idle"

    def __post_init__(self):
        fingers = (float(self.fingers[0]), float(self.fingers[1]))
        pose = tuple(float(v) for v in self.tcp_pose)
        contacts = tuple((str(link), str(name)) for link, name in self.contacts)
        objects = tuple(
            {
                "id": str(item["id"]),
                "centroid": tuple(float(v) for v in item["centroid"]),
                "size": tuple(float(v) for v in item["size"]),
            }
            for item in self.objects
        )
        object.__setattr__(self, "fingers", fingers)
        object.__setattr__(self, "tcp_pose", pose)
        object.__setattr__(self, "contacts", contacts)
        object.__setattr__(self, "objects", objects)


class GripperManager:
    def __init__(self, scene, clock):
        self.scene = scene
        self.clock = clock
        self.state = UNKNOWN
        self.commanded = None
        self.measured_fingers = None
        self.measured_gap_m = None
        self.joint_sum = None
        self.reading = None
        self.controller = "unknown"
        self.contacts = ()
        self.finger_stall = False
        self.candidate = None
        self.confirmed = None
        self.attachment = None
        self.grasp_loss = None
        self.timestamp = None
        self.stopped = None
        self.target_id = None
        self._window = []
        self._pick = None
        self._track = None
        self._lease_id = None
        self._last_between = False

    def view(self):
        return {
            "state": self.state,
            "commanded": self.commanded,
            "measured_fingers": self.measured_fingers,
            "measured_gap_m": self.measured_gap_m,
            "measured_joint_sum_m": self.joint_sum,
            "normalized_reading": self.reading,
            "controller": self.controller,
            "contacts": self.contacts,
            "finger_stall": self.finger_stall,
            "candidate": self.candidate,
            "confirmed": self.confirmed,
            "attachment": self.attachment,
            "grasp_loss": self.grasp_loss,
            "confidence": None,
            "confidence_source": "no calibrated grasp probability",
            "timestamp": self.timestamp,
            "stopped": self.stopped,
            "integrated": INTEGRATED,
        }

    def begin_close(self, context, semantic_id):
        self._guard(context)
        if not self.scene.motion_allowed:
            raise MotionBlocked(self.scene.motion_block_reason or "motion is blocked")
        self.commanded = 1.0
        self.state = CLOSING
        self.stopped = None
        self.target_id = str(semantic_id)
        self.candidate = None
        self.confirmed = None
        self.grasp_loss = None
        self.finger_stall = False
        self._window = []
        self._pick = _centroid_of(self.scene, self.target_id)
        collision_id = self.scene.collision_id_for(self.target_id) or f"col:{self.target_id}"
        lease = self.scene.grant_fingers(
            collision_id, context.episode_id, context.operation_id,
            getattr(context, "deadline", None),
        )
        self._lease_id = lease.lease_id
        return self.view()

    def begin_open(self, context):
        self._guard(context)
        self.commanded = 0.0
        self.state = OPENING
        self.stopped = None
        self._window = []
        return self.view()

    def ingest(self, context, sample):
        if not isinstance(sample, GripperSample):
            raise SceneError("gripper observations must be a GripperSample")
        try:
            self._guard(context)
        except OperationCancelled as exc:
            self._stop(exc)
            raise
        try:
            self._apply(sample)
        except OperationCancelled as exc:
            self._stop(exc)
            raise
        except Exception:
            self.state = ERROR
            self.controller = "error"
            self._release_grasp_permissions("exception")
            raise
        return self.view()

    def execute_close(self, context, semantic_id, action, samples=()):
        self.begin_close(context, semantic_id)
        try:
            action()
            for sample in samples:
                self.ingest(context, sample)
        except OperationCancelled:
            raise
        except Exception:
            self.state = ERROR
            self.controller = "error"
            self._release_grasp_permissions("controller_error")
            raise
        return self.view()

    def observe_lift(self, context, before, after, tcp_before, tcp_after, support_z, requested_lift_m):
        """Promote a candidate only when the lift measurements all agree."""
        self._guard(context)
        if self.state != GRASP_CANDIDATE or self.confirmed is not None:
            return self.view()
        if float(requested_lift_m) <= 0:
            raise SceneError("requested lift must be positive")
        if not (self.finger_stall or self.contacts):
            return self.view()
        if str(before["id"]) != str(after["id"]) or str(after["id"]) != self.target_id:
            return self.view()
        before_c = np.asarray(before["centroid"], float)
        after_c = np.asarray(after["centroid"], float)
        size = np.asarray(after["size"], float)
        if self._at_spot(after_c):
            return self.view()
        delta_obj = after_c - before_c
        delta_tcp = np.asarray(tcp_after[:3], float) - np.asarray(tcp_before[:3], float)
        if float(np.linalg.norm(delta_obj - delta_tcp)) > COMOTION_M:
            return self.view()
        if float(delta_obj[2]) + 1e-9 < max(LIFT_CLEAR_M, 0.5 * float(requested_lift_m)):
            return self.view()
        bottom = float(after_c[2] - size[2] / 2)
        if bottom < float(support_z) + LIFT_CLEAR_M:
            return self.view()
        if self.measured_fingers is None or not between_fingers(tcp_after, self.measured_fingers, after_c, size):
            return self.view()
        local = _tcp_local(tcp_after, after_c)
        box = Box(tuple(float(v) for v in size), (*local, 1.0, 0.0, 0.0, 0.0), "tcp")
        attached = self.scene.confirm_attachment(self.target_id, box)
        grasp_id = (self.candidate or {}).get("grasp_candidate_id") or f"grasp:{self.target_id}"
        self.confirmed = {
            "semantic_id": self.target_id,
            "collision_id": attached.collision_id,
            "grasp_candidate_id": grasp_id,
        }
        self.attachment = {
            "semantic_id": self.target_id,
            "collision_id": attached.collision_id,
            "parent_link": "tcp",
            "confirmed": True,
        }
        self.candidate = {**(self.candidate or {}), "confirmed": False, "semantic_id": self.target_id,
                          "grasp_candidate_id": grasp_id}
        self.state = HOLDING_CONFIRMED
        self._track = {"tcp": tuple(float(v) for v in tcp_after[:3]), "centroid": tuple(float(v) for v in after_c)}
        return self.view()

    def on_episode_end(self, context):
        """A confirmed hold stays attached. Ending the episode is not a release."""
        if not hasattr(context, "episode_id") or not hasattr(context, "operation_id"):
            raise TypeError("OperationContext requires episode_id and operation_id")
        if self.state == HOLDING_CONFIRMED and self.attachment and self.attachment.get("confirmed"):
            return self.view()
        if self.state == GRASP_CANDIDATE and self.finger_stall and self._last_between:
            return self.view()
        self.scene.restore_temporary("episode_end")
        if self.target_id:
            self.scene.retire_candidate(self.target_id)
        self.candidate = None
        if self.state != HOLDING_CONFIRMED:
            self.attachment = None
        return self.view()

    def _apply(self, sample):
        self._record(sample)
        if sample.controller == "error":
            self.controller = "error"
            self.state = ERROR
            self._release_grasp_permissions("controller_error")
            return
        if self.state == HOLDING_CONFIRMED and (self.commanded or 0) >= 0.5:
            self._check_loss(sample)
            return
        self._window = [*self._window, self.reading][-GRIP_WINDOW:]
        if self.commanded is None:
            self.state = UNKNOWN
            return
        if self.commanded < 0.5:
            self._apply_open(sample)
            return
        self._apply_close(sample)

    def _apply_close(self, sample):
        settled = len(self._window) >= GRIP_WINDOW and max(self._window) - min(self._window) <= GRIP_SETTLED
        if not settled:
            self.state = CLOSING
            return
        if self.reading > HELD_BELOW:
            self.state = CLOSED_EMPTY
            self.finger_stall = False
            self.candidate = None
            self.confirmed = None
            self.scene.restore_temporary("failed_grasp")
            if self.target_id:
                self.scene.retire_candidate(self.target_id)
            return
        if self.reading < 0.15:
            self.state = ERROR
            self._release_grasp_permissions("fingers_did_not_close")
            return
        self.finger_stall = True
        obj = self._object_between(sample)
        self._last_between = obj is not None
        if obj is not None:
            self._mark_candidate(obj, sample)
            self.state = GRASP_CANDIDATE
            return
        if self.contacts:
            self.candidate = None
            self.state = CONTACT
            return
        self.candidate = None
        self.state = JAMMED

    def _apply_open(self, sample):
        if self.state == RELEASED:
            return
        self.state = OPENING
        opened = (self.joint_sum or 0) >= OPEN_JOINT_SUM_M
        obj = self._find(sample, self.target_id) if self.target_id else None
        still = obj is not None and between_fingers(sample.tcp_pose, sample.fingers, obj["centroid"], obj["size"])
        self._last_between = still
        if not opened or still or not (self.attachment or self.candidate):
            if opened and not still and not (self.attachment or self.candidate):
                self.state = OPEN
            return
        if obj is None:
            return
        world = Box(obj["size"], (*obj["centroid"], 1.0, 0.0, 0.0, 0.0), "world")
        if self.attachment and self.attachment.get("confirmed"):
            self.scene.drop_attachment(self.target_id, world, "release")
        else:
            self.scene.retire_candidate(self.target_id)
        self.scene.release_permissions("release")
        self.confirmed = None
        self.candidate = None
        self.attachment = None
        self.state = RELEASED

    def _check_loss(self, sample):
        obj = self._find(sample, self.target_id)
        if obj is None or self._track is None:
            return
        delta_obj = np.asarray(obj["centroid"], float) - np.asarray(self._track["centroid"], float)
        delta_tcp = np.asarray(sample.tcp_pose[:3], float) - np.asarray(self._track["tcp"], float)
        diverged = float(np.linalg.norm(delta_tcp)) > 0.01 and float(np.linalg.norm(delta_obj - delta_tcp)) > COMOTION_M
        collapsed = self.reading > HELD_BELOW and not between_fingers(
            sample.tcp_pose, sample.fingers, obj["centroid"], obj["size"])
        if not diverged and not collapsed:
            if float(np.linalg.norm(delta_tcp)) > 0:
                self._track = {
                    "tcp": tuple(float(v) for v in sample.tcp_pose[:3]),
                    "centroid": tuple(float(v) for v in obj["centroid"]),
                }
            return
        reason = "object stopped moving with the gripper" if diverged else (
            "finger gap collapsed and the object is outside the fingers")
        self.grasp_loss = {
            "reason": reason,
            "measured_gap_m": self.measured_gap_m,
            "measured_joint_sum_m": self.joint_sum,
            "object_centroid": obj["centroid"],
            "tcp": sample.tcp_pose[:3],
            "timestamp": self.timestamp,
        }
        self.state = GRASP_LOST
        self.confirmed = None
        world = Box(obj["size"], (*obj["centroid"], 1.0, 0.0, 0.0, 0.0), "world")
        self.scene.drop_attachment(self.target_id, world, "grasp_lost")
        self.attachment = None
        self.scene.release_permissions("grasp_lost")

    def _mark_candidate(self, obj, sample):
        local = _tcp_local(sample.tcp_pose, obj["centroid"])
        box = Box(obj["size"], (*local, 1.0, 0.0, 0.0, 0.0), "tcp")
        collision_id = self.scene.add_candidate(self.target_id, box)
        self.candidate = {
            "semantic_id": self.target_id,
            "collision_id": collision_id,
            "grasp_candidate_id": f"grasp:{self.target_id}",
            "confirmed": False,
        }
        self.confirmed = None
        self.attachment = None

    def _object_between(self, sample):
        for obj in sample.objects:
            if self.target_id is not None and obj["id"] != self.target_id:
                continue
            if between_fingers(sample.tcp_pose, sample.fingers, obj["centroid"], obj["size"]):
                return obj
        return None

    def _find(self, sample, semantic_id):
        for obj in sample.objects:
            if obj["id"] == semantic_id:
                return obj
        return None

    def _at_spot(self, centroid):
        if self._pick is None:
            return False
        delta = np.asarray(centroid, float) - np.asarray(self._pick, float)
        return float(np.hypot(delta[0], delta[1])) <= SPOT_XY_M and abs(float(delta[2])) <= SPOT_Z_M

    def _record(self, sample):
        self.timestamp = float(sample.timestamp)
        self.measured_fingers = sample.fingers
        self.measured_gap_m, self.joint_sum = finger_opening(sample.fingers)
        self.reading = min(1.0, max(0.0, 1.0 - self.joint_sum / STROKE_M))
        self.contacts = sample.contacts
        self.controller = sample.controller

    def _guard(self, context):
        if not hasattr(context, "episode_id") or not hasattr(context, "operation_id"):
            raise TypeError("OperationContext requires episode_id and operation_id")
        event = getattr(context, "cancellation_event", None)
        if event is None:
            raise TypeError("OperationContext.cancellation_event is not available")
        if event.is_set():
            raise OperationCancelled("cancellation_event")
        deadline = getattr(context, "deadline", None)
        if deadline is not None and self.clock() > float(deadline):
            raise OperationCancelled("deadline")

    def _stop(self, exc):
        if self.state == HOLDING_CONFIRMED:
            return
        reason = "timeout" if "deadline" in str(exc) else "cancel"
        self.stopped = reason
        self._release_grasp_permissions(reason)

    def _release_grasp_permissions(self, reason):
        self.stopped = reason
        if self.state == HOLDING_CONFIRMED:
            return
        self.scene.release_permissions(reason)
        if self.target_id:
            self.scene.retire_candidate(self.target_id)
        self.candidate = None


def _centroid_of(scene, semantic_id):
    for obj in scene.snapshot().observed_dynamic_geometry:
        if obj.semantic_id == semantic_id:
            return obj.box.pose[:3]
    return None


def _tcp_local(tcp_pose, centroid):
    origin, rotation = pose_parts(tcp_pose)
    local = rotation.T @ (np.asarray(centroid, float) - origin)
    return tuple(float(v) for v in local)
