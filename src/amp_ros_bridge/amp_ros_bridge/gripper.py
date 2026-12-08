"""Gripper state for RC10. Command, measurement, contact, candidate, and hold are separate.

Apple's grip_state / pick_verdict shape is followed for the PGC-140-50 jaw.
The normalized reading is 0 open .. 1 closed over the 51.7 mm fingertip gap.
An empty close is a reading past held_below, which is 1 - 8 mm / 51.7 mm.
Eight millimetres is above the 1.7 mm closed residual of the stock fingertips.
DROID's 0.85 threshold is not used. The two joint positions are measured;
the mimic joint is not replaced by a copy of the command.

Proximity to the TCP does not produce HOLDING_CONFIRMED. Confirmation also needs
a finger stall or an explicit contact, the object center inside the opening, the
object moving with the requested lift, and the object leaving its support.
Nothing here reads Gazebo ground truth.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .collision import between_fingers, finger_opening, pose_parts
from .gripper_model import GAP_CLOSED, HELD_BELOW, FINGER_OPEN, OPEN_JOINT_SUM_M, STROKE_M, normalized_reading
from .gripper_motion import endpoint_reached
from .planning_scene import INTEGRATED, Box, MotionBlocked, OperationCancelled, SceneError

GRIP_WINDOW = 5
# 0.02 of the normalized reading is about 1 mm of the 51.7 mm jaw.
GRIP_SETTLED = 0.02
LIFT_CLEAR_M = 0.01
COMOTION_M = 0.015
SPOT_XY_M = 0.015
SPOT_Z_M = 0.010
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
RELEASE_UNCERTAIN = "RELEASE_UNCERTAIN"
ERROR = "ERROR"

STATES = (
    UNKNOWN, OPEN, CLOSING, CLOSED_EMPTY, CONTACT, GRASP_CANDIDATE, HOLDING_CONFIRMED,
    GRASP_LOST, JAMMED, OPENING, RELEASED, RELEASE_UNCERTAIN, ERROR,
)


@dataclass(frozen=True)
class GripperSample:
    timestamp: float
    fingers: tuple
    tcp_pose: tuple
    contacts: tuple = ()
    objects: tuple = ()
    controller: str = "idle"
    effort: tuple | None = None

    def __post_init__(self):
        fingers = (float(self.fingers[0]), float(self.fingers[1]))
        pose = tuple(float(v) for v in self.tcp_pose)
        contacts = tuple((str(link), str(name)) for link, name in self.contacts)
        effort = None if self.effort is None else tuple(float(v) for v in self.effort)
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
        object.__setattr__(self, "effort", effort)


class GripperManager:
    def __init__(self, scene, clock):
        self.scene = scene
        self.clock = clock
        self.state = UNKNOWN
        self.commanded = None
        self.measured_fingers = None
        self.measured_gap_m = None
        self.joint_sum = None
        self.effort = None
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
        self.uncertain_release = None
        self._window = []
        self._pick = None
        self._track = None
        self._last_between = False

    def view(self):
        return {
            "state": self.state,
            "commanded": self.commanded,
            "measured_fingers": self.measured_fingers,
            "measured_gap_m": self.measured_gap_m,
            "measured_joint_sum_m": self.joint_sum,
            "master_joint_m": None if self.measured_fingers is None else self.measured_fingers[0],
            "mimic_joint_m": None if self.measured_fingers is None else self.measured_fingers[1],
            "measured_effort_n": self.effort,
            "normalized_reading": self.reading,
            "controller": self.controller,
            "contacts": self.contacts,
            "finger_stall": self.finger_stall,
            "candidate": self.candidate,
            "confirmed": self.confirmed,
            "attachment": self.attachment,
            "release_unobserved": self.uncertain_release,
            "grasp_loss": self.grasp_loss,
            "confidence": None,
            "confidence_source": "no calibrated grasp probability",
            "timestamp": self.timestamp,
            "stopped": self.stopped,
            "integrated": INTEGRATED,
        }

    def begin_close(self, context, semantic_id):
        self._guard(context)
        if self.uncertain_release is not None:
            raise MotionBlocked("release unresolved; open and reobserve the object")
        if not self.scene.motion_allowed:
            raise MotionBlocked(self.scene.motion_block_reason or "motion is blocked")
        self.commanded = 1.0
        self.state = CLOSING
        self.stopped = None
        self.target_id = None if semantic_id is None else str(semantic_id)
        self.candidate = None
        self.confirmed = None
        self.grasp_loss = None
        self.finger_stall = False
        self._window = []
        self._pick = _centroid_of(self.scene, self.target_id)
        if self.target_id is not None:
            collision_id = self.scene.collision_id_for(self.target_id) or f"col:{self.target_id}"
            self.scene.grant_fingers(collision_id, context.episode_id, context.operation_id,
                                     getattr(context, "deadline", None))
            try:
                self._guard(context)
            except OperationCancelled as exc:
                self._stop(exc)
                raise
        return self.view()

    def begin_open(self, context):
        self._guard(context)
        self.commanded = 0.0
        self.state = OPENING
        self.stopped = None
        self._window = []
        return self.view()

    def recognize_open(self, context, sample):
        """Recognize an already-open jaw from measurement without dispatching motion."""
        self._guard(context)
        if self.attachment or self.candidate or self.uncertain_release:
            return False
        if not isinstance(sample, GripperSample):
            raise SceneError("gripper observations must be a GripperSample")
        if not endpoint_reached(sample.fingers, FINGER_OPEN):
            return False
        self.begin_open(context)
        self.ingest(context, sample)
        return self.state == OPEN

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
        except OperationCancelled as exc:
            self._stop(exc)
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
        before_size = np.asarray(before["size"], float)
        size = np.asarray(after["size"], float)
        if (not all(np.all(np.isfinite(v)) for v in (before_c, after_c, before_size, size,
                                                      tcp_before, tcp_after, support_z, requested_lift_m))
                or np.any(before_size <= 0) or np.any(size <= 0)):
            return self.view()
        if self._at_spot(after_c):
            return self.view()
        delta_obj = after_c - before_c
        # A pinched center can be offset from TCP. Rigid co-motion includes
        # rotation of that offset, not just translation of the TCP origin.
        origin0, rot0 = pose_parts(tcp_before)
        origin1, rot1 = pose_parts(tcp_after)
        relative_rotation = rot1 @ rot0.T
        expected = origin1 + relative_rotation @ (before_c - origin0)
        if float(np.linalg.norm(after_c - expected)) > COMOTION_M:
            return self.view()
        if float(delta_obj[2]) + 1e-9 < max(LIFT_CLEAR_M, 0.5 * float(requested_lift_m)):
            return self.view()
        # The visible lifted points may cover only one face. Include both
        # observed boxes, carrying the pre-close AABB through the measured
        # rigid transform before checking clearance and attaching geometry.
        expected_half = np.abs(relative_rotation) @ before_size / 2
        lo = np.minimum(after_c - size / 2, expected - expected_half)
        hi = np.maximum(after_c + size / 2, expected + expected_half)
        if lo[2] < float(support_z) + LIFT_CLEAR_M:
            return self.view()
        if self.measured_fingers is None or not between_fingers(tcp_after, self.measured_fingers, after_c, size):
            return self.view()
        box = _in_tcp(tcp_after, (lo + hi) / 2, hi - lo)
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
        self._track = {"tcp": tuple(float(v) for v in tcp_after), "centroid": tuple(float(v) for v in after_c)}
        return self.view()

    def on_episode_end(self, context):
        """Keep a confirmed physical hold across episode boundaries."""
        if not hasattr(context, "episode_id") or not hasattr(context, "operation_id"):
            raise TypeError("OperationContext requires episode_id and operation_id")
        return self.abort("episode_end")

    def abort(self, reason):
        self.stopped = reason
        if self.uncertain_release is not None or (
                self.commanded == 0 and self.target_id and (self.candidate or self.attachment)):
            self._uncertain_open()
            return self.view()
        if self.attachment and self.attachment.get("confirmed"):
            self.state = HOLDING_CONFIRMED
            return self.view()
        self._release_grasp_permissions(reason)
        self.target_id = None
        self._track = None
        self._window = []
        self.state = ERROR if reason == "controller_error" else UNKNOWN
        return self.view()

    def _apply(self, sample):
        if self.timestamp is not None and float(sample.timestamp) <= self.timestamp:
            return
        self._record(sample)
        if sample.controller == "error":
            self.controller = "error"
            self.state = ERROR
            self._release_grasp_permissions("controller_error")
            return
        if self.state in (GRASP_LOST, CLOSED_EMPTY, JAMMED, ERROR) and (self.commanded or 0) >= 0.5:
            return
        self._window = [*self._window, (self.reading, *sample.fingers)][-GRIP_WINDOW:]
        if self.state == HOLDING_CONFIRMED and (self.commanded or 0) >= 0.5:
            self._check_loss(sample)
            return
        if self.commanded is None:
            self.state = UNKNOWN
            return
        if self.commanded < 0.5:
            self._apply_open(sample)
            return
        self._apply_close(sample)

    def _apply_close(self, sample):
        # Opposite movements of the two force-coupled joints can produce a
        # perfectly constant aperture without either finger being stalled.
        settled = len(self._window) == GRIP_WINDOW and np.all(
            np.ptp(self._window, axis=0) <= (GRIP_SETTLED, GRIP_SETTLED * STROKE_M,
                                              GRIP_SETTLED * STROKE_M))
        if not settled:
            self.finger_stall = False
            self.state = CLOSING
            return
        if endpoint_reached(sample.fingers, 0.0):
            self.state = CLOSED_EMPTY
            self.finger_stall = False
            self.candidate = None
            self.confirmed = None
            self.scene.release_permissions("failed_grasp")
            if self.target_id:
                self.scene.retire_candidate(self.target_id)
            return
        if self.reading > HELD_BELOW:
            # A small summed gap is not proof that both jaws reached the stop.
            self.finger_stall = True
            self.state = JAMMED
            self._release_grasp_permissions("incomplete_empty_close")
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
        self._release_grasp_permissions("no_object_between_fingers")
        self.state = JAMMED

    def _apply_open(self, sample):
        if self.state == RELEASED:
            return
        self.state = OPENING
        opened = endpoint_reached(sample.fingers, FINGER_OPEN)
        obj = self._find(sample, self.target_id) if self.target_id else None
        if opened and obj is None and (self.attachment or self.candidate or self.uncertain_release):
            self._uncertain_open()
            return
        still = obj is not None and between_fingers(sample.tcp_pose, sample.fingers, obj["centroid"], obj["size"])
        if opened and still:
            # A released object on its support can remain centered between the open
            # fingers. Require observed clearance on BOTH pad faces, not a command.
            origin, rotation = pose_parts(sample.tcp_pose)
            center = (rotation.T @ (np.asarray(obj["centroid"]) - origin))[1]
            width = np.abs(rotation[:, 1]) @ obj["size"]
            left = GAP_CLOSED/2 + sample.fingers[0] - (center + width/2)
            right = GAP_CLOSED/2 + sample.fingers[1] + (center - width/2)
            still = min(left, right) < .003
        self._last_between = still
        tracking = self.attachment or self.candidate or self.uncertain_release
        if not opened or still or not tracking:
            if opened and not still and not tracking:
                self.state = OPEN
            return
        self._detach("release", obj, sample.tcp_pose)
        self.uncertain_release = None
        self.state = RELEASED

    def _uncertain_open(self):
        # Retain collision geometry, not a physical hold verdict. A retry of
        # open() can reconcile the same ID with a fresh view and measured gap.
        self.uncertain_release = self.target_id
        self.confirmed = self.candidate = None
        self.scene.retire_candidate(self.target_id)
        self.scene.release_permissions("unobserved_release")
        self.state = RELEASE_UNCERTAIN

    def _check_loss(self, sample):
        obj = self._find(sample, self.target_id)
        if self._track is None:
            return
        previous_local = _tcp_local(self._track["tcp"], self._track["centroid"])
        diverged = False
        if obj is not None:
            current_local = _tcp_local(sample.tcp_pose, obj["centroid"])
            diverged = float(np.linalg.norm(np.subtract(current_local, previous_local))) > COMOTION_M
        collapsed = len(self._window) >= GRIP_WINDOW and all(
            row[0] > HELD_BELOW for row in self._window)
        if not diverged and not collapsed:
            return
        self.lose("object stopped moving with the gripper" if diverged else "finger gap collapsed",
                  obj, sample.tcp_pose)

    def lose(self, reason, observed, tcp):
        """Consume measured loss evidence and return collision permissions."""
        self.grasp_loss = {
            "reason": reason,
            "measured_gap_m": self.measured_gap_m,
            "measured_joint_sum_m": self.joint_sum,
            "object_centroid": None if observed is None else observed["centroid"],
            "tcp": tcp[:3],
            "timestamp": self.timestamp,
        }
        self._detach("grasp_lost", observed, tcp)
        self.state = GRASP_LOST

    def _detach(self, reason, observed, tcp):
        if self.attachment and self.attachment.get("confirmed"):
            if observed is None:
                # The last observed geometry still constrains motion until the next scan.
                attached = next(item for item in self.scene.snapshot().attached_objects
                                if item.semantic_id == self.target_id)
                origin, rotation = pose_parts(tcp)
                position = origin + rotation @ np.asarray(attached.box.pose[:3], float)
                world_q = Rotation.from_matrix(rotation @ pose_parts(attached.box.pose)[1]).as_quat()
                world = Box(attached.box.size, (*position, world_q[3], *world_q[:3]), "world")
            else:
                world = Box(observed["size"], (*observed["centroid"], 1.0, 0.0, 0.0, 0.0), "world")
            self.scene.drop_attachment(self.target_id, world, reason)
        else:
            self.scene.retire_candidate(self.target_id)
        self.scene.release_permissions(reason)
        self.confirmed = None
        self.candidate = None
        self.attachment = None

    def _mark_candidate(self, obj, sample):
        box = _in_tcp(sample.tcp_pose, obj["centroid"], obj["size"])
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
        if self.target_id is None:
            return None
        for obj in sample.objects:
            if obj["id"] != self.target_id:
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
        self.reading = normalized_reading(self.measured_gap_m)
        self.effort = sample.effort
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
        self.abort("timeout" if "deadline" in str(exc) else "cancel")

    def _release_grasp_permissions(self, reason):
        self.stopped = reason
        if self.attachment and self.attachment.get("confirmed"):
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


def _in_tcp(tcp_pose, centroid, size):
    local = _tcp_local(tcp_pose, centroid)
    _, world_R_tcp = pose_parts(tcp_pose)
    q = Rotation.from_matrix(world_R_tcp.T).as_quat()
    return Box(tuple(float(v) for v in size), (*local, q[3], *q[:3]), "tcp")
