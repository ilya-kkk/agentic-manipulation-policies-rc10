"""Saved previews. The trajectory is frozen when it is stored. Status changes separately."""
import threading
import time
from dataclasses import dataclass


READY = "READY"
EXECUTING = "EXECUTING"
CONSUMED = "CONSUMED"
EXPIRED = "EXPIRED"
INVALIDATED = "INVALIDATED"
FAILED = "FAILED"
CANCELLED = "CANCELLED"

def _freeze_waypoint(wp):
    """One waypoint as numbers. A tuple that still holds lists is copied too."""
    if isinstance(wp, tuple):
        if len(wp) != 4:
            raise ValueError("waypoint tuple must be (t, pos, quat, gripper)")
        stamp, pos, quat, grip = wp
    else:
        stamp, pos, quat, grip = wp["t"], wp["pos"], wp["quat"], wp.get("gripper")
    return (
        round(float(stamp), 6),
        tuple(round(float(v), 6) for v in pos),
        tuple(round(float(v), 6) for v in quat),
        None if grip is None else round(float(grip), 6),
    )


def _freeze_waypoints(waypoints):
    """Numeric tuples only. Mutating the caller's lists cannot change a stored plan."""
    return tuple(_freeze_waypoint(wp) for wp in waypoints)


def _freeze_phases(phases):
    """One level of lists becomes tuples. Arm plan objects stay as they are."""
    frozen = []
    for phase in phases:
        if isinstance(phase, list):
            phase = tuple(phase)
        frozen.append(phase)
    return tuple(frozen)


_TRANSITIONS = {
    READY: {EXECUTING, EXPIRED, INVALIDATED},
    EXECUTING: {CONSUMED, FAILED, CANCELLED},
}


@dataclass(frozen=True)
class PlanRecord:
    plan_id: str
    episode_id: str
    created_monotonic: float
    expires_monotonic: float
    request_fingerprint: tuple
    requested_waypoints: tuple
    interpolation: str
    speed_scale: float | None
    motion_mode: str
    initial_robot_state: tuple
    initial_gripper_state: int
    scene_revision: tuple
    attached_objects: tuple
    trajectory_payload: bytes
    execution_phases: tuple = ()
    duration: float = 0.0
    stationary: bool = False


class PlanRegistry:
    def __init__(self, ttl=60.0, limit=32, clock=None):
        self.ttl = float(ttl)
        self.limit = int(limit)
        self.clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._plans = {}
        self._status = {}

    def add(self, record):
        with self._lock:
            self._expire_locked()
            self._make_room()
            if record.plan_id in self._plans:
                raise ValueError("duplicate plan id")
            now = self.clock()
            stored = PlanRecord(
                plan_id=record.plan_id, episode_id=record.episode_id,
                created_monotonic=now, expires_monotonic=now + self.ttl,
                request_fingerprint=record.request_fingerprint,
                requested_waypoints=_freeze_waypoints(record.requested_waypoints),
                interpolation=record.interpolation, speed_scale=record.speed_scale,
                motion_mode=record.motion_mode,
                initial_robot_state=tuple(record.initial_robot_state),
                initial_gripper_state=int(record.initial_gripper_state),
                scene_revision=record.scene_revision,
                attached_objects=tuple(record.attached_objects),
                trajectory_payload=bytes(record.trajectory_payload),
                execution_phases=_freeze_phases(record.execution_phases),
                duration=float(record.duration), stationary=bool(record.stationary),
            )
            self._plans[stored.plan_id] = stored
            self._status[stored.plan_id] = READY
            return stored

    def get(self, plan_id):
        with self._lock:
            self._expire_locked()
            return self._plans.get(plan_id)

    def status(self, plan_id):
        with self._lock:
            self._expire_locked()
            return self._status.get(plan_id)

    def claim(self, plan_id, episode_id):
        with self._lock:
            self._expire_locked()
            record = self._plans.get(plan_id)
            if record is None:
                raise ValueError("unknown plan")
            if record.episode_id != episode_id:
                raise ValueError("plan belongs to another episode")
            state = self._status.get(plan_id)
            if state == CONSUMED:
                raise ValueError("plan already consumed")
            if state == EXPIRED:
                raise ValueError("plan expired")
            if state != READY:
                raise ValueError(f"plan is {state}")
            self._status[plan_id] = EXECUTING
            return record

    def finish(self, plan_id, status):
        with self._lock:
            state = self._status.get(plan_id)
            if state is None or status not in _TRANSITIONS.get(state, ()):
                return
            self._status[plan_id] = status

    def invalidate_all(self):
        with self._lock:
            for plan_id, state in list(self._status.items()):
                if state == READY:
                    self._status[plan_id] = INVALIDATED
                elif state == EXECUTING:
                    self._status[plan_id] = CANCELLED

    def _expire_locked(self):
        # Preview age applies only while the plan is waiting. An accepted
        # execution is governed by its own controller timeout.
        now = self.clock()
        for plan_id, record in self._plans.items():
            if self._status.get(plan_id) == READY and now > record.expires_monotonic:
                self._status[plan_id] = EXPIRED

    def _make_room(self):
        if len(self._plans) < self.limit:
            return
        terminal = [plan_id for plan_id, state in self._status.items()
                    if state not in (READY, EXECUTING)]
        if not terminal:
            raise ValueError("plan registry is full")
        oldest = min(terminal, key=lambda plan_id: self._plans[plan_id].created_monotonic)
        del self._plans[oldest]
        del self._status[oldest]
