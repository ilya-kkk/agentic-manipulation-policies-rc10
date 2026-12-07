"""Saved previews. A plan id always means that preview, never the latest one."""
import threading
import time
from dataclasses import dataclass, field


READY = "READY"
EXECUTING = "EXECUTING"
CONSUMED = "CONSUMED"
EXPIRED = "EXPIRED"
INVALIDATED = "INVALIDATED"
FAILED = "FAILED"
CANCELLED = "CANCELLED"


@dataclass
class PlanRecord:
    plan_id: str
    episode_id: str
    created_monotonic: float
    expires_monotonic: float
    request_fingerprint: tuple
    requested_waypoints: list
    interpolation: str
    speed_scale: float | None
    motion_mode: str
    initial_robot_state: tuple
    initial_gripper_state: int
    scene_revision: tuple
    attached_objects: tuple
    trajectory_payload: bytes
    execution_phases: list = field(default_factory=list)
    validation_report: dict = field(default_factory=dict)
    duration: float = 0.0
    status: str = READY
    stationary: bool = False


class PlanRegistry:
    def __init__(self, ttl=60.0, limit=32, clock=None):
        self.ttl = float(ttl)
        self.limit = int(limit)
        self.clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._plans = {}

    def add(self, record):
        with self._lock:
            self._expire_locked()
            self._make_room()
            if record.plan_id in self._plans:
                raise ValueError("duplicate plan id")
            # The clock at insertion is the only creation time. Callers cannot refresh it.
            now = self.clock()
            record.created_monotonic = now
            record.expires_monotonic = now + self.ttl
            record.status = READY
            self._plans[record.plan_id] = record
            return record

    def get(self, plan_id):
        with self._lock:
            self._expire_locked()
            return self._plans.get(plan_id)

    def claim(self, plan_id, episode_id):
        with self._lock:
            self._expire_locked()
            record = self._plans.get(plan_id)
            if record is None:
                raise ValueError("unknown plan")
            if record.episode_id != episode_id:
                raise ValueError("plan belongs to another episode")
            if record.status == CONSUMED:
                raise ValueError("plan already consumed")
            if record.status == EXPIRED:
                raise ValueError("plan expired")
            if record.status != READY:
                raise ValueError(f"plan is {record.status}")
            record.status = EXECUTING
            return record

    def finish(self, plan_id, status):
        with self._lock:
            record = self._plans.get(plan_id)
            if record is None or record.status in (CONSUMED, EXPIRED):
                return
            record.status = status

    def invalidate_all(self):
        with self._lock:
            for record in self._plans.values():
                if record.status in (READY, EXECUTING):
                    record.status = INVALIDATED

    def _expire_locked(self):
        now = self.clock()
        for record in self._plans.values():
            if record.status in (READY, EXECUTING) and now > record.expires_monotonic:
                record.status = EXPIRED

    def _make_room(self):
        if len(self._plans) < self.limit:
            return
        terminal = [item for item in self._plans.values() if item.status not in (READY, EXECUTING)]
        if not terminal:
            raise ValueError("plan registry is full")
        oldest = min(terminal, key=lambda item: item.created_monotonic)
        del self._plans[oldest.plan_id]
