"""One place that decides whether an episode may move the robot."""
import threading
import time
import uuid
from dataclasses import dataclass


READY = "READY"
RUNNING = "RUNNING"
CANCELLING = "CANCELLING"
FINISHING = "FINISHING"
FINISHED = "FINISHED"
CANCELLED = "CANCELLED"
FAILED = "FAILED"
STOP_UNCONFIRMED = "STOP_UNCONFIRMED"

_TRANSITIONS = {
    READY: {RUNNING},
    RUNNING: {FINISHING, CANCELLING, FAILED},
    FINISHING: {FINISHED, FAILED},
    CANCELLING: {CANCELLED, STOP_UNCONFIRMED},
    FINISHED: {RUNNING},
    CANCELLED: {RUNNING},
    FAILED: {RUNNING},
    STOP_UNCONFIRMED: set(),
}


class LifecycleError(RuntimeError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class OperationContext:
    operation_id: str
    episode_id: str
    generation: int
    kind: str
    started_monotonic: float


def arm_drift(expected, positions, arm, tolerance=0.01):
    """Compare an expected arm pose with a name→position map.

    Missing joints are an error. The return is None when the arm is where the
    plan said it would be, otherwise (joint name, delta radians).
    """
    missing = [name for name in arm if name not in positions]
    if missing:
        raise ValueError("incomplete joint state: " + ",".join(missing))
    drift = {name: float(positions[name]) - float(value) for name, value in expected if name in arm}
    if not drift:
        return None
    worst = max(drift, key=lambda name: abs(drift[name]))
    if abs(drift[worst]) > tolerance:
        return worst, drift[worst]
    return None


class EpisodeManager:
    def __init__(self, clock=None):
        self.clock = clock or time.monotonic
        self._lock = threading.Lock()
        self.status = READY
        self.episode_id = ""
        self.created_monotonic = 0.0
        self.generation = 0
        self.reason = ""
        self._cancel = threading.Event()

    def snapshot(self):
        with self._lock:
            return {
                "status": self.status,
                "episode_id": self.episode_id,
                "generation": self.generation,
                "reason": self.reason,
            }

    def open(self, episode_id):
        with self._lock:
            if self.status in (CANCELLING, STOP_UNCONFIRMED):
                raise LifecycleError(self.status, f"episode is {self.status}")
            if self.status == RUNNING:
                self._move(FINISHING)
                self._move(FINISHED)
            self._move(RUNNING)
            self.episode_id = episode_id
            self.created_monotonic = self.clock()
            self.generation += 1
            self.reason = ""
            self._cancel.clear()
            return self.generation

    def operation(self, kind):
        with self._lock:
            if self.status != RUNNING:
                raise LifecycleError(self.status, f"episode is {self.status}")
            return OperationContext(
                operation_id=uuid.uuid4().hex[:12],
                episode_id=self.episode_id,
                generation=self.generation,
                kind=kind,
                started_monotonic=self.clock(),
            )

    def current(self, operation):
        """False once this operation's generation has been superseded or the episode left RUNNING."""
        with self._lock:
            if operation is None:
                return self.status == RUNNING and not self._cancel.is_set()
            return (self.status == RUNNING and operation.generation == self.generation
                    and operation.episode_id == self.episode_id and not self._cancel.is_set())

    def agent_stop(self):
        """Stop the current operation. The episode stays open when the call returns to RUNNING."""
        with self._lock:
            if self.status != RUNNING:
                return self.status
            self.generation += 1
            self._cancel.set()
            return RUNNING

    def resume_after_agent_stop(self):
        with self._lock:
            if self.status == RUNNING:
                self._cancel.clear()

    def begin_dashboard_cancel(self):
        with self._lock:
            if self.status == STOP_UNCONFIRMED:
                raise LifecycleError(self.status, "stop is unconfirmed")
            if self.status in (CANCELLED, FINISHED, READY):
                return self.status
            if self.status == RUNNING:
                self._move(CANCELLING)
            elif self.status != CANCELLING:
                raise LifecycleError(self.status, f"episode is {self.status}")
            self.generation += 1
            self._cancel.set()
            self.reason = "dashboard_stop"
            return CANCELLING

    def resolve_cancel(self, confirmed):
        with self._lock:
            if self.status != CANCELLING:
                return self.status
            self._move(CANCELLED if confirmed else STOP_UNCONFIRMED)
            self.reason = "motion_stopped" if confirmed else "stop_unconfirmed"
            return self.status

    def finish(self):
        with self._lock:
            if self.status in (FINISHED, CANCELLED):
                return self.status
            if self.status == STOP_UNCONFIRMED:
                raise LifecycleError(self.status, "stop is unconfirmed")
            if self.status == RUNNING:
                self._move(FINISHING)
            if self.status == FINISHING:
                self.generation += 1
                self._cancel.set()
                self._move(FINISHED)
                self.reason = "finished"
            return self.status

    def _move(self, target):
        allowed = _TRANSITIONS.get(self.status, set())
        if target not in allowed:
            raise LifecycleError(self.status, f"cannot move from {self.status} to {target}")
        self.status = target
