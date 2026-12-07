"""One place that decides whether an episode may move the robot."""
import math
import threading
import time
import uuid
from dataclasses import dataclass, field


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

# Terminal states in which a new episode may be opened. CANCELLING and
# STOP_UNCONFIRMED are intentionally absent: a new episode waits until the
# stop is resolved, and an unconfirmed stop is not cleared by open().
_OPEN_BLOCKED = frozenset({CANCELLING, STOP_UNCONFIRMED})


class LifecycleError(RuntimeError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class OperationContext:
    """Admitted work. kind and started_monotonic stay; cancellation and deadline are added.

    cancellation_event is the EpisodeManager event set by agent stop, dashboard
    cancel, and finish. deadline is monotonic seconds.
    """

    operation_id: str
    episode_id: str
    generation: int
    kind: str
    started_monotonic: float
    cancellation_event: threading.Event = field(compare=False, hash=False)
    deadline: float = math.inf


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
    """The only episode lifecycle. episode_id is the existing episode token."""

    def __init__(self, clock=None):
        self.clock = clock or time.monotonic
        self._lock = threading.Lock()
        self.status = READY
        self.episode_id = ""
        self.created_monotonic = 0.0
        self.generation = 0
        self.reason = ""
        self.deadline = math.inf
        self._cancel = threading.Event()
        self._finalized = {}

    def snapshot(self):
        with self._lock:
            return {
                "status": self.status,
                "episode_id": self.episode_id,
                "generation": self.generation,
                "reason": self.reason,
                "deadline": None if math.isinf(self.deadline) else self.deadline,
                "control_allowed": self._control_allowed_locked(),
            }

    def open(self, episode_id, timeout_s=None):
        """Start an episode. Refuses CANCELLING and STOP_UNCONFIRMED.

        timeout_s None keeps the historical episode with no deadline. A positive
        finite timeout is monotonic seconds from now and is copied onto every
        operation admitted for this episode.
        """
        with self._lock:
            if self.status in _OPEN_BLOCKED:
                raise LifecycleError(self.status, f"episode is {self.status}")
            deadline = self._deadline_for(timeout_s)
            if self.status == RUNNING:
                self._move(FINISHING)
                self._move(FINISHED)
            self._move(RUNNING)
            self.episode_id = episode_id
            self.created_monotonic = self.clock()
            self.deadline = deadline
            self.generation += 1
            self.reason = ""
            self._finalized.clear()
            self._cancel.clear()
            return self.generation

    def operation(self, kind):
        """Admit one operation before planning. The same call is the check for the next one."""
        with self._lock:
            self._admit_locked()
            return self._context_locked(kind)

    def current(self, operation):
        """False once this operation was superseded, finalized, cancelled, or the deadline passed."""
        with self._lock:
            return self._current_locked(operation)

    def accept_result(self, operation):
        """A controller result may be applied only for the live, unfinished operation."""
        with self._lock:
            return self._current_locked(operation)

    def finalize(self, operation, status="done"):
        """Record a terminal outcome. A later result for this operation is ignored."""
        with self._lock:
            if operation is None:
                return False
            self._finalized[operation.operation_id] = str(status)
            return (operation.episode_id == self.episode_id and operation.generation == self.generation
                    and self.status == RUNNING and not self._cancel.is_set()
                    and not self._expired_locked())

    def control_allowed(self):
        """False after completion and while a cancel or unconfirmed stop is in progress."""
        with self._lock:
            return self._control_allowed_locked()

    def owns_plan(self, episode_id):
        """Plans stay on the episode token that created them, and only while it may move."""
        with self._lock:
            return bool(episode_id) and episode_id == self.episode_id and self._control_allowed_locked()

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

    def fail(self, reason="failed"):
        with self._lock:
            if self.status == FAILED:
                return FAILED
            if self.status not in (RUNNING, FINISHING):
                raise LifecycleError(self.status, f"episode is {self.status}")
            self._move(FAILED)
            self.generation += 1
            self._cancel.set()
            self.reason = reason or "failed"
            return FAILED

    def _deadline_for(self, timeout_s):
        if timeout_s is None:
            return math.inf
        try:
            timeout_s = float(timeout_s)
        except (TypeError, ValueError) as exc:
            raise LifecycleError(self.status, "episode timeout must be positive") from exc
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise LifecycleError(self.status, "episode timeout must be positive")
        return self.clock() + timeout_s

    def _expired_locked(self):
        return self.clock() > self.deadline

    def _control_allowed_locked(self):
        return self.status == RUNNING and not self._cancel.is_set() and not self._expired_locked()

    def _admit_locked(self):
        if self.status != RUNNING:
            raise LifecycleError(self.status, f"episode is {self.status}")
        if self._cancel.is_set():
            raise LifecycleError(self.status, "episode is cancelling")
        if self._expired_locked():
            raise LifecycleError(self.status, "episode deadline exceeded")

    def _context_locked(self, kind):
        now = self.clock()
        return OperationContext(
            operation_id=uuid.uuid4().hex[:12],
            episode_id=self.episode_id,
            generation=self.generation,
            kind=kind,
            started_monotonic=now,
            cancellation_event=self._cancel,
            deadline=self.deadline,
        )

    def _current_locked(self, operation):
        if self.status != RUNNING or self._cancel.is_set() or self._expired_locked():
            return False
        if operation is None:
            return True
        if operation.operation_id in self._finalized:
            return False
        if operation.cancellation_event.is_set():
            return False
        if self.clock() > operation.deadline:
            return False
        return operation.generation == self.generation and operation.episode_id == self.episode_id

    def _move(self, target):
        allowed = _TRANSITIONS.get(self.status, set())
        if target not in allowed:
            raise LifecycleError(self.status, f"cannot move from {self.status} to {target}")
        self.status = target
