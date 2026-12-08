"""Goal-state machine for one FollowJointTrajectory client.

No ROS messages are imported here, so the cancellation races can be tested
without MoveIt and without a controller.
"""
import numbers
from threading import Event, RLock


class MotionResult(Exception):
    """Controller outcome. kind is succeeded, cancelled, aborted, rejected, timeout, or controller."""

    def __init__(self, kind, message, status=None, code=None):
        super().__init__(message)
        self.kind = kind
        self.status = status
        self.code = code


def wait(future, timeout):
    event = Event()
    future.add_done_callback(lambda _: event.set())
    if not event.wait(timeout):
        raise TimeoutError('ROS response timeout')
    return future.result()


# action_msgs/GoalStatus. These are integer codes, not words searched in a message.
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6


def controller_outcome(status, code):
    """Kind from the numeric action status. A sentence that contains 'status 5' is not a status."""
    if isinstance(status, bool) or not isinstance(status, numbers.Integral):
        return 'controller'
    status = int(status)
    if status == STATUS_SUCCEEDED:
        return 'succeeded' if code == 0 else 'controller'
    if status == STATUS_CANCELED:
        return 'cancelled'
    if status == STATUS_ABORTED:
        return 'aborted'
    return 'controller'


def ensure_controller(action, timeout=5):
    if not action.wait_for_server(timeout_sec=timeout):
        raise TimeoutError('Trajectory controller unavailable')


def trajectory_goal_record(path):
    """Fields actually present on the trajectory handed to the controller."""
    velocities = [[float(v) for v in (getattr(pt, 'velocities', None) or [])] for pt in path.points]
    accelerations = [[float(v) for v in (getattr(pt, 'accelerations', None) or [])] for pt in path.points]
    return {
        'names': list(path.joint_names),
        'positions': [[float(v) for v in pt.positions] for pt in path.points],
        'velocities': velocities,
        'accelerations': accelerations,
        'times': [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in path.points],
        'velocities_filled': any(velocities),
        'accelerations_filled': any(accelerations),
    }


def _future_done(future):
    done = getattr(future, 'done', None)
    if not callable(done):
        return False
    try:
        return bool(done())
    except Exception:
        return False


class GoalTracker:
    """FollowJointTrajectory goal states for one client.

    NO_GOAL, PENDING_GOAL, ACTIVE_GOAL, CANCEL_REQUESTED, TERMINAL, UNKNOWN.
    A cancel acknowledgement is not a terminal result. last_terminal_status is
    the integer status from the action result, or None when that result is absent.
    """

    NO_GOAL = 'NO_GOAL'
    PENDING_GOAL = 'PENDING_GOAL'
    ACTIVE_GOAL = 'ACTIVE_GOAL'
    CANCEL_REQUESTED = 'CANCEL_REQUESTED'
    TERMINAL = 'TERMINAL'
    UNKNOWN = 'UNKNOWN'

    def __init__(self, lock=None, wait_fn=None):
        self.lock = lock or RLock()
        self.wait_fn = wait_fn or wait
        self.cancel_flag = Event()
        self.pending_future = None
        self.active = None
        self._result_handle = None
        self._result_future = None
        self.goal_state = self.NO_GOAL
        self.goal_dispatched = False
        self.last_terminal_status = None
        self.abandoned = False
        self.settled = Event()
        self.settled.set()

    def cancel(self):
        """Request cancel. True is only the cancel ack, not proof the arm stopped."""
        self.cancel_flag.set()
        with self.lock:
            if self.goal_state != self.TERMINAL:
                self.goal_state = self.CANCEL_REQUESTED
            handle = self.active
        if handle is None:
            return False
        try:
            ack = self.wait_fn(handle.cancel_goal_async(), 5)
        except TimeoutError:
            with self.lock:
                if self.goal_state != self.TERMINAL:
                    self._set_state(self.UNKNOWN)
            return False
        ack_ok = bool(getattr(ack, 'goals_canceling', None) or getattr(ack, 'return_code', 1) == 0)
        try:
            response = self.wait_fn(self._result_for(handle), 15)
        except TimeoutError:
            with self.lock:
                if self.goal_state != self.TERMINAL:
                    self._set_state(self.UNKNOWN)
            return ack_ok
        self._remember_status(response)
        with self.lock:
            if self.goal_state != self.TERMINAL:
                self._set_state(self.TERMINAL)
        return ack_ok

    def _result_for(self, handle):
        # get_result_async sends a new ROS service request on every call.
        # Execution and cancellation must wait on the same controller result.
        with self.lock:
            if self._result_handle is not handle:
                self._result_future = handle.get_result_async()
                self._result_handle = handle
            return self._result_future

    def follow(self, send_goal, accept_timeout=5, result_timeout=90):
        with self.lock:
            if self.abandoned or (self.pending_future is not None and not _future_done(self.pending_future)):
                self._set_state(self.UNKNOWN)
                raise MotionResult('controller', 'previous goal is still pending')
            if self.cancel_flag.is_set():
                self.goal_dispatched = False
                self._set_state(self.TERMINAL)
                raise MotionResult('cancelled', 'cancelled before dispatch')
            self.goal_state = self.PENDING_GOAL
            # send_goal() is outside the lock and can be in flight before
            # it returns a future. Stop must not confirm "no goal" then.
            self.goal_dispatched = True
            self.last_terminal_status = None
            self.active = None
            self.pending_future = None
            self.settled.clear()
        try:
            future = send_goal()
        except Exception as exc:
            with self.lock:
                self._set_state(self.UNKNOWN)
            raise MotionResult('controller', f'goal send failed: {exc}') from exc
        with self.lock:
            self.pending_future = future
            if self.cancel_flag.is_set():
                self.goal_state = self.CANCEL_REQUESTED
        try:
            handle = self.wait_fn(future, accept_timeout)
        except TimeoutError:
            with self.lock:
                self.abandoned = True
                self._set_state(self.UNKNOWN)
            self._watch_late(future)
            raise MotionResult('timeout', 'goal handle timeout') from None
        except Exception as exc:
            with self.lock:
                self._set_state(self.UNKNOWN)
            raise MotionResult('controller', f'goal handle lost: {exc}') from exc
        with self.lock:
            self.active = handle if getattr(handle, 'accepted', False) else None
            late = self.cancel_flag.is_set() or self.goal_state == self.CANCEL_REQUESTED
            if late:
                self.goal_state = self.CANCEL_REQUESTED
            else:
                self.goal_state = self.ACTIVE_GOAL
        if not getattr(handle, 'accepted', False):
            with self.lock:
                self.active = None
                self.pending_future = None
                self.goal_dispatched = False
                self._set_state(self.TERMINAL)
            raise MotionResult('rejected', 'Execution rejected')
        if late:
            self._finish_cancel(handle)
            return
        try:
            response = self.wait_fn(self._result_for(handle), result_timeout)
        except TimeoutError:
            self.cancel()
            with self.lock:
                if self.goal_state not in (self.TERMINAL, self.UNKNOWN):
                    self._set_state(self.UNKNOWN)
            raise MotionResult('timeout', 'controller result timeout') from None
        finally:
            with self.lock:
                self.active = None
        self._raise_for_result(response)

    def _finish_cancel(self, handle):
        try:
            self.wait_fn(handle.cancel_goal_async(), 5)
        except TimeoutError:
            # An ack can be lost even when the controller terminates. Only
            # its numeric result can settle this dispatched goal.
            pass
        try:
            response = self.wait_fn(self._result_for(handle), 15)
        except TimeoutError:
            with self.lock:
                self.active = None
                if self.goal_state != self.TERMINAL:
                    self._set_state(self.UNKNOWN)
            raise MotionResult('timeout', 'cancel result timeout') from None
        with self.lock:
            self.active = None
            self.pending_future = None
        kind = self._remember_status(response)
        status = getattr(response, 'status', None)
        code = getattr(getattr(response, 'result', None), 'error_code', None)
        with self.lock:
            self._set_state(self.TERMINAL)
        if kind == 'succeeded':
            return
        raise MotionResult(kind, f'Controller status {status}, code {code}', status, code)

    def _raise_for_result(self, response):
        kind = self._remember_status(response)
        status = getattr(response, 'status', None)
        code = getattr(getattr(response, 'result', None), 'error_code', None)
        with self.lock:
            self.pending_future = None
            if not self.cancel_flag.is_set():
                self.goal_dispatched = False
            self._set_state(self.TERMINAL)
        if kind == 'succeeded':
            return
        raise MotionResult(kind, f'Controller status {status}, code {code}', status, code)

    def _remember_status(self, response):
        status = getattr(response, 'status', None)
        code = getattr(getattr(response, 'result', None), 'error_code', None)
        if isinstance(status, bool) or not isinstance(status, numbers.Integral):
            stored = None
        else:
            stored = int(status)
        with self.lock:
            self.last_terminal_status = stored
        return controller_outcome(status, code)

    def _watch_late(self, future):
        """If the goal is accepted after we stopped waiting, cancel that goal."""
        def terminal(result):
            with self.lock:
                try:
                    self._remember_status(result.result())
                except Exception:
                    self._set_state(self.UNKNOWN)
                    return
                if self.last_terminal_status not in (STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED):
                    self._set_state(self.UNKNOWN)
                    return
                self.abandoned = False
                self.active = None
                self.pending_future = None
                self._set_state(self.TERMINAL)

        def done(fut):
            try:
                handle = fut.result()
            except Exception:
                with self.lock:
                    self.abandoned = False
                    self._set_state(self.UNKNOWN)
                return
            with self.lock:
                if not getattr(handle, 'accepted', False):
                    self.abandoned = False
                    self.pending_future = None
                    self.goal_dispatched = False
                    self._set_state(self.TERMINAL)
                    return
                self.active = handle
                self.goal_state = self.CANCEL_REQUESTED
            try:
                handle.cancel_goal_async()
                self._result_for(handle).add_done_callback(terminal)
            except Exception:
                with self.lock:
                    self._set_state(self.UNKNOWN)
        try:
            future.add_done_callback(done)
        except Exception:
            with self.lock:
                self._set_state(self.UNKNOWN)

    def _set_state(self, state):
        self.goal_state = state
        if state in (self.TERMINAL, self.UNKNOWN, self.NO_GOAL):
            self.settled.set()


