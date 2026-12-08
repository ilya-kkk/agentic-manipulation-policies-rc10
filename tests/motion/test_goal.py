"""Goal-handle races against a fake action server. No Gazebo and no sleep for the race."""
import json
import threading
import unittest
from types import SimpleNamespace

try:
    import support
except ImportError:
    from tests.motion import support
from rc10_examples.goals import (
    STATUS_ABORTED, STATUS_CANCELED, STATUS_SUCCEEDED, GoalTracker, MotionResult,
    controller_outcome, ensure_controller, trajectory_goal_record,
)


class FakeFuture:
    def __init__(self):
        self._done = threading.Event()
        self._result = None
        self._callbacks = []
        self._lock = threading.Lock()
        self._exc = None

    def done(self):
        return self._done.is_set()

    def add_done_callback(self, fn):
        with self._lock:
            self._callbacks.append(fn)
            ready = self._done.is_set()
        if ready:
            fn(self)

    def result(self):
        if self._exc is not None:
            raise self._exc
        return self._result

    def set_result(self, value):
        self._result = value
        self._done.set()
        with self._lock:
            callbacks = list(self._callbacks)
        for fn in callbacks:
            fn(self)

    def set_exception(self, exc):
        self._exc = exc
        self._done.set()
        with self._lock:
            callbacks = list(self._callbacks)
        for fn in callbacks:
            fn(self)


class FakeHandle:
    def __init__(self, accepted=True, status=STATUS_SUCCEEDED, code=0):
        self.accepted = accepted
        self.cancel_calls = 0
        self.result_requests = 0
        self.cancel_started = threading.Event()
        self.ack = FakeFuture()
        self.ack.set_result(SimpleNamespace(goals_canceling=[1], return_code=0))
        self.result_future = FakeFuture()
        self._status = status
        self._code = code

    def cancel_goal_async(self):
        self.cancel_calls += 1
        self.cancel_started.set()
        return self.ack

    def get_result_async(self):
        self.result_requests += 1
        return self.result_future

    def succeed(self):
        self.result_future.set_result(SimpleNamespace(
            status=self._status,
            result=SimpleNamespace(error_code=self._code),
            message="Controller status 5 is text and must be ignored",
        ))


def wait_for(future, timeout):
    if not future._done.wait(timeout):
        raise TimeoutError("ROS response timeout")
    return future.result()


class OutcomeTest(unittest.TestCase):
    def test_status_text_is_not_a_result_code(self):
        self.assertEqual(controller_outcome(STATUS_SUCCEEDED, 0), "succeeded")
        self.assertEqual(controller_outcome(STATUS_CANCELED, 0), "cancelled")
        self.assertEqual(controller_outcome(STATUS_ABORTED, 1), "aborted")
        self.assertEqual(controller_outcome("Controller status 5, code 0", 0), "controller")
        self.assertEqual(controller_outcome(True, 0), "controller")
        try:
            from action_msgs.msg import GoalStatus
        except Exception as exc:
            self.skipTest(f"action_msgs unavailable: {exc}")
        self.assertEqual(int(GoalStatus.STATUS_SUCCEEDED), STATUS_SUCCEEDED)
        self.assertEqual(int(GoalStatus.STATUS_CANCELED), STATUS_CANCELED)
        self.assertEqual(int(GoalStatus.STATUS_ABORTED), STATUS_ABORTED)


class GoalRaceTest(unittest.TestCase):
    def tracker(self):
        return GoalTracker(wait_fn=wait_for)

    def test_cancel_before_send_does_not_dispatch(self):
        tracker = self.tracker()
        tracker.cancel_flag.set()
        sent = []
        with self.assertRaises(MotionResult) as caught:
            tracker.follow(lambda: sent.append("sent"))
        self.assertEqual(caught.exception.kind, "cancelled")
        self.assertEqual(sent, [])
        self.assertEqual(tracker.goal_state, "TERMINAL")
        self.assertFalse(tracker.goal_dispatched)

    def test_cancel_during_send_cancels_the_accepted_goal(self):
        tracker = self.tracker()
        entered = threading.Event()
        release = threading.Event()
        future = FakeFuture()
        handle = FakeHandle(status=STATUS_CANCELED, code=0)
        handle.succeed()

        def send():
            entered.set()
            self.assertTrue(release.wait(2))
            return future

        box = {}

        def run():
            try:
                tracker.follow(send)
            except MotionResult as exc:
                box["exc"] = exc

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(entered.wait(2))
        self.assertFalse(tracker.cancel())
        self.assertTrue(tracker.goal_dispatched)
        self.assertIsNone(tracker.last_terminal_status)
        release.set()
        future.set_result(handle)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(box["exc"].kind, "cancelled")
        self.assertEqual(box["exc"].status, STATUS_CANCELED)
        self.assertGreaterEqual(handle.cancel_calls, 1)
        self.assertEqual(tracker.last_terminal_status, STATUS_CANCELED)
        self.assertEqual(tracker.goal_state, "TERMINAL")

    def test_stop_before_the_goal_handle_cancels_when_it_arrives(self):
        tracker = self.tracker()
        future = FakeFuture()
        handle = FakeHandle(status=STATUS_CANCELED, code=0)
        waiting = threading.Event()

        def wait_fn(item, timeout):
            if item is future and not future.done():
                waiting.set()
            if not item._done.wait(timeout):
                raise TimeoutError("ROS response timeout")
            return item.result()

        tracker.wait_fn = wait_fn
        handle.succeed()
        box = {}

        def run():
            try:
                tracker.follow(lambda: future)
            except MotionResult as exc:
                box["exc"] = exc

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(waiting.wait(2))
        self.assertEqual(tracker.goal_state, "PENDING_GOAL")
        self.assertIs(tracker.pending_future, future)
        self.assertFalse(tracker.cancel())
        future.set_result(handle)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(box["exc"].kind, "cancelled")
        self.assertEqual(box["exc"].status, STATUS_CANCELED)
        self.assertGreaterEqual(handle.cancel_calls, 1)
        self.assertTrue(tracker.goal_dispatched)
        self._write("stop-before-handle.json", {
            "goal_state": tracker.goal_state,
            "terminal_status": tracker.last_terminal_status,
            "cancel_calls": handle.cancel_calls,
            "kind": box["exc"].kind,
            "physical_robot": False,
        })

    def test_handle_timeout_keeps_the_future_and_cancels_a_late_accept(self):
        tracker = self.tracker()
        future = FakeFuture()
        handle = FakeHandle(status=STATUS_CANCELED, code=0)

        def wait_fn(item, timeout):
            raise TimeoutError("ROS response timeout")

        tracker.wait_fn = wait_fn
        with self.assertRaises(MotionResult) as caught:
            tracker.follow(lambda: future)
        self.assertEqual(caught.exception.kind, "timeout")
        self.assertIs(tracker.pending_future, future)
        self.assertEqual(tracker.goal_state, "UNKNOWN")
        self.assertTrue(tracker.abandoned)
        future.set_result(handle)
        self.assertGreaterEqual(handle.cancel_calls, 1)
        self.assertTrue(tracker.abandoned)
        self.assertIsNone(tracker.last_terminal_status)
        handle.succeed()
        self.assertFalse(tracker.abandoned)
        self.assertEqual(tracker.goal_state, tracker.TERMINAL)
        self.assertEqual(tracker.last_terminal_status, STATUS_CANCELED)
        self._write("late-handle.json", {
            "pending_future_retained": True,
            "late_cancel_calls": handle.cancel_calls,
            "goal_state_after_timeout": "UNKNOWN",
            "physical_robot": False,
        })

    def test_active_cancel_uses_the_numeric_result(self):
        self._cancel_active("gripper", ("pgc_finger",))
        self._cancel_active("home", tuple(f"joint_{i}" for i in range(1, 7)))

    def _cancel_active(self, label, names):
        tracker = self.tracker()
        future = FakeFuture()
        handle = FakeHandle(status=STATUS_CANCELED, code=0)
        future.set_result(handle)
        waiting = threading.Event()

        def wait_fn(item, timeout):
            if item is handle.result_future and not item.done():
                waiting.set()
            if not item._done.wait(timeout):
                raise TimeoutError("ROS response timeout")
            return item.result()

        tracker.wait_fn = wait_fn
        box = {}

        def run():
            try:
                tracker.follow(lambda: future)
            except MotionResult as exc:
                box["exc"] = exc

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(waiting.wait(2), label)
        self.assertEqual(tracker.goal_state, "ACTIVE_GOAL")

        def finish_result():
            self.assertTrue(handle.cancel_started.wait(2))
            handle.succeed()

        helper = threading.Thread(target=finish_result)
        helper.start()
        ack = tracker.cancel()
        helper.join(2)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(ack)
        self.assertEqual(handle.result_requests, 1)
        self.assertEqual(box["exc"].kind, "cancelled")
        self.assertEqual(box["exc"].status, STATUS_CANCELED)
        self.assertNotIn("status 5", box["exc"].kind)
        self.assertEqual(tracker.last_terminal_status, STATUS_CANCELED)
        self._write(f"stop-during-{label}.json", {
            "names": list(names),
            "ack": ack,
            "ack_is_not_stop_confirmation": True,
            "terminal_status": tracker.last_terminal_status,
            "kind": box["exc"].kind,
            "physical_robot": False,
        })

    def test_expired_cancel_ack_cannot_erase_a_terminal_controller_result(self):
        tracker = self.tracker()
        handle = FakeHandle(status=STATUS_CANCELED)
        accepted = FakeFuture()
        accepted.set_result(handle)
        waiting = threading.Event()
        finished = threading.Event()

        def wait_fn(future, timeout):
            if future is handle.result_future:
                waiting.set()
            if future is handle.ack:
                handle.succeed()
                self.assertTrue(finished.wait(2))
                raise TimeoutError("cancel ack did not arrive")
            return wait_for(future, timeout)

        tracker.wait_fn = wait_fn
        def worker():
            try:
                tracker.follow(lambda: accepted)
            except MotionResult:
                pass
            finally:
                finished.set()

        thread = threading.Thread(target=worker)
        thread.start()
        self.assertTrue(waiting.wait(2))
        self.assertFalse(tracker.cancel())
        thread.join(2)
        self.assertEqual(tracker.last_terminal_status, STATUS_CANCELED)
        self.assertEqual(tracker.goal_state, tracker.TERMINAL)
        self.assertTrue(tracker.goal_dispatched)

    def test_connection_loss_is_unknown_and_keeps_the_future(self):
        tracker = self.tracker()
        future = FakeFuture()
        future.set_exception(ConnectionError("action server gone"))
        with self.assertRaises(MotionResult) as caught:
            tracker.follow(lambda: future)
        self.assertEqual(caught.exception.kind, "controller")
        self.assertEqual(tracker.goal_state, "UNKNOWN")
        self.assertIs(tracker.pending_future, future)

    def test_controller_unavailable_does_not_send(self):
        sent = []

        class Down:
            def wait_for_server(self, timeout_sec=5):
                return False

            def send_goal_async(self, goal):
                sent.append(goal)

        with self.assertRaisesRegex(TimeoutError, "Trajectory controller unavailable"):
            ensure_controller(Down())
        self.assertEqual(sent, [])

    def test_success_is_status_4_even_if_the_message_mentions_status_5(self):
        tracker = self.tracker()
        future = FakeFuture()
        handle = FakeHandle(status=STATUS_SUCCEEDED, code=0)
        future.set_result(handle)
        handle.succeed()
        tracker.follow(lambda: future)
        self.assertEqual(tracker.goal_state, "TERMINAL")
        self.assertEqual(tracker.last_terminal_status, STATUS_SUCCEEDED)
        self.assertFalse(tracker.goal_dispatched)

    def test_rejected_goal_is_terminal(self):
        tracker = self.tracker()
        future = FakeFuture()
        future.set_result(FakeHandle(accepted=False))
        with self.assertRaises(MotionResult) as caught:
            tracker.follow(lambda: future)
        self.assertEqual(caught.exception.kind, "rejected")
        self.assertEqual(tracker.goal_state, "TERMINAL")

    def test_recorded_goal_keeps_only_filled_derivatives(self):
        point = SimpleNamespace(
            positions=[0.1, 0.2], velocities=[], accelerations=[],
            time_from_start=SimpleNamespace(sec=1, nanosec=500000000),
        )
        path = SimpleNamespace(joint_names=["joint_1", "joint_2"], points=[point])
        row = trajectory_goal_record(path)
        self.assertEqual(row["positions"], [[0.1, 0.2]])
        self.assertEqual(row["times"], [1.5])
        self.assertFalse(row["velocities_filled"])
        self.assertFalse(row["accelerations_filled"])
        point.velocities = [0.0, 0.2]
        point.accelerations = [0.0, 0.4]
        filled = trajectory_goal_record(path)
        self.assertTrue(filled["velocities_filled"])
        self.assertEqual(filled["velocities"], [[0.0, 0.2]])

    def _write(self, name, payload):
        support.CANCELLATION.mkdir(parents=True, exist_ok=True)
        (support.CANCELLATION / name).write_text(json.dumps(payload, indent=2) + "\n")
        support.record(name, payload)


if __name__ == "__main__":
    unittest.main()
