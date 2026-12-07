"""Episode lifecycle without a robot."""
import json
import threading
import unittest

try:
    import support
except ImportError:
    from tests.motion import support
from amp_ros_bridge.episode import (
    STOP_UNCONFIRMED, EpisodeManager, LifecycleError, OperationContext,
)
from amp_ros_bridge.motion import (
    activity_after_stop, episode_token_route_allowed, plan_if_current, run_phases,
)
from amp_ros_bridge.plans import CONSUMED, PlanRecord, PlanRegistry


ARM = tuple(f"joint_{i}" for i in range(1, 7))


class DeadlineTest(unittest.TestCase):
    def test_operation_carries_the_episode_deadline_and_cancel_event(self):
        now = {"t": 10.0}
        episodes = EpisodeManager(clock=lambda: now["t"])
        episodes.open("token-a", timeout_s=5)
        operation = episodes.operation("preview")
        self.assertIsInstance(operation, OperationContext)
        self.assertIs(operation.cancellation_event, episodes._cancel)
        self.assertEqual(operation.deadline, 15.0)
        self.assertEqual(operation.episode_id, "token-a")
        self.assertEqual(operation.kind, "preview")
        self.assertTrue(episodes.control_allowed())
        now["t"] = 15.01
        self.assertFalse(episodes.current(operation))
        self.assertFalse(episodes.control_allowed())
        with self.assertRaisesRegex(LifecycleError, "deadline"):
            episodes.operation("execute")

    def test_open_rejects_a_non_positive_timeout(self):
        episodes = EpisodeManager()
        with self.assertRaises(LifecycleError):
            episodes.open("token-a", timeout_s=0)


class StopSplitTest(unittest.TestCase):
    def test_agent_stop_then_continue_rejects_the_old_operation(self):
        episodes = EpisodeManager()
        episodes.open("token-a")
        operation = episodes.operation("execute")
        self.assertEqual(episodes.agent_stop(), "RUNNING")
        self.assertTrue(operation.cancellation_event.is_set())
        self.assertFalse(episodes.accept_result(operation))
        self.assertFalse(episodes.control_allowed())
        episodes.resume_after_agent_stop()
        self.assertFalse(operation.cancellation_event.is_set())
        self.assertFalse(episodes.accept_result(operation))
        nxt = episodes.operation("execute")
        self.assertEqual(nxt.episode_id, "token-a")
        self.assertNotEqual(nxt.generation, operation.generation)
        self.assertTrue(episodes.current(nxt))
        self.assertTrue(episodes.owns_plan("token-a"))
        self.assertFalse(episodes.owns_plan("token-b"))

    def test_dashboard_cancel_blocks_control_and_a_new_episode(self):
        episodes = EpisodeManager()
        episodes.open("token-a")
        operation = episodes.operation("execute")
        self.assertEqual(episodes.begin_dashboard_cancel(), "CANCELLING")
        self.assertFalse(episodes.control_allowed())
        with self.assertRaises(LifecycleError):
            episodes.operation("execute")
        with self.assertRaises(LifecycleError):
            episodes.open("token-b")
        sent = run_phases([("arm", 1), ("gripper", 1)], operation=operation, episodes=episodes,
                          dispatch=lambda phase: phase)
        self.assertEqual(sent, [])
        self.assertEqual(episodes.resolve_cancel(False), STOP_UNCONFIRMED)
        with self.assertRaises(LifecycleError):
            episodes.open("token-b")
        self.assertEqual(activity_after_stop(False), "stopping")

    def test_confirmed_dashboard_cancel_allows_the_next_episode(self):
        episodes = EpisodeManager()
        episodes.open("token-a")
        episodes.begin_dashboard_cancel()
        self.assertEqual(episodes.resolve_cancel(True), "CANCELLED")
        self.assertEqual(activity_after_stop(True), "idle")
        episodes.open("token-b")
        self.assertEqual(episodes.snapshot()["episode_id"], "token-b")
        self.assertTrue(episodes.control_allowed())

    def test_finish_and_fail_forbid_further_control(self):
        episodes = EpisodeManager()
        episodes.open("token-a")
        operation = episodes.operation("execute")
        self.assertTrue(episodes.finalize(operation, "done"))
        self.assertFalse(episodes.accept_result(operation))
        self.assertEqual(episodes.operation("execute").episode_id, "token-a")
        self.assertEqual(episodes.finish(), "FINISHED")
        self.assertEqual(episodes.finish(), "FINISHED")
        self.assertFalse(episodes.control_allowed())
        with self.assertRaises(LifecycleError):
            episodes.operation("execute")
        episodes.open("token-b")
        episodes.fail("controller")
        self.assertEqual(episodes.snapshot()["status"], "FAILED")
        self.assertFalse(episodes.control_allowed())

    def test_late_result_from_the_previous_episode_is_ignored(self):
        episodes = EpisodeManager()
        episodes.open("one")
        old = episodes.operation("execute")
        episodes.finish()
        episodes.open("two")
        self.assertFalse(episodes.accept_result(old))
        self.assertFalse(episodes.current(old))
        self.assertNotEqual(old.episode_id, episodes.snapshot()["episode_id"])
        self.assertFalse(episodes.finalize(old, "late"))
        self.assertFalse(episodes.accept_result(old))


class PhaseCancelTest(unittest.TestCase):
    def test_stop_between_phases_does_not_start_the_next(self):
        for stop in ("agent", "dashboard", "finish"):
            with self.subTest(stop=stop):
                episodes = EpisodeManager()
                episodes.open("token-a")
                operation = episodes.operation("execute")
                entered = threading.Event()
                stopped = threading.Event()
                sent = []

                def dispatch(phase):
                    sent.append(phase[0])
                    if phase[0] == "arm" and len(sent) == 1:
                        entered.set()
                        self.assertTrue(stopped.wait(2))
                    return phase[0]

                def runner():
                    run_phases(
                        [("arm", 1), ("gripper", 1), ("arm", 2)],
                        operation=operation, episodes=episodes, dispatch=dispatch)

                thread = threading.Thread(target=runner)
                thread.start()
                self.assertTrue(entered.wait(2))
                if stop == "agent":
                    episodes.agent_stop()
                elif stop == "dashboard":
                    episodes.begin_dashboard_cancel()
                else:
                    episodes.finish()
                stopped.set()
                thread.join(2)
                self.assertFalse(thread.is_alive())
                self.assertEqual(sent, ["arm"])

    def test_stop_during_planning_does_not_store_the_plan(self):
        episodes = EpisodeManager()
        registry = PlanRegistry(clock=lambda: 1.0)
        episodes.open("token-a")
        operation = episodes.operation("preview")
        entered = threading.Event()
        release = threading.Event()
        box = {}

        def build():
            entered.set()
            self.assertTrue(release.wait(2))
            return PlanRecord(
                plan_id="p", episode_id="token-a", created_monotonic=0, expires_monotonic=0,
                request_fingerprint=(), requested_waypoints=[], interpolation="minjerk",
                speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
                initial_gripper_state=0, scene_revision=(), attached_objects=(),
                trajectory_payload=b"",
            )

        def runner():
            try:
                plan = plan_if_current(episodes, operation, build)
                box["stored"] = registry.add(plan)
            except LifecycleError as exc:
                box["error"] = exc

        thread = threading.Thread(target=runner)
        thread.start()
        self.assertTrue(entered.wait(2))
        episodes.agent_stop()
        release.set()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertIn("error", box)
        self.assertIsNone(registry.get("p"))
        self.assertNotIn("stored", box)

    def test_concurrent_execute_stop_and_finish_end_consistent(self):
        episodes = EpisodeManager()
        episodes.open("token-a")
        operation = episodes.operation("execute")
        barrier = threading.Barrier(3)
        errors = []

        def execute():
            barrier.wait(2)
            try:
                if episodes.current(operation):
                    episodes.operation("execute")
            except LifecycleError:
                return
            except Exception as exc:
                errors.append(exc)

        def stopper():
            barrier.wait(2)
            try:
                episodes.agent_stop()
            except Exception as exc:
                errors.append(exc)

        def finisher():
            barrier.wait(2)
            try:
                episodes.finish()
            except LifecycleError:
                return
            except Exception as exc:
                errors.append(exc)

        threads = [threading.Thread(target=fn) for fn in (execute, stopper, finisher)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(2)
            self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(episodes.snapshot()["status"], "FINISHED")
        self.assertFalse(episodes.current(operation))
        self.assertFalse(episodes.control_allowed())


class RouteContractTest(unittest.TestCase):
    def test_episode_token_does_not_open_dashboard_cancel(self):
        self.assertTrue(episode_token_route_allowed(["api", "stop"]))
        self.assertTrue(episode_token_route_allowed(["_episode", "finish"]))
        self.assertTrue(episode_token_route_allowed(["api", "plan", "execute"]))
        self.assertFalse(episode_token_route_allowed(["_episode", "cancel"]))
        self.assertFalse(episode_token_route_allowed(["api", "dashboard", "telemetry"]))
        support.record("episode-token-routes", {
            "agent_stop": "POST /api/stop with the episode token; leaves the episode RUNNING when the stop is confirmed",
            "dashboard_cancel": "POST /_episode/cancel with the control credential only; closes the episode",
        })


class RegistryEpisodeTest(unittest.TestCase):
    def test_consumed_plan_is_not_executed_again(self):
        registry = PlanRegistry(clock=lambda: 5.0)
        registry.add(PlanRecord(
            plan_id="p", episode_id="one", created_monotonic=0, expires_monotonic=0,
            request_fingerprint=(), requested_waypoints=[], interpolation="minjerk",
            speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
            initial_gripper_state=0, scene_revision=(), attached_objects=(),
            trajectory_payload=b"plan",
        ))
        self.assertEqual(registry.claim("p", "one").trajectory_payload, b"plan")
        registry.finish("p", CONSUMED)
        with self.assertRaisesRegex(ValueError, "already consumed"):
            registry.claim("p", "one")


if __name__ == "__main__":
    unittest.main()
