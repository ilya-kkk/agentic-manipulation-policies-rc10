"""Plan registry behaviour that does not need a robot."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "amp_ros_bridge"))

from amp_ros_bridge.plans import CANCELLED, CONSUMED, EXECUTING, PlanRecord, PlanRegistry, READY


def record(plan_id, episode="ep"):
    return PlanRecord(
        plan_id=plan_id, episode_id=episode, created_monotonic=0, expires_monotonic=0,
        request_fingerprint=(("a",),), requested_waypoints=[], interpolation="minjerk",
        speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
        initial_gripper_state=0, scene_revision=(), attached_objects=(), trajectory_payload=b"",
    )


class RegistryTest(unittest.TestCase):
    def clock(self):
        return self.now

    def setUp(self):
        self.now = 100.0
        self.registry = PlanRegistry(ttl=10, limit=2, clock=self.clock)

    def test_claim_keeps_creation_time(self):
        stored = self.registry.add(record("a"))
        created = stored.created_monotonic
        self.now += 3
        claimed = self.registry.claim("a", "ep")
        self.assertEqual(claimed.created_monotonic, created)
        self.assertEqual(claimed.expires_monotonic, created + 10)
        self.assertEqual(self.registry.status("a"), EXECUTING)
        self.now = claimed.expires_monotonic + 5
        self.assertEqual(self.registry.status("a"), EXECUTING)

    def test_selects_the_requested_plan(self):
        self.registry.add(record("a"))
        self.registry.add(record("b"))
        self.assertEqual(self.registry.claim("a", "ep").plan_id, "a")
        self.assertEqual(self.registry.status("b"), READY)

    def test_unknown_consumed_and_foreign(self):
        self.registry.add(record("a", episode="one"))
        with self.assertRaisesRegex(ValueError, "unknown plan"):
            self.registry.claim("missing", "one")
        with self.assertRaisesRegex(ValueError, "another episode"):
            self.registry.claim("a", "two")
        self.registry.claim("a", "one")
        self.registry.finish("a", CONSUMED)
        with self.assertRaisesRegex(ValueError, "already consumed"):
            self.registry.claim("a", "one")

    def test_expiry_uses_the_original_clock(self):
        stored = self.registry.add(record("a"))
        self.now = stored.expires_monotonic + 0.01
        with self.assertRaisesRegex(ValueError, "plan expired"):
            self.registry.claim("a", "ep")
        self.assertEqual(self.registry.status("a"), "EXPIRED")

    def test_invalidate_and_cancel(self):
        self.registry.add(record("a"))
        self.registry.invalidate_all()
        with self.assertRaisesRegex(ValueError, "INVALIDATED"):
            self.registry.claim("a", "ep")
        self.registry.finish("a", CANCELLED)
        self.assertEqual(self.registry.status("a"), "INVALIDATED")

    def test_full_registry_drops_a_finished_plan_only(self):
        self.registry.add(record("a"))
        self.registry.add(record("b"))
        self.registry.claim("a", "ep")
        self.registry.finish("a", CONSUMED)
        self.now += 1
        self.registry.add(record("c"))
        self.assertIsNone(self.registry.get("a"))
        self.assertEqual(self.registry.status("b"), READY)

    def test_tuple_waypoints_do_not_keep_the_caller_lists(self):
        pos = [0.2, 0.0, 0.4]
        quat = [1.0, 0.0, 0.0, 0.0]
        waypoint = (1.0, pos, quat, None)
        stored = PlanRegistry(ttl=10, clock=self.clock).add(PlanRecord(
            plan_id="nested", episode_id="ep", created_monotonic=0, expires_monotonic=0,
            request_fingerprint=(), requested_waypoints=(waypoint,), interpolation="minjerk",
            speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
            initial_gripper_state=0, scene_revision=(), attached_objects=(), trajectory_payload=b"",
        ))
        pos[0] = 9
        quat[1] = 9
        self.assertEqual(stored.requested_waypoints[0][1][0], 0.2)
        self.assertEqual(stored.requested_waypoints[0][2][1], 0.0)
        with self.assertRaises(TypeError):
            stored.requested_waypoints[0][1][0] = 1

    def test_phase_lists_are_not_shared(self):
        phase = ["hold", 1.5]
        stored = PlanRegistry(ttl=10, clock=self.clock).add(PlanRecord(
            plan_id="phase", episode_id="ep", created_monotonic=0, expires_monotonic=0,
            request_fingerprint=(), requested_waypoints=[], interpolation="minjerk",
            speed_scale=None, motion_mode="cartesian", initial_robot_state=(),
            initial_gripper_state=0, scene_revision=(), attached_objects=(),
            trajectory_payload=b"", execution_phases=[phase],
        ))
        phase[1] = 9
        self.assertEqual(stored.execution_phases[0], ("hold", 1.5))


if __name__ == "__main__":
    unittest.main()
