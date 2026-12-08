"""Scene bookkeeping without Gazebo or MoveIt."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "amp_ros_bridge"))

from amp_ros_bridge.planning_scene import (
    INTEGRATED,
    Box,
    MotionBlocked,
    SceneError,
    SceneObject,
    PlanningSceneSynchronizer,
    apply_hypothesis,
    load_static_description,
)

ROOT = Path(__file__).resolve().parents[2]
SDF = ROOT / "src" / "rc10_simulation" / "worlds" / "workcell.sdf"


def perceived(name, center, size=0.04, source="perception"):
    half = size / 2
    return {
        "id": name,
        "source": source,
        "aabb": [[center[0] - half, center[1] - half, center[2] - half],
                 [center[0] + half, center[1] + half, center[2] + half]],
    }


class StaticAndDynamicTest(unittest.TestCase):
    def test_description_keeps_fixtures_and_skips_cubes(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 1.0)
        scene.install_description(load_static_description(SDF))
        snap = scene.snapshot()
        kinds = {obj.kind for obj in snap.static_geometry}
        names = {obj.collision_id for obj in snap.static_geometry}
        self.assertIn("table", kinds)
        self.assertIn("floor", kinds)
        self.assertIn("container", kinds)
        self.assertTrue(any(name.startswith("static:bin_") for name in names))
        self.assertFalse(any("cube" in name for name in names))
        self.assertEqual(snap.observed_dynamic_geometry, ())
        self.assertFalse(INTEGRATED)

    def test_perception_object_is_dynamic_and_keeps_its_collision_id(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 2.0)
        scene.ingest_perception({"revision": 1, "objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        first = scene.collision_id_for("cube")
        scene.ingest_perception({"objects": [perceived("cube", (0.62, -0.2, 0.32))]})
        self.assertEqual(scene.collision_id_for("cube"), first)
        dynamic = scene.snapshot().observed_dynamic_geometry
        self.assertEqual(len(dynamic), 1)
        self.assertEqual(dynamic[0].role, "dynamic")
        self.assertEqual(dynamic[0].source, "perception")
        self.assertAlmostEqual(dynamic[0].box.pose[0], 0.62)

    def test_ground_truth_is_rejected(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [
            perceived("hidden", (0.6, 0.0, 0.32), source="gazebo"),
            perceived("topic", (0.6, 0.1, 0.32), source="/truth/cube_red"),
        ]})
        self.assertEqual(scene.snapshot().observed_dynamic_geometry, ())
        self.assertEqual(len(scene.rejected), 2)

    def test_forget_keeps_the_collision_body(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        scene.forget_semantic("cube")
        dynamic = scene.snapshot().observed_dynamic_geometry
        self.assertEqual(len(dynamic), 1)
        self.assertTrue(dynamic[0].forgotten)
        self.assertEqual(dynamic[0].collision_id, "col:cube")

    def test_remove_for_a_failed_plan_is_refused(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        for reason in ("forget", "pass", "plan_failed", "disable_collision", ""):
            with self.assertRaises(SceneError):
                scene.remove_collision("col:cube", reason)
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)

    def test_snapshot_does_not_follow_later_edits(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 5.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        frozen = scene.snapshot()
        scene.update_dynamic("cube", Box((0.04, 0.04, 0.04), (0.9, 0.0, 0.32, 1, 0, 0, 0)))
        self.assertAlmostEqual(frozen.observed_dynamic_geometry[0].box.pose[0], 0.6)
        self.assertAlmostEqual(scene.snapshot().observed_dynamic_geometry[0].box.pose[0], 0.9)
        self.assertEqual(frozen.snapshot_time, 5.0)
        self.assertNotEqual(frozen.identity(), scene.snapshot().identity())

    def test_identity_includes_octomap_bytes(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        empty = scene.snapshot()
        scene.set_occupancy("world", 0.025, b"")
        blank = scene.snapshot()
        scene.set_occupancy("world", 0.025, b"cells")
        filled = scene.snapshot()
        self.assertFalse(blank.occupancy.working_backend())
        self.assertTrue(filled.occupancy.working_backend())
        self.assertNotEqual(blank.identity(), filled.identity())
        self.assertEqual(empty.observed_dynamic_geometry[0].collision_id,
                         filled.observed_dynamic_geometry[0].collision_id)
        self.assertEqual(len(filled.observed_dynamic_geometry), 1)

    def test_candidate_is_not_a_confirmed_hold(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        scene.add_candidate("cube", Box((0.04, 0.04, 0.04), (0, 0, 0, 1, 0, 0, 0), "tcp"))
        snap = scene.snapshot()
        self.assertEqual(len(snap.observed_dynamic_geometry), 1)
        self.assertFalse(snap.candidate_objects[0].confirmed)
        self.assertEqual(snap.attached_objects, ())

    def test_confirm_transfers_the_body(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        collision_id = scene.collision_id_for("cube")
        scene.confirm_attachment("cube", Box((0.04, 0.04, 0.04), (0, 0, 0, 1, 0, 0, 0), "tcp"))
        snap = scene.snapshot()
        self.assertEqual(snap.observed_dynamic_geometry, ())
        self.assertEqual(snap.attached_objects[0].collision_id, collision_id)
        self.assertTrue(snap.attached_objects[0].confirmed)

    def test_hypothesis_does_not_change_the_live_scene(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [perceived("cube", (0.6, -0.2, 0.32))]})
        scene.confirm_attachment("cube", Box((0.04, 0.04, 0.04), (0, 0, 0, 1, 0, 0, 0), "tcp"))
        before = scene.snapshot()
        mutations = scene.mutations
        copied = apply_hypothesis(before, held=False)
        ignored = apply_hypothesis(before, ignore=("cube",))
        self.assertEqual(copied.attached_objects, ())
        self.assertEqual(ignored.attached_objects, ())
        self.assertEqual(scene.snapshot().identity(), before.identity())
        self.assertEqual(scene.mutations, mutations)
        self.assertEqual(before.attached_objects[0].collision_id, "col:cube")


class LeaseTest(unittest.TestCase):
    def test_finger_permission_restores(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        lease = scene.grant_fingers("col:cube", "ep", "op", deadline=10.0)
        self.assertTrue(scene.allowed("col:cube", "left_finger_pad"))
        self.assertTrue(scene.allowed("col:cube", "right_finger_pad"))
        self.assertFalse(scene.allowed("col:cube", "left_finger"))
        self.assertFalse(scene.allowed("col:cube", "right_finger"))
        self.assertTrue(scene.restore_lease(lease.lease_id, "failed_grasp"))
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertFalse(scene.allowed("col:cube", "right_finger_pad"))
        self.assertTrue(scene.motion_allowed)
        self.assertEqual(lease.episode_id, "ep")
        self.assertEqual(lease.operation_id, "op")

    def test_partial_grant_is_rolled_back_or_motion_is_blocked(self):
        for rollback_ok in (True, False):
            writes = []
            def publisher(acm):
                writes.append(acm)
                return rollback_ok and len(writes) > 1
            scene = PlanningSceneSynchronizer(publisher=publisher)
            with self.assertRaisesRegex(ValueError, "publisher rejected"):
                scene.grant_fingers("col:cube", "ep", "close")
            self.assertEqual(len(writes), 2)
            self.assertIn(("col:cube", "left_finger_pad", False), writes[-1])
            self.assertEqual(scene.motion_allowed, rollback_ok)
            self.assertEqual(scene.leases()[0].status, "restored" if rollback_ok else "restore_failed")

    def test_rejected_restore_blocks_motion(self):
        calls = {"n": 0}

        def publish(_acm):
            calls["n"] += 1
            return calls["n"] == 1

        scene = PlanningSceneSynchronizer(clock=lambda: 0.0, publisher=publish)
        scene.grant_fingers("col:cube", "ep", "op")
        self.assertFalse(scene.restore_temporary("controller_error"))
        self.assertFalse(scene.motion_allowed)
        with self.assertRaises(MotionBlocked):
            scene.grant_fingers("col:other", "ep", "op2")

    def test_static_object_records_its_kind(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.add_static(SceneObject(
            "static:table", None, "static", "table",
            Box((0.64, 0.95, 0.30), (0.70, 0.0, 0.15, 1, 0, 0, 0)),
            "workcell_sdf_description",
        ))
        self.assertEqual(scene.snapshot().static_geometry[0].kind, "table")


if __name__ == "__main__":
    unittest.main()
