"""Collision queries on an independent snapshot. No Gazebo and no live ACM writes."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "amp_ros_bridge"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "rc10_examples"))

from amp_ros_bridge.collision import (
    LinkVolume,
    cartesian_poses,
    geometric_contacts,
    moveit_validity_view,
    plan_free_space,
)
from amp_ros_bridge.planning_scene import UNSET, Box, MotionBlocked, SceneError, PlanningSceneSynchronizer
from amp_ros_bridge.collision import CollisionChecker

QUAT = (1.0, 0.0, 0.0, 0.0)


def cube(name, center, half=0.02):
    return LinkVolume(name, center, np.eye(3), (half, half, half))


def pose(point):
    return (*point, *QUAT)


def checker_with_box(center, size, role="static"):
    scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
    if role == "static":
        from amp_ros_bridge.planning_scene import SceneObject
        scene.add_static(SceneObject(
            "static:block", None, "static", "stationary_obstacle",
            Box(size, (*center, *QUAT)), "known_static",
        ))
    return scene, CollisionChecker(scene)


class CollisionTest(unittest.TestCase):
    def test_known_obstacle_blocks_the_cartesian_path_and_stays(self):
        scene, checker = checker_with_box((0.0, 0.0, 0.2), (0.20, 0.08, 0.16))
        poses = cartesian_poses((0.0, -0.30, 0.2), (0.0, 0.30, 0.2), QUAT, 0.02)
        samples = [{"q": [0, 0, 0, 0, 0, 0], "tcp_pose": item, "links": [cube("tool", item[:3])]} for item in poses]
        result = checker.validate_execution(samples)
        self.assertFalse(result["collision_free"])
        self.assertIsNone(result["min_clearance_m"])
        self.assertTrue(samples[0] and checker.check(**samples[0])["collision_free"])
        self.assertTrue(checker.check(**samples[-1])["collision_free"])
        self.assertTrue(any(not checker.check(**sample)["collision_free"] for sample in samples[1:-1]))
        self.assertEqual(len(scene.snapshot().static_geometry), 1)
        self.assertTrue(all(contact["clearance_m"] is None
                            for row in result["samples"] for contact in row["contacts"]))

    def test_free_space_grid_goes_around_the_obstacle(self):
        scene, checker = checker_with_box((0.0, 0.0, 0.2), (0.20, 0.08, 0.16))
        bounds = ((-0.2, 0.2), (-0.4, 0.4), (0.0, 0.5))

        def free(point):
            row = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
            return row["collision_free"]

        straight = cartesian_poses((0.0, -0.30, 0.2), (0.0, 0.30, 0.2), QUAT, 0.05)
        self.assertTrue(any(not free(item[:3]) for item in straight))
        path = plan_free_space(free, (0.0, -0.30, 0.2), (0.0, 0.30, 0.2), bounds, step=0.05)
        self.assertIsNotNone(path)
        self.assertTrue(all(free(point) for point in path))
        self.assertLess(np.linalg.norm(np.asarray(path[0]) - np.asarray((0.0, -0.30, 0.2))), 1e-6)
        self.assertLess(np.linalg.norm(np.asarray(path[-1]) - np.asarray((0.0, 0.30, 0.2))), 1e-6)
        self.assertTrue(any(point[2] > 0.30 or abs(point[0]) > 0.05 for point in path))
        self.assertEqual(len(scene.snapshot().static_geometry), 1)
        self.assertNotEqual(path[0][1], 0.0)

    def test_perception_object_changes_the_answer(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        checker = CollisionChecker(scene)
        point = (0.60, -0.20, 0.32)
        before = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point, 0.02)])
        scene.ingest_perception({"objects": [{
            "id": "unknown",
            "source": "perception",
            "aabb": [[0.58, -0.22, 0.30], [0.62, -0.18, 0.34]],
        }]})
        after = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point, 0.02)])
        self.assertTrue(before["collision_free"])
        self.assertFalse(after["collision_free"])
        self.assertEqual(after["contacts"][0]["obstacle"], "col:unknown")
        self.assertIsNone(after["min_clearance_m"])

    def test_moving_the_obstacle_invalidates_the_saved_snapshot(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [{
            "id": "block",
            "source": "perception",
            "aabb": [[-0.05, -0.05, 0.1], [0.05, 0.05, 0.2]],
        }]})
        saved = scene.snapshot()
        point = (0.0, 0.0, 0.15)
        checker = CollisionChecker(scene)
        blocked = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
        scene.update_dynamic("block", Box((0.10, 0.10, 0.10), (0.40, 0.0, 0.15, *QUAT)))
        current = scene.snapshot()
        clear = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
        self.assertFalse(blocked["collision_free"])
        self.assertTrue(clear["collision_free"])
        self.assertNotEqual(saved.identity(), current.identity())
        self.assertAlmostEqual(saved.observed_dynamic_geometry[0].box.pose[0], 0.0)
        self.assertEqual(len(current.observed_dynamic_geometry), 1)

    def test_attached_object_is_in_the_check_and_held_false_is_only_a_copy(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        from amp_ros_bridge.planning_scene import SceneObject
        scene.add_static(SceneObject(
            "static:table", None, "static", "table",
            Box((1.0, 1.0, 0.30), (0.0, 0.0, 0.15, *QUAT)), "known_static",
        ))
        scene.ingest_perception({"objects": [{
            "id": "cube", "source": "perception",
            "aabb": [[0.5, -0.02, 0.30], [0.54, 0.02, 0.34]],
        }]})
        scene.confirm_attachment("cube", Box((0.08, 0.08, 0.16), (0.0, 0.0, -0.30, *QUAT), "tcp"))
        tcp = (0.0, 0.0, 0.50, *QUAT)
        tool = [cube("tool0", tcp[:3], 0.02)]
        checker = CollisionChecker(scene)
        mutations = scene.mutations
        acm = scene.acm_tuple()
        held = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=tcp, links=tool)
        empty = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=tcp, links=tool, held=False)
        self.assertFalse(held["collision_free"])
        self.assertTrue(any("col:cube" in (contact["link"], contact["obstacle"]) for contact in held["contacts"]))
        self.assertTrue(empty["collision_free"])
        self.assertEqual(scene.mutations, mutations)
        self.assertEqual(scene.acm_tuple(), acm)
        self.assertTrue(scene.snapshot().attached_objects[0].confirmed)

    def test_forget_does_not_remove_protection(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        point = (0.6, -0.2, 0.32)
        scene.ingest_perception({"objects": [{
            "id": "cube", "source": "perception",
            "aabb": [[0.58, -0.22, 0.30], [0.62, -0.18, 0.34]],
        }]})
        checker = CollisionChecker(scene)
        scene.forget_semantic("cube")
        row = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
        self.assertFalse(row["collision_free"])
        self.assertTrue(scene.snapshot().observed_dynamic_geometry[0].forgotten)

    def test_ignore_and_held_leave_the_live_acm_alone(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        point = (0.0, 0.0, 0.2)
        from amp_ros_bridge.planning_scene import SceneObject
        scene.add_static(SceneObject(
            "static:block", None, "static", "stationary_obstacle",
            Box((0.2, 0.2, 0.2), (*point, *QUAT)), "known_static",
        ))
        checker = CollisionChecker(scene)
        before_acm = scene.acm_tuple()
        before_mutations = scene.mutations
        blocked = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
        ignored = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)],
                                ignore=("static:block",))
        again = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=pose(point), links=[cube("tool", point)])
        self.assertFalse(blocked["collision_free"])
        self.assertTrue(ignored["collision_free"])
        self.assertFalse(again["collision_free"])
        self.assertEqual(scene.acm_tuple(), before_acm)
        self.assertEqual(scene.mutations, before_mutations)
        self.assertIsNone(ignored["min_clearance_m"])
        batch = checker.check_batch([[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
                                    tcp_pose=pose(point), links=[cube("tool", point)], ignore=("static:block",))
        self.assertEqual([row["collision_free"] for row in batch], [True, True])
        self.assertEqual(scene.acm_tuple(), before_acm)

    def test_execution_refuses_ignore_and_a_blocked_scene(self):
        scene, checker = checker_with_box((0.0, 0.0, 0.2), (0.2, 0.2, 0.2))
        sample = {"q": [0, 0, 0, 0, 0, 0], "tcp_pose": pose((0.0, 0.0, 0.2)),
                  "links": [cube("tool", (0.0, 0.0, 0.2))], "ignore": ("static:block",)}
        with self.assertRaises(SceneError):
            checker.validate_execution([sample])
        scene.motion_allowed = False
        scene.motion_block_reason = "ACM restore failed"
        with self.assertRaises(MotionBlocked):
            checker.validate_execution([{"q": [0, 0, 0, 0, 0, 0], "tcp_pose": pose((0.4, 0.0, 0.2)),
                                         "links": [cube("tool", (0.4, 0.0, 0.2))]}])

    def test_self_collision_respects_adjacent_pairs(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        checker = CollisionChecker(scene)
        overlap = [cube("link_2", (0, 0, 0), 0.05), cube("link_5", (0.01, 0, 0), 0.05)]
        adjacent = [cube("link_1", (0, 0, 0), 0.05), cube("link_2", (0.01, 0, 0), 0.05)]
        blocked = checker.check(q=[0, 0, 0, 0, 0, 0], links=overlap)
        allowed = checker.check(q=[0, 0, 0, 0, 0, 0], links=adjacent)
        self.assertFalse(blocked["collision_free"])
        self.assertTrue(allowed["collision_free"])

    def test_limits_and_unreachable_tcp_do_not_invent_clearance(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        checker = CollisionChecker(scene)
        limited = checker.check(q=[4, 0, 0, 0, 0, 0], links=[cube("tool", (0, 0, 0))])
        self.assertFalse(limited["in_limits"])
        self.assertFalse(limited["collision_free"])
        self.assertIsNone(limited["min_clearance_m"])
        missing = checker.check(tcp=(0.2, 0.0, 0.4, *QUAT), ik=lambda _tcp: None)
        self.assertFalse(missing["reachable"])
        self.assertIsNone(missing["min_clearance_m"])
        self.assertEqual(missing["contacts"], [])

    def test_moveit_contact_depth_is_not_reported_as_clearance(self):
        class Contact:
            contact_body_1 = "link_3"
            contact_body_2 = "<octomap>"
            depth = 0.004

        class Result:
            valid = False
            contacts = [Contact()]

        view = moveit_validity_view(Result())
        self.assertIsNone(view["min_clearance_m"])
        self.assertIsNone(view["contacts"][0]["clearance_m"])
        self.assertEqual(view["contacts"][0]["moveit_depth_m"], 0.004)
        self.assertFalse(view["valid"])

    def test_held_id_parents_the_copy_only(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        scene.ingest_perception({"objects": [{
            "id": "cube", "source": "perception",
            "aabb": [[-0.02, -0.02, 0.28], [0.02, 0.02, 0.32]],
        }]})
        from amp_ros_bridge.planning_scene import SceneObject
        scene.add_static(SceneObject(
            "static:table", None, "static", "table",
            Box((1.0, 1.0, 0.30), (0.0, 0.0, 0.15, *QUAT)), "known_static",
        ))
        checker = CollisionChecker(scene)
        tcp = (0.0, 0.0, 0.50, *QUAT)
        tool = [cube("tool0", (0.0, 0.0, 0.50), 0.02)]
        plain = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=tcp, links=tool)
        hypothetical = checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=tcp, links=tool, held="cube")
        self.assertTrue(plain["collision_free"])
        self.assertFalse(hypothetical["collision_free"])
        self.assertEqual(scene.snapshot().attached_objects, ())
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)
        with self.assertRaises(SceneError):
            checker.check(q=[0, 0, 0, 0, 0, 0], tcp_pose=tcp, links=tool, held="missing")


class GeometryTest(unittest.TestCase):
    def test_separated_boxes_are_not_contacts(self):
        scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
        from amp_ros_bridge.planning_scene import SceneObject
        scene.add_static(SceneObject(
            "static:far", None, "static", "stationary_obstacle",
            Box((0.04, 0.04, 0.04), (1.0, 0.0, 0.0, *QUAT)), "known_static",
        ))
        contacts = geometric_contacts([cube("tool", (0, 0, 0))], scene.snapshot(), None)
        self.assertEqual(contacts, [])


if __name__ == "__main__":
    unittest.main()
