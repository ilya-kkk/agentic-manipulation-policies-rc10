"""Gripper state from measurements. No Gazebo poses and no planted hold flag."""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "amp_ros_bridge"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "rc10_examples"))

from amp_ros_bridge.gripper import (
    CLOSED_EMPTY,
    CONTACT,
    ERROR,
    GRASP_CANDIDATE,
    GRASP_LOST,
    HOLDING_CONFIRMED,
    JAMMED,
    OPEN,
    OPENING,
    RELEASED,
    GripperManager,
    GripperSample,
)
from amp_ros_bridge.planning_scene import MotionBlocked, OperationCancelled, PlanningSceneSynchronizer

DOWN = (0.0, 1.0, 0.0, 0.0)
SUPPORT_Z = 0.30
CUBE = (0.59, -0.23, 0.32)
SIZE = (0.04, 0.04, 0.04)


class Context:
    def __init__(self, deadline=None):
        self.episode_id = "episode"
        self.operation_id = "operation"
        self.generation = 1
        self.kind = "gripper"
        self.started_monotonic = 0.0
        self.cancellation_event = threading.Event()
        self.deadline = deadline


def scene_with_cube(center=CUBE):
    scene = PlanningSceneSynchronizer(clock=lambda: 0.0)
    half = 0.02
    scene.ingest_perception({"revision": 1, "objects": [{
        "id": "cube",
        "source": "perception",
        "aabb": [[center[i] - half for i in range(3)], [center[i] + half for i in range(3)]],
    }]})
    return scene


def tcp_at(point):
    return (*point, *DOWN)


def sample(point, fingers, obj=CUBE, contacts=(), when=0.0, controller="idle"):
    objects = () if obj is None else ({"id": "cube", "centroid": obj, "size": SIZE},)
    return GripperSample(when, fingers, tcp_at(point), contacts, objects, controller)


def close_on(manager, context, point, fingers, obj=CUBE, contacts=()):
    manager.begin_close(context, "cube")
    view = None
    for index in range(5):
        view = manager.ingest(context, sample(point, fingers, obj, contacts, when=index))
    return view


class GripperTest(unittest.TestCase):
    def test_measured_open_is_recognized_without_a_motion_command(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        observed = sample(CUBE, (0.0249, 0.0248), obj=None, when=1)
        self.assertTrue(manager.recognize_open(context, observed))
        self.assertEqual(manager.state, OPEN)
        self.assertEqual(manager.commanded, 0.0)
        self.assertAlmostEqual(manager.joint_sum, 0.0497)

    def test_one_jaw_short_of_open_cannot_skip_dispatch(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        observed = sample(CUBE, (.025, .018), obj=None, when=1)
        self.assertFalse(manager.recognize_open(Context(), observed))
        self.assertIsNone(manager.commanded)

    def test_small_total_gap_does_not_prove_both_jaws_closed(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        manager.begin_close(context, None)
        for i in range(5):
            view = manager.ingest(context, sample(CUBE, (0., .006), obj=None, when=i))
        self.assertEqual(view["state"], JAMMED)
        self.assertIsNone(view["confirmed"])

    def test_open_recognition_does_not_bypass_release_tracking(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        close_on(manager, context, CUBE, (0.019, 0.019))
        self.assertIsNotNone(manager.candidate)
        observed = sample(CUBE, (0.025, 0.025), obj=None, when=10)
        self.assertFalse(manager.recognize_open(context, observed))
        self.assertEqual(manager.state, GRASP_CANDIDATE)
        self.assertEqual(manager.commanded, 1.0)

    def test_partially_open_measurement_still_requires_dispatch(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        observed = sample(CUBE, (0.015, 0.015), obj=None, when=1)
        self.assertFalse(manager.recognize_open(Context(), observed))
        self.assertIsNone(manager.commanded)

    def test_command_and_measurement_stay_separate_on_an_empty_close(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        view = close_on(manager, Context(), CUBE, (0.0, 0.0))
        self.assertEqual(view["commanded"], 1.0)
        self.assertEqual(view["measured_fingers"], (0.0, 0.0))
        self.assertAlmostEqual(view["measured_joint_sum_m"], 0.0)
        self.assertGreater(view["normalized_reading"], 0.95)
        self.assertEqual(view["state"], CLOSED_EMPTY)
        self.assertIsNone(view["confirmed"])
        self.assertIsNone(view["candidate"])
        self.assertNotEqual(view["state"], HOLDING_CONFIRMED)
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)

    def test_empty_close_without_a_semantic_target_requires_five_distinct_measurements(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        manager.begin_close(context, None)
        first = sample(CUBE, (0.0, 0.0), obj=None)
        for _ in range(5):
            self.assertEqual(manager.ingest(context, first)["state"], "CLOSING")
        for timestamp in range(1, 5):
            view = manager.ingest(context, sample(CUBE, (0.0, 0.0), obj=None, when=timestamp))
        self.assertEqual(view["state"], CLOSED_EMPTY)
        self.assertIsNone(view["candidate"])
        self.assertIsNone(view["confirmed"])

    def test_closing_past_the_object_does_not_confirm(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        missed = (CUBE[0], CUBE[1] + 0.08, CUBE[2])
        view = close_on(manager, Context(), missed, (0.0, 0.0), obj=CUBE)
        self.assertEqual(view["state"], CLOSED_EMPTY)
        self.assertIsNone(view["confirmed"])
        self.assertAlmostEqual(scene.snapshot().observed_dynamic_geometry[0].box.pose[0], CUBE[0])

    def test_a_correct_close_is_only_a_candidate(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        view = close_on(manager, Context(), CUBE, (0.019, 0.019), contacts=(("left_finger", "cube"),))
        self.assertEqual(view["state"], GRASP_CANDIDATE)
        self.assertIsNone(view["confirmed"])
        self.assertFalse(view["candidate"]["confirmed"])
        self.assertEqual(view["commanded"], 1.0)
        self.assertLess(view["normalized_reading"], 0.89)
        snap = scene.snapshot()
        self.assertFalse(snap.candidate_objects[0].confirmed)
        self.assertEqual(len(snap.observed_dynamic_geometry), 1)
        self.assertEqual(snap.attached_objects, ())

    def test_a_nearby_object_is_not_holding_confirmed(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        near = (CUBE[0], CUBE[1] + 0.05, CUBE[2])
        view = close_on(manager, Context(), near, (0.019, 0.019), obj=CUBE,
                        contacts=(("left_finger", "cube"),))
        self.assertIsNone(view["confirmed"])
        self.assertNotEqual(view["state"], HOLDING_CONFIRMED)
        self.assertIn(view["state"], {CONTACT, JAMMED})
        self.assertIsNone(view["candidate"])

    def test_constant_aperture_with_moving_jaws_is_not_a_stall(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        manager.begin_close(context, "cube")
        for i in range(5):
            view = manager.ingest(context, sample(CUBE, (0.017 + i*.001, 0.021 - i*.001), when=i))
        self.assertAlmostEqual(view["measured_gap_m"], 0.0397)
        self.assertEqual(view["state"], "CLOSING")
        self.assertFalse(view["finger_stall"])
        self.assertIsNone(view["candidate"])

    def test_stall_with_no_selected_target_cannot_create_anonymous_candidate(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        manager.begin_close(context, None)
        for i in range(5):
            view = manager.ingest(context, sample(CUBE, (0.019, 0.019), when=i))
        self.assertEqual(view["state"], JAMMED)
        self.assertIsNone(view["candidate"])
        self.assertEqual(scene.snapshot().candidate_objects, ())

    def test_rotating_lift_requires_the_offset_center_to_rotate_with_tcp(self):
        # A half turn carries a center 8 mm off-axis by 16 mm. Looking
        # only at world translation accepts the non-rotating object instead.
        tcp0 = tcp_at((CUBE[0] - .008, CUBE[1], CUBE[2]))
        tcp1 = (*tcp0[:2], tcp0[2] + .080, 0., 0., 1., 0.)
        for carried, expected in ((True, HOLDING_CONFIRMED), (False, GRASP_CANDIDATE)):
            with self.subTest(carried=carried):
                manager = GripperManager(scene_with_cube(), clock=lambda: 0.)
                context = Context()
                close_on(manager, context, tcp0[:3], (.019, .019))
                center1 = (tcp1[0] + (-.008 if carried else .008), tcp1[1], tcp1[2])
                view = manager.observe_lift(
                    context, {"id": "cube", "centroid": CUBE, "size": SIZE},
                    {"id": "cube", "centroid": center1, "size": SIZE},
                    tcp0, tcp1, SUPPORT_Z, .080)
                self.assertEqual(view["state"], expected)

    def test_visible_upper_face_is_not_evidence_of_bottom_clearance(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.)
        context = Context()
        close_on(manager, context, CUBE, (.019, .019))
        # TCP lifted only 5 mm. Only the top face is visible and its center
        # appears to have risen 15 mm. The pre-close body is not 10 mm clear.
        after = (*CUBE[:2], CUBE[2] + .015)
        view = manager.observe_lift(
            context, {"id": "cube", "centroid": CUBE, "size": SIZE},
            {"id": "cube", "centroid": after, "size": (.04, .04, .006)},
            tcp_at(CUBE), tcp_at((*CUBE[:2], CUBE[2] + .005)), SUPPORT_Z, .020)
        self.assertEqual(view["state"], GRASP_CANDIDATE)
        self.assertIsNone(view["attachment"])

    def test_candidate_center_must_be_on_stock_tip_patch(self):
        for dx, dz in ((.010, 0), (0, .014)):
            with self.subTest(dx=dx, dz=dz):
                manager = GripperManager(scene_with_cube(), clock=lambda: 0.)
                tcp = (CUBE[0] + dx, CUBE[1], CUBE[2] + dz)
                view = close_on(manager, Context(), tcp, (.019, .019))
                self.assertEqual(view["state"], JAMMED)
                self.assertIsNone(view["candidate"])

    def test_lift_confirms_and_a_later_matching_move_keeps_the_hold(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        close_on(manager, context, CUBE, (0.019, 0.019), contacts=(("left_finger", "cube"),))
        lifted = (CUBE[0], CUBE[1], CUBE[2] + 0.08)
        stalled = manager.observe_lift(
            context,
            {"id": "cube", "centroid": CUBE, "size": SIZE},
            {"id": "cube", "centroid": lifted, "size": SIZE},
            tcp_at(CUBE), tcp_at(lifted), SUPPORT_Z, 0.08,
        )
        self.assertEqual(stalled["state"], HOLDING_CONFIRMED)
        self.assertTrue(stalled["attachment"]["confirmed"])
        self.assertIsNone(stalled["confidence"])
        attached = scene.snapshot().attached_objects[0]
        self.assertTrue(attached.confirmed)
        self.assertLess(abs(attached.box.pose[0]) + abs(attached.box.pose[1]) + abs(attached.box.pose[2]), 1e-6)
        carried = (lifted[0] + 0.05, lifted[1], lifted[2])
        carried_tcp = (CUBE[0] + 0.05, CUBE[1], CUBE[2] + 0.08)
        kept = manager.ingest(context, sample(carried_tcp, (0.019, 0.019), obj=carried, when=6))
        self.assertEqual(kept["state"], HOLDING_CONFIRMED)
        self.assertIsNone(kept["grasp_loss"])

    def test_lift_without_motion_does_not_confirm(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        close_on(manager, context, CUBE, (0.019, 0.019), contacts=(("left_finger", "cube"),))
        view = manager.observe_lift(
            context,
            {"id": "cube", "centroid": CUBE, "size": SIZE},
            {"id": "cube", "centroid": CUBE, "size": SIZE},
            tcp_at(CUBE), tcp_at(CUBE), SUPPORT_Z, 0.08,
        )
        self.assertEqual(view["state"], GRASP_CANDIDATE)
        self.assertIsNone(view["confirmed"])

    def test_unknown_support_height_cannot_establish_clearance(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        close_on(manager, context, CUBE, (.019, .019))
        lifted = (*CUBE[:2], CUBE[2] + .080)
        view = manager.observe_lift(
            context, {"id": "cube", "centroid": CUBE, "size": SIZE},
            {"id": "cube", "centroid": lifted, "size": SIZE},
            tcp_at(CUBE), tcp_at(lifted), float("nan"), .080)
        self.assertEqual(view["state"], GRASP_CANDIDATE)
        self.assertIsNone(view["confirmed"])

    def test_release_detaches_and_restores_the_acm(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        self._confirm(manager, context)
        manager.begin_open(context)
        resting = (CUBE[0], CUBE[1], 0.32)
        view = None
        for index in range(5):
            view = manager.ingest(context, sample((CUBE[0], CUBE[1], 0.50), (0.025, 0.025), obj=resting, when=10 + index))
        self.assertEqual(view["state"], RELEASED)
        self.assertIsNone(view["attachment"])
        self.assertEqual(view["commanded"], 0.0)
        self.assertAlmostEqual(view["measured_joint_sum_m"], 0.050)
        self.assertEqual(scene.snapshot().attached_objects, ())
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))

    def test_open_command_does_not_drop_a_pinched_object(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        self._confirm(manager, context)
        lifted = (CUBE[0], CUBE[1], CUBE[2] + 0.08)
        manager.begin_open(context)
        view = manager.ingest(context, sample(lifted, (0.019, 0.019), obj=lifted, when=3))
        self.assertNotEqual(view["state"], RELEASED)
        self.assertEqual(view["commanded"], 0.0)
        self.assertTrue(view["attachment"]["confirmed"])
        self.assertEqual(scene.snapshot().attached_objects[0].semantic_id, "cube")

    def test_occluded_release_is_not_confirmed_or_forgotten_on_cancel(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.)
        context = Context()
        self._confirm(manager, context)
        manager.begin_open(context)
        manager.ingest(context, sample(CUBE, (.025, .025), obj=None, when=10))
        manager.abort("cancel")
        self.assertEqual(manager.uncertain_release, "cube")
        self.assertIsNone(manager.confirmed)
        self.assertTrue(manager.scene.snapshot().attached_objects)
        self.assertFalse(manager.scene.allowed("col:cube", "left_finger_pad"))
        with self.assertRaisesRegex(MotionBlocked, "unresolved"):
            manager.begin_close(context, "cube")
        manager.begin_open(context)
        manager.ingest(context, sample(CUBE, (.025, .025), obj=CUBE, when=11))
        self.assertEqual(manager.state, RELEASED)
        self.assertFalse(manager.scene.snapshot().attached_objects)
        self.assertIsNone(manager.uncertain_release)

    def test_cancel_during_action_restores_contact_without_waiting_for_samples(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.)
        def action():
            raise OperationCancelled("cancellation_event")
        with self.assertRaises(OperationCancelled):
            manager.execute_close(Context(), "cube", action)
        self.assertFalse(manager.scene.allowed("col:cube", "left_finger_pad"))
        self.assertIsNone(manager.candidate)

    def test_release_at_support_requires_both_observed_faces_clear(self):
        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        context = Context()
        self._confirm(manager, context)
        lifted = (CUBE[0], CUBE[1], CUBE[2] + .08)
        manager.begin_open(context)
        off_center = (lifted[0], lifted[1] + .005, lifted[2])
        manager.ingest(context, sample(lifted, (.025, .025), obj=off_center, when=10))
        self.assertTrue(manager.attachment["confirmed"])
        manager.ingest(context, sample(lifted, (.025, .025), obj=lifted, when=11))
        self.assertEqual(manager.state, RELEASED)
        self.assertIsNone(manager.attachment)

    def test_grasp_loss_when_the_object_stops_following_the_tcp(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        self._confirm(manager, context)
        lifted = (CUBE[0], CUBE[1], CUBE[2] + 0.08)
        higher = (CUBE[0], CUBE[1], CUBE[2] + 0.14)
        view = manager.ingest(context, sample(higher, (0.019, 0.019), obj=lifted, when=8))
        self.assertEqual(view["state"], GRASP_LOST)
        self.assertIn("stopped moving", view["grasp_loss"]["reason"])
        self.assertEqual(view["grasp_loss"]["object_centroid"], lifted)
        self.assertIsNone(view["confirmed"])
        dynamic = scene.snapshot().observed_dynamic_geometry
        self.assertEqual(len(dynamic), 1)
        self.assertAlmostEqual(dynamic[0].box.pose[2], lifted[2])
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))

    def test_controller_failure_restores_or_blocks(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        with self.assertRaises(RuntimeError):
            manager.execute_close(Context(), "cube", self._abort, ())
        self.assertEqual(manager.view()["state"], ERROR)
        self.assertIsNone(manager.view()["confirmed"])
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertTrue(scene.motion_allowed)
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)

    def test_unpublished_restore_blocks_later_motion(self):
        calls = {"n": 0}

        def publish(_acm):
            calls["n"] += 1
            return calls["n"] == 1

        scene = scene_with_cube()
        scene._publisher = publish
        manager = GripperManager(scene, clock=lambda: 0.0)
        with self.assertRaises(RuntimeError):
            manager.execute_close(Context(), "cube", self._abort, ())
        self.assertFalse(scene.motion_allowed)
        checker_scene = scene
        from amp_ros_bridge.collision import CollisionChecker
        with self.assertRaises(MotionBlocked):
            CollisionChecker(checker_scene).validate_execution([{
                "q": [0, 0, 0, 0, 0, 0],
                "tcp_pose": tcp_at((0.2, 0.0, 0.5)),
                "links": [],
            }])

    def test_cancel_and_timeout_restore_the_permission(self):
        scene = scene_with_cube()
        now = [0.0]
        manager = GripperManager(scene, clock=lambda: now[0])
        context = Context(deadline=5.0)
        manager.begin_close(context, "cube")
        self.assertTrue(scene.allowed("col:cube", "left_finger_pad"))
        context.cancellation_event.set()
        with self.assertRaises(OperationCancelled):
            manager.ingest(context, sample(CUBE, (0.02, 0.02), when=1))
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertIsNone(manager.view()["confirmed"])
        self.assertEqual(manager.view()["stopped"], "cancel")

        scene = scene_with_cube()
        now = [0.0]
        manager = GripperManager(scene, clock=lambda: now[0])
        context = Context(deadline=5.0)
        manager.begin_close(context, "cube")
        now[0] = 6.0
        with self.assertRaises(OperationCancelled):
            manager.ingest(context, sample(CUBE, (0.02, 0.02), when=2))
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertEqual(manager.view()["stopped"], "timeout")

    def test_episode_end_keeps_a_confirmed_hold(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        self._confirm(manager, context)
        view = manager.on_episode_end(context)
        self.assertEqual(view["state"], HOLDING_CONFIRMED)
        self.assertTrue(scene.snapshot().attached_objects[0].confirmed)
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))
        self.assertTrue(all(lease.status == "restored" for lease in scene.leases()))

    def test_episode_end_after_an_empty_close_leaves_the_object_protected(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        context = Context()
        close_on(manager, context, CUBE, (0.0, 0.0))
        manager.on_episode_end(context)
        self.assertEqual(len(scene.snapshot().observed_dynamic_geometry), 1)
        self.assertFalse(scene.allowed("col:cube", "left_finger_pad"))

    def test_close_is_refused_without_a_cancellation_event(self):
        class Bare:
            episode_id = "episode"
            operation_id = "operation"

        manager = GripperManager(scene_with_cube(), clock=lambda: 0.0)
        with self.assertRaises(TypeError):
            manager.begin_close(Bare(), "cube")

    def test_jam_is_not_a_hold(self):
        scene = scene_with_cube()
        manager = GripperManager(scene, clock=lambda: 0.0)
        view = close_on(manager, Context(), (0.2, 0.2, 0.5), (0.015, 0.015), obj=None)
        self.assertEqual(view["state"], JAMMED)
        self.assertIsNone(view["confirmed"])
        self.assertTrue(view["finger_stall"])

    def _confirm(self, manager, context):
        close_on(manager, context, CUBE, (0.019, 0.019), contacts=(("left_finger", "cube"),))
        lifted = (CUBE[0], CUBE[1], CUBE[2] + 0.08)
        view = manager.observe_lift(
            context,
            {"id": "cube", "centroid": CUBE, "size": SIZE},
            {"id": "cube", "centroid": lifted, "size": SIZE},
            tcp_at(CUBE), tcp_at(lifted), SUPPORT_Z, 0.08,
        )
        self.assertEqual(view["state"], HOLDING_CONFIRMED)
        return view

    @staticmethod
    def _abort():
        raise RuntimeError("controller aborted")


if __name__ == "__main__":
    unittest.main()
