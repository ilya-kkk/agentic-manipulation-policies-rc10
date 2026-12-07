"""Plan admission, small motions, tracking error, and stop confirmation. No robot."""
import json
import unittest

try:
    import support
except ImportError:
    from tests.motion import support
from amp_ros_bridge.cartesian import motion_slices, point_derivatives, slice_samples
from amp_ros_bridge.motion import (
    ARM, EXECUTE_M, EXECUTE_RAD, NOISE_M, STATUS_CANCELED, STATUS_SUCCEEDED,
    STILL_INTERVAL_S, STILL_TOLERANCE_RAD, classify_motion, confirm_stop,
    describe_trajectory, prepare_execution, preflight, select_phases, tracking_error,
    trajectory_bundle, trajectory_consistency,
)
from amp_ros_bridge.plans import PlanRecord


def positions(value=0.2, missing=()):
    return {name: value for name in ARM if name not in missing}


def record(gripper=0, joints=None, episode="ep"):
    joints = positions() if joints is None else joints
    return PlanRecord(
        plan_id="p", episode_id=episode, created_monotonic=0, expires_monotonic=0,
        request_fingerprint=(("stay",),), requested_waypoints=[], interpolation="minjerk",
        speed_scale=None, motion_mode="cartesian",
        initial_robot_state=tuple(joints.items()), initial_gripper_state=gripper,
        scene_revision=(("world",),), attached_objects=(), trajectory_payload=b"traj",
    )


class ClassifyTest(unittest.TestCase):
    def test_half_millimetre_is_motion_and_noise_is_not_a_hold_of_a_real_request(self):
        self.assertEqual(classify_motion(EXECUTE_M, 0.0), "move")
        self.assertEqual(classify_motion(0.001, 0.0), "move")
        self.assertEqual(classify_motion(0.005, 0.0), "move")
        self.assertEqual(classify_motion(0.0003, 0.0), "too_small")
        with self.assertRaisesRegex(Exception, "below 0.5 mm"):
            select_phases("too_small", [("arm", object())], 1.0)
        self.assertEqual(classify_motion(NOISE_M, 0.0), "hold")
        self.assertEqual(classify_motion(0.0, 0.0), "hold")
        # A small rotation above the noise floor is not dropped into a hold.
        self.assertEqual(classify_motion(0.0, 0.002), "too_small")
        self.assertEqual(classify_motion(0.0, EXECUTE_RAD), "move")
        support.record("small-motion-policy", {
            "execute_m": EXECUTE_M,
            "execute_rad": EXECUTE_RAD,
            "noise_m": NOISE_M,
            "below_2mm_historical": "gate-02 refused below 2 mm; this branch executes from 0.5 mm and still refuses the band above noise with below_resolution",
        })

    def test_hold_and_gripper_do_not_keep_an_arm_phase(self):
        raw = [("arm", "path"), ("gripper", 1)]
        self.assertEqual(select_phases("hold", raw, 1.2), [("gripper", 1)])
        self.assertEqual(select_phases("hold", [("arm", "path")], 1.2), [("hold", 1.2)])
        self.assertEqual(select_phases("move", raw, 1.2), raw)


class PreflightTest(unittest.TestCase):
    def test_gripper_only_at_the_planned_pose_is_admitted(self):
        phases = prepare_execution(
            record(gripper=0), episode_id="ep", gripper_command=0, positions=positions(),
            now=0.0, motion="hold", raw_phases=[("arm", "path"), ("gripper", 1)], duration=1.0,
        )
        self.assertEqual(phases, [("gripper", 1)])

    def test_stale_gripper_plan_is_not_dispatched(self):
        dispatched = []
        with self.assertRaisesRegex(Exception, "gripper changed since planning"):
            prepare_execution(
                record(gripper=0), episode_id="ep", gripper_command=1, positions=positions(),
                now=0.0, motion="hold", raw_phases=[("gripper", 1)], duration=1.0,
            )
        self.assertEqual(dispatched, [])

    def test_stale_hold_is_not_dispatched(self):
        moved = positions(0.2)
        moved["joint_2"] = 0.25
        with self.assertRaisesRegex(Exception, "changed since planning"):
            prepare_execution(
                record(), episode_id="ep", gripper_command=0, positions=moved,
                now=0.0, motion="hold", raw_phases=[("hold", 1.0)], duration=1.0,
            )

    def test_missing_joint_is_an_error_for_every_plan(self):
        with self.assertRaisesRegex(Exception, "incomplete joint state"):
            preflight(record(), episode_id="ep", gripper_command=0,
                      positions=positions(missing=("joint_4",)), now=0.0)

    def test_start_tolerance_stays_at_one_hundredth_of_a_radian(self):
        drifted = positions()
        drifted["joint_1"] = 0.2 + 0.0101
        with self.assertRaisesRegex(Exception, "changed since planning"):
            preflight(record(), episode_id="ep", gripper_command=0, positions=drifted, now=0.0)
        near = positions()
        near["joint_1"] = 0.2 + 0.009
        self.assertTrue(preflight(record(), episode_id="ep", gripper_command=0, positions=near, now=0.0)["ok"])

    def test_tracking_error_is_measured_when_the_start_matches(self):
        commanded = [[0.0, 0.0], [0.2, 0.0], [0.4, 0.0]]
        measured = [[0.0, 0.0], [0.2, 0.02], [0.4, 0.0]]
        report = tracking_error(commanded, measured)
        self.assertAlmostEqual(report["max_abs_rad"], 0.02)
        self.assertEqual(report["samples"], 3)
        support.record("tracking-error", report)


class DerivativeTest(unittest.TestCase):
    def test_filled_derivatives_match_the_samples_and_empty_ones_are_not_invented(self):
        times = [0.0, 0.5, 1.0]
        positions = [[0.0, 0.0], [0.1, -0.2], [0.05, -0.2]]
        velocity, acceleration = point_derivatives(times, positions)
        report = trajectory_consistency(times, positions, velocity.tolist(), acceleration.tolist())
        self.assertTrue(report["velocity_consistent"])
        self.assertTrue(report["acceleration_consistent"])
        self.assertLessEqual(report["max_velocity_step_error"], 1e-9)
        empty = trajectory_consistency(times, positions, [[], [], []], [[], [], []])
        self.assertFalse(empty["velocities_filled"])
        self.assertIsNone(empty["velocity_consistent"])
        described = describe_trajectory(["joint_1", "joint_2"], [
            {"positions": row, "velocities": [], "accelerations": [], "time_from_start": stamp}
            for stamp, row in zip(times, positions)
        ])
        self.assertFalse(described["velocities_filled"])
        self.assertEqual(described["positions"], positions)
        self.assertEqual(described["time_from_start"], times)


class PhaseShapeTest(unittest.TestCase):
    def test_close_and_open_between_arm_segments(self):
        times = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
        waypoints = [
            {"t": 1.0, "gripper": 0},
            {"t": 2.0, "gripper": 1},
            {"t": 3.0, "gripper": 1},
            {"t": 4.0, "gripper": 0},
            {"t": 5.0, "gripper": 0},
        ]
        phases = motion_slices(times, 0, waypoints)
        self.assertEqual([phase[0] for phase in phases], ["arm", "gripper", "arm", "gripper", "arm"])
        self.assertEqual(phases[1], ("gripper", 1))
        self.assertEqual(phases[3], ("gripper", 0))

    def test_second_arm_phase_starts_at_the_end_of_the_first(self):
        times = [0.0, 1.0, 2.0, 3.0]
        rows = [[0.0], [0.2], [0.5], [0.1]]
        first = slice_samples(times, rows, 0.0, 1.0)
        second = slice_samples(times, rows, 1.0, 3.0)
        self.assertNotEqual(list(second[1][0]), list(rows[0]))
        self.assertEqual(list(second[1][0]), list(first[1][-1]))


class ConfirmStopTest(unittest.TestCase):
    def samples(self, count=5, span=0.0, velocity=0.0, skip=()):
        rows = []
        times = []
        for index in range(count):
            position = {}
            speed = {}
            for name in ARM:
                if name in skip:
                    continue
                position[name] = 0.3 + (span if index else 0.0)
                speed[name] = velocity
            rows.append({"position": position, "velocity": speed})
            times.append(index * STILL_INTERVAL_S)
        return rows, times

    def test_cancel_ack_without_a_terminal_result_is_not_a_stop(self):
        rows, times = self.samples()
        report = confirm_stop(
            terminal_status=None, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=True,
        )
        self.assertFalse(report["confirmed"])
        self.assertIn("no_terminal_result", report["reasons"])
        self.assertEqual(report["activity"], "stopping")
        support.record("stop-ack-is-not-confirmation", report)

    def test_terminal_status_and_still_arm_confirm(self):
        rows, times = self.samples(span=STILL_TOLERANCE_RAD - 1e-6)
        report = confirm_stop(
            terminal_status=STATUS_CANCELED, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=True,
        )
        self.assertTrue(report["confirmed"])
        self.assertEqual(report["activity"], "idle")
        self.assertLess(report["measurements"]["position_span_rad"], STILL_TOLERANCE_RAD)
        self.assertEqual(report["measurements"]["terminal_status"], STATUS_CANCELED)

    def test_the_still_threshold_is_not_widened(self):
        rows, times = self.samples(span=STILL_TOLERANCE_RAD)
        report = confirm_stop(
            terminal_status=STATUS_SUCCEEDED, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=True,
        )
        self.assertFalse(report["confirmed"])
        self.assertIn("not_still", report["reasons"])

    def test_velocity_or_a_short_window_blocks_confirmation(self):
        rows, times = self.samples(velocity=0.05)
        report = confirm_stop(
            terminal_status=STATUS_CANCELED, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=True,
        )
        self.assertFalse(report["confirmed"])
        self.assertIn("velocity_not_settled", report["reasons"])
        rows, times = self.samples()
        times = [index * 0.01 for index in range(5)]
        report = confirm_stop(
            terminal_status=STATUS_CANCELED, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=False,
        )
        self.assertFalse(report["confirmed"])
        self.assertIn("window_too_short", report["reasons"])

    def test_planning_stop_can_be_confirmed_without_a_controller_goal(self):
        rows, times = self.samples()
        report = confirm_stop(
            terminal_status=None, samples=rows, sample_times=times,
            now=times[-1] + 0.05, goal_dispatched=False,
        )
        self.assertTrue(report["confirmed"])
        self.assertIsNone(report["measurements"]["terminal_status"])

    def test_bundle_leaves_simulation_time_empty_without_a_clock(self):
        bundle = trajectory_bundle(
            requested_tcp=[[0.0, 0.0, 0.0]], planned_tcp=None, dispatched=None,
            measured_joints=None, measured_tcp=None, phases=[("hold", 1.0)],
            wall_time_s=1.0, simulation_time_s=None,
            simulation_time_source="no simulation clock was read",
        )
        self.assertIsNone(bundle["simulation_time_s"])
        self.assertFalse(bundle["integrated_planning_scene_snapshot"])
        self.assertIn("not claimed", bundle["collision_check"])
        path = support.CANCELLATION / "confirm-policy.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({
            "still_tolerance_rad": STILL_TOLERANCE_RAD,
            "still_interval_s": STILL_INTERVAL_S,
            "collision_check": bundle["collision_check"],
        }, indent=2) + "\n")


if __name__ == "__main__":
    unittest.main()
