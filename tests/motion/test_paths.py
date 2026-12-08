"""Cartesian paths from the RC10 kinematic model. This does not move Gazebo."""
import json
import os
import subprocess
import time
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

try:
    import support
except ImportError:
    from tests.motion import support
from amp_ros_bridge.cartesian import motion_slices, point_derivatives, sample_path
from amp_ros_bridge.geometry import Geometry
from amp_ros_bridge.motion import (
    EXECUTE_M, classify_motion, describe_trajectory, trajectory_bundle, trajectory_consistency,
)

ARM = tuple(f"joint_{i}" for i in range(1, 7))
READY = {
    "joint_1": 0.0, "joint_2": -0.45, "joint_3": 0.75,
    "joint_4": 0.0, "joint_5": 0.4, "joint_6": 0.0,
    "pgc_finger": 0.025, "pgc_finger_mimic": 0.025,
}
VELOCITY = np.full(6, 0.65)
ACCELERATION = np.full(6, 1.2)
OFFSETS = ((0.0, -0.04, 0.0), (0.0, 0.04, 0.0), (0.0, 0.0, -0.03), (0.04, 0.0, 0.0), (-0.03, 0.0, 0.0))


def _urdf():
    desc = support.ROOT / "src" / "rc10_description"
    prefix = Path("/tmp/rc10-motion-ament")
    share = prefix / "share" / "rc10_description"
    share.mkdir(parents=True, exist_ok=True)
    marker = prefix / "share" / "ament_index" / "resource_index" / "packages"
    marker.mkdir(parents=True, exist_ok=True)
    (marker / "rc10_description").write_text("")
    for name in ("urdf", "meshes", "package.xml"):
        link = share / name
        target = desc / name
        if link.is_symlink() or link.exists():
            continue
        link.symlink_to(target)
    env = os.environ.copy()
    env["AMENT_PREFIX_PATH"] = str(prefix) + os.pathsep + env.get("AMENT_PREFIX_PATH", "")
    xml = subprocess.check_output(
        ["xacro", str(desc / "urdf" / "rc10.urdf.xacro"), "mode:=mock"],
        env=env, text=True, timeout=60,
    )
    return xml, str(desc)


def _pose_error(got, want):
    """Position in metres and rotation in radians between two wxyz TCP poses."""
    got = np.asarray(got, float)
    want = np.asarray(want, float)
    pos = float(np.linalg.norm(got[:3] - want[:3]))
    gq = got[3:] if got.shape[0] == 7 else got
    wq = want[3:] if want.shape[0] == 7 else want
    delta = Rotation.from_quat(gq[[1, 2, 3, 0]]) * Rotation.from_quat(wq[[1, 2, 3, 0]]).inv()
    return pos, float(delta.magnitude())


class KinematicPathTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        xml, package = _urdf()
        cls.geometry = Geometry(xml, package)
        cls.start = cls.geometry.query(READY, ARM)["tcp_pose"]

    def _sample(self, waypoints):
        started = time.perf_counter()
        times, qs, planned, minimum = sample_path(
            self.geometry, dict(READY), ARM, waypoints, "minjerk", VELOCITY, ACCELERATION)
        wall = time.perf_counter() - started
        return times, qs, planned, minimum, wall

    def _waypoint(self, pose, seconds, gripper=0, offset=(0, 0, 0), quat=None):
        pos = [float(pose[i] + offset[i]) for i in range(3)]
        return {"t": seconds, "pos": pos, "quat": list(pose[3:7] if quat is None else quat), "gripper": gripper}

    def _reachable(self, offset, seconds=2.0, gripper=0, quat=None):
        waypoint = self._waypoint(self.start, seconds, gripper, offset, quat)
        try:
            return waypoint, self._sample([waypoint])
        except ValueError:
            return waypoint, None

    def _dispatch(self, times, qs):
        velocity, acceleration = point_derivatives(times, qs)
        points = []
        for index, row in enumerate(qs):
            points.append({
                "positions": [float(v) for v in row],
                "velocities": [float(v) for v in velocity[index]],
                "accelerations": [float(v) for v in acceleration[index]],
                "time_from_start": float(times[index]),
            })
        described = describe_trajectory(ARM, points)
        report = trajectory_consistency(
            described["time_from_start"], described["positions"],
            described["velocities"], described["accelerations"])
        self.assertTrue(report["velocities_filled"])
        self.assertTrue(report["accelerations_filled"])
        self.assertTrue(report["velocity_consistent"], report)
        self.assertTrue(report["acceleration_consistent"], report)
        return described, report

    def _save(self, name, bundle):
        support.TRAJECTORIES.mkdir(parents=True, exist_ok=True)
        path = support.TRAJECTORIES / f"{name}.json"
        path.write_text(json.dumps(bundle, indent=2) + "\n")
        support.record(name, {"path": str(path), "wall_time_s": bundle["wall_time_s"],
                               "planned_tcp_samples": None if not bundle["planned_tcp"] else len(bundle["planned_tcp"])})
        return path

    def test_a_to_b_matches_the_dispatched_samples(self):
        chosen = None
        for offset in OFFSETS:
            waypoint, sampled = self._reachable(offset)
            if sampled is not None:
                chosen = (offset, waypoint, sampled)
                break
        self.assertIsNotNone(chosen, "no kinematic A to B offset was reachable")
        offset, waypoint, (times, qs, planned, _minimum, wall) = chosen
        described, report = self._dispatch(times, qs)
        end_err, _ = _pose_error(planned[-1], [*waypoint["pos"], *waypoint["quat"]])
        travelled = float(np.linalg.norm(np.asarray(planned[-1][:3]) - np.asarray(self.start[:3])))
        self.assertLess(end_err, 0.001)
        self.assertGreater(travelled, 0.02)
        bundle = trajectory_bundle(
            requested_tcp=[{"t": waypoint["t"], "pos": waypoint["pos"], "quat": waypoint["quat"]}],
            planned_tcp=[[float(v) for v in row] for row in planned],
            dispatched=described,
            measured_joints=None,
            measured_tcp=None,
            phases=motion_slices(times, 0, [waypoint]),
            wall_time_s=wall,
            simulation_time_s=None,
            simulation_time_source="no simulation clock was read; Gazebo was not run",
        )
        bundle["kinematic_end_error_m"] = end_err
        bundle["planned_travel_m"] = travelled
        bundle["derivative_check"] = report
        bundle["controller_interpolation_claimed"] = False
        bundle["offset_m"] = list(offset)
        self._save("a-to-b", bundle)

    def test_a_to_b_to_c_and_back_to_a(self):
        first = second = None
        for offset in OFFSETS:
            _, sampled = self._reachable(offset, 2.0)
            if sampled is not None:
                first = offset
                break
        self.assertIsNotNone(first)
        for offset in OFFSETS:
            if offset == first:
                continue
            waypoints = [self._waypoint(self.start, 2.0, offset=first), self._waypoint(self.start, 4.0, offset=offset)]
            try:
                self._sample(waypoints)
            except ValueError:
                continue
            second = offset
            break
        self.assertIsNotNone(second, "no second kinematic target")
        waypoints = [self._waypoint(self.start, 2.0, offset=first), self._waypoint(self.start, 4.0, offset=second)]
        times, qs, planned, _minimum, wall = self._sample(waypoints)
        described, _report = self._dispatch(times, qs)
        mid = min(range(len(times)), key=lambda i: abs(times[i] - 2.0))
        mid_travel = float(np.linalg.norm(np.asarray(planned[mid][:3]) - np.asarray(self.start[:3])))
        end_err, _ = _pose_error(planned[-1], [*waypoints[-1]["pos"], *waypoints[-1]["quat"]])
        self.assertGreater(mid_travel, 0.02)
        self.assertLess(end_err, 0.001)
        self.assertEqual(len(described["positions"]), len(qs))
        bundle = trajectory_bundle(
            requested_tcp=[{"t": wp["t"], "pos": wp["pos"], "quat": wp["quat"]} for wp in waypoints],
            planned_tcp=[[float(v) for v in row] for row in planned],
            dispatched=described, measured_joints=None, measured_tcp=None,
            phases=motion_slices(times, 0, waypoints), wall_time_s=wall,
            simulation_time_s=None, simulation_time_source="no simulation clock was read; Gazebo was not run",
        )
        bundle["mid_travel_m"] = mid_travel
        bundle["end_error_m"] = end_err
        self._save("a-to-b-to-c", bundle)

        back = [self._waypoint(self.start, 2.0, offset=first), self._waypoint(self.start, 4.0)]
        times, qs, planned, _minimum, wall = self._sample(back)
        end_err, _ = _pose_error(planned[-1], self.start)
        far = max(float(np.linalg.norm(np.asarray(row[:3]) - np.asarray(self.start[:3]))) for row in planned)
        self.assertGreater(far, 0.02)
        self.assertLess(end_err, 0.001)
        described, _report = self._dispatch(times, qs)
        bundle = trajectory_bundle(
            requested_tcp=[{"t": wp["t"], "pos": wp["pos"], "quat": wp["quat"]} for wp in back],
            planned_tcp=[[float(v) for v in row] for row in planned],
            dispatched=described, measured_joints=None, measured_tcp=None,
            phases=motion_slices(times, 0, back), wall_time_s=wall,
            simulation_time_s=None, simulation_time_source="no simulation clock was read; Gazebo was not run",
        )
        bundle["far_m"] = far
        bundle["return_error_m"] = end_err
        self._save("a-to-b-to-a", bundle)

    def test_closed_tcp_rotation(self):
        base = Rotation.from_quat(np.asarray(self.start[3:7])[[1, 2, 3, 0]])
        turned = None
        sampled = None
        for angle in (0.35, 0.2, 0.12):
            out = (Rotation.from_rotvec([0, 0, angle]) * base).as_quat()
            quat = [float(out[3]), float(out[0]), float(out[1]), float(out[2])]
            waypoints = [self._waypoint(self.start, 2.0, quat=quat), self._waypoint(self.start, 4.0)]
            try:
                sampled = (angle, waypoints, self._sample(waypoints))
                turned = angle
                break
            except ValueError:
                continue
        self.assertIsNotNone(turned, "no closed rotation was reachable")
        angle, waypoints, (times, qs, planned, _minimum, wall) = sampled
        mid = min(range(len(times)), key=lambda i: abs(times[i] - 2.0))
        _pos, swing = _pose_error(planned[mid], self.start)
        end_err, end_swing = _pose_error(planned[-1], self.start)
        self.assertGreater(swing, 0.1)
        self.assertLess(end_err, 0.001)
        self.assertLess(end_swing, 0.02)
        described, _report = self._dispatch(times, qs)
        bundle = trajectory_bundle(
            requested_tcp=[{"t": wp["t"], "pos": wp["pos"], "quat": wp["quat"]} for wp in waypoints],
            planned_tcp=[[float(v) for v in row] for row in planned],
            dispatched=described, measured_joints=None, measured_tcp=None,
            phases=motion_slices(times, 0, waypoints), wall_time_s=wall,
            simulation_time_s=None, simulation_time_source="no simulation clock was read; Gazebo was not run",
        )
        bundle["requested_angle_rad"] = angle
        bundle["planned_swing_rad"] = swing
        bundle["return_rad"] = end_swing
        self._save("closed-rotation", bundle)

    def test_half_millimetre_request_is_not_a_hold(self):
        waypoint = self._waypoint(self.start, 1.5, offset=(EXECUTE_M, 0.0, 0.0))
        requested = float(np.linalg.norm(np.asarray(waypoint["pos"]) - np.asarray(self.start[:3])))
        self.assertAlmostEqual(requested, EXECUTE_M)
        self.assertEqual(classify_motion(requested, 0.0), "move")
        times, qs, planned, _minimum, wall = self._sample([waypoint])
        planned_move = float(np.linalg.norm(np.asarray(planned[-1][:3]) - np.asarray(self.start[:3])))
        joint_move = float(np.max(np.abs(qs[-1] - qs[0])))
        phases = motion_slices(times, 0, [waypoint])
        self.assertEqual(phases[0][0], "arm")
        described, report = self._dispatch(times, qs)
        bundle = trajectory_bundle(
            requested_tcp=[{"t": waypoint["t"], "pos": waypoint["pos"], "quat": waypoint["quat"]}],
            planned_tcp=[[float(v) for v in row] for row in planned],
            dispatched=described, measured_joints=None, measured_tcp=None,
            phases=phases, wall_time_s=wall, simulation_time_s=None,
            simulation_time_source="no simulation clock was read; Gazebo was not run",
        )
        bundle["requested_m"] = requested
        bundle["planned_move_m"] = planned_move
        bundle["joint_delta_rad"] = joint_move
        bundle["derivative_check"] = report
        bundle["physical_execution"] = False
        self._save("half-millimetre", bundle)
        self.assertAlmostEqual(requested, EXECUTE_M, delta=1e-9)
        self.assertGreater(planned_move, 0.0004)
        self.assertGreater(joint_move, 1e-4)
        support.record("half-millimetre-measured", {
            "requested_m": requested,
            "planned_move_m": planned_move,
            "joint_delta_rad": joint_move,
            "classified": "move",
            "physical_execution": False,
        })


if __name__ == "__main__":
    unittest.main()
