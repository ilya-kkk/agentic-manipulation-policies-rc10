"""Full preview on a private ROS fixture. The test robot exposes no actuation methods."""
from copy import deepcopy
import json
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rclpy
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

from amp_ros_bridge import collision_snapshot
from amp_ros_bridge.episode import EpisodeManager
from amp_ros_bridge.geometry import Geometry
from amp_ros_bridge.gripper import CLOSED_EMPTY
from amp_ros_bridge.plans import FAILED, PlanRegistry
from amp_ros_bridge.server import Bridge, pose_of
from rc10_examples.client import ARM, FINGERS, RC10, box


def main():
    rclpy.init()
    ros = RC10(use_sim_time=True)
    try:
        b = Bridge.__new__(Bridge)
        b.recorder = Mock()
        b._urdf = None
        b.geometry = Geometry(b.description_xml(), "/ws/src/rc10_description")
        # A non-singular virtual configuration with room above it.
        positions = dict(zip([*ARM, *FINGERS], [-.623, -.340, 1.353, -3.020, 1.571, -.623, .025, .025]))
        initial = RobotState(joint_state=JointState(name=list(positions), position=list(positions.values())))
        b.robot = SimpleNamespace(get_robot_state=lambda: initial, _scene_key=ros._scene_key,
                                  call=ros.call)
        b.q = lambda: ([positions[n] for n in ARM], dict(positions))
        pose = b.geometry.query(positions, ARM)["tcp_pose"]
        world = collision_snapshot.read_scene(ros)
        world.world.collision_objects.append(box("col:specimen", [.022]*3, pose_of([*pose[:3], 1., 0., 0., 0.])))
        b._contact_rows = lambda: [{"id": "specimen", "centroid": pose[:3], "size": [.022]*3}]
        b._grippers = None
        b.attached_id = None
        b.held = None
        b.gripper_command = 0.
        b.mode = "ready"
        b.episode_token = "unit"
        b.episodes = EpisodeManager()
        b.episodes.open(b.episode_token)
        b.velocity, b.acceleration = np.full(6, .65), np.full(6, 1.2)
        b.registry = PlanRegistry()

        def wp(t, z, grip):
            return {"t": t, "pos": [pose[0], pose[1], pose[2] + z], "quat": pose[3:], "gripper": grip}

        with patch.object(collision_snapshot, "read_scene", side_effect=lambda _: deepcopy(world)):
            path = [wp(1., 0., 1), wp(5., .030, 1), wp(7., .030, 0), wp(11., .052, 0)]
            good = b.preview(path)
            assert good["ok"], (good["issues"], good["diagnostics"])
            stages = good["diagnostics"]["stages"]
            assert all(s["status"] == "PASS" for s in stages)
            assert [(s["role"], s["target"]) for s in stages if s["phase"] != "arm"] == [
                ("candidate_close", "col:specimen"), ("release", "col:specimen")]
            assert any(s.get("verification_t", 0) > 1 for s in stages)
            assert stages[-1]["role"] == "retreat" and stages[-1]["held"] is None
            assert stages[-1]["release_drop_bound_m"] > 0 and stages[-1]["release_settled_pose"] == "NOT CHECKED"
            print("verification fixture:", json.dumps(next(s for s in stages if s["role"] == "verification_lift")))
            # Revalidation may update measured fingers and scene identity, never
            # the cached controller trajectory. This test double cannot move.
            entry = b.registry.get(good["plan_id"])
            cached = next(p[1] for p in entry.execution_phases if p[0] == "arm" and p[4])
            b.motion_epoch = 0
            b._charge_plan = Mock()
            b.robot.validate_path = Mock()
            b.robot._execute_plan = Mock()
            b._dispatch(cached, 0)
            assert b.robot._execute_plan.call_args.args[0].payload == cached.payload
            b.robot.validate_path.side_effect = ValueError("fixture changed")
            try:
                b._dispatch(cached, 0)
            except ValueError as exc:
                assert "fixture changed" in str(exc)
            else:
                raise AssertionError("trajectory dispatched despite failed revalidation")
            assert b.robot._execute_plan.call_count == 1

            support = next(o for o in world.world.collision_objects if o.id == "table")
            support.id = "unidentified_support"  # preserve geometry, withhold known support identity
            unbounded = b.preview(path)
            assert not unbounded["ok"] and not unbounded["plan_id"], unbounded
            assert unbounded["issues"][0]["role"] == "retreat"
            assert "no bounded world box" in unbounded["message"]
            support.id = "table"

            fast = b.preview([wp(.01, .045, 0), wp(.8, .045, 1)])
            assert not fast["ok"] and fast["plan_id"] is None
            assert fast["diagnostics"]["timing"]["joint"] in ARM
            assert all(s["status"] == "NOT CHECKED" for s in fast["diagnostics"]["stages"])
            print("timing fixture:", json.dumps({**fast["diagnostics"]["timing"], "min_duration": fast["min_duration"]}))

            blocked = box("fixture_other", [.015]*3, pose_of(pose))
            blocked.primitive_poses[0].position.y += .005
            world.world.collision_objects.append(blocked)
            bad = b.preview(path)
            assert not bad["ok"] and not bad["plan_id"], bad
            issue = bad["issues"][0]
            assert issue["kind"] == "collision" and issue["waypoint"] == 0 and issue["contacts"], issue
            assert all(s["status"] == "NOT CHECKED" for s in bad["diagnostics"]["stages"][2:])
            world.world.collision_objects.remove(blocked)

            # Measured empty close after a positive candidate prediction: no arm dispatch.
            close = b.preview([path[0]])
            assert close["ok"], close["issues"]
            b._scenes = SimpleNamespace(motion_allowed=True)
            b._grippers = SimpleNamespace(state=CLOSED_EMPTY, target_id="specimen")
            b.gripper = Mock()
            b._dispatch = Mock(side_effect=AssertionError("unexpected dispatch"))
            b._end_grasp_episode = Mock()
            b._tcp_xyzq = lambda: None
            b.motion_epoch = 0
            try:
                b.execute(close["plan_id"])
            except RuntimeError as exc:
                assert "did not produce" in str(exc), exc
            else:
                raise AssertionError("fruitless close accepted")
            assert b.registry.status(close["plan_id"]) == FAILED and not b._dispatch.called
            print("PASS: composite preview close/lift/release/retreat, failure localization, velocity short circuit, measured empty-close veto")
    finally:
        ros.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
