"""Network-isolated home/transfer dispatch regression. See run_offline_octomap.sh.

No action client, planner, TF, simulator or live planning scene. Use an actual
MoveIt collision checker with the RC10 URDF/SRDF and a real serialized OcTree.
"""
import subprocess
import tempfile
import time
import threading
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
import yaml
from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene, RobotTrajectory
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from amp_ros_bridge.collision_snapshot import CollisionAt
from amp_ros_bridge.geometry import Geometry
from amp_ros_bridge.server import Bridge
from rc10_collision_snapshot.srv import CheckSnapshot
from rc10_examples.client import ARM, FINGERS, Plan, RC10


def run(tmp):
    root = Path("/ws/src")
    pkg = root / "rc10_description"
    urdf = subprocess.check_output(["xacro", str(pkg / "urdf/rc10.urdf.xacro"), "mode:=sim"], text=True)
    srdf = (root / "rc10_moveit_config/config/rc10.srdf").read_text()
    geometry = Geometry(urdf, pkg)
    params = tmp / "params.yaml"
    params.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
        "robot_description": urdf, "robot_description_semantic": srdf}}}))
    # Native writer ensures the field is valid MoveIt full-map data, not a byte-string mock.
    cpp = tmp / "voxel.cpp"
    cpp.write_text('''#include <octomap/OcTree.h>
#include <iostream>
int main(int argc, char** a) {
  octomap::OcTree t(.005);
  for (int i=1; i+2<argc; i+=3)
    t.updateNode(octomap::point3d(std::stod(a[i]),std::stod(a[i+1]),std::stod(a[i+2])),true);
  t.writeData(std::cout);
}''')
    subprocess.run(["g++", str(cpp), "-loctomap", "-loctomath", "-o", str(tmp/"voxel")], check=True)
    def voxel(xyz):
        return np.frombuffer(subprocess.check_output([str(tmp/"voxel"), *map(str, xyz)]), np.int8).tolist()
    base = PlanningScene(robot_model_name="rc10")
    acm = base.allowed_collision_matrix
    pairs = [tuple(x.attrib[a] for a in ("link1", "link2")) for x in ET.fromstring(srdf).findall("disable_collisions")]
    acm.entry_names = sorted(set(n for p in pairs for n in p))
    acm.entry_values = [AllowedCollisionEntry(enabled=[(a,b) in pairs or (b,a) in pairs
                        for b in acm.entry_names]) for a in acm.entry_names]
    ready = [0., -.45, .75, 0., .4, 0.]
    start = [1., *ready[1:]]
    names = [*ARM, *FINGERS]
    positions = dict(zip(names, [*start, .025, .025]))
    base.robot_state.joint_state = JointState(name=names, position=list(positions.values()))
    octo = base.world.octomap
    octo.header.frame_id = octo.octomap.header.frame_id = "world"
    octo.origin.orientation.w = 1.
    octo.octomap.id, octo.octomap.resolution = "OcTree", .005
    octo.octomap.data = voxel([2., 2., 2.])
    middle = geometry.transforms({**positions, ARM[0]: .5})["tool0"] @ [0., 0., .08025, 1.]
    clear = voxel([-2., 2., 2.])
    clear_alt = voxel([-2., 2., 2., 2., -2., 2.])
    blocked = voxel(middle[:3])
    trajectory = RobotTrajectory()
    path = trajectory.joint_trajectory
    path.joint_names = list(ARM)
    for i, row in enumerate([start, ready]):
        p = JointTrajectoryPoint(positions=row, velocities=[0.]*6, accelerations=[0.]*6)
        p.time_from_start.sec = 2*i
        path.points.append(p)
    payload = serialize_message(trajectory)
    node = Node("isolated_checker_client")
    client = node.create_client(CheckSnapshot, "/rc10/check_snapshot")
    checker = subprocess.Popen(["ros2", "run", "rc10_collision_snapshot", "check_snapshot",
                                "--ros-args", "--params-file", str(params)], start_new_session=True)
    try:
        assert client.wait_for_service(timeout_sec=15)
        for operation in ("home", "transfer"):
            for case in ("clear", "retry", "blocked", "race", "churn", "acm", "missing", "delayed"):
                world = deepcopy(base)
                snapshots, captures, mutated = [], [], set()
                class Robot(RC10):
                    def __init__(self):
                        self.guard = threading.RLock()
                        self.actions = {"arm": Mock()}
                        self._goals = SimpleNamespace(follow=lambda submit: submit())
                        self._record_goal = Mock()
                        self.plan_joints = Mock(side_effect=self.plan_once)
                        self.validate_path = Mock(side_effect=self.live_check)

                    def live_check(self, *args):
                        # The mock live validity service cannot detect our obstacle:
                        # the independent private MoveIt FCL check must catch it.
                        if case == "acm" and operation == "transfer":
                            self.change_acm()

                    def change_acm(self):
                        world.allowed_collision_matrix.default_entry_names = ["unknown"]
                        world.allowed_collision_matrix.default_entry_values = [True]

                    def plan_once(self, target):
                        assert target == dict(zip(ARM, ready))
                        saved = deserialize_message(payload, RobotTrajectory)
                        if case == "delayed":
                            saved.joint_trajectory.points[0].time_from_start.nanosec = 100000000
                        self.pending = Plan(serialize_message(saved), time.monotonic(),
                                            tuple(positions.items()), self._scene_key())
                        world.world.octomap.octomap.data = blocked if case == "blocked" else clear
                        if case == "acm" and operation == "home":
                            self.change_acm()
                        if case == "missing":
                            world.world.octomap.octomap.data = []
                        return self.pending

                    def get_robot_state(self):
                        return deepcopy(world.robot_state)

                    def capture_collision_scene(self):
                        scene = super().capture_collision_scene()
                        captures.append(self.scene_identity(scene))
                        return scene

                    def call(self, kind, name, request):
                        if kind == GetPlanningScene and name == "/get_planning_scene":
                            return SimpleNamespace(scene=deepcopy(world))
                        assert kind == CheckSnapshot and name == "/rc10/check_snapshot"
                        snapshots.append(self.scene_identity(request.scene))
                        attempt = len(captures)
                        if case == "race" and attempt not in mutated:
                            world.world.octomap.octomap.data = blocked
                            mutated.add(attempt)
                        elif case == "retry" and attempt == 1 and attempt not in mutated:
                            world.world.octomap.octomap.data = clear_alt
                            mutated.add(attempt)
                        elif case == "churn" and attempt not in mutated:
                            world.world.octomap.octomap.data = clear_alt if attempt % 2 else clear
                            mutated.add(attempt)
                        future = client.call_async(request)
                        rclpy.spin_until_future_complete(node, future, timeout_sec=20.)
                        assert future.done()
                        return future.result()
                b = object.__new__(Bridge)
                b.robot, b.geometry, b.ready, b.attached_id = Robot(), geometry, ready, None
                b.episodes, b._grippers, b.motion_epoch, b.gripper_command = Mock(), None, 1, 0.
                b.q = lambda: (start, positions)
                for method in ("_scenes_for", "_budget", "_remember", "_settle_window", "_after_arm_phase",
                               "_invalidate_perception", "observe"):
                    setattr(b, method, Mock())
                send = b.robot.actions["arm"].send_goal_async
                try:
                    if operation == "home":
                        result = b.home()
                    else:
                        plan = b.robot.plan_joints(dict(zip(ARM, ready)))
                        result = b._dispatch(plan, 1, (None, False))
                    assert case in ("clear", "retry"), (operation, case)
                    assert result["revalidated"] and snapshots
                    assert len(captures) == (2 if case == "retry" else 1), (
                        operation, case, len(captures))
                    send.assert_called_once()
                    assert send.call_args.args[0].trajectory == deserialize_message(payload, RobotTrajectory).joint_trajectory
                    print(f"{operation} {case}: unchanged saved goal sent once to mock controller")
                except ValueError as exc:
                    if case == "blocked":
                        assert isinstance(exc, CollisionAt) and 0 < exc.stamp < 2 and "octomap" in str(exc), exc
                    elif case == "race":
                        assert snapshots and "octomap" in str(exc), exc
                    elif case == "churn":
                        assert len(captures) == 3 and "octomap" in str(exc), exc
                    elif case == "acm":
                        assert not snapshots and "allowed" in str(exc), exc
                    elif case == "missing":
                        assert not snapshots and "replacement octomap" in str(exc), exc
                    elif case == "delayed":
                        assert not snapshots and "first controller knot" in str(exc), exc
                    else:
                        raise
                    send.assert_not_called()
                    print(f"{operation} {case}: {exc}; t={getattr(exc, 'stamp', None)}; no send")
                b.robot.plan_joints.assert_called_once()
                assert b.robot.pending is None
    finally:
        import os, signal
        os.killpg(checker.pid, signal.SIGTERM)
        checker.wait(timeout=10)
        node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as d:
            run(Path(d))
        print("PASS: bounded octomap retries preserve saved home and transfer trajectories")
    finally:
        rclpy.shutdown()
