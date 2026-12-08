"""Use the worktree robot model without restarting MoveIt/Gazebo or sending goals.

Run in the ROS image with this worktree's src mounted over /ws/src, tests over
/review/tests and PYTHONPATH=/ws/src/amp_ros_bridge. Shares only read services
with the running stack. The private snapshot service gets a unique ROS name.
"""
import subprocess
import tempfile
from pathlib import Path
from unittest.mock import patch
from uuid import uuid4

import yaml
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import AllowedCollisionEntry, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rc10_examples.client import RC10

import composite_preview_live
import composite_snapshot_live


def main():
    name = "contact_test_" + uuid4().hex[:12]
    root = Path("/ws/src")
    urdf = subprocess.check_output(["xacro", str(root / "rc10_description/urdf/rc10.urdf.xacro"),
                                    "mode:=sim"], text=True)
    srdf = (root / "rc10_moveit_config/config/rc10.srdf").read_text()
    assert 'link name="left_finger_pad"' in urdf
    with tempfile.TemporaryDirectory() as d:
        params = Path(d) / "robot.yaml"
        params.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
            "robot_description": urdf, "robot_description_semantic": srdf}}}))
        exe = subprocess.check_output(["ros2", "pkg", "prefix", "rc10_collision_snapshot"], text=True).strip()
        proc = subprocess.Popen([exe + "/lib/rc10_collision_snapshot/check_snapshot", "--ros-args",
                                 "-r", "__node:=" + name, "-r", "/rc10/check_snapshot:=/" + name,
                                 "--params-file", str(params)], cwd=d)
        def route(kind, path, request):
            if path not in ("/rc10/check_snapshot", "/get_planning_scene", "/compute_fk"):
                raise AssertionError(f"unapproved test service: {path}")
            if path == "/rc10/check_snapshot":
                # The live scene may have come from the pre-split model. Install
                # exactly its three new SRDF self-entries on this request only.
                acm = request.scene.allowed_collision_matrix
                for a, b in (("left_finger", "left_finger_pad"), ("right_finger", "right_finger_pad"),
                             ("left_finger_pad", "right_finger_pad")):
                    for link in (a, b):
                        if link not in acm.entry_names:
                            acm.entry_names.append(link)
                            for row in acm.entry_values:
                                row.enabled.append(False)
                            acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
                    i, j = acm.entry_names.index(a), acm.entry_names.index(b)
                    acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = True
                path = "/" + name
            return path

        class Reader(RC10):
            """No subscriptions, action clients, executor threads, or mutating service paths."""
            def __init__(self, use_sim_time=True):
                Node.__init__(self, "reader_" + uuid4().hex[:12])
                self.service_clients = {}

            def call(self, kind, path, request):
                path = route(kind, path, request)
                if path not in self.service_clients:
                    self.service_clients[path] = self.create_client(kind, path)
                client = self.service_clients[path]
                assert client.wait_for_service(timeout_sec=15), path
                future = client.call_async(request)
                rclpy.spin_until_future_complete(self, future, timeout_sec=20.)
                assert future.done(), path
                return future.result()

            def get_robot_state(self):
                components = PlanningSceneComponents(components=PlanningSceneComponents.ROBOT_STATE)
                return self.call(GetPlanningScene, "/get_planning_scene",
                                 GetPlanningScene.Request(components=components)).scene.robot_state

            def close(self):
                self.destroy_node()

        try:
            with patch.object(composite_snapshot_live, "RC10", Reader), patch.object(composite_preview_live, "RC10", Reader):
                composite_snapshot_live.main()
                composite_preview_live.main()
        finally:
            proc.terminate()
            proc.wait(timeout=10)


if __name__ == "__main__":
    main()
