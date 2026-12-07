"""Read the running MoveIt scene. Do not move the arm or edit the scene.

The shared Compose project rc10_amp keeps Gazebo. This process takes
/tmp/rc10-amp-sim.lock, asks for the octomap and topic info, then deletes
the lock. A missing lock acquisition is not a pass.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

LOCK = "/tmp/rc10-amp-sim.lock"
ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "artifacts" / "manipulation" / "octomap-readonly.json"

PROBE = r"""
import json
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPlanningScene

rclpy.init()
node = Node("rc10_manipulation_readonly")
client = node.create_client(GetPlanningScene, "/get_planning_scene")
if not client.wait_for_service(timeout_sec=15.0):
    print(json.dumps({"ok": False, "reason": "get_planning_scene unavailable"}))
    raise SystemExit(4)
req = GetPlanningScene.Request()
req.components.components = 16 | 32 | 128 | 4
future = client.call_async(req)
rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
if not future.done() or future.result() is None:
    print(json.dumps({"ok": False, "reason": "get_planning_scene timed out"}))
    raise SystemExit(5)
scene = future.result().scene
octree = scene.world.octomap.octomap
data = bytes(octree.data)
print(json.dumps({
    "ok": True,
    "octomap_frame": scene.world.octomap.header.frame_id,
    "octomap_resolution_m": float(octree.resolution),
    "octomap_bytes": len(data),
    "octomap_binary": bool(octree.binary),
    "octomap_id": str(octree.id),
    "cells_present": len(data) > 0,
    "collision_object_ids": sorted(obj.id for obj in scene.world.collision_objects),
    "attached_ids": sorted(item.object.id for item in scene.robot_state.attached_collision_objects),
    "acm_entries": len(scene.allowed_collision_matrix.entry_names),
}))
node.destroy_node()
rclpy.shutdown()
"""


def topic_info():
    command = (
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        "ros2 topic info /camera/points -v && echo '---TF---' && ros2 topic info /tf -v"
    )
    completed = subprocess.run(
        ["docker", "exec", "rc10_amp-amp-bridge-1", "bash", "-lc", command],
        capture_output=True, text=True, timeout=40,
    )
    return completed.returncode, completed.stdout[-4000:], completed.stderr[-2000:]


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    try:
        fd = os.open(LOCK, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
    except FileExistsError:
        print(json.dumps({"ok": False, "reason": "sim lock is held", "lock": LOCK}))
        return 3
    os.write(fd, f"pid={os.getpid()}\nbranch=feature/manipulation\n".encode())
    os.close(fd)
    report = {"lock": LOCK, "moved_arm": False, "applied_scene_diff": False}
    try:
        completed = subprocess.run(
            ["docker", "exec", "-i", "rc10_amp-amp-bridge-1", "bash", "-lc",
             "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && python3 -"],
            input=PROBE, capture_output=True, text=True, timeout=50,
        )
        report["scene_exit_code"] = completed.returncode
        report["scene_stderr"] = completed.stderr[-2000:]
        parsed = None
        for line in reversed(completed.stdout.splitlines()):
            line = line.strip()
            if line.startswith("{"):
                parsed = json.loads(line)
                break
        report["scene"] = parsed
        code, stdout, stderr = topic_info()
        report["topic_exit_code"] = code
        report["topic_stdout"] = stdout
        report["topic_stderr"] = stderr
        OUT.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps({"wrote": str(OUT), "scene_exit_code": completed.returncode, "topic_exit_code": code}))
        if completed.returncode != 0 or parsed is None or not parsed.get("ok"):
            return completed.returncode or 6
        return 0 if code == 0 else code
    finally:
        os.remove(LOCK)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(json.dumps({"ok": False, "reason": type(exc).__name__, "detail": str(exc)[:500]}))
        sys.exit(7)
