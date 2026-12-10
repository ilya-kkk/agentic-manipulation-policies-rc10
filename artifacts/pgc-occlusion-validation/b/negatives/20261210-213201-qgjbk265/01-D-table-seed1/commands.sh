docker compose -p rc10_amp exec -T amp-agent python - < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/reset-robot.stdin.py
docker compose -p rc10_amp exec -T rc10 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && python3 tests/amp_contract/physical_trials.py --ros "$1" "$2"' _ 1 cube_red
docker compose -p rc10_amp exec -T rc10 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && python3 -' < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/robot-before.stdin.py
docker compose -p rc10_amp exec -T amp-bridge python3 - < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/goal-offset.stdin.py
# Concurrent observer: keep stdin open until SDK exits
docker compose -p rc10_amp exec -T rc10 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && python3 -u -c "$1" "$2"' _ '"""Evaluator-only robot readback. Run in rc10; never include this in SDK input."""
import json
import math
import select
import sys
import time
import xml.etree.ElementTree as ET


def sample():
    import rclpy
    from rc10_examples.client import ARM, FINGERS, FINGER_OPEN, RC10

    rclpy.init()
    robot = RC10(use_sim_time=True)
    try:
        js = robot.get_robot_state().joint_state
        values = dict(zip(js.name, js.position))
        target = ET.parse("/ws/src/rc10_moveit_config/config/rc10.srdf").find(
            ".//group_state[@name='"'"'ready'"'"'][@group='"'"'arm'"'"']")
        ready = {j.attrib["name"]: float(j.attrib["value"]) for j in target}
        q = [values[n] for n in ARM]
        fingers = [values[n] for n in FINGERS]
        tcp = robot.get_tcp_pose().pose.position
        return {"q": q, "ready_q": [ready[n] for n in ARM], "fingers": fingers,
                "tcp": [tcp.x, tcp.y, tcp.z],
                "ready_open": all(math.isclose(values[n], ready[n], abs_tol=.01) for n in ARM)
                and all(math.isclose(f, FINGER_OPEN, abs_tol=.001) for f in fingers)}
    finally:
        robot.close()
        rclpy.shutdown()


def watch(target):
    """Append correlated, timestamped truth/TCP/jaw samples during SDK execution."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rc10_examples.client import FINGERS, RC10
    from amp_ros_bridge.gripper_model import jaw_gap

    rclpy.init()
    robot = RC10(use_sim_time=True)
    latest = []

    def record(msg):
        p = msg.pose.position
        latest[:] = [(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                      time.monotonic(), [p.x, p.y, p.z])]

    robot.create_subscription(PoseStamped, f"/truth/{target}", record, 10)
    last_stamp = -1
    try:
        deadline = time.monotonic() + 580
        while time.monotonic() < deadline and not select.select([sys.stdin], [], [], .08)[0]:
            if not latest or latest[0][0] <= last_stamp:
                continue
            stamp, received, obj = latest[0]
            joints = robot.get_robot_state().joint_state
            pos = dict(zip(joints.name, joints.position))
            p = robot.get_tcp_pose().pose.position
            if time.monotonic() - received > .4:
                continue
            print(json.dumps({"sim_ns": stamp, "wall_ns": time.time_ns(),
                              "joint_ns": joints.header.stamp.sec*10**9 + joints.header.stamp.nanosec,
                              "q": [pos[f"joint_{i}"] for i in range(1, 7)],
                              "fingers": [pos[n] for n in FINGERS], "object": obj, "tcp": [p.x, p.y, p.z],
                              "gap": jaw_gap([pos[n] for n in FINGERS])[0]}), flush=True)
            last_stamp = stamp
    finally:
        robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) > 1:
        watch(sys.argv[1])
    else:
        print(json.dumps(sample(), allow_nan=False))
' cube_red
docker compose -p rc10_amp exec -T amp-bridge python3 -u -c '
import json, os, select, sys, time
from pathlib import Path
p = Path('"'"'/tmp/rc10-controller-goals.jsonl'"'"')
offset = int(sys.argv[1])
print(json.dumps({'"'"'ready'"'"': True}), flush=True)
while True:
    if p.exists():
        with p.open('"'"'rb'"'"') as f:
            f.seek(offset)
            for line in f:
                if not line.endswith(b'"'"'\n'"'"'): break
                print(json.dumps({'"'"'wall_ns'"'"':time.time_ns(), '"'"'names'"'"':json.loads(line)['"'"'names'"'"']}), flush=True)
                offset += len(line)
    if select.select([sys.stdin], [], [], .01)[0]: break
' 160533
docker compose -p rc10_amp exec -T amp-agent python - < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/sdk.stdin.py
docker compose -p rc10_amp exec -T rc10 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && python3 tests/amp_contract/physical_trials.py --ros "$1" "$2"' _ 0 cube_red
docker compose -p rc10_amp exec -T rc10 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && python3 -' < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/robot-after.stdin.py
docker compose -p rc10_amp exec -T amp-bridge python3 - < /home/user/Documents/ChatGPT/rc10_amp/artifacts/pgc-occlusion-validation/b/negatives/20261210-213201-qgjbk265/01-D-table-seed1/goals.stdin.py
