"""Stop the arm after it has actually started moving. A cancel before motion does not count."""
import threading
import time

import rclpy
from rclpy.duration import Duration as TimeDuration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from bridge_http import Session
from rc10_examples.client import RC10

OFFSETS = ((0, -0.10, 0), (0, -0.08, 0), (0, 0, -0.08), (-0.08, 0, 0), (0, 0.08, 0))
MIN_MOVED_M = 0.015
MIN_REMAINING_M = 0.03


def dist(a, b):
    return sum((a[i] - b[i]) ** 2 for i in range(3)) ** 0.5


def tcp_of(tf):
    got = tf.lookup_transform("world", "tcp", Time(), timeout=TimeDuration(seconds=2.0))
    t = got.transform.translation
    return (t.x, t.y, t.z)


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    tf = Buffer()
    TransformListener(tf, robot, spin_thread=False)
    time.sleep(0.4)
    session = Session("stop during motion")
    try:
        obs = None
        for _ in range(8):
            _, obs = session.call("GET", "/api/agent/observation")
            if "robot" in obs:
                break
            time.sleep(0.25)
        tcp = obs["robot"]["tcp_pose"]
        chosen = body = None
        for offset in OFFSETS:
            item = {"t": 8.0, "pos": [tcp[i] + offset[i] for i in range(3)], "quat": list(tcp[3:7]), "gripper": 0}
            _, body = session.call("POST", "/api/plan/preview", {"waypoints": [item], "motion_mode": "cartesian"})
            if body.get("ok"):
                chosen = item
                break
        if chosen is None:
            print("FAIL STOP-001 preview —", body.get("message") if body else "none", flush=True)
            return 1
        start = tcp_of(tf)
        box = {}

        def run():
            box["result"] = session.call("POST", "/api/plan/execute", {
                "plan_id": body["plan_id"], "waypoints": [chosen], "motion_mode": "cartesian"}, timeout=30)

        thread = threading.Thread(target=run)
        thread.start()
        moved = 0.0
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            moved = dist(tcp_of(tf), start)
            if moved >= MIN_MOVED_M:
                break
            time.sleep(0.05)
        _, stopped = session.control("POST", "/api/stop", {})
        thread.join(timeout=20)
        end = tcp_of(tf)
        goal = chosen["pos"]
        code, done = box.get("result", (0, {}))
        remaining = dist(end, goal)
        print(f"moved_m {moved:.4f} remaining_m {remaining:.4f} stop {stopped} result {code} {done.get('message')}", flush=True)
        ok = (moved >= MIN_MOVED_M and remaining >= MIN_REMAINING_M
              and (stopped.get("cancelled") is True or "cancel" in (done.get("message") or "").lower()))
        print("PASS STOP-001" if ok else "FAIL STOP-001", flush=True)
        return 0 if ok else 1
    finally:
        robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
