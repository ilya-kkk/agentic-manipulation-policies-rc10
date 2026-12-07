"""Episode cancel, stale gripper plans, and explicit refusal below 0.5 mm.

This file matches the wired classifier. It was not re-run against the live
simulator after the threshold moved from 2 mm to 0.5 mm. The old
artifacts/gate-02/result.json log stays as the record of that earlier run.
"""
import time

import rclpy
from rclpy.duration import Duration as TimeDuration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from bridge_http import Session
from rc10_examples.client import RC10

failures = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else f" — {detail}"), flush=True)
    if not cond:
        failures.append(name + " " + str(detail))


def tcp_of(tf):
    got = tf.lookup_transform("world", "tcp", Time(), timeout=TimeDuration(seconds=2.0))
    t = got.transform.translation
    return (t.x, t.y, t.z)


def observe(session):
    for _ in range(8):
        code, body = session.call("GET", "/api/agent/observation")
        if code == 200 and "robot" in body:
            return body
        time.sleep(0.25)
    raise RuntimeError("no observation")


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    tf = Buffer()
    TransformListener(tf, robot, spin_thread=False)
    time.sleep(0.4)
    session = Session("gate 2")
    try:
        session.call("POST", "/api/gripper", {"closed": False})
        small_motions(session)
        stale_gripper(session, robot, tf)
        agent_stop_then_continue(session, tf)
        dashboard_blocks_the_episode(session)
    finally:
        try:
            session.control("POST", "/_episode/cancel", {})
        except Exception:
            pass
        robot.close()
        rclpy.shutdown()
    print("failures", len(failures), flush=True)
    return 1 if failures else 0


def small_motions(session):
    tcp = observe(session)["robot"]["tcp_pose"]

    def at(dx, dy, dz):
        return {"t": 1.5, "pos": [tcp[0] + dx, tcp[1] + dy, tcp[2] + dz], "quat": list(tcp[3:7]), "gripper": 0}

    _, body = session.call("POST", "/api/plan/preview", {"waypoints": [at(0.0002, 0, 0)], "motion_mode": "cartesian"})
    check("PLAN-005 0.2 mm refused", body.get("ok") is False and body.get("plan_id") is None
          and "below" in (body.get("message") or ""), body.get("message"))
    for name, wp in (("0.5 mm", at(0.0005, 0, 0)), ("1 mm", at(0.001, 0, 0))):
        _, body = session.call("POST", "/api/plan/preview", {"waypoints": [wp], "motion_mode": "cartesian"})
        check("PLAN-005 " + name + " planned", body.get("ok") is True, body.get("message"))
    _, body = session.call("POST", "/api/plan/preview", {"waypoints": [at(0, 0.005, 0)], "motion_mode": "cartesian"})
    check("PLAN-005 5 mm planned", body.get("ok") is True, body.get("message"))


def stale_gripper(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    stay = {"t": 1.0, "pos": tcp[:3], "quat": list(tcp[3:7]), "gripper": 1}
    _, grip = session.call("POST", "/api/plan/preview", {"waypoints": [stay], "motion_mode": "cartesian"})
    check("PLAN-001 preview", grip.get("ok") is True, grip.get("message"))
    if not grip.get("ok"):
        return
    start = tcp_of(tf)
    move = {"t": 2.5, "pos": [tcp[0], tcp[1] - 0.05, tcp[2]], "quat": list(tcp[3:7]), "gripper": 0}
    _, arm = session.call("POST", "/api/plan/preview", {"waypoints": [move], "motion_mode": "cartesian"})
    if not arm.get("ok"):
        move["pos"][2] -= 0.04
        _, arm = session.call("POST", "/api/plan/preview", {"waypoints": [move], "motion_mode": "cartesian"})
    check("PLAN-001 move", arm.get("ok") is True, arm.get("message"))
    if not arm.get("ok"):
        return
    session.call("POST", "/api/plan/execute", {"plan_id": arm["plan_id"], "waypoints": [move], "motion_mode": "cartesian"})
    before = observe(session)["robot"]["gripper_gap_m"]
    code, done = session.call("POST", "/api/plan/execute", {
        "plan_id": grip["plan_id"], "waypoints": [stay], "motion_mode": "cartesian"})
    after = observe(session)["robot"]["gripper_gap_m"]
    check("PLAN-001 stale gripper refused", code >= 400 and "changed since planning" in done.get("message", ""),
          done.get("message"))
    check("PLAN-001 fingers stayed", abs(before - after) < 0.01, (before, after))
    # Put the hand back near the start so later tests have room.
    back = {"t": 2.5, "pos": list(start), "quat": list(tcp[3:7]), "gripper": 0}
    _, home = session.call("POST", "/api/plan/preview", {"waypoints": [back], "motion_mode": "cartesian"})
    if home.get("ok"):
        session.call("POST", "/api/plan/execute", {"plan_id": home["plan_id"], "waypoints": [back], "motion_mode": "cartesian"})


def agent_stop_then_continue(session, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    wp = {"t": 6.0, "pos": [tcp[0], tcp[1] - 0.08, tcp[2]], "quat": list(tcp[3:7]), "gripper": 0}
    _, body = session.call("POST", "/api/plan/preview", {"waypoints": [wp], "motion_mode": "cartesian"})
    if not body.get("ok"):
        wp["pos"] = [tcp[0], tcp[1], tcp[2] - 0.06]
        _, body = session.call("POST", "/api/plan/preview", {"waypoints": [wp], "motion_mode": "cartesian"})
    check("STOP-008 preview", body.get("ok") is True, body.get("message"))
    if not body.get("ok"):
        return
    import threading
    box = {}

    def run():
        box["result"] = session.call("POST", "/api/plan/execute", {
            "plan_id": body["plan_id"], "waypoints": [wp], "motion_mode": "cartesian"}, timeout=20)

    thread = threading.Thread(target=run)
    thread.start()
    time.sleep(0.8)
    code, stopped = session.call("POST", "/api/stop", {})
    thread.join(timeout=15)
    check("STOP-008 agent stop", code == 200 and stopped.get("status") == "RUNNING", stopped)
    nxt = {"t": 2.0, "pos": tcp[:3], "quat": list(tcp[3:7]), "gripper": 0}
    _, again = session.call("POST", "/api/plan/preview", {"waypoints": [nxt], "motion_mode": "cartesian"})
    ran = False
    if again.get("ok"):
        code, done = session.call("POST", "/api/plan/execute", {
            "plan_id": again["plan_id"], "waypoints": [nxt], "motion_mode": "cartesian"})
        ran = code == 200 and done.get("ok") is True
    check("STOP-008 continued in the same episode", ran, again.get("message"))


def dashboard_blocks_the_episode(session):
    code, cancelled = session.control("POST", "/_episode/cancel", {})
    check("STOP-007 cancel", code == 200 and cancelled.get("status") == "CANCELLED", cancelled)
    tcp = [0.6, 0.0, 0.4]
    code, refused = session.call("POST", "/api/plan/preview", {"waypoints": [
        {"t": 1, "pos": tcp, "quat": [0, 1, 0, 0], "gripper": 0}], "motion_mode": "cartesian"})
    check("STOP-007 old token refused", code in (403, 410), refused)


if __name__ == "__main__":
    raise SystemExit(main())
