"""Closed paths, gripper-only waypoints, hold, and phase start states.

Thresholds below were fixed before the run. Distances are metres. Joint errors are radians.
"""
import json
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration as TimeDuration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener

from bridge_http import Session
from rc10_examples.client import ARM, RC10

GOAL_LOG = Path("/tmp/rc10-controller-goals.jsonl")
TRAVEL_M = 0.040
BACK_M = 0.015
JOINT_RAD = 0.05
OFFSETS = ((0, -0.05, 0), (0, 0, -0.04), (0, 0.05, 0), (-0.04, 0, 0), (0.05, 0, 0))
SMALL = ((0, 0.008, 0), (0, -0.008, 0), (0, 0, -0.008), (0.008, 0, 0))

failures = []
measured = {}


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else f" — {detail}"), flush=True)
    if not cond:
        failures.append({"name": name, "detail": str(detail)})


def arm_of(robot):
    state = robot.get_robot_state()
    pos = dict(zip(state.joint_state.name, state.joint_state.position))
    return [float(pos[name]) for name in ARM]


def tcp_of(tf):
    got = tf.lookup_transform("world", "tcp", Time(), timeout=TimeDuration(seconds=2.0))
    t = got.transform.translation
    r = got.transform.rotation
    return (t.x, t.y, t.z, r.w, r.x, r.y, r.z)


def dist(a, b):
    return float(np.linalg.norm(np.asarray(a[:3]) - np.asarray(b[:3])))


def arm_error(got, want):
    return max(abs(a - b) for a, b in zip(got, want))


def observe(session):
    last = None
    for _ in range(8):
        code, body = session.call("GET", "/api/agent/observation")
        if code == 200 and "robot" in body:
            return body
        last = body
        time.sleep(0.25)
    raise RuntimeError(last)


def waypoint(tcp, offset, seconds, gripper=0, quat=None):
    return {
        "t": seconds,
        "pos": [tcp[i] + offset[i] for i in range(3)],
        "quat": list(tcp[3:7] if quat is None else quat),
        "gripper": gripper,
    }


def preview(session, waypoints):
    return session.call("POST", "/api/plan/preview", {"waypoints": waypoints, "motion_mode": "cartesian"})


def execute(session, waypoints, plan):
    return session.call("POST", "/api/plan/execute", {
        "plan_id": plan["plan_id"], "waypoints": waypoints, "motion_mode": "cartesian"})


def watch(robot, fn):
    seen = []
    flag = threading.Event()

    def loop():
        while not flag.is_set():
            try:
                seen.append(arm_of(robot))
            except Exception:
                pass
            time.sleep(0.05)

    thread = threading.Thread(target=loop)
    thread.start()
    try:
        return fn(), seen
    finally:
        flag.set()
        thread.join()


def goals():
    if not GOAL_LOG.is_file():
        return []
    return [json.loads(line) for line in GOAL_LOG.read_text().splitlines() if line.strip()]


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    tf = Buffer()
    TransformListener(tf, robot, spin_thread=False)
    out = Path("/ws/artifacts/motion-closed")
    out.mkdir(parents=True, exist_ok=True)
    try:
        time.sleep(0.4)
        session = Session("closed path")
        session.call("POST", "/api/gripper", {"closed": False})
        closed_translation(session, robot, tf)
        closed_rotation(session, robot, tf)
        small_motion(session, robot, tf)
        true_hold(session, robot)
        gripper_only(session, robot)
        phases(session, robot, tf)
    finally:
        try:
            session.call("POST", "/api/gripper", {"closed": False})
        except Exception:
            pass
        (out / "result.json").write_text(json.dumps({"failures": failures, "measured": measured}, indent=2) + "\n")
        robot.close()
        rclpy.shutdown()
    print("failures", len(failures), flush=True)
    return 1 if failures else 0


def reachable_offset(session, tcp, gripper=0):
    last = {}
    for offset in OFFSETS:
        item = waypoint(tcp, offset, 3.0, gripper)
        _, last = preview(session, [item])
        if last.get("ok"):
            return offset, item, last
    return None, None, last


def closed_translation(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    start = tcp_of(tf)
    offset, _, probe = reachable_offset(session, tcp)
    check("MOTION-001 offset", offset is not None, probe.get("message"))
    if offset is None:
        return
    waypoints = [waypoint(tcp, offset, 2.5), waypoint(tcp, (0, 0, 0), 5.0)]
    GOAL_LOG.write_text("")
    _, body = preview(session, waypoints)
    check("MOTION-001 preview", body.get("ok") is True and any(
        np.linalg.norm(np.asarray(row[:3]) - np.asarray(waypoints[0]["pos"])) < 0.02 for row in body.get("tcp_planned") or []),
        body.get("message"))
    if not body.get("ok"):
        return
    (result, seen) = watch(robot, lambda: execute(session, waypoints, body))
    code, done = result
    kinds = [item.get("kind") for item in done.get("dispatched") or []]
    check("MOTION-001 executed", code == 200 and done.get("ok") and "arm" in kinds, done.get("message"))
    if not done.get("ok"):
        return
    sent = [row for row in goals() if row["names"] == list(ARM)]
    check("MOTION-001 controller goal", len(sent) == 1, sent)
    if sent:
        worst = max(arm_error(point, want) for point, want in zip(sent[0]["positions"], body["q"]))
        measured["MOTION-001-goal"] = {"points": len(sent[0]["positions"]), "joint_rad": worst}
        check("MOTION-001 goal matches preview", worst < 1e-4, worst)
    peak = max(dist(sample, start) for sample in [start] + [tcp_of(tf)])
    # The arm samples are joints; use the planned far pose against the live TCP history via joint error.
    far_q = body["q"][min(range(len(body["t"])), key=lambda i: abs(body["t"][i] - 2.5))]
    closest = min(arm_error(sample, far_q) for sample in seen) if seen else 9
    end = tcp_of(tf)
    end_q = arm_of(robot)
    measured["MOTION-001"] = {
        "closest_far_joint_rad": closest,
        "return_m": dist(end, start),
        "return_joint_rad": arm_error(end_q, body["q"][-1]),
        "peak_note": peak,
    }
    check("MOTION-001 reached the far pose", closest <= JOINT_RAD, closest)
    check("MOTION-001 returned", dist(end, start) <= BACK_M and arm_error(end_q, body["q"][0]) <= JOINT_RAD,
          measured["MOTION-001"])


def turned(quat_wxyz, radians):
    base = Rotation.from_quat(np.asarray(quat_wxyz)[[1, 2, 3, 0]])
    out = (Rotation.from_rotvec([0, 0, radians]) * base).as_quat()
    return [float(out[3]), float(out[0]), float(out[1]), float(out[2])]


def closed_rotation(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    start = tcp_of(tf)
    quat = turned(tcp[3:7], 0.35)
    waypoints = [waypoint(tcp, (0, 0, 0), 2.5, quat=quat), waypoint(tcp, (0, 0, 0), 5.0)]
    _, body = preview(session, waypoints)
    if not body.get("ok"):
        quat = turned(tcp[3:7], 0.2)
        waypoints = [waypoint(tcp, (0, 0, 0), 2.5, quat=quat), waypoint(tcp, (0, 0, 0), 5.0)]
        _, body = preview(session, waypoints)
    check("MOTION-002 preview", body.get("ok") is True, body.get("message"))
    if not body.get("ok"):
        return
    (result, seen) = watch(robot, lambda: execute(session, waypoints, body))
    code, done = result
    check("MOTION-002 executed", code == 200 and done.get("ok"), done.get("message"))
    if not done.get("ok"):
        return
    far_q = body["q"][min(range(len(body["t"])), key=lambda i: abs(body["t"][i] - 2.5))]
    closest = min(arm_error(sample, far_q) for sample in seen) if seen else 9
    end = tcp_of(tf)
    # Orientation change is the angle between the far planned quat and the start quat.
    far_quat = body["tcp_fk"][min(range(len(body["t"])), key=lambda i: abs(body["t"][i] - 2.5))][3:]
    swing = float((Rotation.from_quat(np.asarray(far_quat)[[1, 2, 3, 0]])
                   * Rotation.from_quat(np.asarray(start[3:])[[1, 2, 3, 0]]).inv()).magnitude())
    measured["MOTION-002"] = {"closest_joint_rad": closest, "planned_swing_rad": swing, "return_m": dist(end, start)}
    check("MOTION-002 orientation changed", swing >= 0.15 and closest <= JOINT_RAD, measured["MOTION-002"])
    check("MOTION-002 orientation returned", dist(end, start) <= BACK_M, dist(end, start))


def small_motion(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    start = tcp_of(tf)
    item = body = None
    for offset in SMALL:
        item = waypoint(tcp, offset, 2.0)
        _, body = preview(session, [item])
        if body.get("ok"):
            break
    check("MOTION-003 preview", body and body.get("ok") is True, body.get("message") if body else "no pose")
    if not body or not body.get("ok"):
        return
    code, done = execute(session, [item], body)
    end = tcp_of(tf)
    moved = dist(end, start)
    measured["MOTION-003"] = {"moved_m": moved, "kinds": [item.get("kind") for item in done.get("dispatched") or []]}
    check("MOTION-003 small move was executed", code == 200 and done.get("ok") and moved >= 0.004 and "arm" in measured["MOTION-003"]["kinds"],
          measured["MOTION-003"])


def true_hold(session, robot):
    tcp = observe(session)["robot"]["tcp_pose"]
    before = arm_of(robot)
    item = waypoint(tcp, (0, 0, 0), 1.2)
    _, body = preview(session, [item])
    check("MOTION-004 preview", body.get("ok") is True, body.get("message"))
    if not body.get("ok"):
        return
    started = time.monotonic()
    code, done = execute(session, [item], body)
    elapsed = time.monotonic() - started
    after = arm_of(robot)
    kinds = [item.get("kind") for item in done.get("dispatched") or []]
    measured["MOTION-004"] = {"elapsed_s": elapsed, "joint_rad": arm_error(before, after), "kinds": kinds}
    check("MOTION-004 held without moving", code == 200 and done.get("ok") and "hold" in kinds and "arm" not in kinds
          and arm_error(before, after) < 0.02 and elapsed >= 0.8, measured["MOTION-004"])
    # Cancel a longer hold.
    item = waypoint(tcp, (0, 0, 0), 4.0)
    _, body = preview(session, [item])
    box = {}

    def run():
        box["result"] = execute(session, [item], body)

    thread = threading.Thread(target=run)
    thread.start()
    time.sleep(0.4)
    session.control("POST", "/api/stop", {})
    thread.join(timeout=10)
    code, done = box.get("result", (0, {}))
    measured["MOTION-006"] = {"code": code, "message": done.get("message")}
    check("MOTION-006 hold cancelled", code >= 400 and "cancelled" in done.get("message", ""), done.get("message"))


def gripper_only(session, robot):
    tcp = observe(session)["robot"]["tcp_pose"]
    before = arm_of(robot)
    item = waypoint(tcp, (0, 0, 0), 1.0, gripper=1)
    _, body = preview(session, [item])
    check("MOTION-005 preview", body.get("ok") is True, body.get("message"))
    if not body.get("ok"):
        return
    code, done = execute(session, [item], body)
    after = arm_of(robot)
    kinds = [item.get("kind") for item in done.get("dispatched") or []]
    _, obs = session.call("GET", "/api/agent/observation")
    gap = obs["robot"]["gripper_gap_m"]
    measured["MOTION-005"] = {"kinds": kinds, "gap_m": gap, "arm_rad": arm_error(before, after),
                              "message": done.get("message")}
    check("MOTION-005 gripper moved", code == 200 and done.get("ok") and "gripper" in kinds and gap < 0.02
          and arm_error(before, after) < 0.02, measured["MOTION-005"])
    session.call("POST", "/api/gripper", {"closed": False})


def phases(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    first = second = None
    body = {}
    for i, left in enumerate(OFFSETS):
        for right in OFFSETS:
            if right == left:
                continue
            waypoints = [
                waypoint(tcp, left, 2.5, 0),
                waypoint(tcp, left, 3.2, 1),
                waypoint(tcp, right, 6.0, 1),
            ]
            _, body = preview(session, waypoints)
            if body.get("ok"):
                first, second = left, right
                break
        if first:
            break
    check("PHASE-001 preview", first is not None, body.get("message"))
    if first is None:
        return
    GOAL_LOG.write_text("")
    (result, seen) = watch(robot, lambda: execute(session, waypoints, body))
    code, done = result
    kinds = [item.get("kind") for item in done.get("dispatched") or []]
    check("PHASE-001 executed", code == 200 and done.get("ok") and kinds == ["arm", "gripper", "arm"], done.get("message"))
    if not done.get("ok"):
        return
    mid_q = body["q"][min(range(len(body["t"])), key=lambda i: abs(body["t"][i] - 2.5))]
    closest = min(arm_error(sample, mid_q) for sample in seen) if seen else 9
    end = tcp_of(tf)
    sent = [row for row in goals() if row["names"] == list(ARM)]
    measured["PHASE-001"] = {
        "kinds": kinds, "mid_joint_rad": closest, "end_m": dist(end, [tcp[i] + second[i] for i in range(3)]),
        "arm_goals": len(sent),
    }
    check("PHASE-001 passed B then reached C", closest <= JOINT_RAD and dist(end, [tcp[i] + second[i] for i in range(3)]) <= BACK_M,
          measured["PHASE-001"])
    check("PHASE-001 two arm goals", len(sent) == 2, len(sent))
    if len(sent) == 2:
        # The second goal must start at the end of the first, not at the original pose.
        gap = arm_error(sent[1]["positions"][0], sent[0]["positions"][-1])
        measured["PHASE-001"]["second_start_rad"] = gap
        check("PHASE-001 second phase starts at B", gap <= JOINT_RAD, gap)
    session.call("POST", "/api/gripper", {"closed": False})


if __name__ == "__main__":
    raise SystemExit(main())
