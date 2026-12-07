"""Milestone 1 gate. Thresholds below were fixed before the run.

A reached pose is a TCP error of at most 15 mm and an arm joint error of at most
0.05 rad, on a move of at least 40 mm. An 8 mm out-and-back move does not count.
"""
import json
import threading
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from rclpy.duration import Duration as TimeDuration
from rclpy.serialization import serialize_message
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from bridge_http import Session
from rc10_examples.client import ARM, RC10, RobotTrajectory, box

POSITION_LIMIT_M = 0.015
JOINT_LIMIT_RAD = 0.05
# The intermediate configuration has to be a different arm pose, and a measured
# sample has to land much closer to it than the start was.
DISTINCT_RAD = 0.04
MIN_TRAVEL_M = 0.040
OFFSETS = ((0, 0, 0.05), (0.05, 0, 0), (0, 0.05, 0), (0, -0.05, 0), (-0.05, 0, 0))

failures = []
measured = {}


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else f" — {detail}"), flush=True)
    if not cond:
        failures.append({"name": name, "detail": str(detail)})


def arm_of(state):
    pos = dict(zip(state.joint_state.name, state.joint_state.position))
    return [float(pos[name]) for name in ARM]


def trajectory_from(start, delta_joint, delta):
    traj = RobotTrajectory()
    path = traj.joint_trajectory
    path.joint_names = list(ARM)
    goal = list(start)
    goal[delta_joint] += delta
    for index, row in enumerate((start, goal)):
        point = JointTrajectoryPoint(positions=[float(v) for v in row])
        point.time_from_start = Duration(sec=index, nanosec=0)
        path.points.append(point)
    return traj


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    tf = Buffer()
    TransformListener(tf, robot, spin_thread=False)
    out = Path("/ws/artifacts/motion-gate")
    out.mkdir(parents=True, exist_ok=True)
    try:
        time.sleep(0.4)
        try:
            robot.remove("post")
        except Exception:
            pass
        time.sleep(0.3)
        mutation(robot)
        session = Session("motion gate")
        move_a_to_b(session, robot, tf)
        move_a_to_c(session, robot, tf)
        select_plan(session, robot, tf)
        reject_stale(session, robot)
        gripper_change(session, robot)
        scene_changes(session, robot)
        stationary(session, robot)
        concurrent(session)
        other_episode(session)
        cancel_motion(session, robot, tf)
    finally:
        for name in ("gate_box", "gate_far", "gate_held"):
            try:
                robot.detach(name)
            except Exception:
                pass
            try:
                robot.remove(name)
            except Exception:
                pass
        report = {"failures": failures, "measured": measured}
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        robot.close()
        rclpy.shutdown()
    print("failures", len(failures), flush=True)
    return 1 if failures else 0


def mutation(robot):
    state = robot.get_robot_state()
    start = arm_of(state)
    traj = None
    error = None
    for joint, delta in ((5, 0.2), (4, 0.15), (3, -0.15)):
        candidate = trajectory_from(start, joint, delta)
        try:
            robot.validate_path(candidate, state)
        except ValueError as exc:
            error = str(exc)
            continue
        traj = candidate
        break
    check("P0-001 free path exists", traj is not None, error)
    if traj is None:
        return
    before_state = serialize_message(state)
    before_path = serialize_message(traj)
    robot.validate_path(traj, state)
    check("P0-001 state unchanged", serialize_message(state) == before_state, "RobotState bytes differ")
    check("P0-001 trajectory unchanged", serialize_message(traj) == before_path, "trajectory bytes differ")
    pose = robot.get_tcp_pose().pose
    block = Pose()
    block.position.x, block.position.y, block.position.z = pose.position.x, pose.position.y, pose.position.z
    block.orientation.w = 1.0
    robot.apply([box("gate_box", (0.30, 0.30, 0.30), block)])
    time.sleep(0.3)
    refused = False
    try:
        robot.validate_path(traj, state)
    except ValueError as exc:
        refused = "Collision" in str(exc)
        error = str(exc)
    check("P0-001 collision refused", refused, error if not refused else "")
    check("P0-001 state unchanged after refusal", serialize_message(state) == before_state, "mutated on the failing path")
    robot.remove("gate_box")
    time.sleep(0.2)


def tcp_of(robot, tf):
    got = tf.lookup_transform("world", "tcp", Time(), timeout=TimeDuration(seconds=2.0))
    t = got.transform.translation
    return (t.x, t.y, t.z)


def observe(session):
    last = None
    for _ in range(8):
        code, body = session.call("GET", "/api/agent/observation")
        if code == 200 and "robot" in body:
            return body
        last = body
        time.sleep(0.25)
    raise RuntimeError(last)


def waypoint(tcp, offset, seconds):
    return {"t": seconds, "pos": [tcp[i] + offset[i] for i in range(3)], "quat": list(tcp[3:7]), "gripper": 0}


def preview_offset(session, tcp, offsets, seconds):
    for offset in offsets:
        item = waypoint(tcp, offset, seconds)
        code, body = session.call("POST", "/api/plan/preview", {"waypoints": [item], "motion_mode": "cartesian"})
        if body.get("ok"):
            return item, body
    return None, body


def arm_error(got, want):
    return max(abs(a - b) for a, b in zip(got, want))


def dist(a, b):
    return sum((a[i] - b[i]) ** 2 for i in range(3)) ** 0.5


def watch(robot, fn):
    seen = []
    flag = threading.Event()

    def loop():
        while not flag.is_set():
            try:
                seen.append(arm_of(robot.get_robot_state()))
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


def reached(name, robot, tf, target, goal_q, travel_from):
    joints = arm_of(robot.get_robot_state())
    pose = tcp_of(robot, tf)
    pos_err = dist(pose, target)
    joint_err = arm_error(joints, goal_q)
    travel = dist(pose, travel_from)
    measured[name] = {"tcp_m": list(pose), "pos_err_m": pos_err, "joint_err_rad": joint_err, "travel_m": travel}
    check(name + " travel", travel >= MIN_TRAVEL_M, f"travel {travel:.4f} m")
    check(name + " joints", joint_err <= JOINT_LIMIT_RAD, f"joint error {joint_err:.4f} rad")
    check(name + " tcp", pos_err <= POSITION_LIMIT_M, f"tcp error {pos_err * 1000:.1f} mm")
    return joints


def move_a_to_b(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    start = tcp_of(robot, tf)
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    check("P0-002 preview", item is not None, body.get("message"))
    if item is None:
        return
    (result, _seen) = watch(robot, lambda: session.call(
        "POST", "/api/plan/execute",
        {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"}))
    code, done = result
    check("P0-002 execute", code == 200 and done.get("ok") is True, done.get("message"))
    if not done.get("ok"):
        return
    sent = done["dispatched"][0]["positions"]
    check("P0-002 dispatched matches preview", arm_error(sent[-1], body["q"][-1]) < 1e-4, sent[-1])
    reached("P0-002", robot, tf, item["pos"], body["q"][-1], start)


def move_a_to_c(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    start = tcp_of(robot, tf)
    first = second = None
    body = {}
    for i, left in enumerate(OFFSETS):
        for right in OFFSETS[i + 1:]:
            waypoints = [waypoint(tcp, left, 2.0), waypoint(tcp, right, 4.0)]
            code, body = session.call("POST", "/api/plan/preview",
                                      {"waypoints": waypoints, "motion_mode": "cartesian"})
            if body.get("ok"):
                first, second = waypoints
                break
        if first:
            break
    check("P0-003 preview", first is not None, body.get("message"))
    if first is None:
        return
    times = body["t"]
    mid_t = first["t"]
    mid_q = body["q"][min(range(len(times)), key=lambda i: abs(times[i] - mid_t))]
    start_gap = arm_error(mid_q, body["q"][0])
    check("P0-003 middle differs from the start", start_gap > DISTINCT_RAD, start_gap)
    (result, seen) = watch(robot, lambda: session.call(
        "POST", "/api/plan/execute",
        {"plan_id": body["plan_id"], "waypoints": [first, second], "motion_mode": "cartesian"}))
    code, done = result
    check("P0-003 execute", code == 200 and done.get("ok") is True, done.get("message"))
    if not done.get("ok"):
        return
    closest = min(arm_error(sample, mid_q) for sample in seen) if seen else 9
    measured["P0-003-mid"] = closest
    check("P0-003 passed the middle", closest < start_gap * 0.5, f"closest {closest:.4f} rad, start gap {start_gap:.4f}")
    final = arm_of(robot.get_robot_state())
    check("P0-003 did not return to the start", arm_error(final, body["q"][0]) > 0.05, final)
    reached("P0-003", robot, tf, second["pos"], body["q"][-1], start)


def select_plan(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    chosen = []
    last = {}
    for offset in OFFSETS:
        item = waypoint(tcp, offset, 3.0)
        _, last = session.call("POST", "/api/plan/preview", {"waypoints": [item], "motion_mode": "cartesian"})
        if last.get("ok"):
            chosen.append((item, last))
        if len(chosen) == 2:
            break
    check("plan pair preview", len(chosen) == 2, last.get("message"))
    if len(chosen) < 2:
        return
    item_a, plan_a = chosen[0]
    item_b, plan_b = chosen[1]
    code, done = session.call("POST", "/api/plan/execute",
                              {"plan_id": plan_a["plan_id"], "waypoints": [item_a], "motion_mode": "cartesian"})
    check("execute A after preview B", code == 200 and done.get("ok") is True, done.get("message"))
    if not done.get("ok"):
        return
    joints = arm_of(robot.get_robot_state())
    err_a = arm_error(joints, plan_a["q"][-1])
    err_b = arm_error(joints, plan_b["q"][-1])
    measured["select"] = {"err_a": err_a, "err_b": err_b, "executed": done["plan_id"]}
    check("selected plan A", done["plan_id"] == plan_a["plan_id"] and err_a + 0.02 < err_b, measured["select"])
    code, stale = session.call("POST", "/api/plan/execute",
                               {"plan_id": plan_b["plan_id"], "waypoints": [item_b], "motion_mode": "cartesian"})
    check("P0-004 stale start refused", code >= 400 and "changed since planning" in stale.get("message", ""), stale)
    after = arm_of(robot.get_robot_state())
    check("P0-004 arm stayed", arm_error(after, joints) < 0.02, after)


def reject_stale(session, robot):
    code, missing = session.call("POST", "/api/plan/execute",
                                 {"plan_id": "missing-plan", "waypoints": [], "motion_mode": "cartesian"})
    check("unknown plan", code >= 400 and "unknown plan" in missing.get("message", ""), missing)
    # Consumed: the last successful execute in select_plan. Preview a fresh one and execute twice.
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    check("consumed setup", item is not None, body.get("message") if item is None else "")
    if item is None:
        return
    session.call("POST", "/api/plan/execute",
                 {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
    code, again = session.call("POST", "/api/plan/execute",
                               {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
    check("consumed plan", code >= 400 and "consumed" in again.get("message", ""), again)


def gripper_change(session, robot):
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    check("gripper setup", item is not None, body.get("message") if item is None else "")
    if item is None:
        return
    before = arm_of(robot.get_robot_state())
    session.call("POST", "/api/gripper", {"closed": True})
    code, refused = session.call("POST", "/api/plan/execute",
                                 {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
    after = arm_of(robot.get_robot_state())
    check("gripper change refuses the plan", code >= 400 and "gripper" in refused.get("message", ""), refused)
    check("gripper change did not move the arm", arm_error(before, after) < 0.02, arm_error(before, after))
    session.call("POST", "/api/gripper", {"closed": False})


def add_box(robot, name, pose, size):
    shape = Pose()
    shape.position.x, shape.position.y, shape.position.z = pose
    shape.orientation.w = 1.0
    robot.apply([box(name, size, shape)])
    time.sleep(0.3)


def scene_changes(session, robot):
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    check("obstacle setup", item is not None, body.get("message") if item is None else "")
    if item is None:
        return
    before = arm_of(robot.get_robot_state())
    add_box(robot, "gate_box", tuple(item["pos"]), (0.08, 0.08, 0.08))
    try:
        code, refused = session.call("POST", "/api/plan/execute",
                                     {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
        after = arm_of(robot.get_robot_state())
        check("obstacle invalidates the saved path", code >= 400 and "Collision" in refused.get("message", ""), refused)
        check("obstacle did not move the arm", arm_error(before, after) < 0.02, arm_error(before, after))
    finally:
        robot.remove("gate_box")
        time.sleep(0.2)
    item, body = preview_offset(session, observe(session)["robot"]["tcp_pose"], OFFSETS, 3.0)
    if item is None:
        check("revalidate setup", False, body.get("message"))
        return
    add_box(robot, "gate_far", (0.15, 0.42, 0.95), (0.03, 0.03, 0.03))
    try:
        code, done = session.call("POST", "/api/plan/execute",
                                  {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
        same = done.get("ok") and done["dispatched"] and arm_error(
            done["dispatched"][0]["positions"][-1], body["q"][-1]) < 1e-4
        check("far obstacle revalidates the same path", code == 200 and done.get("revalidated") is True and same,
              done.get("message"))
    finally:
        robot.remove("gate_far")
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    if item is None:
        check("attachment setup", False, "no preview")
        return
    held = Pose()
    held.orientation.w = 1.0
    robot.attach(box("gate_held", (0.02, 0.02, 0.02), held, frame="tcp"))
    time.sleep(0.3)
    try:
        code, done = session.call("POST", "/api/plan/execute",
                                  {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
        if done.get("ok"):
            same = arm_error(done["dispatched"][0]["positions"][-1], body["q"][-1]) < 1e-4
            check("attachment keeps the saved path", done.get("revalidated") is True and same, done.get("message"))
        else:
            check("attachment refusal is a collision", "Collision" in done.get("message", ""), done.get("message"))
    finally:
        robot.detach("gate_held")
        robot.remove("gate_held")


def stationary(session, robot):
    tcp = observe(session)["robot"]["tcp_pose"]
    item = waypoint(tcp, (0, 0, 0), 2.0)
    before = arm_of(robot.get_robot_state())
    _, body = session.call("POST", "/api/plan/preview", {"waypoints": [item], "motion_mode": "cartesian"})
    check("stationary preview", body.get("ok") is True, body.get("message"))
    if not body.get("ok"):
        return
    _, done = session.call("POST", "/api/plan/execute",
                           {"plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
    after = arm_of(robot.get_robot_state())
    check("stationary execute does not move", done.get("ok") is True and arm_error(before, after) < 0.02
          and not any(item.get("kind") == "arm" for item in done.get("dispatched") or []),
          {"message": done.get("message"), "moved": arm_error(before, after)})


def concurrent(session):
    tcp = observe(session)["robot"]["tcp_pose"]
    chosen = []
    last = {}
    for offset in OFFSETS:
        item = waypoint(tcp, offset, 3.0)
        _, last = session.call("POST", "/api/plan/preview", {"waypoints": [item], "motion_mode": "cartesian"})
        if last.get("ok"):
            chosen.append((item, last))
        if len(chosen) == 2:
            break
    check("concurrent setup", len(chosen) == 2, last.get("message"))
    if len(chosen) < 2:
        return
    results = []

    def run(item, plan):
        code, body = session.call("POST", "/api/plan/execute", {
            "plan_id": plan["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
        results.append((code, body.get("ok"), body.get("message")))

    threads = [threading.Thread(target=run, args=pair) for pair in chosen]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=30)
    codes = [item[0] for item in results]
    measured["concurrent"] = results
    check("concurrent execute", codes.count(200) == 1 and 409 in codes, results)


def other_episode(session):
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 3.0)
    check("episode setup", item is not None, body.get("message") if item is None else "")
    if item is None:
        return
    code, begun = session.control("POST", "/_episode/begin", {"instruction": "other episode"})
    check("new episode", code == 200, begun)
    code, refused = session.control("POST", "/api/plan/execute", {
        "plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"})
    # The new episode token is what the bridge now checks, even on the control route.
    session.token = begun.get("token", session.token)
    session.root = f"{session.base}/s/{session.token}"
    check("other episode refused", code >= 400 and "another episode" in refused.get("message", ""), refused)


def cancel_motion(session, robot, tf):
    tcp = observe(session)["robot"]["tcp_pose"]
    item, body = preview_offset(session, tcp, OFFSETS, 8.0)
    check("cancel setup", item is not None, body.get("message") if item is None else "")
    if item is None:
        return
    start = tcp_of(robot, tf)
    box = {}

    def run():
        code, done = session.call("POST", "/api/plan/execute", {
            "plan_id": body["plan_id"], "waypoints": [item], "motion_mode": "cartesian"}, timeout=30)
        box["code"] = code
        box["done"] = done

    thread = threading.Thread(target=run)
    thread.start()
    deadline = time.time() + 4
    while time.time() < deadline:
        _, tele = session.control("GET", "/api/dashboard/telemetry")
        if tele.get("activity") == "executing":
            break
        time.sleep(0.05)
    _, stopped = session.control("POST", "/api/stop", {})
    thread.join(timeout=20)
    end = tcp_of(robot, tf)
    measured["cancel"] = {"stop": stopped, "result": box.get("done"), "moved_m": dist(start, end),
                          "remaining_m": dist(end, item["pos"])}
    check("cancel stopped short of the goal", dist(end, item["pos"]) > 0.03, measured["cancel"])


if __name__ == "__main__":
    raise SystemExit(main())
