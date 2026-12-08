"""Code sent to Apple's amp1_basic bwrap kernel. No evaluator or world inputs."""
import json
import threading
import time

import numpy as np
from robolab_harness.geometry import top_down, waypoint

EVENT_FILE = None


def event(stage, **fields):
    line = json.dumps({"stage": stage, "wall_ns": time.time_ns(), **fields}, default=lambda v: v.tolist())
    if EVENT_FILE:
        with open(EVENT_FILE, "a") as out:
            print(line, file=out)
    print("COMPOSITE " + line, flush=True)


def detect(obs, color, container=False):
    found = []
    for obj in obs["objects"]:
        if not obj.get("aabb"):
            continue
        lo, hi = np.array(obj["aabb"], dtype=float)
        size = hi - lo
        rgb = np.asarray(obj["color"], dtype=float)
        channel = {"red": 0, "green": 1, "blue": 2}[color]
        if (color not in obj["label"].split("·")[0].lower()
                and rgb[channel] < max(np.delete(rgb, channel)) + 25):
            continue
        if not np.all(np.isfinite(size)) or min(size) <= 0:
            continue
        if (min(size[:2]) >= .11 if container else max(size) <= .10 and min(size[:2]) >= .015):
            found.append((obj.get("n_points") or 0, obj["id"], lo, hi))
    if not found:
        raise RuntimeError(f"No measured {color} {'bin' if container else 'cube'}")
    _, oid, lo, hi = max(found, key=lambda x: (x[0], x[1]))
    if not container:
        raw = ep.object_points(oid)
        points = np.asarray(raw[0] if isinstance(raw, tuple) else raw, dtype=float)[:, :3]
        if len(points) >= 100:
            lo, hi = np.percentile(points, [2, 98], axis=0)
    event("geometry", id=oid, lo=lo, hi=hi)
    return oid, lo, hi


def preview(ep, label, rows):
    t = 0.
    waypoints = []
    for duration, pose, closed in rows:
        t += duration
        waypoints.append(waypoint(t, pose, gripper=int(closed)))
    event("request", label=label, waypoints=waypoints)
    p = ep.preview(waypoints, interp="minjerk")
    event("preview", label=label, **{k: p.get(k) for k in (
        "ok", "plan_id", "issues", "diagnostics", "min_duration")})
    return p


def execute(ep, label, p):
    if not p.get("ok") or not p.get("plan_id"):
        raise RuntimeError(f"refused {label}: {p.get('issues')}")
    reply = ep.execute(p)
    obs = completed(reply, "execute")
    event("execute", label=label, plan_id=p["plan_id"], tcp=obs["robot"]["tcp_pose"],
          held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))
    return obs


def completed(reply, kind):
    chunk = reply.get("last_chunk") or {}
    if not (reply.get("ok") is True and chunk.get("status") == "done" and chunk.get("kind") == kind):
        raise RuntimeError(f"{kind} unsuccessful: {chunk} / {reply.get('message')}")
    return reply["observation"]


def stop_during(ep, p, phase, start, grasp, bin_xy):
    if not p.get("ok") or not p.get("plan_id"):
        raise RuntimeError(f"{phase} never reached: compound preview refused")
    errors = []

    def run_motion():
        try:
            result = ep.execute(p, wait=False)  # bridge route blocks until execution terminates
            errors.append(str(result.get("message")) if not result.get("ok") else "completed")
        except Exception as exc:
            errors.append(str(exc))

    worker = threading.Thread(target=run_motion)
    worker.start()
    seen = False
    try:
        deadline = time.monotonic() + 150
        while worker.is_alive() and time.monotonic() < deadline:
            obs = ep.observe()
            robot = obs["robot"]
            if phase == "close" and robot["gripper_cmd"] == 1 and robot["gripper_gap_m"] >= .049:
                # observe() may reuse a synchronized camera capture; ask for an actual new sample.
                obs = ep.wait("frame", timeout_s=3, after_seq=obs["frame_seq"])
                robot = obs["robot"]
            tcp = np.array(ep.fk()["tcp_pose"][:3])
            near = np.linalg.norm(tcp[:2] - grasp[:2]) < .02
            state = (obs.get("held") or {}).get("state")
            gap = robot["gripper_gap_m"]
            seen = {"approach": np.linalg.norm(tcp-start) > .005 and tcp[2] > grasp[2]+.06 and gap > .048,
                    "close": near and abs(tcp[2]-grasp[2]) < .012 and robot["gripper_cmd"] == 1
                             and gap < .049 and state != "HOLDING_CONFIRMED",
                    "postgrasp": near and state in ("GRASP_CANDIDATE", "HOLDING_CONFIRMED")
                                 and tcp[2] > grasp[2]+.006,
                    "transfer": state == "HOLDING_CONFIRMED" and not near
                                and np.linalg.norm(tcp[:2]-bin_xy) > .03}[phase]
            if seen and worker.is_alive():
                event("stop_requested", phase=phase, tcp=tcp, held=state, gap=gap)
                stopped = ep.stop()
                event("stop_reply", reply=stopped)
                if not (stopped.get("ok") and stopped.get("motion_stopped") and
                        stopped.get("stop_confirmation", {}).get("confirmed")):
                    raise RuntimeError("stop lacked fresh measured confirmation")
                break
            seen = False
            time.sleep(.025)
    finally:
        if not seen and worker.is_alive():
            ep.stop()
        worker.join(timeout=12)
    if not seen or worker.is_alive() or not errors or "cancel" not in errors[0].lower():
        raise RuntimeError(f"unverified {phase} cancellation: observed={seen} terminal={errors}")
    time.sleep(1.0)  # independent observer continues checking for later dispatch/drift


def negative(ep, name, obs, rows, at, yaw, cube_id, grasp, hover):
    """Prove the *specified* contact was rejected, not a prior IK/timing failure."""
    # MoveIt reports URDF link names: each finger now has distinct rigid
    # backing and pad bodies. Either is forbidden for these negative paths.
    fingers = {"left_finger", "right_finger", "left_finger_pad", "right_finger_pad"}
    target = "col:" + cube_id
    axis = np.asarray(at(grasp)[3:])
    # Tool Y (closing axis) from the authored WXYZ quaternion.
    w, x, y, z = axis
    jaw = np.array([2*(x*y-z*w), 1-2*(x*x+z*z), 2*(y*z+x*w)])
    base = rows[:-3]
    if name == "table":
        below = grasp + jaw*.075
        below[2] = float(obs["table_z"]) - .025
        attempts = [base + [(5., at(below + [0, 0, .10]), 0), (5., at(below), 0)]]
        wanted = lambda pair: any("table" in a for a in pair) and bool(pair & (fingers | {"tool0"}))
    elif name == "housing":
        # Sideways housing sweeps against the observed cube (no target permission for tool0).
        # Approach off the table, then advance housing along the horizontal tool axis.
        attempts = []
        for sign in (-1, 1):
            quat = [2**-.5, 0., sign*2**-.5, 0.]
            goal = grasp + [sign*.105, 0., .012]
            attempts.append([(9., [*(goal + [0, 0, .15]), *quat], 0), (6., [*goal, *quat], 0)])
        wanted = lambda pair: target in pair and "tool0" in pair
    elif name in ("neighbor", "forget", "invalid-closed"):
        obstacle = target
        center = grasp
        if name == "neighbor":
            nid, lo, hi = detect(obs, "blue")
            obstacle, center = "col:" + nid, (lo+hi)/2
        if name == "forget":
            result = ep.forget_object(cube_id)
            if result.get("ok") is False or any(o["id"] == cube_id for o in ep.observe()["objects"]):
                raise RuntimeError("object was not semantically forgotten")
        if name == "invalid-closed":
            attempts = [base + [(1., at(hover), 1), (5., at(center), 1)]]
        else:
            attempts = [[(9., at(center + jaw*side*.03 + [0, 0, .10]), 0),
                         (5., at(center + jaw*side*.03), 0)] for side in (-1, 1)]
        wanted = lambda pair: obstacle in pair and bool(pair & fingers)
    elif name == "carried-wall":
        _, lo, hi = detect(obs, "green", container=True)
        xy = (lo + hi) / 2
        attempts = []
        for a in (0, 1):
            for edge in (lo[a], hi[a]):
                impact = xy.copy()
                impact[a], impact[2] = edge, hi[2] - .012
                z = max(hover[2]+.06, hi[2]+.12)
                attempts.append(rows + [(4., at([*grasp[:2], z]), 1),
                                        (9., at([*impact[:2], z]), 1), (4., at(impact), 1)])
        wanted = lambda pair: target in pair and any(
            any(wall in a for wall in ("bin_north", "bin_south", "bin_east", "bin_west")) for a in pair)
    else:
        raise ValueError(name)
    for path in attempts:
        p = preview(ep, name, path)
        if p.get("ok") or p.get("plan_id"):
            continue
        for issue in p.get("issues", []):
            if issue.get("kind") != "collision" or issue.get("waypoint") != len(path)-1:
                continue
            if name == "carried-wall" and issue.get("held") != target:
                continue
            for c in issue.get("contacts") or []:
                if wanted({c.get("link", ""), c.get("obstacle", "")}):
                    event("negative_verified", variant=name, issue=issue)
                    return
    raise RuntimeError(f"No localized {name} rejection at the requested contact")


def approach_rows(ep, current, grasp, hover, *, check_descent):
    # A previous seed-1 trace reached the hover diagonally (-45) and rotated
    # there to 0; all four face-aligned straight-line approaches were refused.
    # This is an ordering hint only. Use this trial's measurements and preview.
    pairs = ((-45, 0), (90, 90), (-90, -90), (0, 0), (180, 180),
             (45, 0), (-135, -90), (135, 90))
    for approach_yaw, yaw in pairs:
        approach = [(7., top_down(hover, approach_yaw), 0)]
        if approach_yaw != yaw:
            step = 15 if yaw > approach_yaw else -15
            approach.extend((3., top_down(hover, a), 0) for a in range(approach_yaw+step, yaw+step, step))
        # A standalone IK seed may reject a usable elbow branch. The Cartesian
        # validator instead seeds every sample from the preceding actual solution.
        open_rows = [(1., current, 0), *approach]
        if check_descent:
            open_rows.append((4., top_down(grasp, yaw), 0))
        p = preview(ep, "approach-check", open_rows)
        if p.get("ok"):
            return open_rows, yaw
        issues = p.get("issues") or []
        seconds = sum(t for t, _, _ in open_rows)
        minimum = p.get("min_duration")
        if (minimum is not None and seconds < minimum <= 2*seconds
                and issues and all(i.get("kind") == "velocity" for i in issues)):
            scaled = [(d*(1.1*minimum/seconds), pose, cmd) for d,pose,cmd in open_rows]
            if preview(ep, "approach-retimed", scaled).get("ok"):
                return scaled, yaw
    raise RuntimeError("no checked face-aligned path through the observed approach waypoints")


def exercise(ep, case, variant=None):
    obs = ep.observe()
    current = list(obs["robot"]["tcp_pose"])
    cube_id, cube_lo, cube_hi = detect(obs, "red")
    grasp = (cube_lo + cube_hi) / 2
    grasp[2] = max(grasp[2], cube_lo[2] + .016)
    hover = grasp + [0, 0, .10]
    open_rows, yaw = approach_rows(ep, current, grasp, hover, check_descent=case not in ("D","E"))

    def at(xyz):
        return top_down(xyz, yaw)

    lift = grasp + [0, 0, .055]
    rows = [*open_rows, (1., at(grasp), 1), (4., at(lift), 1)]
    if case == "E":
        # Deliberately close above the object, then test the measured outcome.
        p = preview(ep, "miss", [*open_rows, (1., at(hover), 1)])
        after = execute(ep, "miss", p)
        if (after.get("held") or {}).get("state") != "CLOSED_EMPTY":
            raise RuntimeError("missed grasp reported a candidate or hold")
        return
    if case == "D":
        negative(ep, variant, obs, [*open_rows, (4., at(grasp), 0), *rows[-2:]], at, yaw, cube_id, grasp, hover)
        return
    if case in ("C", "F", "G"):
        _, lo, hi = detect(obs, "green", container=True)
        bin_xy = ((lo + hi) / 2)[:2]
        carry_z = max(grasp[2] + .15, hi[2] + .12)
        rows.extend([(4., at([*grasp[:2], carry_z]), 1),
                     (9., at([*bin_xy, carry_z]), 1),
                     (4., at([*bin_xy, hi[2] + .075]), 1),
                     (1., at([*bin_xy, hi[2] + .075]), 0),
                     (4., at([*bin_xy, carry_z]), 0)])
    event("path", case=case, rows=rows)
    if case == "A":
        for i, row in enumerate(rows):
            if i == 0:
                opened = completed(ep.gripper(False, duration=row[0]), "gripper")
                if opened["robot"]["gripper_gap_m"] < .049:
                    raise RuntimeError("separate open did not reach measured opening")
            elif i == len(rows)-2:
                after = completed(ep.gripper(True, duration=row[0]), "gripper")
                if (after.get("held") or {}).get("state") != "GRASP_CANDIDATE":
                    raise RuntimeError("separate close lacked a measured grasp candidate")
            else:
                after = execute(ep, str(i), preview(ep, str(i), [row]))
        if (after.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
            raise RuntimeError("separate lift did not confirm hold")
    else:
        p = preview(ep, "composite", rows)
        event("preview_finished")
        after_preview = ep.observe()
        for field, tol in [("q", .002), ("gripper_fingers_m", .0008), ("tcp_pose", .003)]:
            if not np.allclose(obs["robot"][field], after_preview["robot"][field], atol=tol, rtol=0):
                raise RuntimeError(f"preview changed {field}")
        if obs.get("held") != after_preview.get("held"):
            raise RuntimeError("preview changed grasp state")
        if case == "F":
            stop_during(ep, p, variant, np.array(current[:3]), grasp, bin_xy)
        else:
            after = execute(ep, "composite", p)
            if case == "B" and (after.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
                raise RuntimeError("compound lift did not confirm hold")
