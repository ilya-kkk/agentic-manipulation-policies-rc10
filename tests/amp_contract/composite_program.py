"""Code sent to Apple's amp1_basic bwrap kernel. No evaluator or world inputs."""
import json

import numpy as np
from robolab_harness.geometry import top_down, waypoint


def event(stage, **fields):
    print("COMPOSITE " + json.dumps({"stage": stage, **fields}, default=lambda v: v.tolist()), flush=True)


def detect(obs, color, container=False):
    found = []
    for obj in obs["objects"]:
        if not obj.get("aabb"):
            continue
        lo, hi = np.array(obj["aabb"], dtype=float)
        size = hi - lo
        rgb = np.asarray(obj["color"], dtype=float)
        channel = {"red": 0, "green": 1}[color]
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
    event("geometry", id=oid, lo=lo, hi=hi)
    return lo, hi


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
    obs = reply.get("observation") or ep.observe()
    event("execute", label=label, plan_id=p["plan_id"], tcp=obs["robot"]["tcp_pose"],
          held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))
    return obs


def rejected(ep, label, rows, kind):
    p = preview(ep, label, rows)
    if p.get("ok") or p.get("plan_id") or not any(i.get("kind") == kind for i in p.get("issues", [])):
        raise RuntimeError(f"{label} did not reject for {kind}")


def exercise(ep, case):
    obs = ep.observe()
    current = list(obs["robot"]["tcp_pose"])
    cube_lo, cube_hi = detect(obs, "red")
    grasp = (cube_lo + cube_hi) / 2
    grasp[2] = max(grasp[2], cube_lo[2] + .016)
    hover = grasp + [0, 0, .10]
    if case == "D":
        # Empty close at the ready pose; no arm movement requested.
        p = preview(ep, "empty-close", [(1.0, current, 1)])
        after = execute(ep, "empty-close", p)
        if (after.get("held") or {}).get("state") != "CLOSED_EMPTY":
            raise RuntimeError("empty close did not report CLOSED_EMPTY")
        return
    if case == "F":
        fast = current.copy()
        fast[2] += .04
        rejected(ep, "impossible-timing", [(.10, fast, 0), (1., fast, 1)], "velocity")
        return

    for yaw in (90, -90, 0, 180):
        ik = ep.ik(top_down(grasp, yaw), max=6)
        if not ik.get("reachable") or not any(
                s["pos_err_mm"] <= 5 and s["rot_err_deg"] <= 3 for s in ik["solutions"]):
            continue
        approach = (9., top_down(hover, yaw), 0)
        approach_plan = preview(ep, "approach-check", [approach])
        if approach_plan.get("ok"):
            break
    else:
        raise RuntimeError("no checked approach for a face-aligned grasp")

    def at(xyz):
        return top_down(xyz, yaw)

    if case == "E":
        # No close: crossing the observed cube/support must remain forbidden.
        rejected(ep, "open-through-target",
                 [approach, (5., at(grasp - [0, 0, .045]), 0)], "collision")
        return
    lift = grasp + [0, 0, .055]
    rows = [approach, (4., at(grasp), 0), (1., at(grasp), 1), (4., at(lift), 1)]
    if case in ("A", "B", "G"):
        lo, hi = detect(obs, "green", container=True)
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
            execute(ep, str(i), preview(ep, str(i), [row]))
    elif case == "G":
        # Strictly preview-only; evaluator must also see no actual dispatch.
        p = preview(ep, "preview-only", rows)
        if not p.get("ok") or not p.get("plan_id"):
            raise RuntimeError("nominal preview failed")
    else:
        execute(ep, "composite", preview(ep, "composite", rows))
