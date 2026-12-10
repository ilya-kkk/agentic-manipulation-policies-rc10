"""Run an evaluator transfer using the already-initialized amp1_basic `ep` in bwrap.

The caller supplies the task's color name as `target_color`. Object and bin
positions come from the captured observations. The independent evaluator
samples simulator state around this program and computes the physical verdict.
"""

import json

import numpy as np
from robolab_harness.geometry import top_down, waypoint


def top_down_contact_height(lo, hi, table_z):
    """Test-authored top-down pinch, using observed bounds and modeled PGC.

    TCP is near the distal pad center. For top_down, tool -Z points
    upwards. The closest non-contact carriage face is 12.72 mm above
    TCP; the pad extends 10.005 mm below TCP and 12.425 mm above it.
    Keep the object top below the carriage, while the observed center
    remains inside the contact window. Do not waive collisions.
    """
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    if (lo.shape != (3,) or hi.shape != (3,)
            or not np.isfinite(np.r_[lo, hi, table_z]).all()
            or np.any(hi <= lo)):
        raise ValueError("invalid observed bounds for test pinch")
    center_z = (lo[2] + hi[2]) / 2
    clearance = .001
    lower = max(center_z, hi[2] - .01272 + clearance,
                float(table_z) + .010005 + clearance)
    upper = center_z + .010005 - .0005
    if lower > upper:
        raise ValueError(f"no top-down pad-only pinch height: {lower:.6f} > {upper:.6f}")
    return float(lower)


def transfer(ep, target_color="red"):
    def event(stage, **data):
        print("AMP_TRANSFER " + json.dumps({"stage": stage, **data}), flush=True)

    # The host fixture must prepare ready/open BEFORE resetting the scene.
    # Never home or open as hidden preparation after the scored reset.
    opened = ep.observe()
    robot = opened["robot"]
    q, ready = np.asarray(robot["q"], float), np.asarray(robot["q_home"], float)
    fingers = np.asarray(robot["gripper_fingers_m"], float)
    if (q.shape != (6,) or ready.shape != (6,) or fingers.shape != (2,)
            or not np.isfinite(np.r_[q, ready, fingers]).all()
            or np.max(np.abs(q-ready)) > .01
            or np.max(np.abs(fingers-.025)) > .001):
        raise RuntimeError("transfer requires independently prepared ready/open start")
    event("prepared_start", q=q.tolist(), fingers=fingers.tolist(),
          tcp=robot["tcp_pose"], revision=opened.get("perception_seq"))

    def geometry(color, *, container=False):
        obs = ep.observe()
        objects = []
        for obj in obs["objects"]:
            color_name = obj["label"].split("·", 1)[0].strip().lower()
            rgb = np.asarray(obj["color"], dtype=float)
            dominant = "red" if rgb[0] > max(rgb[1:]) + 25 else (
                "green" if rgb[1] > max(rgb[[0, 2]]) + 20 else (
                    "blue" if rgb[2] > max(rgb[:2]) + 25 else ""))
            if color not in color_name and color != dominant:
                continue
            lo, hi = np.asarray(obj["aabb"], dtype=float)
            extent = hi - lo
            if container and min(extent[:2]) >= 0.11:
                objects.append((float(np.prod(extent[:2])), obj, lo, hi))
            if not container and max(extent) <= 0.10 and min(extent[:2]) >= 0.015:
                objects.append((float(obj.get("n_points") or np.prod(extent) * 1e6), obj, lo, hi))
        if not objects:
            raise RuntimeError(f"No {color} {'bin' if container else 'cube'} in the perception pass")
        _, obj, lo, hi = max(objects, key=lambda row: row[0])
        full_lo, full_hi = lo.copy(), hi.copy()
        if not container:
            raw = ep.object_points(obj["id"])
            points = np.asarray(raw[0] if isinstance(raw, tuple) else raw, dtype=float)[:, :3]
            if len(points) >= 100:
                # Fused RGB-D extrema include sparse edge/registration outliers.
                # Symmetric observed quantiles preserve the cube centre without
                # using evaluator poses or a known scene coordinate.
                lo, hi = np.percentile(points, [2, 98], axis=0)
        return obj["id"], (lo + hi) / 2, lo, hi, full_lo, full_hi

    def accurate_solutions(ik):
        # amp.planning.ik POS_TOL_MM and ROT_TOL_DEG at the pinned revision.
        # The SDK also returns diagnostic candidates outside those tolerances.
        if not ik.get("reachable"):
            return []
        return [sol for sol in ik.get("solutions", [])
                if sol["pos_err_mm"] <= 5.0 and sol["rot_err_deg"] <= 3.0]

    def choose_pose(center, yaw, duration, seed=None, stage="move"):
        pose = top_down(center, yaw)
        ik = ep.ik(pose, seed=seed, max=6)
        solutions = accurate_solutions(ik)
        if not solutions:
            event("rejected_ik", move=stage, yaw=yaw, position=list(center))
            return None
        checks = ep.check_batch([sol["q"] for sol in solutions])
        preview = ep.preview([waypoint(duration, pose)], interp="minjerk")
        if (not preview.get("ok") and any(issue.get("kind") == "velocity"
                                          for issue in preview.get("issues", []))):
            minimum = preview.get("min_duration")
            if minimum is not None and 0 < float(minimum) <= 30.0:
                duration = max(duration, float(minimum) * 1.1)
                preview = ep.preview([waypoint(duration, pose)], interp="minjerk")
        if not preview.get("ok") and not any(row.get("collision_free") for row in checks):
            event("rejected_collision", move=stage, yaw=yaw, contacts=[
                row.get("contacts") for row in checks
            ])
        event("preview", move=stage, yaw=yaw, position=list(center),
              ok=preview.get("ok"), plan_id=preview.get("plan_id"),
              issues=preview.get("issues"))
        return preview if preview.get("ok") else None

    def dispatch(preview, stage):
        reply = ep.execute(preview)
        obs = reply.get("observation") or ep.observe()
        event(stage, plan_id=preview["plan_id"], tcp=obs["robot"]["tcp_pose"],
              fingers=obs["robot"].get("gripper_fingers_m"), held=obs.get("held"),
              revision=obs.get("perception_seq"))
        return obs

    cube_id, center, cube_lo, cube_hi, full_lo, full_hi = geometry(target_color)
    bin_id, bin_center, bin_lo, bin_hi, _, _ = geometry("green", container=True)
    event("detections", cube=cube_id, cube_aabb=[cube_lo.tolist(), cube_hi.tolist()],
          bin=bin_id, bin_center=bin_center.tolist())
    obs = ep.observe()
    if obs["robot"].get("gripper_gap_m", 0) < 0.048:
        raise RuntimeError("open aperture changed before first task motion")
    grasp = center.copy()
    grasp[2] = top_down_contact_height(full_lo, full_hi, obs["table_z"])
    event("pinch_height", view="initial", observed_aabb=[full_lo.tolist(), full_hi.tolist()],
          tcp_z=grasp[2], carriage_clearance_m=grasp[2]+.01272-full_hi[2])
    hover = grasp + [0.0, 0.0, 0.10]
    carry_z = max(grasp[2] + 0.15, bin_hi[2] + 0.12)

    for yaw in (90, -90, 0, 180, 45, -45, 135, -135):
        # A kinematically reachable hover alone is insufficient. Verify the
        # lower endpoint can be reached with the same orientation.
        grasp_ik = accurate_solutions(ep.ik(top_down(grasp, yaw), max=6))
        if not grasp_ik:
            continue
        preview = choose_pose(hover, yaw, 7.0, stage="approach")
        if preview is not None:
            break
    else:
        raise RuntimeError("No checked approach to the perceived cube")

    obs = dispatch(preview, "approach")

    def turn(target):
        """Face the cube before closing. A diagonal pinch slips during the carry."""
        nonlocal yaw, obs
        while abs(((target - yaw + 180) % 360) - 180) > 1e-6:
            delta = ((target - yaw + 180) % 360) - 180
            nxt = target if abs(delta) <= 15 else yaw + (15 if delta > 0 else -15)
            here = np.array(obs["robot"]["tcp_pose"][:3], float)
            aligned = choose_pose(here.tolist(), nxt, 3.0, seed=obs["robot"]["q"], stage="align")
            if aligned is None:
                return False
            obs = dispatch(aligned, "align")
            yaw = nxt
        return True

    faces = sorted((0, 90, -90, 180), key=lambda face: abs(((face - yaw + 180) % 360) - 180))
    if not any(turn(face) for face in faces):
        nearest = min(faces, key=lambda face: abs(((face - yaw + 180) % 360) - 180))
        if abs(((nearest - yaw + 180) % 360) - 180) > 20:
            raise RuntimeError("No checked face-aligned grasp orientation")

    # Re-estimate after the wrist camera has reached the hover. The initial
    # distant view can contain asymmetric edge samples; this is a fresh RGB-D
    # measurement, not an evaluator coordinate or a hidden motion correction.
    refreshed_id, refreshed, refreshed_lo, _refreshed_hi, full_lo, full_hi = geometry(target_color)
    if refreshed_id != cube_id:
        raise RuntimeError("target identity changed between approach and descent")
    grasp = refreshed
    grasp[2] = top_down_contact_height(full_lo, full_hi, ep.observe()["table_z"])
    event("pinch_height", view="hover", observed_aabb=[full_lo.tolist(), full_hi.tolist()],
          tcp_z=grasp[2], carriage_clearance_m=grasp[2]+.01272-full_hi[2])

    # Preflight the proposed descent AND contact phase on a private snapshot.
    # The separate-action trial still executes the descent and close separately.
    # This preview grants no live permissions and does not dispatch anything.
    contact_probe = ep.preview([
        waypoint(3.0, top_down(grasp, yaw), gripper=0),
        waypoint(4.5, top_down(grasp, yaw), gripper=1),
    ], interp="minjerk")
    event("contact_probe", **{k: contact_probe.get(k) for k in
                             ("ok", "plan_id", "issues", "diagnostics")})
    if not contact_probe.get("ok"):
        raise RuntimeError("pad-only contact preview refused at observed pinch height")

    preview = choose_pose(grasp, yaw, 3.0, seed=obs["robot"]["q"], stage="descend")
    if preview is None:
        raise RuntimeError("No checked descent at the selected grasp pose")
    dispatch(preview, "descend")
    ep.gripper(True)
    obs = ep.observe()
    cube = next((obj for obj in obs["objects"] if obj.get("id") == cube_id), None)
    event("close", held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"),
          cube_aabb=None if cube is None else cube.get("aabb"),
          cube_size=None if cube is None else (
              np.subtract(cube["aabb"][1], cube["aabb"][0]).round(4).tolist()
              if cube.get("aabb") else None))
    if (obs.get("held") or {}).get("state") != "GRASP_CANDIDATE":
        raise RuntimeError("Measured close failed to establish a grasp candidate")

    first_lift = grasp + [0.0, 0.0, 0.055]
    preview = choose_pose(first_lift, yaw, 2.5, seed=obs["robot"]["q"], stage="first_lift")
    if preview is None:
        raise RuntimeError("No checked first lift")
    obs = dispatch(preview, "first_lift")
    if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
        raise RuntimeError("A physical hold was not confirmed by the first lift")

    def carry(target, stage, duration):
        """Checked Cartesian steps. A straight line across the table can leave the workspace."""
        nonlocal obs
        goal = np.asarray(target, float)
        preview = choose_pose(goal, yaw, duration, seed=obs["robot"]["q"], stage=stage)
        if preview is not None:
            obs = dispatch(preview, stage)
            return
        current = np.array(obs["robot"]["tcp_pose"][:3], float)
        moved = False
        for _ in range(8):
            remain = goal - current
            distance = float(np.linalg.norm(remain))
            if distance <= 0.03:
                break
            preview = None
            for dist in (0.08, 0.05, 0.03):
                if dist > distance + 1e-6:
                    continue
                step = current + remain / distance * dist
                preview = choose_pose(step.tolist(), yaw, 3.0, seed=obs["robot"]["q"], stage=stage)
                if preview is not None:
                    break
            if preview is None:
                break
            obs = dispatch(preview, stage)
            if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
                raise RuntimeError(f"Lost the observed grasp during {stage}")
            current = np.array(obs["robot"]["tcp_pose"][:3], float)
            moved = True
        if not moved and float(np.linalg.norm(goal - current)) > 0.03:
            raise RuntimeError(f"No checked path for {stage}")

    def over_opening(point):
        margin = 0.03
        return (float(bin_lo[0]) + margin <= point[0] <= float(bin_hi[0]) - margin and
                float(bin_lo[1]) + margin <= point[1] <= float(bin_hi[1]) - margin)

    carry([grasp[0], grasp[1], carry_z], "lift_clear", 3.5)
    if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
        raise RuntimeError("Lost the observed grasp during lift_clear")
    carry([bin_center[0], bin_center[1], carry_z], "transfer", 7.0)
    if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
        raise RuntimeError("Lost the observed grasp during transfer")
    carried = np.array(obs["robot"]["tcp_pose"][:3], float)
    if not over_opening(carried):
        raise RuntimeError(
            "Checked carry did not reach the bin opening: "
            f"tcp={carried.round(3).tolist()} bin={np.asarray(bin_lo).round(3).tolist()}"
            f"..{np.asarray(bin_hi).round(3).tolist()}")
    carry([carried[0], carried[1], bin_hi[2] + 0.075], "lower", 3.0)
    if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
        raise RuntimeError("Lost the observed grasp during lower")

    ep.gripper(False)
    ep.hold(1.0)
    obs = ep.observe()
    event("release", held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))
    return {"runtime_status": "completed", "termination_reason": "executor_finished"}


if "ep" in globals():
    print(json.dumps(transfer(ep, globals().get("target_color", "red"))), flush=True)
