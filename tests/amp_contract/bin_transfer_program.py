"""Run an evaluator transfer using the already-initialized amp1_basic `ep` in bwrap.

The caller supplies the task's color name as `target_color`. Object and bin
positions come from the captured observations. The independent evaluator
samples simulator state around this program and computes the physical verdict.
"""

import json

import numpy as np
from robolab_harness.geometry import top_down, waypoint


def transfer(ep, target_color="red"):
    def event(stage, **data):
        print("AMP_TRANSFER " + json.dumps({"stage": stage, **data}), flush=True)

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
        return obj["id"], (lo + hi) / 2, lo, hi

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
        if not any(row.get("collision_free") for row in checks):
            event("rejected_collision", move=stage, yaw=yaw, contacts=[
                row.get("contacts") for row in checks
            ])
            return None
        preview = ep.preview([waypoint(duration, pose)], interp="minjerk")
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

    cube_id, center, cube_lo, cube_hi = geometry(target_color)
    bin_id, bin_center, _, bin_hi = geometry("green", container=True)
    event("detections", cube=cube_id, cube_aabb=[cube_lo.tolist(), cube_hi.tolist()],
          bin=bin_id, bin_center=bin_center.tolist())
    obs = ep.observe()
    if obs["robot"].get("gripper_gap_m", 0) < 0.068:
        ep.gripper(False)
    grasp = center.copy()
    # The pad extends below the TCP. Preserve table clearance while pinching
    # the upper half of the perceived cube.
    grasp[2] = max(center[2] + 0.014, cube_hi[2] - 0.004)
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
    preview = choose_pose(grasp, yaw, 3.0, seed=obs["robot"]["q"], stage="descend")
    if preview is None:
        raise RuntimeError("No checked descent at the selected grasp pose")
    dispatch(preview, "descend")
    ep.gripper(True)
    obs = ep.observe()
    event("close", held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))
    if (obs.get("held") or {}).get("state") != "GRASP_CANDIDATE":
        raise RuntimeError("Measured close failed to establish a grasp candidate")

    first_lift = grasp + [0.0, 0.0, 0.055]
    preview = choose_pose(first_lift, yaw, 2.5, seed=obs["robot"]["q"], stage="first_lift")
    if preview is None:
        raise RuntimeError("No checked first lift")
    obs = dispatch(preview, "first_lift")
    if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
        raise RuntimeError("A physical hold was not confirmed by the first lift")

    positions = [
        ("lift_clear", [grasp[0], grasp[1], carry_z], 3.5),
        ("transfer", [bin_center[0], bin_center[1], carry_z], 7.0),
        ("lower", [bin_center[0], bin_center[1], bin_hi[2] + 0.075], 3.0),
    ]
    for stage, position, duration in positions:
        preview = choose_pose(position, yaw, duration, seed=obs["robot"]["q"], stage=stage)
        if preview is None:
            raise RuntimeError(f"No checked path for {stage}")
        obs = dispatch(preview, stage)
        if (obs.get("held") or {}).get("state") != "HOLDING_CONFIRMED":
            raise RuntimeError(f"Lost the observed grasp during {stage}")

    ep.gripper(False)
    ep.hold(1.0)
    obs = ep.observe()
    event("release", held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))
    return {"runtime_status": "completed", "termination_reason": "executor_finished"}


if "ep" in globals():
    print(json.dumps(transfer(ep, globals().get("target_color", "red"))), flush=True)
