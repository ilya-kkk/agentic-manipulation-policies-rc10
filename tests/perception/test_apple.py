"""Call the Apple pin on saved arrays and rendered frames. No Gazebo ground truth."""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from amp_ros_bridge.apple_perception.robot import READY, embodiment_from_urdf
from amp_ros_bridge.apple_perception.session import SpatialPerception
from amp_ros_bridge.geometry import Geometry
from amp_ros_bridge.sensors import CAMERA_IDS, ObservationStore, assemble_observation
from render_scene import look_at, project, render, splat

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "artifacts" / "spatial-perception"
WIDTH, HEIGHT = 240, 180
K = np.array([[180.0, 0.0, 119.5], [0.0, 180.0, 89.5], [0.0, 0.0, 1.0]])
COLORS = {
    "red": (220, 30, 30),
    "blue": (30, 40, 220),
    "green": (30, 170, 50),
    "yellow": (230, 200, 30),
    "orange": (230, 120, 20),
}


def dump(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, default=_json) + "\n")


def _json(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.floating):
        return float(value)
    if isinstance(value, np.integer):
        return int(value)
    raise TypeError(type(value))


def forbid_droid(session):
    modules = [session._cloud, session._params, session._held]
    for module in modules:
        if not hasattr(module, "embodiment_or_droid"):
            continue
        original = module.embodiment_or_droid

        def wrapped(embodiment=None, original=original):
            if embodiment is None:
                raise AssertionError("DROID geometry was requested")
            return original(embodiment)

        module.embodiment_or_droid = wrapped
    embodiment = session.embodiment.__class__

    def refused(cls):
        raise AssertionError("Embodiment.droid was called")

    embodiment.droid = classmethod(refused)


def joint_dict(robot, q, fingers):
    joints = {}
    for joint in robot.description.joints:
        if joint.type != "fixed":
            joints[joint.name] = 0.0
    for name, value in zip(robot.arm().spec.joints, q):
        joints[name] = float(value)
    joints.update(fingers)
    return joints


def fk_millimetres(robot, xml, package, q):
    geometry = Geometry(xml, package)
    joints = joint_dict(robot, q, {"pgc_finger": 0.0, "pgc_finger_mimic": 0.0})
    reported = geometry.query(joints, list(robot.arm().spec.joints))
    apple = np.asarray(robot.tcp_pose(q), np.float64).reshape(4, 4)
    translation = float(np.linalg.norm(apple[:3, 3] - np.asarray(reported["tcp_pose"][:3])) * 1000.0)
    apple_q = Rotation.from_matrix(apple[:3, :3]).as_quat()
    other = np.asarray(reported["tcp_pose"][3:], np.float64)[[1, 2, 3, 0]]
    dot = abs(float(np.dot(apple_q, other)))
    rotation = float(np.degrees(2 * np.arccos(np.clip(dot, 0.0, 1.0))))
    return {"translation_mm": translation, "rotation_deg": rotation,
            "source": "URDF forward kinematics, geometry.py against Apple chain FK",
            "not_a_camera_calibration": True}


def free_centers(robot, q, count, table_z, separation):
    model = robot.spheres(robot.arm().name)
    centres, radii, _link = model.world(np.asarray(q, np.float64))
    found = []
    for x in np.linspace(0.50, 0.98, 13):
        for y in np.linspace(-0.36, 0.36, 13):
            center = np.array([x, y, table_z + 0.026])
            clearance = np.linalg.norm(centres - center, axis=1) - radii
            if float(clearance.min()) < 0.16:
                continue
            if any(np.linalg.norm(center[:2] - other[:2]) < separation for other in found):
                continue
            found.append(center)
            if len(found) == count:
                return found, model
    raise RuntimeError(f"only found {len(found)} table cells clear of the robot")


def poses_for(targets):
    mean = np.mean(np.vstack(targets), axis=0)
    offsets = {
        "scene": np.array([0.48, -0.02, 0.42]),
        "wrist": np.array([-0.36, 0.28, 0.30]),
        "j1_mount": np.array([-0.24, -0.38, 0.36]),
    }
    poses = {}
    for name, offset in offsets.items():
        pose = look_at(mean + offset, mean)
        pixels, depth = project(pose, K, targets)
        inside = (depth > 0.15) & (pixels[:, 0] > 6) & (pixels[:, 0] < WIDTH - 7)
        inside &= (pixels[:, 1] > 6) & (pixels[:, 1] < HEIGHT - 7)
        if not inside.all():
            raise RuntimeError(f"{name} misses a target: pixels {pixels.tolist()} depth {depth.tolist()}")
        poses[name] = pose
    return poses


def boxes_of(centers, color_names, size=0.04):
    boxes = []
    for center, name in zip(centers, color_names):
        boxes.append({"center": np.asarray(center, np.float64), "size": np.full(3, size),
                      "color": COLORS[name], "name": name})
    return boxes


def capture(seq, poses, boxes, joints, table_z=0.30, points=None, colors=None, noise=0.0):
    store = ObservationStore()
    stamp = 1_000_000_000 + int(seq) * 1_000_000
    for name in CAMERA_IDS:
        image, depth = render(poses[name], K, WIDTH, HEIGHT, boxes, table_z=table_z)
        if points is not None:
            image, depth = splat(poses[name], K, WIDTH, HEIGHT, image, depth, points, colors)
        if noise:
            rng = np.random.default_rng(seq)
            depth = depth + (rng.normal(0.0, noise, depth.shape) * (depth > 0)).astype(np.float32)
        observation = assemble_observation(
            name, seq, image, depth, K, K.copy(), stamp, stamp, poses[name], stamp, joints, stamp)
        if observation.validity != "ok":
            raise RuntimeError(f"{name} {observation.validity}: {observation.reason}")
        store.add(observation)
    return store.group(seq)


def match(objects, centers):
    if not objects:
        return {"matched": 0, "errors_mm": [], "object_count": 0, "center_count": len(centers)}
    centroids = np.asarray([obj["centroid"] for obj in objects], np.float64)
    used = set()
    errors = []
    pairs = []
    for center in centers:
        distance = np.linalg.norm(centroids - np.asarray(center, np.float64), axis=1)
        choice = next((int(index) for index in np.argsort(distance) if int(index) not in used), None)
        if choice is None:
            continue
        used.add(choice)
        error = float(distance[choice] * 1000.0)
        errors.append(error)
        pairs.append({"id": objects[choice]["id"], "error_mm": error, "label": objects[choice]["label"]})
    return {"matched": len(errors), "errors_mm": errors, "max_mm": max(errors) if errors else None,
            "pairs": pairs, "object_count": len(objects), "center_count": len(centers)}


def perceive(robot, q, tcp, seq, boxes, joints, *, table_z=0.30, points=None, colors=None,
             noise=0.0, gripper_cmd=0, gripper_measured=(0.0,), also_perceive=False, targets=None):
    session = SpatialPerception(robot)
    forbid_droid(session)
    targets = [box["center"] for box in boxes] if targets is None else targets
    poses = poses_for(targets)
    group = capture(seq, poses, boxes, joints, table_z=table_z, points=points, colors=colors, noise=noise)
    started = time.perf_counter()
    snapshot = session.reperceive(
        group, q=q, T_world_tcp=tcp, gripper_cmd=gripper_cmd, gripper_measured=gripper_measured,
        also_perceive=also_perceive)
    return session, snapshot, time.perf_counter() - started


def self_filter(session, q):
    model = session.embodiment.spheres(session.embodiment.arm().name)
    centres, radii, link = model.world(np.asarray(q, np.float64))
    finger = [index for index, name in enumerate(model.link_names) if "finger" in name]
    selected = np.isin(link, finger) if finger else np.zeros(len(radii), bool)
    report = {"finger_spheres": int(selected.sum()), "robot_inflate_m": float(session.state.params.robot_inflate),
              "inflate_was_not_changed": True}
    if not selected.any():
        report["status"] = "no finger spheres"
        return report
    index = int(np.flatnonzero(selected)[0])
    centre = centres[index]
    radius = float(radii[index])
    best_direction = None
    best_clearance = -1e9
    for angle in np.linspace(0, 2 * np.pi, 18, endpoint=False):
        for rise in (-0.2, 0.2, 0.6):
            direction = np.array([np.cos(angle), np.sin(angle), rise])
            direction /= np.linalg.norm(direction)
            sample = centre + direction * (radius + 0.06)
            clearance = float(np.min(np.linalg.norm(centres - sample, axis=1) - radii))
            if clearance > best_clearance:
                best_clearance = clearance
                best_direction = direction
    rng = np.random.default_rng(1)
    inside = centre + rng.normal(0, radius * 0.15, (50, 3))
    near = centre + best_direction * (radius + 0.01) + rng.normal(0, 0.002, (50, 3))
    far = centre + best_direction * (radius + 0.06) + rng.normal(0, 0.002, (50, 3))
    labels = np.array(["inside"] * 50 + ["near_finger"] * 50 + ["clear_of_inflate"] * 50)
    points = np.vstack([inside, near, far])
    keep = session.self_filter_mask(points, q)
    cleaned, _colors = session.clean(points, np.full((len(points), 3), 180, np.uint8), 0.30, q)
    inflate = session.state.params.robot_inflate
    expected = (np.linalg.norm(points[:, None, :] - centres[None], axis=2) > (radii[None] + inflate)).all(1)
    report["distance_agreement"] = float(np.mean(keep == expected))
    for name in ("inside", "near_finger", "clear_of_inflate"):
        mask = labels == name
        report[name] = {"removed_fraction": float(1.0 - keep[mask].mean()),
                        "points": int(mask.sum())}
    report["self_filter_clean_points"] = int(len(cleaned))
    report["direction_clearance_m"] = best_clearance
    report["note"] = ("near_finger is 10 mm outside one finger sphere. robot_inflate is Apple's "
                      "0.02 m and was not edited. clear_of_inflate is 60 mm outside that sphere.")
    return report


def tcp_over_table(robot):
    rng = np.random.default_rng(0)
    lo = np.asarray(robot.arm().spec.q_min, np.float64)
    hi = np.asarray(robot.arm().spec.q_max, np.float64)
    for _ in range(800):
        sample = rng.uniform(lo, hi)
        pose = np.asarray(robot.tcp_pose(sample), np.float64).reshape(4, 4)
        point = pose[:3, 3]
        if 0.42 < point[0] < 0.95 and abs(point[1]) < 0.30 and 0.36 < point[2] < 0.55:
            return sample, pose
    raise RuntimeError("no sampled TCP pose inside the table workspace")


def main():
    urdf_path = Path(os.environ["RC10_URDF"])
    package = Path(os.environ["RC10_DESCRIPTION"])
    xml = urdf_path.read_text()
    started = time.perf_counter()
    robot = embodiment_from_urdf(xml, package)
    q = np.asarray(robot.arm().spec.q_home, np.float64)
    assert list(robot.arm().spec.joints) == list(READY)
    assert type(robot.arm()).__name__ == "ChainArm"
    assert robot.name == "rc10"
    assert robot.spec.workspace.table_region[3] >= 0.15
    tcp = np.asarray(robot.tcp_pose(q), np.float64).reshape(4, 4)
    agreement = fk_millimetres(robot, xml, package, q)
    print(f"FK_AGREEMENT {agreement}", flush=True)
    if agreement["translation_mm"] > 1.0 or agreement["rotation_deg"] > 0.1:
        raise AssertionError(f"RC10 FK disagrees with geometry.py: {agreement}")
    session = SpatialPerception(robot)
    forbid_droid(session)
    assert session.state.params.table.z_window[0] >= 0.15
    assert not str(session.state.params.table.z_window).startswith("(-0.05")
    filtered = self_filter(session, q)
    print(f"SELF_FILTER {json.dumps(filtered)}", flush=True)
    if filtered.get("inside", {}).get("removed_fraction", 0) < 0.8:
        raise AssertionError(f"points inside a robot sphere were kept: {filtered}")
    fingers = {"pgc_finger": 0.025, "pgc_finger_mimic": 0.025}
    joints = joint_dict(robot, q, fingers)
    centers, _model = free_centers(robot, q, 4, 0.30, 0.14)
    print(f"CENTERS {np.vstack(centers).round(3).tolist()}", flush=True)
    report = {"fk_model_agreement": agreement, "self_filter": filtered, "scenes": {}}

    def run(name, chosen, names, **kwargs):
        local, snapshot, elapsed = perceive(
            robot, q, tcp, kwargs.pop("seq"), boxes_of(chosen, names), joints, **kwargs)
        summary = match(snapshot["objects"] or [], chosen)
        summary.update(table_z=snapshot["table_z"], table_source=snapshot["table_source"],
                       freshness=snapshot["freshness"], revision=snapshot["revision"],
                       held=snapshot["held"], notes=snapshot["notes"], seconds=round(elapsed, 3),
                       comparison_points=None if local.last_comparison is None else local.last_comparison["input_points"],
                       rc10_objects=None if local.last_comparison is None else len(local.last_comparison["rc10_clustering"]),
                       apple_objects=None if snapshot["objects"] is None else len(snapshot["objects"]),
                       ids=[] if not snapshot["objects"] else [obj["id"] for obj in snapshot["objects"]])
        report["scenes"][name] = summary
        print(f"SCENE {name} {json.dumps(summary, default=_json)}", flush=True)
        return local, snapshot

    one, snap = run("one_cube", [centers[0]], ["red"], seq=1, also_perceive=True)
    if snap["freshness"] != "ok" or not snap["objects"]:
        raise AssertionError(f"one cube produced no fresh objects: {snap['reason']}")
    if report["scenes"]["one_cube"]["max_mm"] is None or report["scenes"]["one_cube"]["max_mm"] > 30:
        raise AssertionError(f"one cube centroid is not near the rendered box: {report['scenes']['one_cube']}")
    if one.last_comparison["input_points"] <= 0:
        raise AssertionError("comparison did not share the fused cloud")
    if one.last_comparison["rc10_clustering"] is None:
        raise AssertionError("clustering comparison missing")
    # Identical frames keep the id. A 1 mm depth perturbation is recorded the same way.
    poses = poses_for([centers[0]])
    again = capture(2, poses, boxes_of([centers[0]], ["red"]), joints)
    second = one.reperceive(again, q=q, T_world_tcp=tcp, gripper_measured=(0.0,))
    report["scenes"]["one_cube"]["id_repeat"] = [obj["id"] for obj in second["objects"]]
    noisy = capture(3, poses, boxes_of([centers[0]], ["red"]), joints, noise=0.001)
    third = one.reperceive(noisy, q=q, T_world_tcp=tcp, gripper_measured=(0.0,))
    report["scenes"]["one_cube"]["id_noise_1mm"] = [obj["id"] for obj in third["objects"]]
    if report["scenes"]["one_cube"]["ids"] != report["scenes"]["one_cube"]["id_repeat"]:
        raise AssertionError(f"id changed on an identical cloud: {report['scenes']['one_cube']}")
    hidden = one.read(rgb_frame_seq=99)
    if hidden["objects"] is not None or hidden["freshness"] != "stale":
        raise AssertionError("a newer rgb frame was served with the old coordinates")
    one.invalidate("arm moved")
    if one.read()["objects"] is not None or one.lease.revision != hidden["revision"]:
        raise AssertionError("invalidation served or renumbered the old revision")
    stale_group = capture(4, poses, boxes_of([centers[0]], ["red"]), joints)
    # Break one camera after a valid capture by asking for a seq that was not stored.
    empty = ObservationStore().group(4)
    before = one.lease.revision
    refused = one.reperceive(empty, q=q, T_world_tcp=tcp)
    if refused["freshness"] == "ok" or refused["objects"] is not None or one.lease.revision != before:
        raise AssertionError("an invalid bundle was published as fresh")
    # Restore a fresh pass for the SDK tools.
    fresh = one.reperceive(stale_group, q=q, T_world_tcp=tcp, gripper_measured=(0.0,))
    target = fresh["objects"][0]
    located = one.locate(target["centroid"])
    if located["id"] != target["id"]:
        raise AssertionError(f"object_at missed {target['id']}: {located}")
    wrist = stale_group.by_id()["wrist"]
    pixels, depth = project(wrist.camera_pose, K, [target["centroid"]])
    pixel = one.locate_pixel(wrist, pixels[0, 0], pixels[0, 1])
    report["scenes"]["one_cube"]["object_at_pixel"] = pixel
    points = one.object_points(target["id"])
    if points.ndim != 2 or points.shape[1] != 6 or points.shape[0] < 10:
        raise AssertionError(f"object_points shape {points.shape}")
    report["scenes"]["one_cube"]["reconstruct"] = one.reconstruct(
        one.state.perception.objects[target["id"]].points,
        one.state.perception.objects[target["id"]].rgb)
    defined = one.define(points=np.asarray(one.state.perception.objects[target["id"]].points[:40]),
                         label="marked cube", kind="object")
    if defined["source"] != "agent":
        raise AssertionError(defined)
    segmented = one.segment(target["centroid"], radius=0.02, label="grown")
    report["scenes"]["one_cube"]["define"] = defined["id"]
    report["scenes"]["one_cube"]["segment"] = segmented["id"]
    forgotten = one.forget(defined["id"])
    if not forgotten["collision_retained"] or defined["id"] not in one.collision:
        raise AssertionError("forget removed collision geometry")
    if not one.collision[defined["id"]]["semantic_forgotten"]:
        raise AssertionError("forget did not record the semantic drop")
    if any(obj["id"] == defined["id"] for obj in one.read()["objects"]):
        raise AssertionError("forgotten id is still served")
    if len(one.collision[defined["id"]]["verts"]) < 3:
        raise AssertionError("collision mesh is empty")
    report["scenes"]["one_cube"]["forget"] = forgotten
    direction = -0.07 if centers[0][0] > 0.70 else 0.07
    moved_centers = [centers[0] + np.array([direction, 0.0, 0.0])]
    mover, first = run("moved_before", [centers[0]], ["red"], seq=10)
    oid = first["objects"][0]["id"]
    obj = mover.state.perception.objects[oid]
    delta = moved_centers[0] - centers[0]
    mover.note_release(oid, np.asarray(obj.verts).mean(0) + delta, np.asarray(obj.verts) + delta,
                       obj.faces, obj.color)
    group = capture(11, poses_for(moved_centers), boxes_of(moved_centers, ["red"]), joints)
    after = mover.reperceive(group, q=q, T_world_tcp=tcp, gripper_measured=(0.0,), wanted=(oid,))
    report["scenes"]["moved"] = {"before": oid, "after": [item["id"] for item in after["objects"]],
                                 "notes": after["notes"], "kept": oid in {item["id"] for item in after["objects"]},
                                 "match": match(after["objects"], moved_centers)}
    print(f"SCENE moved {json.dumps(report['scenes']['moved'], default=_json)}", flush=True)

    run("several_colors", centers[:3], ["red", "blue", "green"], seq=20)
    run("two_identical", centers[:2], ["red", "red"], seq=21)
    adjacent = [centers[0], centers[0] + np.array([0.05, 0.0, 0.0])]
    run("adjacent_same_color", adjacent, ["blue", "blue"], seq=22)
    # A longer box, rotated about z by constructing it as an AABB that is already long in x
    # and a second pass whose points are rotated. The rendered box is axis-aligned; yaw is
    # measured on a splatted rotated rectangle so the renderer is not asked to tilt an AABB.
    rectangle = centers[3]
    yaw = np.deg2rad(35.0)
    rotation = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    local = np.array([[x, y, z] for x in np.linspace(-0.04, 0.04, 12)
                      for y in np.linspace(-0.015, 0.015, 6) for z in np.linspace(-0.015, 0.015, 4)])
    rect_points = rectangle + local @ rotation.T
    rect_colors = np.tile(COLORS["orange"], (len(rect_points), 1))
    session_r, snap_r, _elapsed = perceive(
        robot, q, tcp, 23, [], joints, points=rect_points, colors=rect_colors, targets=[rectangle])
    # perceive() with boxes=[] still renders the table. points are splatted.
    report["scenes"]["rotated_rectangle"] = match(snap_r["objects"] or [], [rectangle])
    report["scenes"]["rotated_rectangle"]["obb"] = None if not snap_r["objects"] else snap_r["objects"][0]["obb"]
    report["scenes"]["rotated_rectangle"]["notes"] = snap_r["notes"]
    # Occlusion: the second box sits between the scene camera and the first.
    front = centers[0] + np.array([0.10, 0.0, 0.0])
    run("partial_occlusion", [centers[0], front], ["red", "yellow"], seq=24)
    near = filtered.get("near_finger")
    report["scenes"]["near_fingers"] = {"self_filter": filtered.get("near_finger"),
                                        "clear": filtered.get("clear_of_inflate")}
    run("table_height_0_30", [centers[0]], ["red"], seq=30)
    high = [np.array([centers[0][0], centers[0][1], 0.476])]
    _session_h, high_snap, _elapsed = perceive(robot, q, tcp, 31, boxes_of(high, ["green"]), joints, table_z=0.45)
    report["scenes"]["table_height_0_45"] = {"table_z": high_snap["table_z"], "table_source": high_snap["table_source"],
                                             "match": match(high_snap["objects"] or [], high)}
    if high_snap["table_z"] is None or abs(high_snap["table_z"] - 0.45) > 0.005:
        raise AssertionError(f"table height was not estimated: {high_snap['table_z']}")
    # Moving the wrist camera 30 mm without moving the cube.
    base_poses = poses_for([centers[0]])
    moved_poses = dict(base_poses)
    moved_poses["wrist"] = base_poses["wrist"].copy()
    moved_poses["wrist"][:3, 3] = moved_poses["wrist"][:3, 3] + np.array([0.03, 0.0, 0.0])
    cam_session = SpatialPerception(robot)
    forbid_droid(cam_session)
    first_cam = capture(40, base_poses, boxes_of([centers[0]], ["red"]), joints)
    second_cam = capture(41, moved_poses, boxes_of([centers[0]], ["red"]), joints)
    cam_before = cam_session.reperceive(first_cam, q=q, T_world_tcp=tcp, gripper_measured=(0.0,))
    cam_after = cam_session.reperceive(second_cam, q=q, T_world_tcp=tcp, gripper_measured=(0.0,))
    report["scenes"]["moving_camera"] = {
        "ids_before": [] if not cam_before["objects"] else [obj["id"] for obj in cam_before["objects"]],
        "match": match(cam_after["objects"] or [], [centers[0]]),
        "ids": [] if not cam_after["objects"] else [obj["id"] for obj in cam_after["objects"]],
        "notes": cam_after["notes"],
    }
    # Held and released. The gripper reading is Apple's 0..1 scale.
    held_session, held_snap, _elapsed = perceive(
        robot, q, tcp, 50, boxes_of([centers[0]], ["red"]), joints, gripper_cmd=1,
        gripper_measured=(0.45, 0.45, 0.45, 0.45, 0.45))
    signature = held_session.pick_signature(held_snap["objects"][0]["id"]) if held_snap["objects"] else None
    report["scenes"]["in_grasp"] = {"held": held_snap["held"], "match": match(held_snap["objects"] or [], [centers[0]]),
                                    "signature": None if signature is None else {"table_z": signature.get("table_z")}}
    if held_snap["held"]["grip_state"] != "object":
        raise AssertionError(f"closed gripper on a partial reading was {held_snap['held']}")
    release_group = capture(51, poses_for([centers[1]]), boxes_of([centers[1]], ["red"]), joints)
    if held_snap["objects"]:
        held_id = held_snap["objects"][0]["id"]
        held_obj = held_session.state.perception.objects[held_id]
        shift = centers[1] - centers[0]
        held_session.note_release(held_id, np.asarray(held_obj.verts).mean(0) + shift,
                                  np.asarray(held_obj.verts) + shift, held_obj.faces, held_obj.color)
        released = held_session.reperceive(
            release_group, q=q, T_world_tcp=tcp, gripper_cmd=0, gripper_measured=(0.0, 0.0),
            wanted=(held_id,))
        report["scenes"]["released"] = {"before": held_id, "after": [item["id"] for item in released["objects"]],
                                        "kept": held_id in {item["id"] for item in released["objects"]},
                                        "notes": released["notes"], "held": released["held"]}
    q_grasp, tcp_grasp = tcp_over_table(robot)
    grasp_center = tcp_grasp[:3, 3]
    grasp_joints = joint_dict(robot, q_grasp, {"pgc_finger": 0.012, "pgc_finger_mimic": 0.012})
    _grasp, grasp_snap, _elapsed = perceive(
        robot, q_grasp, tcp_grasp, 60, boxes_of([grasp_center], ["red"], size=0.03), grasp_joints,
        gripper_cmd=1, gripper_measured=(0.45, 0.45, 0.45, 0.45, 0.45))
    report["scenes"]["at_tcp"] = {
        "tcp_m": grasp_center.tolist(),
        "q": q_grasp.tolist(),
        "held": grasp_snap["held"],
        "notes": grasp_snap["notes"],
        "match": match(grasp_snap["objects"] or [], [grasp_center]),
        "objects": grasp_snap["objects"],
    }
    at_tcp = report["scenes"]["at_tcp"]["match"]
    if at_tcp["matched"] != 1 or at_tcp["max_mm"] > 15.0:
        raise AssertionError(f"self-filter hid the 30 mm near-TCP object: {at_tcp}")
    if grasp_snap["held"]["candidate_id"] is None:
        raise AssertionError("Apple held_from could not locate the observed candidate")
    print(f"SCENE at_tcp {json.dumps(at_tcp)}", flush=True)
    # Stride changes the fused cloud from the same frames.
    dense = one.fuse(stale_group, stride=1)
    sparse = one.fuse(stale_group, stride=2, max_depth=2.5, crop=True)
    report["cloud"] = {"stride_1": int(len(dense[0])), "stride_2": int(len(sparse[0])),
                       "per_cam_stride_1": {key: int(value) for key, value in dense[2].items()}}
    if report["cloud"]["stride_2"] >= report["cloud"]["stride_1"]:
        raise AssertionError(f"stride did not thin the cloud: {report['cloud']}")
    calls = sorted(set(one.calls + session.calls + held_session.calls + cam_session.calls + mover.calls))
    report["apple_calls"] = calls
    report["apple_pin"] = one.apple_pin
    report["apple_source"] = one.apple_source
    report["seconds"] = round(time.perf_counter() - started, 3)
    dump(OUT / "comparison" / "scenes.json", {key: value for key, value in report["scenes"].items()})
    dump(OUT / "segmentation" / "scenes.json", report["scenes"])
    dump(OUT / "object-tracking" / "ids.json", {
        "repeat": report["scenes"]["one_cube"].get("id_repeat"),
        "noise_1mm": report["scenes"]["one_cube"].get("id_noise_1mm"),
        "moved": report["scenes"].get("moved"),
        "released": report["scenes"].get("released"),
        "moving_camera": report["scenes"].get("moving_camera"),
    })
    dump(OUT / "self-filter.json", filtered)
    np.savez_compressed(OUT / "comparison" / "one_cube_cloud.npz", xyz=one.last_scan.xyz, rgb=one.last_scan.rgb)
    dump(OUT / "apple_report.json", report)
    print("apple perception ok", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        dump(OUT / "apple_report_error.txt", {"error": "see traceback"})
        raise
