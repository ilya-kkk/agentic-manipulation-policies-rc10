"""Reconstruct the archived Cartesian preview, offline. Run directly; stdout is JSON.

No robot clients, ROS nodes, simulator, network, scene mutation, or command dispatch.
The collision oracle is deliberately limited to the named tool/world boxes.
"""
import hashlib
import json
import math
import subprocess
import tempfile
import types
import zipfile
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

import hppfcl as fcl
import numpy as np
import xacro
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[2]
OLD = "da4df75804cb2ae5cb452a685abdd7e93d4a6a0c"
PGC = "fe1d5695c0eda74bd0edaae07b9237d6cfa04bba"
ARM = [f"joint_{i}" for i in range(1, 7)]
FINGERS = {"left_finger", "right_finger"}
TARGET = "obj3"
PKG = "src/rc10_description"
BRIDGE = "src/amp_ros_bridge/amp_ros_bridge"


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def source(rev, path):
    return git("show", f"{rev}:{path}")


def module(rev, name):
    # Only import the two pure numerical routines from the immutable, reviewed pins.
    mod = types.ModuleType(name)
    exec(compile(source(rev, f"{BRIDGE}/{name}.py"), f"{rev}:{name}.py", "exec"), mod.__dict__)
    return mod


def xyz(values):
    t = np.eye(4)
    t[:3, 3] = values
    return t


class Model:
    def __init__(self, rev, tmp):
        desc = tmp / rev
        prefix = f"{PKG}/urdf/"
        for path in git("ls-tree", "-r", "--name-only", rev, prefix).splitlines():
            dest = desc / path.removeprefix(PKG + "/")
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_text(source(rev, path).replace("$(find rc10_description)", str(desc))
                            .replace("$(find rc10_moveit_config)", str(tmp / "unused-in-mock")))
        root = ET.fromstring(xacro.process_file(str(desc / "urdf/rc10.urdf.xacro")).toxml())
        geo = module(rev, "geometry")
        self.boxes = []
        for link in root.findall("link"):
            for col in link.findall("collision"):
                name = link.get("name")
                if name in FINGERS | {"tool0", "wrist_camera_link"}:
                    size = geo.vector(col.find("geometry/box").get("size"))
                    self.boxes.append((name, geo.origin(col.find("origin")), size))
                # FK needs the complete joint tree, not collision envelopes/mesh hulls.
                link.remove(col)
        self.geom = geo.Geometry(ET.tostring(root), desc)
        self.cart = module(rev, "cartesian")
        self.jaws = [j.get("name") for j in root.findall("joint") if j.get("type") == "prismatic"]
        self.open = .036 if rev == OLD else .025  # server.OPEN / gripper_model.FINGER_OPEN
        limits = yaml.safe_load(source(rev, "src/rc10_moveit_config/config/joint_limits.yaml"))["joint_limits"]
        self.limits = [np.array([limits[n][k] for n in ARM]) for k in ("max_velocity", "max_acceleration")]

    def joints(self, q, jaw):
        return {**dict(zip(ARM, q)), **dict.fromkeys(self.jaws, jaw)}

    def tcp(self, q):
        return self.geom.transforms(self.joints(q, self.open))["tcp"]

    def path(self, q, waypoints, interp):
        return self.cart.sample_path(self.geom, self.joints(q, self.open), ARM,
                                     waypoints, interp, *self.limits)

    def fit(self, tcp, seed):
        def residual(q):
            tf = self.tcp(q)
            return np.r_[tf[:3, 3] - tcp[:3, 3],
                         Rotation.from_matrix(tf[:3, :3] @ tcp[:3, :3].T).as_rotvec()]
        q = least_squares(residual, seed, bounds=np.array([self.geom.limits[n][:2] for n in ARM]).T,
                          gtol=1e-12).x
        assert np.linalg.norm(residual(q)) < 1e-7
        return q


def box(size, tf):
    return fcl.Box(*size), fcl.Transform3f(tf[:3, :3], tf[:3, 3])


def overlaps(a, b):
    return bool(fcl.collide(*a, *b, fcl.CollisionRequest(), fcl.CollisionResult()))


class Scene:
    def __init__(self, table, aabbs):
        self.table = table
        self.top = table[0][2] + table[1][2] / 2
        self.aabbs = aabbs
        self.world = {"table": box(table[1], xyz(table[0]))}
        for name, bounds in aabbs.items():
            lo, hi = np.array(bounds)
            self.world[name] = box(hi - lo, xyz((lo + hi) / 2))

    def check(self, model, q, jaw, carried=None):
        frames = model.geom.transforms(model.joints(q, jaw))
        world = dict(self.world)
        if carried is not None:
            # Keep the observed size and orientation, transform rigidly with the TCP.
            lo, hi = np.array(self.aabbs[TARGET])
            placed = frames["tcp"] @ carried
            world[TARGET] = box(hi-lo, placed)
        hits = set()
        tip = float("inf")
        for link, local, size in model.boxes:
            tf = frames[link] @ local
            body = box(size, tf)
            if link in FINGERS:
                tip = min(tip, tf[2, 3] - abs(tf[2, :3]) @ (size / 2))
            for name, obj in world.items():
                if overlaps(body, obj):
                    hits.add((name, link))
        if carried is not None:
            # Observed AABB already straddles the modeled plane. Report this bias;
            # flag worsening rather than declaring exact initial support clearance.
            bottom = placed[2, 3] - abs(placed[2, :3]) @ ((hi-lo)/2)
            if bottom < min(lo[2], self.top) - 1e-6:
                hits.add(("table", "carried_target"))
            for name in self.aabbs.keys() - {TARGET}:
                if overlaps(world[TARGET], world[name]):
                    hits.add((name, "carried_target"))
        return hits, tip - self.top


def trace(scene, model, qs, start, jaw, carried=None):
    previous = start
    first, clearance = None, float("inf")
    for i, point in enumerate(qs):
        steps = max(1, math.ceil(max(abs(point - previous)) / .01))
        for k in range(1, steps + 1):
            hits, gap = scene.check(model, previous + (point - previous)*k/steps, jaw, carried)
            if carried is not None:
                hits -= {(TARGET, finger) for finger in FINGERS}
            if hits and first is None:
                first = {"point": i, "fraction": [k, steps], "pairs": sorted("/".join(p) for p in hits)}
            clearance = min(clearance, gap)
        previous = point
    return {"first_contact": first, "min_finger_table_mm": round(1000*clearance, 3)}


def replay(model, scene, start, req):
    wps = req["waypoints"]
    interp = req.get("interp", "minjerk")
    [(when, close, at)] = model.cart.gripper_changes(0, wps)
    assert close == 1
    # Historical _validate_arm built each phase from fresh *live* arm state,
    # not the end of the preceding predicted phase (client.validate_path).
    try:
        times, qs, _, minimum = model.path(start, wps, interp)
    except ValueError as exc:
        out = {"composite": "sampler refused", "reason": str(exc)}
    else:
        out = {"min_duration_s": round(minimum, 5)}
        if minimum > times[-1] + .001:
            out["composite"] = "timing"
        else:
            _, approach = model.cart.slice_samples(times, qs, 0, when)
            _, lift = model.cart.slice_samples(times, qs, when, times[-1])
            out["approach"] = trace(scene, model, approach, start, model.open)
            if out["approach"]["first_contact"]:
                out["composite"] = "approach contact"
            else:
                out["legacy_lift"] = trace(scene, model, lift, start, 0)
                out["composite"] = "post-close contact" if out["legacy_lift"]["first_contact"] else "no subset collision"

    # A separate pinned Cartesian preview for each split leg. Rebase time only.
    # The close waypoint holds the same pose as the open descent endpoint.
    assert wps[at]["pos"] == wps[at-1]["pos"] and wps[at]["quat"] == wps[at-1]["quat"]
    try:
        _, split_in, _, t_in = model.path(start, wps[:at], interp)
    except ValueError as exc:
        return {**out, "split": "approach sampler refused", "split_reason": str(exc)}
    split_wps = [{**wp, "t": wp["t"] - when} for wp in wps[at+1:]]
    out["split_approach_min_s"] = round(t_in, 5)
    if t_in > wps[at-1]["t"]+.001:
        out["split"] = "approach timing; geometry not checked"
        return out
    out["split_approach"] = trace(scene, model, split_in, start, model.open)
    _, clearance = scene.check(model, split_in[-1], model.open)
    out["target_top_above_lowest_open_finger_at_close_mm"] = round(
        (scene.aabbs[TARGET][1][2] - scene.top - clearance) * 1000, 3)
    if out["split_approach"]["first_contact"]:
        out["split"] = "approach blocked"
        return out
    try:
        _, split_out, _, t_out = model.path(split_in[-1], split_wps, interp)
    except ValueError as exc:
        return {**out, "split": "lift sampler refused", "split_reason": str(exc)}
    out["split_lift_min_s"] = round(t_out, 5)
    if t_out > split_wps[-1]["t"]+.001:
        out["split"] = "lift timing; close/lift geometry not checked"
        return out
    out["split_lift_if_closed_empty_world_unchanged"] = trace(scene, model, split_out, split_in[-1], 0)
    for jaw in np.linspace(model.open, 0, math.ceil(model.open / .00025) + 1):
        hits, _ = scene.check(model, split_in[-1], jaw)
        pad_pairs = {(TARGET, finger) for finger in FINGERS}
        if hits - pad_pairs:
            out["split"] = "non-target or non-finger close contact"
            break
        if hits == pad_pairs:
            lo, hi = np.array(scene.aabbs[TARGET])
            attached = np.linalg.inv(model.tcp(split_in[-1])) @ xyz((lo+hi)/2)
            out["bilateral_each_slide_m"] = round(jaw, 6)
            out["split_lift"] = trace(scene, model, split_out, split_in[-1], jaw, attached)
            out["split"] = ("conditional bilateral lift" if not out["split_lift"]["first_contact"]
                            else "lift blocked")
            break
    else:
        out["split"] = "no bilateral contact; lift not checked"
    return out


def load_archives():
    inventory, session = {}, None
    for path in sorted((ROOT / "logs").glob("*.zip")):
        with zipfile.ZipFile(path) as archive:
            entries = {}
            for name in archive.namelist():
                raw = archive.read(name)  # CRC checked; parse all records, not just first match
                data = ([json.loads(line) for line in raw.splitlines()] if name.endswith(".jsonl")
                        else json.loads(raw) if name.endswith(".json") else raw.decode())
                entries[name] = data
            inventory[path.name] = {n: len(v) if n.endswith(".jsonl") else "read" for n, v in entries.items()}
            if path.name == "20261208-115758-agent-logs.zip":
                session = entries
    assert session is not None
    return inventory, session


def run():
    inventory, session = load_archives()
    sdk = session["sdk.jsonl"]
    table_xml = ET.fromstring(source(OLD, "src/rc10_simulation/worlds/workcell.sdf")).find(".//model[@name='table']")
    table = [np.fromstring(table_xml.findtext(path), sep=" ")[:3] for path in
             ["pose", "link/collision/geometry/box/size"]]
    with tempfile.TemporaryDirectory() as tmp:
        old, pgc = (Model(rev, Path(tmp)) for rev in (OLD, PGC))
        aabbs, cases, fits = {}, [], []
        for i, row in enumerate(sdk, 1):
            resp = row["response"]
            if row["route"] == "api/agent/observation":
                obs = resp
                for obj in obs["objects"]:
                    lo, hi = np.array(obj["aabb"])
                    if min(hi-lo) >= .03 and max(hi-lo) <= .12:
                        aabbs[obj["id"]] = obj["aabb"]
                        if obj["id"] == TARGET:
                            target_line = i
                            target_obb = obj["obb"]
            if row["route"] == "api/agent/robot":
                fits.append({"line": i, "tcp_position_error_mm_at_logged_q": [
                    round(1000*np.linalg.norm(m.tcp(resp["q"])[:3, 3]-resp["tcp_pose"][:3]), 6)
                    for m in (old, pgc)]})
            req = row["request"] or {}
            if len(req.get("waypoints", [])) < 2:
                continue
            q = np.array(resp.get("q", obs["robot"]["q"]))
            scene = Scene(table, aabbs)
            cases.append({"sdk_line": i, "route": row["route"], "status": row["status"], "request": req,
                          "recorded": resp["message"], "recorded_min_s": resp.get("min_duration"),
                          "start_q": q.tolist(), "q_source": "reply" if "q" in resp else "preceding observation",
                          "target_observation_line": target_line, "target_aabb": aabbs[TARGET],
                          "perceived_target_obb_not_collision_box": target_obb,
                          "target_semantically_visible": any(obj["id"] == TARGET for obj in obs["objects"]),
                          "observed_table_z": obs["table_z"], "modeled_table_z": scene.top,
                          "primitive": replay(old, scene, q, req),
                          "pgc_same_tcp": replay(pgc, scene, pgc.fit(old.tcp(q), q), req)})
        return {"pins": [OLD, PGC], "inventory": inventory, "fit": fits, "cases": cases,
                "archive_sha256": hashlib.sha256((ROOT/"logs/20261208-115758-agent-logs.zip").read_bytes()).hexdigest(),
                "archived_dispatches": [{"line": i, "route": r["route"], "plan": r["response"].get("plan_id")}
                                        for i, r in enumerate(sdk, 1) if r["route"] in
                                        ("api/plan/execute", "api/gripper") and r["response"]["ok"]],
                "archived_held_states": dict(Counter(r["held"]["state"] for r in session["measured_motion.jsonl"])),
                "forget_acknowledgements": [r["response"] for r in sdk if r["route"] == "api/agent/forget_object"],
                "accepted_single_waypoint_preview_lines": [i for i, r in enumerate(sdk, 1)
                    if r["route"] == "api/plan/preview" and r["response"]["ok"] and
                    len(r["request"]["waypoints"]) == 1],
                "archived_evaluation": session["metadata.json"]["evaluation_result"]}


if __name__ == "__main__":
    print(json.dumps(run(), indent=2, allow_nan=False))
