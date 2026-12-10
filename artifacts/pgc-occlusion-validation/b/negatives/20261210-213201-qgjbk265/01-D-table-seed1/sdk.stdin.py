"""Exercise the installed amp1_basic SDK through its real persistent bwrap kernel.

The default fixture verifies SDK request and reply behavior without moving the robot.
Use --live with a prepared Gazebo bridge to verify measured motion and perception.
"""

import argparse
import json
import secrets
import sys
import tempfile
import threading
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from amp.agents.run import install_sdk
from amp.gateway.policy import load_policy
from amp.harnesses import registry
from amp.kernel import Kernel
from amp.trace.redact import DEFAULT, register_secret
from rc10_amp.__main__ import Proxy, bridge_call
from rc10_amp.sdk_patch import verify
from rc10_amp.security.redact import redact

INSTRUCTION = "RC10 SDK preflight in the prepared test scene"


class FixtureStatus(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path != f"/s/{self.server.episode_token}/_episode":
            self.send_error(404)
            return
        reply = json.dumps({"state": "ready", "instruction": INSTRUCTION}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)


@contextmanager
def episode_kernel(live):
    spec = registry.load("amp1_basic")
    with tempfile.TemporaryDirectory(prefix="rc10-sdk-contract-") as directory:
        path = Path(directory)
        with ThreadingHTTPServer(("127.0.0.1", 0), Proxy if live else FixtureStatus) as server:
            server.episode_token = secrets.token_urlsafe(32)
            register_secret(server.episode_token)
            worker_token = None
            if live:
                server.policy = load_policy(registry.DEFAULT.path(spec, spec.route_policy))
                worker_token = bridge_call("POST", "/_episode/begin", {"instruction": INSTRUCTION})["token"]
                server.worker_token = worker_token
                register_secret(worker_token)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                port = server.server_port
                (path / "episode.json").write_text(json.dumps({
                    "gateway": f"http://127.0.0.1:{port}", "token": server.episode_token,
                    "instruction": INSTRUCTION,
                }))
                sdk = install_sdk(spec, registry.sdk_source(spec), path)
                kernel = Kernel(path, python=Path(sys.executable), sdk_dir=sdk,
                                gateway_port=port, sandbox="bwrap", bootstrap=spec.bootstrap,
                                deadline=True)
                try:
                    kernel.start(ready_timeout_s=45)
                    yield kernel, spec.version
                finally:
                    kernel.close()
            finally:
                server.shutdown()
                thread.join()
                if worker_token is not None:
                    primary = sys.exc_info()[1]
                    try:
                        bridge_call("POST", f"/s/{worker_token}/_episode/finish", {})
                    except Exception as cleanup:
                        if primary is None:
                            raise
                        primary.add_note(f"Episode cleanup also failed: {type(cleanup).__name__}: {cleanup}")


def run(kernel, stage, code, timeout_s=150):
    result = kernel.run(code, timeout_s=timeout_s)
    if result.stdout:
        print(redact(DEFAULT.text(result.stdout.rstrip())), flush=True)
    if result.error or result.timed_out:
        raise RuntimeError(f"{stage} failed: {redact(DEFAULT.text(result.error or 'timeout'))}")
    print(f"PASS {stage}", flush=True)


FIXTURE = """
from robolab_harness.client import HarnessError

calls = []
def fixture(method, path, body=None, **kw):
    calls.append((method, path, body))
    if path == "api/agent/observation":
        return {"robot": {"gripper_cmd": 1}}
    if path == "api/agent/wait":
        return {"observation": {"last_chunk": {"status": "done"}}}
    if path == "api/plan/preview":
        return {"ok": True, "plan_id": f"id-{len(calls)}", "issues": []}
    return {"ok": True}

ep._request = fixture
assert ep.observe()["robot"]["gripper_cmd"] == 1
wp = rh.waypoint(2, [0.6, 0, 0.4, 1, 0, 0, 0])
a = ep.preview(iter([wp]), speed_scale=0.5)
b = ep.preview([{**wp, "gripper": 0}])
assert a["plan_id"] != b["plan_id"]
assert a["request"]["waypoints"][0].get("gripper") is None
sent = [body for _, path, body in calls if path == "api/plan/preview"]
assert sent[0]["waypoints"][0]["gripper"] == 1 and sent[0]["speed_scale"] == 0.5
assert not any(path == "api/plan/execute" for _, path, _ in calls)
done = ep.execute(a)
assert calls[-2] == ("POST", "api/plan/execute", {"plan_id": a["plan_id"]})
assert done["observation"]["last_chunk"] == done["last_chunk"] == {"status": "done"}
ep.move_to([0.6, 0, 0.4, 1, 0, 0, 0], 2, gripper=1, wait=False)
assert calls[-1] == ("POST", "api/plan/execute", {"plan_id": f"id-{len(calls) - 1}"})
ep.execute([wp], wait=False)
assert calls[-1][2]["waypoints"][0]["gripper"] == 1
for action, route in [
    (lambda: ep.gripper(False), "api/gripper"),
    (ep.hold, "api/hold"),
    (ep.home, "api/home"),
]:
    assert action()["observation"]["last_chunk"]["status"] == "done"
    assert calls[-2][1] == route
assert ep.stop()["ok"] and calls[-1][1] == "api/stop"
count = len(calls)
try:
    ep.execute({**a, "plan_id": ""})
except HarnessError as exc:
    assert "no plan_id" in exc.message
else:
    raise AssertionError("an invalid preview was submitted")
assert len(calls) == count

bound = ep.preview({"ee": "lab_arm", "waypoints": [{**wp, "gripper": 1}]})
with ep._bind("other_arm"):
    ep.execute(bound, wait=False)
    assert ep._ee == "other_arm"
assert calls[-1] == ("POST", "api/plan/execute", {"plan_id": bound["plan_id"], "ee": "lab_arm"})

def never_idle(method, path, body=None, **kw):
    if path == "api/agent/wait":
        return {"timed_out": True}
    return fixture(method, path, body, **kw)

ep._request = never_idle
try:
    ep.execute(b, timeout_s=0)
except HarnessError as exc:
    assert "timed out" in exc.message
else:
    raise AssertionError("SDK execute wait returned without an idle observation")
"""

LIVE_INPUTS = """
import json
import os
from pathlib import Path
from robolab_harness.client import HarnessError

initial = ep.observe()
robot = initial["robot"]
before = np.array(robot["q"])
pose = np.array(robot["tcp_pose"])
assert before.shape == (6,) and np.all(np.isfinite(before))
assert pose.shape == (7,) and np.all(np.isfinite(pose))
assert "OPENROUTER_API_KEY" not in os.environ and "RC10_CONTROL_KEY" not in os.environ
for secret in ("/run/secrets/openrouter_api_key", "/run/rc10-control/key", "/var/run/docker.sock"):
    assert not Path(secret).exists(), secret
for route in ("api/dashboard/telemetry", "api/dashboard/world"):
    try:
        ep._get(route)
    except HarnessError as exc:
        assert exc.status == 403
    else:
        raise AssertionError(f"privileged route accessible: {route}")

for cam in ("scene", "wrist", "j1_mount"):
    rgb, depth = ep.rgb(cam), ep.depth(cam)
    assert rgb.shape[:2] == depth.shape and np.any(np.isfinite(depth) & (depth > 0))
    ep.camera(cam, obs=initial)
    model = initial["cameras"][cam]
    assert np.asarray(model["K"]).shape == (3, 3)
    assert np.asarray(model["T_world_cam"]).shape == (4, 4)
cloud = ep.cloud(cams=["scene", "wrist", "j1_mount"], stride=12, crop=False)
assert len(cloud.xyz) > 0 and np.all(np.isfinite(cloud.xyz))
objects = ep.objects()
geometry = [obj for obj in objects if obj.aabb is not None]
assert geometry and any("Apple perception" in note and "freshness ok" in note
                        for note in initial["perception_notes"]), initial["perception_notes"]
xyz, rgb = ep.object_points(geometry[0])
assert len(xyz) > 0 and np.all(np.isfinite(xyz))
print(json.dumps({"camera_names": sorted(initial["cameras"]), "cloud_points": len(cloud.xyz),
                  "objects": objects.ids(), "perception_notes": initial["perception_notes"]}))
"""

LIVE_KINEMATICS = """
lo, hi = np.array(robot["q_min"]), np.array(robot["q_max"])
too_far = [2.5, 2.5, 2.5, 1, 0, 0, 0]
single = ep.ik(pose, seed=before, max=4)
batch = ep.ik_batch([pose, too_far], seed=before)
assert single["reachable"] and [row["reachable"] for row in batch] == [True, False]
for solution in single["solutions"] + batch[0]["solutions"]:
    q = np.array(solution["q"])
    margin = np.min(np.minimum(q - lo, hi - q))
    assert abs(solution["limit_margin_rad"] - margin) <= 1e-5
    assert abs(solution["dist_from_seed_rad"] - np.linalg.norm(q - before)) <= 1e-5
    assert isinstance(solution["singular"], bool)
assert single["solutions"][0]["pos_err_mm"] < 5
assert single["solutions"][0]["rot_err_deg"] < 3
assert len(single["solutions"]) >= 2
assert all(np.max(np.abs(np.array(left["q"]) - right["q"])) >= 0.05
           for i, left in enumerate(single["solutions"]) for right in single["solutions"][:i])
check = ep.check(before)
checks = ep.check_batch([before, before], held=False)
assert isinstance(check["collision_free"], bool)
assert len(checks) == 2 and checks[0]["collision_free"] == checks[1]["collision_free"]
item = next((obj for obj in geometry if obj.kind == "object"), None)
assert item is not None, "no perceived object for held and ignore checks"
ep.check(before, held=item.id)
ep.check(before, ignore=[item.id])
print(json.dumps({"ik": single, "ik_batch": batch, "check": check, "held_object": item.id}))
"""

LIVE_PREVIEW = """
ep.home()
ep.hold(0.5)
print('FINGER after home', ep.observe()['robot']['gripper_fingers_m'])
start = ep.fk()
before = np.array(start["q"])
pose = np.array(start["tcp_pose"])
target_a, target_b = pose.copy(), pose.copy()
target_a[2] += 0.012
target_b[2] += 0.022
a = ep.preview([rh.waypoint(2.0, target_a)])
b = ep.preview([rh.waypoint(2.5, target_b)])
assert a["ok"] and b["ok"] and a["plan_id"] != b["plan_id"], (a.get("message"), b.get("message"))
after_preview = np.array(ep.fk()["q"])
assert np.max(np.abs(after_preview - before)) < 0.001
done = ep.execute(a)
print('FINGER after execute', done['observation']['robot']['gripper_fingers_m'])
assert done["plan_id"] == a["plan_id"] and done["plan_id"] != b["plan_id"]
assert done["last_chunk"] == done["observation"]["last_chunk"]
assert len(done["dispatched"]) == 1
arm = done["dispatched"][0]
assert arm["kind"] == "arm"
np.testing.assert_allclose(arm["positions"], a["q"], atol=1e-12, rtol=0)
np.testing.assert_allclose(arm["times"], a["t"], atol=1e-8, rtol=0)
moved = np.array(done["observation"]["robot"]["q"])
reached = np.array(done["observation"]["robot"]["tcp_pose"])
assert np.max(np.abs(moved - before)) > 0.003
assert np.linalg.norm(reached[:3] - target_a[:3]) < 0.003
try:
    ep.execute(b)
except HarnessError as exc:
    assert "state changed" in exc.message.lower(), exc.message
else:
    raise AssertionError("a preview from an earlier arm state was accepted")
moved_back = ep.move_to(pose, 2)
print('FINGER after move back', moved_back['observation']['robot']['gripper_fingers_m'])
assert np.linalg.norm(np.array(moved_back["observation"]["robot"]["tcp_pose"][:3]) - pose[:3]) < 0.003
print(json.dumps({"chosen_plan": a["plan_id"], "other_plan": b["plan_id"],
                  "matched_arm_samples": len(arm["positions"]), "q_before": before.tolist(),
                  "q_after_preview": after_preview.tolist(), "q_after_execute": moved.tolist(),
                  "tcp_before": pose.tolist(), "tcp_after_execute": reached.tolist()}))
"""

LIVE_GRIPPER = """
print('FINGER before gripper', ep.observe()['robot']['gripper_fingers_m'])
gripper_open = ep.gripper(False)["observation"]["robot"]
gripper_closed = ep.gripper(True)["observation"]["robot"]
print(json.dumps({"open_gap_m": gripper_open["gripper_gap_m"],
                  "closed_gap_m": gripper_closed["gripper_gap_m"],
                  "open_fingers_m": gripper_open["gripper_fingers_m"],
                  "closed_fingers_m": gripper_closed["gripper_fingers_m"]}))
assert gripper_open["gripper_gap_m"] - gripper_closed["gripper_gap_m"] > 0.03
assert np.all(np.array(gripper_open["gripper_fingers_m"]) >
              np.array(gripper_closed["gripper_fingers_m"]) + 0.01)
assert not (ep.observe().get("held") or {}).get("object"), "empty close reported an object"
holding = ep.hold(0.35)["observation"]["robot"]
np.testing.assert_allclose(holding["q"], gripper_closed["q"], atol=0.001, rtol=0)
current = np.array(holding["tcp_pose"])
up = current.copy()
up[2] += 0.012
sequence = ep.preview([rh.waypoint(0.7, current, 0), rh.waypoint(2.7, up, 0)])
assert sequence["ok"], sequence["message"]
combined = ep.execute(sequence)
assert [part["kind"] for part in combined["dispatched"]].count("gripper") == 1
assert any(part["kind"] == "arm" for part in combined["dispatched"])
assert combined["observation"]["robot"]["gripper_gap_m"] > gripper_closed["gripper_gap_m"] + 0.03
home = ep.home()["observation"]["robot"]
np.testing.assert_allclose(home["q"], home["q_home"], atol=0.01, rtol=0)
print(json.dumps({"open_gap_m": gripper_open["gripper_gap_m"],
                  "closed_gap_m": gripper_closed["gripper_gap_m"],
                  "open_fingers_m": gripper_open["gripper_fingers_m"],
                  "closed_fingers_m": gripper_closed["gripper_fingers_m"],
                  "hold_q": holding["q"], "home_q": home["q"]}))
"""

LIVE_STOP = """
import threading
import time

current = np.array(ep.fk()["tcp_pose"])
higher = current.copy()
higher[2] += 0.035
moving = ep.preview([rh.waypoint(8.0, higher)])
assert moving["ok"], moving["message"]
errors = []
def move():
    try:
        ep.execute(moving, wait=False)
    except HarnessError as exc:
        errors.append(exc.message)

thread = threading.Thread(target=move)
thread.start()
seen_motion = False
try:
    deadline = time.monotonic() + 30
    while thread.is_alive() and time.monotonic() < deadline:
        measured = np.array(ep.fk()["tcp_pose"])
        if np.linalg.norm(measured[:3] - current[:3]) >= 0.003:
            seen_motion = True
            break
        time.sleep(0.08)
finally:
    try:
        stopped = ep.stop()
    except HarnessError as exc:
        print(json.dumps({"stop_confirmation": (exc.reply or {}).get("stop_confirmation")}), flush=True)
        raise
    finally:
        thread.join(timeout=10)
assert seen_motion and not thread.is_alive(), "no active motion was measured before stop"
assert stopped["motion_stopped"] and stopped["stop_confirmation"]["confirmed"], stopped
still = ep.fk()
time.sleep(0.25)
np.testing.assert_allclose(ep.fk()["q"], still["q"], atol=0.001, rtol=0)
assert np.linalg.norm(np.array(still["tcp_pose"][:3]) - higher[:3]) > 0.005
assert errors, "active execution completed without reporting a stop"
print(json.dumps({"stop_confirmation": stopped["stop_confirmation"], "tcp_stopped": still["tcp_pose"]}))
ep.home()
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="move the robot in the prepared Gazebo scene")
    args = parser.parse_args()
    digest = verify()
    with episode_kernel(args.live) as (kernel, version):
        run(kernel, "sandbox SDK hash", (
            "import hashlib, robolab_harness.client\n"
            "from pathlib import Path\n"
            f"assert hashlib.sha256(Path(robolab_harness.client.__file__).read_bytes()).hexdigest() == {digest!r}\n"
            f"print('amp1_basic version {version}, sandbox SDK SHA-256 {digest}')"
        ))
        if args.live:
            for stage, source in (
                ("cameras, Apple perception and isolation", LIVE_INPUTS),
                ("IK and collision checks", LIVE_KINEMATICS),
                ("exact preview selection and measured arm motion", LIVE_PREVIEW),
                ("gripper, hold, composed motion and home", LIVE_GRIPPER),
                ("stop during measured motion", LIVE_STOP),
            ):
                run(kernel, stage, source)
        else:
            run(kernel, "SDK requests and observations (fixture)", FIXTURE)



print('SDK sha256', verify(), flush=True)
with episode_kernel(True) as (kernel, version):
    print('amp1_basic', version, flush=True)
    try:
        run(kernel, 'sdk', '"""Code sent to Apple\'s amp1_basic bwrap kernel. No evaluator or world inputs."""\nimport json\nimport threading\nimport time\n\nimport numpy as np\nfrom robolab_harness.geometry import top_down, waypoint\n\nEVENT_FILE = None\n\n\ndef event(stage, **fields):\n    line = json.dumps({"stage": stage, "wall_ns": time.time_ns(), **fields}, default=lambda v: v.tolist())\n    if EVENT_FILE:\n        with open(EVENT_FILE, "a") as out:\n            print(line, file=out)\n    print("COMPOSITE " + line, flush=True)\n\n\ndef detect(obs, color, container=False):\n    found = []\n    for obj in obs["objects"]:\n        if not obj.get("aabb"):\n            continue\n        lo, hi = np.array(obj["aabb"], dtype=float)\n        size = hi - lo\n        rgb = np.asarray(obj["color"], dtype=float)\n        channel = {"red": 0, "green": 1, "blue": 2}[color]\n        if (color not in obj["label"].split("·")[0].lower()\n                and rgb[channel] < max(np.delete(rgb, channel)) + 25):\n            continue\n        if not np.all(np.isfinite(size)) or min(size) <= 0:\n            continue\n        if (min(size[:2]) >= .11 if container else max(size) <= .10 and min(size[:2]) >= .015):\n            found.append((obj.get("n_points") or 0, obj["id"], lo, hi))\n    if not found:\n        raise RuntimeError(f"No measured {color} {\'bin\' if container else \'cube\'}")\n    _, oid, lo, hi = max(found, key=lambda x: (x[0], x[1]))\n    if not container:\n        raw = ep.object_points(oid)\n        points = np.asarray(raw[0] if isinstance(raw, tuple) else raw, dtype=float)[:, :3]\n        if len(points) >= 100:\n            lo, hi = np.percentile(points, [2, 98], axis=0)\n    event("geometry", id=oid, lo=lo, hi=hi)\n    return oid, lo, hi\n\n\ndef preview(ep, label, rows):\n    t = 0.\n    waypoints = []\n    for duration, pose, closed in rows:\n        t += duration\n        waypoints.append(waypoint(t, pose, gripper=int(closed)))\n    event("request", label=label, waypoints=waypoints)\n    p = ep.preview(waypoints, interp="minjerk")\n    event("preview", label=label, **{k: p.get(k) for k in (\n        "ok", "plan_id", "issues", "diagnostics", "min_duration")})\n    return p\n\n\ndef execute(ep, label, p):\n    if not p.get("ok") or not p.get("plan_id"):\n        raise RuntimeError(f"refused {label}: {p.get(\'issues\')}")\n    reply = ep.execute(p)\n    obs = completed(reply, "execute")\n    event("execute", label=label, plan_id=p["plan_id"], tcp=obs["robot"]["tcp_pose"],\n          held=obs.get("held"), fingers=obs["robot"].get("gripper_fingers_m"))\n    return obs\n\n\ndef completed(reply, kind):\n    chunk = reply.get("last_chunk") or {}\n    if not (reply.get("ok") is True and chunk.get("status") == "done" and chunk.get("kind") == kind):\n        raise RuntimeError(f"{kind} unsuccessful: {chunk} / {reply.get(\'message\')}")\n    return reply["observation"]\n\n\ndef stop_during(ep, p, phase, start, grasp, bin_xy):\n    if not p.get("ok") or not p.get("plan_id"):\n        raise RuntimeError(f"{phase} never reached: compound preview refused")\n    errors = []\n\n    def run_motion():\n        try:\n            result = ep.execute(p, wait=False)  # bridge route blocks until execution terminates\n            errors.append(str(result.get("message")) if not result.get("ok") else "completed")\n        except Exception as exc:\n            errors.append(str(exc))\n\n    worker = threading.Thread(target=run_motion)\n    worker.start()\n    seen = False\n    try:\n        deadline = time.monotonic() + 150\n        while worker.is_alive() and time.monotonic() < deadline:\n            obs = ep.observe()\n            robot = obs["robot"]\n            if phase == "close" and robot["gripper_cmd"] == 1 and robot["gripper_gap_m"] >= .049:\n                # observe() may reuse a synchronized camera capture; ask for an actual new sample.\n                obs = ep.wait("frame", timeout_s=3, after_seq=obs["frame_seq"])\n                robot = obs["robot"]\n            tcp = np.array(ep.fk()["tcp_pose"][:3])\n            near = np.linalg.norm(tcp[:2] - grasp[:2]) < .02\n            state = (obs.get("held") or {}).get("state")\n            gap = robot["gripper_gap_m"]\n            seen = {"approach": np.linalg.norm(tcp-start) > .005 and tcp[2] > grasp[2]+.06 and gap > .048,\n                    "close": near and abs(tcp[2]-grasp[2]) < .012 and robot["gripper_cmd"] == 1\n                             and gap < .049 and state != "HOLDING_CONFIRMED",\n                    "postgrasp": near and state in ("GRASP_CANDIDATE", "HOLDING_CONFIRMED")\n                                 and tcp[2] > grasp[2]+.006,\n                    "transfer": state == "HOLDING_CONFIRMED" and not near\n                                and np.linalg.norm(tcp[:2]-bin_xy) > .03}[phase]\n            if seen and worker.is_alive():\n                event("stop_requested", phase=phase, tcp=tcp, held=state, gap=gap)\n                stopped = ep.stop()\n                event("stop_reply", reply=stopped)\n                if not (stopped.get("ok") and stopped.get("motion_stopped") and\n                        stopped.get("stop_confirmation", {}).get("confirmed")):\n                    raise RuntimeError("stop lacked fresh measured confirmation")\n                break\n            seen = False\n            time.sleep(.025)\n    finally:\n        if not seen and worker.is_alive():\n            ep.stop()\n        worker.join(timeout=12)\n    if not seen or worker.is_alive() or not errors or "cancel" not in errors[0].lower():\n        raise RuntimeError(f"unverified {phase} cancellation: observed={seen} terminal={errors}")\n    time.sleep(1.0)  # independent observer continues checking for later dispatch/drift\n\n\ndef negative(ep, name, obs, rows, at, yaw, cube_id, grasp, hover):\n    """Prove the *specified* contact was rejected, not a prior IK/timing failure."""\n    # MoveIt reports URDF link names: each finger now has distinct rigid\n    # backing and pad bodies. Either is forbidden for these negative paths.\n    fingers = {"left_finger", "right_finger", "left_finger_pad", "right_finger_pad"}\n    target = "col:" + cube_id\n    axis = np.asarray(at(grasp)[3:])\n    # Tool Y (closing axis) from the authored WXYZ quaternion.\n    w, x, y, z = axis\n    jaw = np.array([2*(x*y-z*w), 1-2*(x*x+z*z), 2*(y*z+x*w)])\n    base = rows[:-3]\n    if name == "table":\n        below = grasp + jaw*.075\n        below[2] = float(obs["table_z"]) - .025\n        attempts = [base + [(5., at(below + [0, 0, .10]), 0), (5., at(below), 0)]]\n        wanted = lambda pair: any("table" in a for a in pair) and bool(pair & (fingers | {"tool0"}))\n    elif name == "housing":\n        # Sideways housing sweeps against the observed cube (no target permission for tool0).\n        # Approach off the table, then advance housing along the horizontal tool axis.\n        attempts = []\n        for sign in (-1, 1):\n            quat = [2**-.5, 0., sign*2**-.5, 0.]\n            goal = grasp + [sign*.105, 0., .012]\n            attempts.append([(9., [*(goal + [0, 0, .15]), *quat], 0), (6., [*goal, *quat], 0)])\n        wanted = lambda pair: target in pair and "tool0" in pair\n    elif name in ("neighbor", "forget", "invalid-closed"):\n        obstacle = target\n        center = grasp\n        if name == "neighbor":\n            nid, lo, hi = detect(obs, "blue")\n            obstacle, center = "col:" + nid, (lo+hi)/2\n        if name == "forget":\n            result = ep.forget_object(cube_id)\n            if result.get("ok") is False or any(o["id"] == cube_id for o in ep.observe()["objects"]):\n                raise RuntimeError("object was not semantically forgotten")\n        if name == "invalid-closed":\n            attempts = [base + [(1., at(hover), 1), (5., at(center), 1)]]\n        else:\n            attempts = [[(9., at(center + jaw*side*.03 + [0, 0, .10]), 0),\n                         (5., at(center + jaw*side*.03), 0)] for side in (-1, 1)]\n        wanted = lambda pair: obstacle in pair and bool(pair & fingers)\n    elif name == "carried-wall":\n        _, lo, hi = detect(obs, "green", container=True)\n        xy = (lo + hi) / 2\n        attempts = []\n        for a in (0, 1):\n            for edge in (lo[a], hi[a]):\n                impact = xy.copy()\n                impact[a], impact[2] = edge, hi[2] - .012\n                z = max(hover[2]+.06, hi[2]+.12)\n                attempts.append(rows + [(4., at([*grasp[:2], z]), 1),\n                                        (9., at([*impact[:2], z]), 1), (4., at(impact), 1)])\n        wanted = lambda pair: target in pair and any(\n            any(wall in a for wall in ("bin_north", "bin_south", "bin_east", "bin_west")) for a in pair)\n    else:\n        raise ValueError(name)\n    for path in attempts:\n        p = preview(ep, name, path)\n        if p.get("ok") or p.get("plan_id"):\n            continue\n        for issue in p.get("issues", []):\n            if issue.get("kind") != "collision" or issue.get("waypoint") != len(path)-1:\n                continue\n            if name == "carried-wall" and issue.get("held") != target:\n                continue\n            for c in issue.get("contacts") or []:\n                if wanted({c.get("link", ""), c.get("obstacle", "")}):\n                    event("negative_verified", variant=name, issue=issue)\n                    return\n    raise RuntimeError(f"No localized {name} rejection at the requested contact")\n\n\ndef approach_rows(ep, current, grasp, hover, *, check_descent):\n    # A previous seed-1 trace reached the hover diagonally (-45) and rotated\n    # there to 0; all four face-aligned straight-line approaches were refused.\n    # This is an ordering hint only. Use this trial\'s measurements and preview.\n    pairs = ((-45, 0), (90, 90), (-90, -90), (0, 0), (180, 180),\n             (45, 0), (-135, -90), (135, 90))\n    for approach_yaw, yaw in pairs:\n        approach = [(7., top_down(hover, approach_yaw), 0)]\n        if approach_yaw != yaw:\n            step = 15 if yaw > approach_yaw else -15\n            approach.extend((3., top_down(hover, a), 0) for a in range(approach_yaw+step, yaw+step, step))\n        # A standalone IK seed may reject a usable elbow branch. The Cartesian\n        # validator instead seeds every sample from the preceding actual solution.\n        open_rows = [(1., current, 0), *approach]\n        if check_descent:\n            open_rows.append((4., top_down(grasp, yaw), 0))\n        p = preview(ep, "approach-check", open_rows)\n        if p.get("ok"):\n            return open_rows, yaw\n        issues = p.get("issues") or []\n        seconds = sum(t for t, _, _ in open_rows)\n        minimum = p.get("min_duration")\n        if (minimum is not None and seconds < minimum <= 2*seconds\n                and issues and all(i.get("kind") == "velocity" for i in issues)):\n            scaled = [(d*(1.1*minimum/seconds), pose, cmd) for d,pose,cmd in open_rows]\n            if preview(ep, "approach-retimed", scaled).get("ok"):\n                return scaled, yaw\n    raise RuntimeError("no checked face-aligned path through the observed approach waypoints")\n\n\ndef exercise(ep, case, variant=None):\n    obs = ep.observe()\n    current = list(obs["robot"]["tcp_pose"])\n    cube_id, cube_lo, cube_hi = detect(obs, "red")\n    grasp = (cube_lo + cube_hi) / 2\n    grasp[2] = max(grasp[2], cube_lo[2] + .016)\n    hover = grasp + [0, 0, .10]\n    open_rows, yaw = approach_rows(ep, current, grasp, hover, check_descent=case not in ("D","E"))\n\n    def at(xyz):\n        return top_down(xyz, yaw)\n\n    lift = grasp + [0, 0, .055]\n    rows = [*open_rows, (1., at(grasp), 1), (4., at(lift), 1)]\n    if case == "E":\n        # Deliberately close above the object, then test the measured outcome.\n        p = preview(ep, "miss", [*open_rows, (1., at(hover), 1)])\n        after = execute(ep, "miss", p)\n        if (after.get("held") or {}).get("state") != "CLOSED_EMPTY":\n            raise RuntimeError("missed grasp reported a candidate or hold")\n        return\n    if case == "D":\n        negative(ep, variant, obs, [*open_rows, (4., at(grasp), 0), *rows[-2:]], at, yaw, cube_id, grasp, hover)\n        return\n    if case in ("C", "F", "G"):\n        _, lo, hi = detect(obs, "green", container=True)\n        bin_xy = ((lo + hi) / 2)[:2]\n        carry_z = max(grasp[2] + .15, hi[2] + .12)\n        rows.extend([(4., at([*grasp[:2], carry_z]), 1),\n                     (9., at([*bin_xy, carry_z]), 1),\n                     (4., at([*bin_xy, hi[2] + .075]), 1),\n                     (1., at([*bin_xy, hi[2] + .075]), 0),\n                     (4., at([*bin_xy, carry_z]), 0)])\n    event("path", case=case, rows=rows)\n    if case == "A":\n        for i, row in enumerate(rows):\n            if i == 0:\n                opened = completed(ep.gripper(False, duration=row[0]), "gripper")\n                if opened["robot"]["gripper_gap_m"] < .049:\n                    raise RuntimeError("separate open did not reach measured opening")\n            elif i == len(rows)-2:\n                after = completed(ep.gripper(True, duration=row[0]), "gripper")\n                if (after.get("held") or {}).get("state") != "GRASP_CANDIDATE":\n                    raise RuntimeError("separate close lacked a measured grasp candidate")\n            else:\n                after = execute(ep, str(i), preview(ep, str(i), [row]))\n        if (after.get("held") or {}).get("state") != "HOLDING_CONFIRMED":\n            raise RuntimeError("separate lift did not confirm hold")\n    else:\n        p = preview(ep, "composite", rows)\n        event("preview_finished")\n        after_preview = ep.observe()\n        for field, tol in [("q", .002), ("gripper_fingers_m", .0008), ("tcp_pose", .003)]:\n            if not np.allclose(obs["robot"][field], after_preview["robot"][field], atol=tol, rtol=0):\n                raise RuntimeError(f"preview changed {field}")\n        if obs.get("held") != after_preview.get("held"):\n            raise RuntimeError("preview changed grasp state")\n        if case == "F":\n            stop_during(ep, p, variant, np.array(current[:3]), grasp, bin_xy)\n        else:\n            after = execute(ep, "composite", p)\n            if case == "B" and (after.get("held") or {}).get("state") != "HOLDING_CONFIRMED":\n                raise RuntimeError("compound lift did not confirm hold")\n\nEVENT_FILE = \'tmp/composite-events.jsonl\'\nexercise(ep, \'D\', \'table\')\n', timeout_s=450)
    finally:
        events = kernel.episode_dir / 'tmp/composite-events.jsonl'
        if events.is_file():
            for line in events.read_text().splitlines():
                print('FIXTURE_JSON '+line, flush=True)
    if not events.is_file() or not events.stat().st_size:
        raise RuntimeError('missing sandbox event journal')
