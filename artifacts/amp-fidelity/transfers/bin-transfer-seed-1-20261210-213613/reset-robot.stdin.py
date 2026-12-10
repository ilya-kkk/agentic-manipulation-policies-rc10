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
        run(kernel, 'reset-robot', '\nimport inspect\nfor method, args in [(\'gripper\',(False,)), (\'home\',()), (\'hold\',(.5,))]:\n    fn = getattr(ep, method, None)\n    if not callable(fn): raise RuntimeError(f"installed SDK lacks ep.{method}")\n    inspect.signature(fn).bind(*args)\nep.observe()\nfor kind, cmd, args in [(\'gripper\', ep.gripper, (False,)), (\'home\', ep.home, ()), (\'execute\', ep.hold, (.5,))]:\n    result = cmd(*args)\n    chunk = result.get(\'last_chunk\') or {}\n    if result.get(\'ok\') is not True or chunk.get(\'kind\') != kind or chunk.get(\'status\') != \'done\':\n        raise RuntimeError(f"unsuccessful reset {kind}: {chunk} / {result.get(\'message\')}")\n', timeout_s=450)
    finally:
        events = kernel.episode_dir / 'tmp/composite-events.jsonl'
        if events.is_file():
            for line in events.read_text().splitlines():
                print('FIXTURE_JSON '+line, flush=True)
