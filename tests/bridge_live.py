"""Exercise the bridge over HTTP. Ground truth is not read. The arm moves only in the execute step."""
import io
import json
import os
import sys
import urllib.error
import urllib.request

import numpy as np

BASE = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710").rstrip("/")
TOKEN = os.environ.get("AMP_TOKEN", "rc10")
ROOT = f"{BASE}/s/{TOKEN}"


def call(method, path, body=None, raw=False):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(ROOT + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=120) as response:
            payload = response.read()
            return response.status, response.headers, payload if raw else json.loads(payload)
    except urllib.error.HTTPError as exc:
        payload = exc.read()
        if raw:
            raise
        return exc.code, exc.headers, json.loads(payload or b"{}")


def main():
    failures = []

    def check(name, cond, detail):
        print(("PASS " if cond else "FAIL ") + name + ("" if cond else f" — {detail}"), flush=True)
        if not cond:
            failures.append(name)

    _, _, health = call("GET", "/../../health") if False else (None, None, None)
    with urllib.request.urlopen(BASE + "/health", timeout=10) as response:
        health = json.load(response)
    check("health", health.get("ok") is True, health)

    code, _, begun = call("POST", "/_episode/begin", {"instruction": "bridge live test"})
    check("begin", code == 200 and begun.get("instruction") == "bridge live test", begun)

    code, _, obs = call("GET", "/api/agent/observation")
    names = set(obs.get("cameras") or {})
    check("three cameras", names == {"wrist", "j1_mount", "scene"}, sorted(names))
    check("embodiment joints", obs["embodiment"]["arms"][0]["joints"] == [f"joint_{i}" for i in range(1, 7)],
          obs["embodiment"]["arms"][0]["joints"])
    q_before = list(obs["robot"]["q"])

    for name in ("wrist", "j1_mount", "scene"):
        status, _headers, png = call("GET", f"/api/frame/{name}", raw=True)
        check(f"rgb {name}", status == 200 and png[:8] == b"\x89PNG\r\n\x1a\n", status)
        status, _headers, raw = call("GET", f"/api/agent/depth/{name}", raw=True)
        depth = np.load(io.BytesIO(raw))
        finite = float(np.mean(depth > 0))
        check(f"depth {name}", depth.shape[0] > 0 and finite > 0.01, f"shape {depth.shape} finite {finite:.3f}")

    code, _, preview = call("POST", "/api/plan/preview", {"waypoints": [
        {"t": 2.0, "pos": [0.2, 0.0, 0.05], "quat": [0, 1, 0, 0], "gripper": 0}]})
    _, _, obs_after = call("GET", "/api/agent/observation")
    drift = max(abs(a - b) for a, b in zip(q_before, obs_after["robot"]["q"]))
    check("preview does not move", drift < 0.02, f"drift {drift}")
    check("low pose refused", preview.get("ok") is False, preview.get("message"))

    code, _, denied = call("POST", "/api/plan/preview",
                           {"waypoints": [{"t": 1, "pos": [0.7, 0, 0.5], "quat": [0, 1, 0, 0]}],
                            "disable_collision": True})
    check("cannot disable collision", code == 403, denied)

    out = os.environ.get("ARTIFACT_DIR", "")
    if out:
        os.makedirs(out, exist_ok=True)
        (Path(out) / "observation.json").write_text(json.dumps(obs, indent=2)[:20000])

    print("failures", len(failures), flush=True)
    return 1 if failures else 0


if __name__ == "__main__":
    from pathlib import Path
    sys.exit(main())
