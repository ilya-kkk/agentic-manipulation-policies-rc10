"""One checked move through the bridge, plus a pixel pick and a cloud frame."""
import json
import urllib.request

BASE = "http://127.0.0.1:8710/s/rc10"


def get(path):
    with urllib.request.urlopen(BASE + path, timeout=90) as response:
        return response.read()


def post(path, body):
    req = urllib.request.Request(BASE + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=90) as response:
        return json.load(response)


def main():
    obs = json.loads(get("/api/agent/observation"))
    tcp = obs["robot"]["tcp_pose"]
    q0 = obs["robot"]["q"]
    print("tcp", [round(v, 3) for v in tcp], flush=True)
    picked = post("/api/pick", {"cam": "scene", "u": 640, "v": 360})
    print("pick", [round(v, 3) for v in picked["point"]], "depth", round(picked["depth"], 3), flush=True)
    cloud = get("/api/cloud?stride=8&cams=scene")
    print("cloud", cloud[:4], len(cloud), flush=True)
    pose = {"t": 2, "pos": [tcp[0], tcp[1], tcp[2] + 0.04], "quat": tcp[3:], "gripper": 0}
    preview = post("/api/plan/preview", {"waypoints": [pose]})
    print("preview", preview.get("ok"), preview.get("message"), flush=True)
    q1 = json.loads(get("/api/agent/observation"))["robot"]["q"]
    drift = max(abs(a - b) for a, b in zip(q0, q1))
    print("drift", round(drift, 5), flush=True)
    if not preview.get("ok"):
        return 1
    done = post("/api/plan/execute", {"waypoints": [pose], "plan_id": preview["plan_id"]})
    print("execute", done.get("message"), flush=True)
    q2 = json.loads(get("/api/agent/observation"))["robot"]["q"]
    print("moved", round(max(abs(a - b) for a, b in zip(q0, q2)), 4), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
