"""One checked move through the bridge, plus a pixel pick and a cloud frame."""
import json

from bridge_http import Session

session = Session("motion probe")


def get(path):
    if path.startswith("/api/cloud"):
        return session.raw(path)[1]
    code, body = session.call("GET", path)
    if code != 200:
        raise SystemExit(f"{path} {code} {body}")
    return json.dumps(body).encode()


def post(path, body):
    code, payload = session.call("POST", path, body)
    if code >= 400:
        raise SystemExit(f"{path} {code} {payload}")
    return payload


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
