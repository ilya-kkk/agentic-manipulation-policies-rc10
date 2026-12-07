"""Undo the 4 cm probe lift. One waypoint, same orientation, 4 cm down."""
import json
import urllib.request

BASE = "http://127.0.0.1:8710/s/rc10"
obs = json.loads(urllib.request.urlopen(BASE + "/api/agent/observation", timeout=20).read())
tcp = obs["robot"]["tcp_pose"]
pose = {"t": 2, "pos": [tcp[0], tcp[1], tcp[2] - 0.04], "quat": tcp[3:], "gripper": 0}
req = urllib.request.Request(BASE + "/api/plan/execute", data=json.dumps({"waypoints": [pose]}).encode(),
                             headers={"Content-Type": "application/json"})
print(json.load(urllib.request.urlopen(req, timeout=90)).get("message"))
