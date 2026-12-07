"""Undo the 4 cm probe lift. One waypoint, same orientation, 4 cm down."""
from bridge_http import Session

session = Session("restore tcp")
_, obs = session.call("GET", "/api/agent/observation")
tcp = obs["robot"]["tcp_pose"]
pose = {"t": 2, "pos": [tcp[0], tcp[1], tcp[2] - 0.04], "quat": tcp[3:], "gripper": 0}
_, done = session.call("POST", "/api/plan/execute", {"waypoints": [pose]})
print(done.get("message"))
