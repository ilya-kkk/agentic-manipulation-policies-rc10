"""The pinned Apple client must send plan_id when executing a preview."""
from rc10_amp.sdk_patch import MARKER, apply

path = apply()
text = path.read_text()
if MARKER not in text:
    raise SystemExit("marker missing")
if 'req["plan_id"] = p["plan_id"]' not in text:
    raise SystemExit("execute(preview) does not send plan_id")
if "return self.execute(pv, wait=wait)" not in text:
    raise SystemExit("move_to does not execute its own preview")
if 'self._post("api/plan/execute", self._plan(req))' in text:
    raise SystemExit("preview execution still replans from waypoints")
print("sdk patch ok", path)
