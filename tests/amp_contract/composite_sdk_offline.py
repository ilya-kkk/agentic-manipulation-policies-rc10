"""Verify the deployed SDK and bwrap journal mount; never connect to the robot bridge."""
import json
import tempfile
from pathlib import Path

from composite_trials import Attempt, EVENT_PATH, HERE, RESET


def main():
    program = (HERE / "composite_program.py").read_text()
    # These are the RC10 synchronous route shapes (the raw motion response does
    # NOT have an outer last_chunk). Only the real SDK's wait fills that field.
    program += """
command = None
def synthetic_request(method, path, body=None, **kw):
    global command
    obs = {"robot": {"gripper_gap_m": .0517}, "last_chunk": {"kind": command, "status": "done"}}
    if path == "api/agent/observation": return obs
    if path == "api/agent/wait": return {"observation": obs, "timed_out": False}
    command = {"api/home": "home", "api/hold": "execute", "api/gripper": "gripper",
               "api/plan/execute": "execute"}[path]
    return {"ok": True, "observation": obs}
ep._request = synthetic_request
"""
    program += RESET
    program += f"""
completed(ep.execute({{"ok": True, "plan_id": "offline", "request": {{}}}}), "execute")
EVENT_FILE = {EVENT_PATH!r}
event("offline_contract_checked", status="done")
"""
    with tempfile.TemporaryDirectory() as tmp:
        fixture = Attempt(Path(tmp) / "offline-sdk")
        try:
            fixture.sdk("sdk", program, live=False)
        finally:
            log = fixture.path / "sdk.log"
            if log.exists():
                print(log.read_text(), end="")
        rows = [json.loads(s.removeprefix("FIXTURE_JSON ")) for s in log.read_text().splitlines()
                if s.startswith("FIXTURE_JSON ")]
        if [r["stage"] for r in rows] != ["offline_contract_checked"]:
            raise RuntimeError("SDK/bwrap journal was not recovered by the host")


if __name__ == "__main__":
    main()
