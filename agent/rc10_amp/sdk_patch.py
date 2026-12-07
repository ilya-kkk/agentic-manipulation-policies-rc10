"""RC10_PLAN_PATCH v1.

Apple's pinned client posts the original waypoints again on execute(preview) and
does not send the server plan id. This replaces preview, execute and move_to in
the installed SDK file so the sandbox, which imports that file, sends the id.
The agent loop itself is unchanged. Applying the patch twice is a no-op.
"""
from pathlib import Path

MARKER = "RC10_PLAN_PATCH v1"

PATCHED = '''    def preview(self, waypoints, interp="minjerk", speed_scale=None) -> dict:
        """Densify and validate TCP waypoints (Plan JSON): preview JSON with `issues`; no motion.

        RC10_PLAN_PATCH v1: `request` is the exact posted body, and execute(preview)
        sends that reply's plan_id instead of asking the server to plan again.
        """
        own = waypoints.get("ee") if isinstance(waypoints, dict) else None
        if own is not None and own != self._ee:
            # A Plan JSON naming its end effector is previewed, filled and executed on that one.
            with self._bind(own):
                return self.preview(waypoints, interp, speed_scale)
        if not isinstance(waypoints, dict):
            waypoints = list(waypoints)  # read twice below: a generator would be spent by the first
        body = self._plan(waypoints, interp, speed_scale)
        r = self._post("api/plan/preview", body, check=False)
        if isinstance(r, dict):
            r["request"] = body
            # execute(preview) then runs on the end effector it was checked for, the primary's
            # when unbound, never on whichever one a handle executing it is bound to.
            ee = self._ee or (self._robot.primary_ee if self._robot.multi else None)
            if ee is not None:
                r["request"]["ee"] = ee
        return r

    def execute(self, plan, wait=True, timeout_s=300) -> dict:
        """Run a preview, or waypoints / Plan JSON. With wait, returns after the motion with the
        reply's "observation" and "last_chunk" filled in.

        RC10_PLAN_PATCH v1: a preview dict is executed by plan_id. Raw waypoints still
        ask the server to plan and check a new path.
        """
        p = plan
        if isinstance(p, dict) and "waypoints" not in p and isinstance(p.get("request"), dict):
            if not p.get("ok"):
                raise HarnessError(explain(p, p.get("message") or "the preview has errors"),
                                   None, "execute", p)
            if not p.get("plan_id"):
                raise HarnessError("preview has no plan_id", None, "execute", p)
            req = dict(p["request"])
            req["plan_id"] = p["plan_id"]
            with self._bind(req.get("ee")):
                r = self._post("api/plan/execute", req)
        elif isinstance(p, (list, tuple)) or isinstance(p, dict) and "waypoints" in p:
            r = self._post("api/plan/execute", self._plan(p))
        else:
            reply = p if isinstance(p, dict) else {}
            raise HarnessError(explain(reply, reply.get("message") or "not an executable plan (no "
                                       "preview and no waypoints)"), None, "execute", p)
        return self._after_execute(r, wait, timeout_s)

    def move_to(self, pose7, duration, gripper=None, wait=True, interp="minjerk") -> dict:
        """Move the TCP to pose7 in `duration` s (one waypoint); refuses on preview errors.

        RC10_PLAN_PATCH v1: the motion is the preview just computed, not a second plan.
        """
        wp = waypoint(duration, pose7, gripper)
        pv = self.preview([wp], interp=interp)
        errors = [i for i in pv.get("issues") or [] if i.get("severity") == "error"]
        if errors:
            msg = "preview has errors: " + "; ".join(i["message"] for i in errors)
            if any(i.get("kind") == "velocity" for i in errors) and pv.get("min_duration"):
                msg += f" (min_duration {float(pv['min_duration']):.2f} s)"
            raise HarnessError(msg, None, "api/plan/preview", pv)
        return self.execute(pv, wait=wait)

'''


def sdk_client_path():
    import amp.harnesses._sdk_amp1_basic.robolab_harness.client as client
    return Path(client.__file__)


def apply():
    path = sdk_client_path()
    text = path.read_text()
    if MARKER in text:
        return path
    start = text.find('    def preview(self, waypoints, interp="minjerk", speed_scale=None) -> dict:')
    end = text.find('    def gripper(self, closed: bool, duration=1.0, wait=True) -> dict:')
    window = text[start:end]
    if start < 0 or end < 0 or "def execute(" not in window or "def move_to(" not in window:
        raise RuntimeError(f"pinned Apple client.py does not match the RC10 plan patch: {path}")
    path.write_text(text[:start] + PATCHED + text[end:])
    cache = path.parent / "__pycache__"
    if cache.is_dir():
        for item in cache.glob("client*.pyc"):
            item.unlink()
    return path
