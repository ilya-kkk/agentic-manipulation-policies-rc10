# Errors present at efa83c4 before Milestone 1

Confirmed in the source, not assumed from the audit note alone.

1. `RC10.validate_path` writes interpolated joint positions into the caller's `RobotState`.
   `Bridge._dispatch` then builds the plan start from that object, so a real A-to-B move
   can be recorded as starting at B. The previous live check moved about 8 mm and returned.

2. `Bridge.preview` replaces `self.plans` with a one-entry dict. `execute` without a plan id
   falls back to the latest preview whose request fingerprint matches. Apple's SDK posts the
   waypoints again and does not send `plan_id`, so the server cannot tell two previews apart
   when `execute(preview)` is used.

3. `tests/bridge_live.py`, `tests/motion_probe.py`, `tests/restore_tcp.py` and
   `tests/save_views.py` call `/s/rc10/...`. The bridge now issues a per-episode token and
   rejects that fixed token.

4. `tests/run_tests.py` exits 0 when the bridge is down, so a skipped live run looks like success.

Not re-tested in this baseline pass: the full Apple contract suite and a paid model run.
The simulator was already up. It was not restarted.
