"""Preflight reads the host and does not stop or start Compose."""

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from rc10_evals.preflight import HostSnapshot, capture_host, decide, parse_mem, write_preflight


def _snapshot(**overrides) -> HostSnapshot:
    values = dict(
        mem_available_bytes=10 * 1024**3,
        swap_total_bytes=8 * 1024**3,
        swap_free_bytes=8 * 1024**3,
        simulator_running=False,
        simulator_status=None,
        simulator_memory_bytes=None,
        lock_held=False,
        lock_holder=None,
        docker_error=None,
    )
    values.update(overrides)
    return HostSnapshot(**values)


class PreflightTest(unittest.TestCase):
    def test_parse_mem(self):
        self.assertEqual(parse_mem("1GiB"), 1024**3)
        self.assertEqual(parse_mem("512MiB"), 512 * 1024**2)
        self.assertEqual(parse_mem("2.0GiB / 30GiB"), 2 * 1024**3)

    def test_running_simulator_on_a_swapping_host_does_not_launch(self):
        decision = decide(_snapshot(
            simulator_running=True,
            simulator_status="Up (unhealthy)",
            simulator_memory_bytes=3 * 1024**3,
            swap_free_bytes=4 * 1024**3,
            mem_available_bytes=9 * 1024**3,
        ))
        self.assertFalse(decision.launch)
        self.assertFalse(decision.started)
        self.assertEqual(decision.commands, ())
        text = decision.summary()
        self.assertIn("swap", text)
        self.assertIn("not started", text)
        self.assertNotIn("compose down", text)

    def test_held_lock_is_not_overridden(self):
        decision = decide(_snapshot(lock_held=True, lock_holder='{"pid": 1, "branch": "other"}'))
        self.assertFalse(decision.launch)
        self.assertIn("sim lock is held", decision.summary())

    def test_clear_host_still_does_not_launch_from_this_command(self):
        decision = decide(_snapshot())
        self.assertFalse(decision.launch)
        self.assertFalse(decision.started)
        self.assertIn("does not launch", decision.summary())

    def test_capture_uses_read_only_docker_commands(self):
        calls = []

        def runner(argv, **kwargs):
            calls.append(argv)
            if argv[1] == "ps":
                return SimpleNamespace(
                    returncode=0,
                    stdout="rc10_amp-rc10-1\tUp 7 hours (unhealthy)\nwindows\tUp\n",
                    stderr="",
                )
            return SimpleNamespace(returncode=0, stdout="2.611GiB / 30.12GiB\n", stderr="")

        with tempfile.TemporaryDirectory() as tmp:
            meminfo = Path(tmp) / "meminfo"
            meminfo.write_text(
                "MemAvailable:    10000000 kB\nSwapTotal:     8000000 kB\nSwapFree:      4000000 kB\n",
                encoding="utf-8",
            )
            lock = Path(tmp) / "absent.lock"
            snapshot, commands = capture_host(runner, lock_path=lock, meminfo_path=meminfo)
        self.assertTrue(snapshot.simulator_running)
        self.assertIn("unhealthy", snapshot.simulator_status)
        self.assertGreater(snapshot.simulator_memory_bytes, 2 * 1024**3)
        self.assertGreater(snapshot.swap_used_bytes, 0)
        self.assertFalse(snapshot.lock_held)
        joined = " ".join(commands)
        self.assertNotIn("down", joined)
        self.assertNotIn("compose", joined)
        self.assertTrue(any(argv[:2] == ["docker", "ps"] for argv in calls))
        self.assertTrue(any(argv[:3] == ["docker", "stats", "--no-stream"] for argv in calls))
        decision = decide(snapshot)
        self.assertFalse(decision.launch)
        self.assertFalse(decision.started)

    def test_written_preflight_records_that_compose_was_not_stopped(self):
        snapshot = _snapshot(simulator_running=True, swap_free_bytes=1)
        decision = decide(snapshot)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "preflight.json"
            write_preflight(path, snapshot, decision, ("docker ps",))
            text = path.read_text(encoding="utf-8")
        self.assertIn('"compose_down_invoked": false', text)
        self.assertIn('"started": false', text)
        self.assertNotIn("compose down", text)


if __name__ == "__main__":
    unittest.main()
