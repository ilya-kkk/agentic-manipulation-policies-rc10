"""Fails until the integrator exposes a read-only perception snapshot.

Agent 6 does not edit server.py. The dashboard already treats a missing
route as an absent snapshot. This check turns green only after the patch in
docs/development/requests/frontend-perception-snapshot.md is applied.
"""
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SERVER = ROOT / "src" / "amp_ros_bridge" / "amp_ros_bridge" / "server.py"


class PerceptionRouteRequest(unittest.TestCase):
    def test_dashboard_perception_route_exists(self):
        text = SERVER.read_text()
        self.assertTrue(
            '["api", "dashboard", "perception"]' in text,
            "GET /api/dashboard/perception is not in server.py yet",
        )


if __name__ == "__main__":
    unittest.main()
