"""The episode token allowlist is a property of the bridge source.

This does not open a live episode and does not call ``POST /_episode/cancel``.
The live rejection of an episode token on a dashboard route is
``tests/amp_contract/live.py`` ``test_isolation``.
"""

import unittest
from pathlib import Path

SERVER = Path(__file__).resolve().parents[2] / "src" / "amp_ros_bridge" / "amp_ros_bridge" / "server.py"


class EpisodeBoundaryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = SERVER.read_text()

    def test_token_allowlist_does_not_include_cancel(self):
        allow = 'if route in (["_episode"], ["_episode", "finish"]):'
        self.assertIn(allow, self.text)
        window = self.text[self.text.index(allow):self.text.index(allow) + 90]
        self.assertNotIn("cancel", window)

    def test_cancel_handler_is_behind_the_control_credential(self):
        self.assertIn('elif self._same_secret(self.headers.get("Authorization", ""), "Bearer " + self.server.control_key):', self.text)
        self.assertIn('elif parts == ["_episode", "cancel"]:', self.text)
        # The token branch returns before the control-key branch. Cancel is not
        # one of the routes that branch returns.
        token_at = self.text.index('if parts[:1] == ["s"]')
        cancel_at = self.text.index('elif parts == ["_episode", "cancel"]:')
        allow_at = self.text.index('if route in (["_episode"], ["_episode", "finish"]):')
        self.assertLess(token_at, allow_at)
        self.assertLess(allow_at, cancel_at)

    def test_dashboard_routes_are_excluded_from_the_token_api_allowlist(self):
        self.assertIn('if route[:1] == ["api"] and route[1:2] != ["dashboard"]:', self.text)


if __name__ == "__main__":
    unittest.main()
