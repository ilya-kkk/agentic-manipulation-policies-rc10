import io
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

from preflight import wait_capture_tf


class CaptureTfPreflightTest(unittest.TestCase):
    def test_waits_for_the_actual_listener_not_http_liveness(self):
        replies = [io.BytesIO(b'{"ok":true,"mode":"ready"}'),
                   HTTPError("", 503, "", {}, io.BytesIO(b'{"missing_tf":{"scene":"world missing"}}')),
                   io.BytesIO(b'{"ok":true,"missing_tf":{}}')]
        with patch("preflight.urllib.request.urlopen", side_effect=replies) as request, \
                patch("preflight.time.sleep"):
            wait_capture_tf()
        self.assertEqual(request.call_count, 3)

    def test_timeout_keeps_the_bridge_diagnostic(self):
        unavailable = HTTPError("", 503, "", {}, io.BytesIO(b'{"reason":"world frame missing"}'))
        with patch("preflight.urllib.request.urlopen", side_effect=unavailable), \
                patch("preflight.time.monotonic", side_effect=[0, 36]), \
                self.assertRaisesRegex(TimeoutError, "world frame missing"):
            wait_capture_tf()
