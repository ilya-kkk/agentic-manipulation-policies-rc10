"""Redaction coverage for the on-disk key shapes.

The samples are synthetic. They use the same classes as the files in
``.secrets/`` (``sk-or-v1-`` plus a url-safe body, and a 64-character url-safe
control token) and are not the keys themselves.
"""

import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "agent"))

from rc10_amp.security.redact import redact, secrets_from_env  # noqa: E402

SYN_OR = "sk-or-v1-" + ("a" * 32)
SYN_CTL = "Aa1-" * 16  # 64 chars, url-safe, not an sk- token


class RedactTests(unittest.TestCase):
    def test_openrouter_shape_is_covered_without_an_exact_secret(self):
        samples = [
            SYN_OR,
            f"key is {SYN_OR} end",
            '{"api_key": "%s"}' % SYN_OR,
            f"Authorization: Bearer {SYN_OR}",
            f"OPENROUTER_API_KEY={SYN_OR}",
            f'rejected "{SYN_OR}"',
        ]
        for sample in samples:
            masked = redact(sample, secrets=[])
            self.assertNotIn(SYN_OR, masked)
            self.assertIn("[redacted]", masked)

    def test_control_key_shape_is_covered_when_the_value_is_known(self):
        masked = redact(f"control {SYN_CTL} end", secrets=[SYN_CTL])
        self.assertNotIn(SYN_CTL, masked)
        self.assertIn("[redacted]", masked)

    def test_quoted_control_key_on_a_bearer_line_is_covered(self):
        sample = f"Authorization: Bearer {SYN_CTL}"
        masked = redact(sample, secrets=[SYN_CTL])
        self.assertNotIn(SYN_CTL, masked)

    def test_file_secrets_are_loaded_and_not_echoed(self):
        with tempfile.TemporaryDirectory() as directory:
            key = Path(directory) / "openrouter_api_key"
            control = Path(directory) / "rc10_control_key"
            key.write_text(SYN_OR + "\n")
            control.write_text(SYN_CTL)
            env = {
                "OPENROUTER_API_KEY_FILE": str(key),
                "RC10_CONTROL_KEY_FILE": str(control),
            }
            loaded = secrets_from_env(env)
            self.assertEqual(loaded, [SYN_CTL, SYN_OR])
            masked = redact(f"{SYN_OR} {SYN_CTL}", secrets=loaded)
            self.assertNotIn(SYN_OR, masked)
            self.assertNotIn(SYN_CTL, masked)

    def test_non_strings_pass_through(self):
        self.assertIsNone(redact(None, secrets=[]))
        self.assertEqual(redact(3, secrets=[]), 3)


class SupervisorRedactTests(unittest.TestCase):
    """The supervisor uses the shared redactor, including quoted and assignment forms."""

    @classmethod
    def setUpClass(cls):
        if os.environ.get("OPENROUTER_API_KEY") or os.environ.get("RC10_CONTROL_KEY"):
            raise AssertionError("refusing to import control.redact while a key is in the environment")
        import rc10_amp.control as control
        cls.control = control

    def test_bare_sk_token_is_redacted_by_the_heuristic(self):
        masked = self.control.redact(f"key is {SYN_OR} end")
        self.assertNotIn(SYN_OR, masked)

    def test_quoted_json_and_assignment_forms_are_redacted(self):
        self.assertNotIn(SYN_OR, self.control.redact('{"api_key": "%s"}' % SYN_OR))
        self.assertNotIn(SYN_OR, self.control.redact(f"OPENROUTER_API_KEY={SYN_OR}"))

    def test_control_key_is_redacted_when_its_file_is_visible(self):
        with tempfile.TemporaryDirectory() as directory:
            control = Path(directory) / "rc10_control_key"
            control.write_text(SYN_CTL)
            previous = os.environ.get("RC10_CONTROL_KEY_FILE")
            os.environ["RC10_CONTROL_KEY_FILE"] = str(control)
            try:
                masked = self.control.redact(f"control {SYN_CTL}")
                bearer = self.control.redact(f"Authorization: Bearer {SYN_CTL}")
            finally:
                if previous is None:
                    os.environ.pop("RC10_CONTROL_KEY_FILE", None)
                else:
                    os.environ["RC10_CONTROL_KEY_FILE"] = previous
        self.assertNotIn(SYN_CTL, masked)
        self.assertNotIn(SYN_CTL, bearer)


if __name__ == "__main__":
    unittest.main()
