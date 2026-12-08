"""Offline tests with the pinned Apple source on PYTHONPATH. No HTTP or simulation."""
import copy
import hashlib
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from amp.agents.loop import Agent
from rc10_amp import control
from rc10_amp.__main__ import CHOICES, LEVELS, run_configuration
from rc10_amp.openrouter import OpenRouterClient
from rc10_amp.tool_context import TOOL_TEXT_CHARS, bounded_messages


class WireTests(unittest.TestCase):
    def test_effort_for_every_offered_pair(self):
        for model in CHOICES:
            for level in (*LEVELS[model], None):
                config = run_configuration(model, level, "test")
                spec = config["model"]
                client = OpenRouterClient(spec["served"], effort=spec["effort"], base_url="https://unused.invalid")
                body = client.build(messages=[], tools=[], system=[])
                key, value = next(iter(spec["effort"].items()))
                self.assertEqual(body[key], value)
                self.assertNotIn("reasoning_effort" if key == "reasoning" else "reasoning", body)
                if level is None:
                    self.assertEqual(spec["effort"], CHOICES[model]["effort"])
                self.assertEqual(config["prompt_sha256"], hashlib.sha256(b"test").hexdigest())

    def test_bad_values_are_rejected_before_preflight(self):
        with patch.object(control, "require_preflight") as preflight:
            for model, level in [("gemini-4-argon", "xhigh"), ("opus-5.5", "off"),
                                 ("qwen3.8-flash", {}), ([], None), ("unknown", "low")]:
                with self.assertRaises(ValueError):
                    control.start_task("hi", model, level)
            preflight.assert_not_called()

    def test_kernel_trace_record_survives_wire_compaction(self):
        # Actual pinned Agent.python_reply: trace gets raw output; tool messages
        # already contain Apple's separate 20k-character excerpt.
        stdout = "plan_id=abcd\n" + "array " * 12000 + "\nend-of-array"
        with tempfile.TemporaryDirectory() as root:
            kernel = SimpleNamespace(stdout=stdout, stderr="", error="RuntimeError: bad preview",
                                     duration_s=1, timed_out=False, images=[])
            agent = SimpleNamespace(dir=Path(root), kernel_uid=None, image_policy="jpeg_q95")
            blocks, is_error, trace = Agent.python_reply(agent, kernel, None, 2)
        self.assertTrue(is_error)
        blocks.extend([{"type": "text", "text": "image saved.png: view"},
                       {"type": "image", "source": {"data": "eA==", "media_type": "image/png"}}])
        messages = [{"role": "user", "content": [{"type": "tool_result", "tool_use_id": "id",
                                                 "content": blocks, "is_error": is_error}]}]
        original = copy.deepcopy(messages)
        client = OpenRouterClient("fixture", base_url="https://unused.invalid")
        body = client.build(messages=messages, tools=[], system=[])
        result, = body["messages"]
        self.assertEqual(result["tool_call_id"], "id")
        text, label, image = result["content"]
        self.assertIn("plan_id=abcd", text["text"])
        self.assertIn("RuntimeError: bad preview", text["text"])
        self.assertIn("excerpt", text["text"])
        self.assertEqual(label, blocks[-2])
        self.assertIn("eA==", image["image_url"]["url"])
        self.assertEqual(client.context_counts["sent_chars"], TOOL_TEXT_CHARS)
        self.assertEqual(trace["stdout"], stdout)
        self.assertEqual(kernel.stdout, stdout)
        self.assertEqual(messages, original)
        self.assertEqual(body, client.build(messages=messages, tools=[], system=[]))

    def test_string_results_and_user_text_are_distinct(self):
        value = "a" * 8000
        messages = [{"role": "user", "content": value}, {"role": "assistant", "content": value},
                    {"role": "user", "content": [{"type": "tool_result", "content": value},
                                                 {"type": "tool_result", "content": "ok"}]}]
        compact, counts = bounded_messages(messages)
        self.assertEqual(compact[:2], messages[:2])
        self.assertEqual(counts["sent_chars"], TOOL_TEXT_CHARS + 2)
        self.assertEqual(counts["shortened_results"], 1)

    def test_supervisor_passes_exact_recorded_settings(self):
        with patch.dict(os.environ, {"AMP_MAX_ITERATIONS": "17"}, clear=True), \
                patch.object(control, "require_preflight", return_value={"runtime": {"mode": "fixture"}}), \
                patch.object(control.Task, "add"), patch.object(control, "write_session"), \
                patch.object(control, "arm_record"), patch("subprocess.Popen") as popen, \
                patch("threading.Thread"), patch.object(control, "TASKS", {}), patch.object(control, "ACTIVE", None):
            task, err = control.start_task("test", None, "low")
            self.assertIsNone(err)
            env = popen.call_args.kwargs["env"]
            self.assertEqual((env["AMP_MODEL"], env["AMP_REASONING"]), ("qwen3.8-flash", "low"))
            self.assertEqual(task.configuration["reasoning_level"], env["AMP_REASONING"])
            self.assertEqual(task.configuration["turn_limit"], 17)
            self.assertEqual(task.public()["evaluation_result"], "not_evaluated")
