"""Offline tests with the pinned Apple source on PYTHONPATH. No HTTP or simulation."""
import copy
import hashlib
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from amp.agents.loop import Agent
from rc10_amp import control
from rc10_amp.__main__ import CHOICES, COMPARABLE, LEVELS, begin_run, run_configuration, wire_options
from rc10_amp.openrouter import OpenRouterClient
from rc10_amp.tool_context import TOOL_TEXT_CHARS, bounded_messages


class WireTests(unittest.TestCase):
    def test_comparable_child_budget_and_provider_wire(self):
        bench = {"trial_id": "bin-transfer-seed-1", "scene_id": "bin-transfer", "seed": 1,
                 "experiment": COMPARABLE["id"], "evaluator_sha256": "fixture", "policy": "fixture"}
        with patch.dict(os.environ, {}, clear=True), patch.object(control, "require_preflight", return_value={}), \
                patch.object(control.Task, "add"), patch.object(control, "write_session"), \
                patch.object(control, "bridge_json", return_value={"ok": True}), patch("subprocess.Popen") as popen, \
                patch("threading.Thread"), patch.object(control, "TASKS", {}), patch.object(control, "ACTIVE", None):
            task, err = control.start_task(COMPARABLE["instruction"], "qwen3.8-flash", "xhigh", bench)
            self.assertIsNone(err)
            env = popen.call_args.kwargs["env"]
            self.assertEqual([env[k] for k in control.LIMIT_ENV.values()], ["50", "600", "3"])
            body = OpenRouterClient(CHOICES["qwen3.8-flash"]["served"], effort=wire_options(task.configuration),
                                    base_url="https://unused.invalid").build(system=[], messages=[], tools=[])
            self.assertEqual(body["reasoning"], {"effort": "xhigh"})
            self.assertEqual(body["provider"], {"only": ["alibaba"], "allow_fallbacks": False})
            self.assertIn(COMPARABLE["instruction"], popen.call_args.args[0])
            with patch.dict(os.environ, {"AMP_MAX_ITERATIONS": "10"}), self.assertRaisesRegex(ValueError, "server limit"):
                control.start_task(COMPARABLE["instruction"], "qwen3.8-flash", "xhigh", bench)

    def test_pinned_work_deadline_and_report_grace(self):
        from amp.agents.loop import REPORT_GRACE_S
        limits = {"max_turns": 50, "wall_s": 600, "max_cost_usd": 3}
        agent = SimpleNamespace(phase="work", llm=SimpleNamespace(deadline=None), limits=limits,
                                t0=100, turn=26, totals={"cost_usd": .039}, abort_reason=lambda: None)
        with patch("time.monotonic", return_value=701):
            Agent.arm_limits(agent)
            self.assertEqual(agent.llm.deadline, 700)
            self.assertTrue(Agent.limit_hit(agent).startswith("wall-clock"))
            agent.phase = "report"
            Agent.arm_limits(agent)
            self.assertEqual(agent.llm.deadline, 701 + REPORT_GRACE_S)

    def test_api_chooses_canonical_benchmark_prompt_and_validates_slot(self):
        body = {"run_mode": "benchmark", "instruction": "untrusted override", "seed": 1}
        handler = SimpleNamespace(path="/tasks", _read=lambda: body, _json=Mock())
        slot = {"instruction": "fixed task", "seed": 1}
        with patch.object(control, "bridge_json", return_value={"available": True, "slots": [slot]}), \
                patch.object(control, "start_task", return_value=(Mock(), None)) as launch:
            control.Handler.do_POST(handler)
            launch.assert_called_once_with("fixed task", None, None, slot)
            body["seed"] = True
            control.Handler.do_POST(handler)
            self.assertEqual(handler._json.call_args.args[0], 400)
            self.assertEqual(launch.call_count, 1)

    def test_scored_launch_has_separate_reset_budget_and_no_truth(self):
        bench = {"seed": 1, "session_id": "20261208-120001"}
        calls = []
        def fake(_, path, data, **kw):
            calls.append((path, data))
            return {"ok": True, "token": str(len(calls))}
        begun = begin_run("fixed task", {"wall_s": 600}, bench, fake)
        self.assertEqual([path for path, _ in calls], ["/_benchmark/reserve", "/_episode/begin",
                         "/_benchmark/prepare", "/s/2/_episode/finish", "/_episode/begin", "/_benchmark/start"])
        self.assertEqual(begun["token"], "5")
        self.assertEqual(calls[4][1]["instruction"], "fixed task")
        calls.clear()
        def refuse(m, path, body, **kw):
            if path == "/_benchmark/prepare":
                raise RuntimeError("reset refused")
            return fake(m, path, body)
        with self.assertRaisesRegex(RuntimeError, "reset refused"):
            begin_run("fixed task", {"wall_s": 600}, bench, refuse)
        self.assertEqual(calls[-1][0], "/s/2/_episode/finish")
        self.assertFalse(any(c.get("instruction") == "fixed task" for _, c in calls))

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
