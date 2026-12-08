"""Offline fixtures through the real Apple HTTP client, transport retry and history."""

import io
import json
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "agent"), str(ROOT / "dashboard")]

from amp.agents.llm import openai_chat as apple
from amp.agents.llm.base import LLMError, Observer

from rc10_amp.openrouter import LOG_NAME, OpenRouterClient, install, native_message
from sessions import Library

TOOLS = [
    {"name": "python", "input_schema": {"type": "object", "properties": {"code": {"type": "string"}}}},
    {"name": "report", "input_schema": {"type": "object"}},
]
USAGE = {"prompt_tokens": 91, "completion_tokens": 15, "cost": 0.000123,
         "completion_tokens_details": {"reasoning_tokens": 7}}
DETAIL = {"index": 0, "id": "rd-1", "type": "reasoning.encrypted", "data": "opaque+signature"}


def call(index=0, call_id="call_1", name="python", arguments='{"code":"print(1)"}'):
    return {"index": index, "id": call_id, "type": "function",
            "function": {"name": name, "arguments": arguments}}


def frame(delta=None, finish=None, **extra):
    return {"id": "gen-1", "provider": "fixture", "model": "qwen/fixture",
            "choices": [{"index": 0, "delta": delta or {}, "finish_reason": finish}], **extra}


def sse(*frames, done=True):
    out = b": processing\n\n"
    out += b"".join(b"data: " + (item if isinstance(item, bytes) else json.dumps(item).encode())
                    + b"\n\n" for item in frames)
    return out + (b"data: [DONE]\n\n" if done else b"")


def whole(*calls, finish="tool_calls"):
    return sse(frame({"tool_calls": calls}), frame(finish=finish),
               frame(finish=finish, usage=USAGE))


class Response(io.BytesIO):
    status = 200

    def getheaders(self):
        return [("x-generation-id", "generation-header")]


class Connection:
    def __init__(self, body):
        self.body = body
        self.request_body = None

    def request(self, method, path, payload, headers):
        assert (method, path) == ("POST", "/api/v1/chat/completions")
        self.request_body = json.loads(payload)

    def getresponse(self):
        return Response(self.body)

    def close(self):
        pass


class Events(Observer):
    def __init__(self):
        self.retries = []

    def retry(self, err):
        self.retries.append(err)


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.log = Path(self.tmp.name) / LOG_NAME
        self.events = Events()

    def create(self, *bodies, stream=True, messages=(), client=None):
        client = client or OpenRouterClient("qwen/fixture", base_url="https://unused.invalid/api/v1",
                                           sleep=lambda _: None, observer=self.events,
                                           response_log=self.log, stream=stream)
        connections = [Connection(body) for body in bodies]
        with patch.object(client, "connect", side_effect=connections) as connect:
            turn = client.create(system=[], messages=list(messages), tools=TOOLS)
        return turn, connections[connect.call_count - 1].request_body

    def records(self):
        return [json.loads(line) for line in self.log.read_text().splitlines()]

    def test_native_call_and_openrouter_usage(self):
        turn, _ = self.create(whole(call()))
        self.assertEqual(turn.stop_reason, "tool_use")
        self.assertEqual(turn.content[0]["input"], {"code": "print(1)"})
        self.assertEqual(turn.usage["output_tokens_details"]["thinking_tokens"], 7)
        self.assertEqual(turn.request_id, "gen-1")
        self.assertEqual(turn.cost_usd, USAGE["cost"])
        self.assertEqual(turn.cost_source, "openrouter_usage")
        record, = self.records()
        self.assertEqual(record["provider"], "fixture")
        self.assertEqual(record["request_id"], "generation-header")
        self.assertEqual(record["usage"]["cost"], USAGE["cost"])
        self.assertEqual(record["finish_reason"], "tool_calls")
        self.assertEqual(record["tool_calls"][0]["arguments"], {"code": "print(1)"})

    def test_fragmented_names_arguments_multiple_calls_and_nonstream_match(self):
        response = sse(
            frame({"tool_calls": [call(0, "call_1", "py", '{"code":'),
                                  call(1, "call_2", "re", "{")]}),
            frame({"tool_calls": [call(1, None, "port", "}"),
                                  call(0, None, "thon", '"print(1)"}')]}),
            frame(finish="tool_calls", usage=USAGE),
        )
        stream_turn, _ = self.create(response)
        calls = [call(), call(1, "call_2", "report", "{}")]
        for item in calls:
            del item["index"]
        normalized, request = self.create(json.dumps({
            "id": "gen-1", "provider": "fixture", "model": "qwen/fixture", "usage": USAGE,
            "choices": [{"index": 0, "message": {"content": None, "tool_calls": calls},
                         "finish_reason": "tool_calls"}],
        }).encode(), stream=False)
        self.assertFalse(request["stream"])
        self.assertNotIn("stream_options", request)
        self.assertEqual(normalized.content, stream_turn.content)
        self.assertEqual(normalized.usage, stream_turn.usage)
        fragment = self.records()[0]["fragments"][0]["tool_calls"][0]
        self.assertEqual(fragment["name_fragment"], "py")
        self.assertEqual(fragment["argument_chars"], 8)

    def test_malformed_replies_never_become_turns(self):
        fixtures = {
            "empty name": whole(call(name="")),
            "missing ID": whole(call(call_id=None)),
            "whitespace ID": whole(call(call_id=" ")),
            "duplicate ID": whole(call(), call(1)),
            "bad index": whole(call(index=-1)),
            "missing index": whole(call(index=None)),
            "index hole": whole(call(index=2)),
            "reused index": whole(call(), call(call_id="different")),
            "changed ID": sse(frame({"tool_calls": [call(arguments="{")]}),
                               frame({"tool_calls": [call(call_id="changed", name=None, arguments="}")]}),
                               frame(finish="tool_calls", usage=USAGE)),
            "incomplete JSON": whole(call(arguments='{"code":')),
            "empty JSON": whole(call(arguments="")),
            "list arguments": whole(call(arguments="[]")),
            "non-JSON literal": whole(call(arguments='{"invalid":NaN}')),
            "non-finite float": whole(call(arguments='{"invalid":1e999}')),
            "provider truncated output": whole(call(), finish="max_tokens"),
            "unknown name": whole(call(name="missing")),
            "no terminal frame": sse(frame({"tool_calls": [call()]})),
            "no DONE": sse(frame({"tool_calls": [call()]}), frame(finish="tool_calls"), done=False),
            "missing calls": sse(frame(finish="tool_calls")),
            "truncated tool": whole(call(), finish="length"),
            "corrupt frame": sse(b"{", frame({"tool_calls": [call()]}), frame(finish="tool_calls")),
            "tool after terminal frame": sse(frame(finish="stop"), frame({"tool_calls": [call()]})),
            "unknown textual call": sse(frame({"content": '<tool_call>{"name":"missing"}</tool_call>'},
                                              finish="stop")),
            "truncated textual call": sse(frame({"content": '<tool_call><function=python>'},
                                                finish="length")),
            "mixed calls": sse(frame({"tool_calls": [call()],
                                      "content": '<tool_call>{"name":"python"}</tool_call>'},
                                     finish="tool_calls")),
        }
        for label, reply in fixtures.items():
            with self.subTest(label=label), self.assertRaisesRegex(LLMError, "openrouter_protocol") as error:
                self.create(reply, reply)
            self.assertEqual(error.exception.attempts, 2)

    def test_retry_uses_the_same_body_and_bills_rejected_usage(self):
        turn, request = self.create(whole(call(name="")), whole(call()))
        self.assertEqual(turn.attempts, 2)
        self.assertEqual(turn.billed_cost_usd, 2 * USAGE["cost"])
        self.assertEqual(turn.errors[0]["retry_kind"], "openrouter_protocol")
        self.assertEqual(turn.errors[0]["cost_usd"], USAGE["cost"])
        wrong, right = self.records()
        self.assertEqual(wrong["retry_reason"], "empty or unknown tool name")
        self.assertNotIn("retry_reason", right)
        self.assertEqual(request["model"], "qwen/fixture")

    def test_provider_error_retries_without_exposing_provider_message(self):
        secret = "sk-or-v1-this-is-a-test-placeholder"
        body = sse(frame({"tool_calls": [call()]}, finish="error",
                         error={"code": 502, "message": secret}, usage=USAGE), done=False)
        turn, _ = self.create(body, whole(call()))
        self.assertEqual(turn.errors[0]["status"], 502)
        self.assertEqual(turn.errors[0]["retry_kind"], "openrouter_provider_error")
        self.assertEqual(turn.billed_cost_usd, 2 * USAGE["cost"])
        self.assertNotIn(secret, self.log.read_text())

    def test_reasoning_and_raw_arguments_round_trip_with_tool_result(self):
        response = sse(frame({"reasoning": "  context ", "reasoning_details": [DETAIL]}),
                       frame({"reasoning_content": "chain  "}),
                       frame({"tool_calls": [call(arguments='{ "code" : "print(1)" }')]},
                             finish="tool_calls", usage=USAGE))
        turn, _ = self.create(response)
        history = [
            {"role": "assistant", "content": turn.content},
            {"role": "user", "content": [{"type": "tool_result", "tool_use_id": "call_1",
                                         "content": "1"}]},
        ]
        with patch.object(apple, "native_message", native_message):
            _, request = self.create(sse(frame({"content": "done"}, finish="stop")), messages=history)
        assistant, result = request["messages"]
        self.assertEqual(assistant["reasoning_details"], [DETAIL])
        self.assertEqual(assistant["reasoning_content"], "  context chain  ")
        self.assertEqual(assistant["tool_calls"][0]["function"]["arguments"], '{ "code" : "print(1)" }')
        self.assertEqual(result["tool_call_id"], "call_1")
        self.assertEqual(result["role"], "tool")

    def test_documented_textual_tool_uses_apple_parser_and_replays_once(self):
        response = sse(frame({"content": '<tool_call><function=python><parameter=code>'
                                         'print(1)</parameter></function></tool_call>'},
                             finish="stop"))
        turn, _ = self.create(response)
        self.assertEqual(turn.content[0]["input"], {"code": "print(1)"})
        message = native_message(turn.content)
        self.assertEqual(message["content"], "")
        self.assertEqual(message["tool_calls"][0]["id"], turn.content[0]["id"])

    def test_diagnostics_redact_joined_arguments_and_omit_credentials(self):
        secret = "sk-or-v1-this-is-a-test-placeholder"
        response = sse(frame({"tool_calls": [call(arguments='{"code":"sk-or-v1-this-')]}),
                       frame({"tool_calls": [call(call_id=None, name=None,
                                                  arguments='is-a-test-placeholder"}')]}),
                       frame(finish="tool_calls", usage=USAGE))
        self.create(response)
        self.assertEqual(self.records()[0]["tool_calls"][0]["arguments"], {"code": "[redacted]"})
        self.assertNotIn(secret, self.log.read_text())
        self.assertNotIn("sk-or-v1-this-", self.log.read_text())

    def test_diagnostics_are_exported_for_the_linked_dashboard_session(self):
        self.create(whole(call()))
        root = Path(self.tmp.name)
        session_id, episode_id = "20261207-120012", "20261207-120014"
        session = root / "sessions" / session_id
        episode = root / "episodes" / episode_id
        session.mkdir(parents=True)
        episode.mkdir(parents=True)
        (session / "metadata.json").write_text(json.dumps({
            "episode_id": episode_id, "session_status": "completed", "started": 0.0,
        }))
        self.log.rename(episode / LOG_NAME)
        with zipfile.ZipFile(io.BytesIO(Library(root).logs_zip(session_id))) as bundle:
            exported = json.loads(bundle.read(LOG_NAME))
            context = json.loads(bundle.read("context.jsonl"))
            self.assertEqual(context["prompt_tokens"], 91)
            self.assertEqual(context["request_bytes"], exported["request_bytes"])
            self.assertNotIn("tool_calls", context)
        self.assertEqual(exported["tool_calls"][0]["arguments"], {"code": "print(1)"})
        self.assertEqual(exported["usage"]["prompt_tokens"], 91)
        self.assertGreater(exported["request_bytes"], 0)
        self.assertGreaterEqual(exported["message_count"], 0)

    def test_factory_binding_is_scoped_to_the_configured_model(self):
        with patch.object(apple, "OpenAIChatClient"), patch.object(apple, "native_message"):
            install("configured", {"reasoning": {"effort": "xhigh"}},
                    lambda body: body.update(prepared=True), self.log)
            client = apple.OpenAIChatClient("configured")
            control = apple.OpenAIChatClient("unrelated")
            self.assertIsInstance(client, OpenRouterClient)
            self.assertNotIsInstance(control, OpenRouterClient)
            body = client.build(system=[], messages=[], tools=TOOLS)
            self.assertTrue(body["prepared"])
            self.assertNotIn("chat_template_kwargs", body)
            self.assertEqual(body["reasoning"], {"effort": "xhigh"})


if __name__ == "__main__":
    unittest.main()
