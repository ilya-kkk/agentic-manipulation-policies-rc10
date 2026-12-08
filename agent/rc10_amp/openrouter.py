"""OpenRouter's completion wire on top of Apple's OpenAI chat client."""

import http.client
import json
import logging
import math
import time

from amp.agents.context import REASONING_ELIDED
from amp.agents.llm import openai_chat as apple
from amp.agents.llm.base import BudgetExhausted, LLMError, Retry, iter_sse, per_token_cost
from amp.trace.redact import DEFAULT as TRACE_REDACTOR, Redactor

from rc10_amp.security.redact import redact, secrets_from_env
from rc10_amp.tool_context import bounded_messages

PROTOCOL = "openrouter_protocol"
PROVIDER_ERROR = "openrouter_provider_error"
LOG_NAME = "openrouter_responses.jsonl"
MAX_FRAGMENTS = 4096
log = logging.getLogger(__name__)
_APPLE_CLIENT = apple.OpenAIChatClient
_apple_native_message = apple.native_message


class MalformedResponse(ValueError):
    """The provider reply cannot safely be used as an assistant turn."""


def json_object(raw):
    def invalid_constant(value):
        raise ValueError(f"{value} is outside JSON")

    def finite_float(value):
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("number is outside finite float range")
        return number

    value = json.loads(raw, parse_constant=invalid_constant, parse_float=finite_float)
    if not isinstance(value, dict):
        raise ValueError("expected a JSON object")
    return value


def optional_text(record, key):
    value = record.get(key)
    if value is not None and not isinstance(value, str):
        raise MalformedResponse(f"invalid {key} field")
    return value or ""


def metered_usage(payload):
    """Keep billing fields with valid numeric values, including OpenRouter's USD total."""
    if not isinstance(payload, dict):
        return {}
    counts = ("prompt_tokens", "completion_tokens", "total_tokens", "reasoning_tokens")
    usage = {key: payload[key] for key in counts
             if type(payload.get(key)) is int and payload[key] >= 0}
    prompt = payload.get("prompt_tokens_details")
    cached = prompt.get("cached_tokens") if isinstance(prompt, dict) else None
    if type(cached) is int and cached >= 0:
        usage["prompt_tokens_details"] = {"cached_tokens": cached}
    completion = payload.get("completion_tokens_details")
    reasoning = completion.get("reasoning_tokens") if isinstance(completion, dict) else None
    if type(reasoning) is int and reasoning >= 0:
        usage["reasoning_tokens"] = reasoning
    cost = payload.get("cost")
    if type(cost) in (float, int) and 0 <= cost < math.inf:
        usage["cost"] = cost
    return usage


class RouterResponse(apple.SSE):
    """Validate OpenRouter envelopes, then reuse Apple SSE fragment assembly."""

    def __init__(self, guard=None):
        super().__init__(guard)
        self.provider = self.model = ""
        self.reasoning_details = []
        self.native_finish_reason = ""
        self.fragments = []
        self.fragment_count = 0

    def feed_frame(self, data, *, streaming):
        self.fragment_count += 1
        self.id = self.id or optional_text(data, "id")
        self.provider = self.provider or optional_text(data, "provider")
        self.model = self.model or optional_text(data, "model")
        self.usage = metered_usage(data.get("usage")) or self.usage

        if data.get("error") is not None or data.get("object") == "error":
            self.provider_error(data.get("error"))
        choices = data.get("choices")
        if not isinstance(choices, list) or len(choices) > 1:
            raise MalformedResponse("expected one completion choice or an accounting frame")
        if not choices:
            return
        choice = choices[0]
        index = choice.get("index", 0) if isinstance(choice, dict) else None
        if type(index) is not int or index != 0:
            raise MalformedResponse("invalid completion choice index")
        finish_reason = optional_text(choice, "finish_reason")
        self.native_finish_reason = optional_text(choice, "native_finish_reason") or self.native_finish_reason
        if choice.get("error") is not None or finish_reason == "error":
            self.provider_error(choice.get("error"))
        message = choice.get("delta" if streaming else "message")
        if not isinstance(message, dict):
            raise MalformedResponse("missing assistant message")
        content = optional_text(message, "content")
        reasoning = optional_text(message, "reasoning_content") or optional_text(message, "reasoning")
        details = message.get("reasoning_details")
        if details is None:
            details = []
        if not isinstance(details, list) or any(not isinstance(item, dict) for item in details):
            raise MalformedResponse("invalid reasoning_details field")
        calls = message.get("tool_calls")
        if calls is None:
            calls = []
        if not isinstance(calls, list) or message.get("function_call") is not None:
            raise MalformedResponse("invalid tool_calls field")
        normalized = [self.tool_fragment(call, position, streaming)
                      for position, call in enumerate(calls)]
        if len({call["index"] for call in normalized}) != len(normalized):
            raise MalformedResponse("duplicate tool call index in one frame")
        if len(self.fragments) < MAX_FRAGMENTS:
            self.fragments.append({
                "frame": self.fragment_count, "finish_reason": finish_reason or None,
                "content_chars": len(content), "reasoning_chars": len(reasoning),
                "reasoning_detail_count": len(details),
                "tool_calls": [
                    {"index": call["index"], "id": call["id"] or None,
                     "name_fragment": call["function"]["name"],
                     "argument_chars": len(call["function"]["arguments"])}
                    for call in normalized
                ],
            })
        if self.finish_reason and (content or reasoning or details or calls
                                   or finish_reason not in ("", self.finish_reason)):
            raise MalformedResponse("completion data after the terminal frame")
        self.reasoning_details.extend(details)
        self.feed({"choices": [{"delta": {"content": content, "reasoning_content": reasoning,
                                          "tool_calls": normalized},
                                "finish_reason": finish_reason}]})

    def tool_fragment(self, call, position, streaming):
        if not isinstance(call, dict) or call.get("type") not in (None, "function"):
            raise MalformedResponse("invalid tool call fragment")
        index = call.get("index") if streaming else call.get("index", position)
        if type(index) is not int or index < 0:
            raise MalformedResponse("invalid tool call index")
        call_id = optional_text(call, "id")
        known_id = self.tool_calls.get(index, {}).get("id")
        if known_id and call_id and known_id != call_id:
            raise MalformedResponse("tool call index changed ID")
        function = call.get("function")
        if function is None:
            function = {}
        if not isinstance(function, dict):
            raise MalformedResponse("invalid function fragment")
        return {"index": index, "id": call_id,
                "function": {"name": optional_text(function, "name"),
                             "arguments": optional_text(function, "arguments")}}

    @staticmethod
    def provider_error(error):
        code = error.get("code") if isinstance(error, dict) else None
        code = code if type(code) is int else None
        # The provider's message/body can echo credentials. Keep its code only.
        if code == 402:
            raise BudgetExhausted("OpenRouter refused the request for insufficient credits", code)
        if code in (400, 401, 403, 404):
            raise LLMError("OpenRouter rejected the completion request", code)
        raise Retry("OpenRouter returned an error frame", status=code, kind=PROVIDER_ERROR)

    def validate(self, schemas):
        if not self.finish_reason:
            raise MalformedResponse("missing finish_reason")
        if self.finish_reason == "content_filter":
            raise MalformedResponse("completion was filtered")
        if sorted(self.tool_calls) != list(range(len(self.tool_calls))):
            raise MalformedResponse("missing tool call index")
        ids = set()
        for call in self.tool_calls.values():
            call_id = call["id"]
            if not call_id.strip() or call_id != call_id.strip() or call_id in ids:
                raise MalformedResponse("missing, invalid or duplicate tool call ID")
            ids.add(call_id)
            if not call["name"] or call["name"] not in schemas:
                raise MalformedResponse("empty or unknown tool name")
            try:
                json_object(call["arguments"])
            except (ValueError, RecursionError):
                raise MalformedResponse("tool arguments must be a complete JSON object") from None
        _, parsed, unclosed = apple.parse_content("".join(self.content), schemas)
        if unclosed or (self.finish_reason == "length" and (parsed or self.tool_calls)):
            raise MalformedResponse("tool call was truncated")
        if (parsed or self.tool_calls) and self.finish_reason not in ("stop", "tool_calls"):
            raise MalformedResponse("unexpected finish_reason on tool calls")
        if parsed and self.tool_calls:
            raise MalformedResponse("mixed textual and native tool calls")
        if any(call["name"] == apple.MALFORMED or call["name"] not in schemas for call in parsed):
            raise MalformedResponse("malformed or unknown textual tool call")
        if self.finish_reason == "tool_calls" and not (self.tool_calls or parsed):
            raise MalformedResponse("tool_calls finish without any tool calls")
        return bool(parsed)


def native_message(content):
    """Extend Apple replay for OpenRouter's signed/opaque reasoning fragments."""
    message = _apple_native_message(content)
    record = next(block[apple.NATIVE] for block in content if apple.NATIVE in block)
    thinking_elided = any(block.get("thinking") == REASONING_ELIDED for block in content)
    if record.get("reasoning_details") and not thinking_elided:
        message["reasoning_details"] = record["reasoning_details"]
    return message


class OpenRouterClient(_APPLE_CLIENT):
    """Reuse the Apple request/Turn/Retry machinery with OpenRouter validation."""

    def __init__(self, model, *, effort=None, prepare=None, response_log=None, stream=True, **kwargs):
        super().__init__(model, **{**kwargs, "native_history": True})
        self.effort = dict(effort or {})
        self.prepare = prepare
        self.response_log = response_log
        self.stream = stream
        self.resamples.update({PROTOCOL: 1, PROVIDER_ERROR: 1})
        self._secrets = [self.api_key, *secrets_from_env()]
        self._redactor = Redactor(self._secrets)
        self._diagnostic = {}

    def build(self, **kwargs):
        kwargs["messages"], self.context_counts = bounded_messages(kwargs["messages"])
        body = super().build(**kwargs)
        body.pop("chat_template_kwargs", None)
        body.update(self.effort)
        if not self.stream:
            body["stream"] = False
            body.pop("stream_options", None)
        if self.prepare:
            self.prepare(body)
        return body

    def headers(self, force_token=False):
        headers = super().headers(force_token)
        if not self.stream:
            headers["accept"] = "application/json"
        return headers

    def estimate_prompt_tokens(self, messages, tools):
        estimate = super().estimate_prompt_tokens(messages, tools)
        return estimate + sum(len(json.dumps(msg["reasoning_details"])) // 3
                              for msg in messages if "reasoning_details" in msg)

    @staticmethod
    def response_cost(state):
        return (state.usage or {}).get("cost")

    def read_response(self, resp, state, body, rid):
        if not body["stream"]:
            state.feed_frame(json_object(resp.read()), streaming=False)
            return
        violation = None
        for _, data in iter_sse(resp):
            if data.strip() == "[DONE]":
                state.done = True
                break
            try:
                state.feed_frame(json_object(data), streaming=True)
            except MalformedResponse as exc:
                violation = violation or exc
            except (ValueError, RecursionError):
                violation = violation or MalformedResponse("invalid SSE JSON frame")
            if state.degenerate:
                raise self.degenerate_retry(state, resp, rid, body["max_tokens"])
        if violation:
            raise violation
        if not state.done:
            raise MalformedResponse("stream ended before [DONE]")

    def parse(self, resp, headers, rid, body):
        state = RouterResponse(apple.BangGuard() if apple.DEGENERATE in self.resamples else None)
        if not rid:
            rid = headers.get("x-generation-id", "")
        self._diagnostic["request_id"] = rid
        try:
            self.read_response(resp, state, body, rid)
            textual = state.validate(self._schemas)
        except (ValueError, RecursionError, http.client.IncompleteRead) as exc:
            reason = str(exc) if isinstance(exc, MalformedResponse) else "invalid or truncated completion"
            raise Retry(reason, kind=PROTOCOL, retry_after=0) from None
        finally:
            measured = (apple.usage(state.usage, body["max_tokens"], state.finish_reason)
                        if state.usage else None)
            resp.partial_usage = measured
            self.response_diagnostic(state)
        turn = self._turn(state, self._schemas, rid, body["max_tokens"])
        if state.reasoning_details and not turn.content:
            turn.content.append({"type": "thinking", "thinking": ""})
        if turn.content:
            native = turn.content[0].setdefault(apple.NATIVE, {"text": ""})
            if textual:
                native["content"] = native["text"]  # Tool blocks are sent once, in tool_calls.
            if state.reasoning_details:
                native["reasoning_details"] = state.reasoning_details
        if state.reasoning_details:
            turn.native["reasoning_details"] = state.reasoning_details
        cost = self.response_cost(state)
        if cost is not None:
            turn.cost_usd, turn.cost_source = cost, "openrouter_usage"
        elif (cost := self.header_cost(headers)) is not None:
            turn.cost_usd, turn.cost_source = cost, "header"
        elif self.price:
            turn.cost_usd, turn.cost_source = self.computed(
                turn.usage, per_token_cost(turn.usage, self.price, inclusive=True), True)
        return turn

    def attempt_cost(self, usage):
        cost = ((usage or {}).get("raw") or {}).get("cost")
        return cost if cost is not None else super().attempt_cost(usage)

    def response_diagnostic(self, state):
        if self.response_log is None:
            return
        calls = []
        for index, call in sorted(state.tool_calls.items()):
            # Redact decoded arguments after joining, including credentials split at SSE boundaries.
            # Missing or malformed JSON is represented by length and fragment metadata.
            try:
                args = json_object(call["arguments"])
            except (ValueError, RecursionError):
                args = None
            calls.append({"index": index, "id": call["id"], "name": call["name"],
                          "arguments": args, "argument_chars": len(call["arguments"])})
        self._diagnostic.update(response_id=state.id, provider=state.provider or "openrouter",
                                served_model=state.model or self.model, finish_reason=state.finish_reason,
                                native_finish_reason=state.native_finish_reason, usage=state.usage,
                                stream_done=state.done, fragment_count=state.fragment_count,
                                fragments=state.fragments, tool_calls=calls)

    def http_error(self, status, raw, msg, headers):
        self._diagnostic["request_id"] = (headers.get("request-id") or headers.get("x-request-id")
                                          or headers.get("x-generation-id"))
        return super().http_error(status, self._redactor.text(redact(raw, self._secrets)),
                                  self._redactor.text(redact(msg, self._secrets)), headers)

    def once(self, payload, body, force_token, attempt):
        self._diagnostic = {"time": time.time(), "attempt": attempt, "model": self.model,
                            "tool_text": self.context_counts, "effort": self.effort,
                            "request_bytes": len(payload), "message_count": len(body["messages"]),
                            "generation": {key: body[key] for key in ("temperature", "top_p", "max_tokens")
                                           if type(body.get(key)) in (int, float)},
                            "streaming": body["stream"]}
        try:
            turn = super().once(payload, body, force_token, attempt)
            return turn
        except (Retry, LLMError) as exc:
            self._diagnostic.update(status=exc.status,
                                    retry_reason=str(exc) if getattr(exc, "kind", None) in
                                    (PROTOCOL, PROVIDER_ERROR) else type(exc).__name__)
            raise
        finally:
            if self.response_log is not None:
                try:
                    row = self._redactor.value(TRACE_REDACTOR.value(self._diagnostic))
                    # Names are fragmented on the wire, so only expose name fragments if the
                    # assembled name is unchanged by the credential redactor.
                    safe_names = {call["index"] for call in row.get("tool_calls", [])
                                  if call["name"] in self._schemas}
                    for fragment in row.get("fragments", []):
                        for call in fragment["tool_calls"]:
                            if call["index"] not in safe_names:
                                call["name_fragment"] = None
                    with self.response_log.open("a", encoding="utf-8") as handle:
                        handle.write(redact(json.dumps(row), self._secrets) + "\n")
                except (OSError, RecursionError):
                    log.warning("could not write OpenRouter response diagnostics")


def install(served, effort, prepare, response_log, *, stream=True):
    """Bind the OpenRouter transport to the RC10 model through Apple's existing client factory."""
    def client(model, **kwargs):
        if model == served:
            return OpenRouterClient(model, effort=effort, prepare=prepare, response_log=response_log,
                                    stream=stream, **kwargs)
        return _APPLE_CLIENT(model, **kwargs)

    apple.native_message = native_message
    apple.OpenAIChatClient = client
