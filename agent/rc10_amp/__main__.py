"""Start one natural-language task on the RC10 bridge through Apple's agent loop.

The process that talks to OpenRouter is this one. The model writes Python that runs
inside AMP's bubblewrap sandbox and can reach only the episode gateway, which is
a localhost proxy to the ROS bridge. The key stays in this process environment
and is registered with AMP's redactor so it is not written into the trace.
"""
import json
import os
import secrets
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

BRIDGE = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710").rstrip("/")


# Figure 5A of arXiv:2611.09892, basic harness, the higher reasoning setting.
# Prices are OpenRouter's per-million-token rates read from /api/v1/models on 2026-12-06.
CHOICES = {
    "gemini-4-argon": {
        "served": "google/gemini-4-argon",
        "effort": {"reasoning_effort": "high"},
        "input": 4.0, "output": 20.0, "context": 1048576,
        "paper": "85.6% on RoboLab-120, the highest of the 13 models",
    },
    "opus-5.5": {
        "served": "anthropic/claude-opus-5.5",
        "effort": {"reasoning_effort": "high"},
        "input": 4.0, "output": 20.0, "context": 1048576,
        "paper": "82.8% on the same RoboLab-120 setting",
    },
    "qwen3.8-flash": {
        "served": "qwen/qwen3.8-flash",
        "effort": {"reasoning": {"effort": "xhigh"}},
        "input": 0.15, "output": 0.47, "context": 262144,
        "paper": "OpenRouter name for the Qwen3.8 Flash line; Flash-Next scored 64.9%, the best open-weight result",
    },
}
DEFAULT_MODEL = "qwen3.8-flash"


def load_key():
    path = os.environ.get("OPENROUTER_API_KEY_FILE", "")
    if path and Path(path).is_file() and not os.environ.get("OPENROUTER_API_KEY"):
        os.environ["OPENROUTER_API_KEY"] = Path(path).read_text().strip()
    key = os.environ.get("OPENROUTER_API_KEY", "")
    if not key:
        raise SystemExit("OPENROUTER_API_KEY is empty. Put the key in the environment or OPENROUTER_API_KEY_FILE.")
    return key


def probe(key, base):
    """Return the model ids this key can list. Do not print the key or the raw body if it echoes it."""
    req = urllib.request.Request(base.rstrip("/") + "/models",
                                 headers={"Authorization": f"Bearer {key}"})
    try:
        with urllib.request.urlopen(req, timeout=30) as response:
            payload = json.load(response)
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode(errors="replace")[:240]
        if key and key in detail:
            detail = detail.replace(key, "[redacted]")
        raise SystemExit(f"OpenRouter rejected the key ({exc.code}) at {base}: {detail}") from None
    return [item.get("id") for item in payload.get("data", []) if isinstance(item, dict)]


def choose_model(requested):
    if requested not in CHOICES:
        lines = [f"  {name}: {item['served']} — {item['paper']}" for name, item in CHOICES.items()]
        raise SystemExit("AMP_MODEL must be one of:\n" + "\n".join(lines))
    return requested, CHOICES[requested]


BRIDGE_NOTES = (Path(__file__).resolve().parent / "bridge_prompt.md").read_text().strip()
BRIDGE_MARK = "# RC10 bridge"


def append_bridge_notes(body):
    """Add the RC10 exceptions after Apple's system prompt. AMP's harness text stays as shipped."""
    messages = body.get("messages") or []
    if not messages or messages[0].get("role") != "system":
        return body
    content = messages[0].get("content")
    if isinstance(content, str):
        if BRIDGE_MARK not in content:
            messages[0]["content"] = content.rstrip() + "\n\n" + BRIDGE_NOTES + "\n"
    elif isinstance(content, list):
        texts = [part.get("text", "") for part in content if isinstance(part, dict)]
        if BRIDGE_MARK not in "\n".join(texts):
            content.append({"type": "text", "text": BRIDGE_NOTES})
    return body


def install_effort(served, effort):
    """Ask OpenRouter for the paper's reasoning level. AMP's OpenAI body has no such field for these ids."""
    from amp.agents.llm.openai_chat import OpenAIChatClient
    original = OpenAIChatClient.build

    def build(self, **kwargs):
        body = original(self, **kwargs)
        body.pop("chat_template_kwargs", None)
        if self.model == served:
            body.update(effort)
        append_bridge_notes(body)
        return body

    OpenAIChatClient.build = build


class Proxy(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        # Request paths carry the bearer token.
        pass

    def _forward(self):
        target = urlparse(self.path)
        prefix = f"/s/{self.server.episode_token}/"
        if not target.path.startswith(prefix):
            self.send_error(403)
            return
        rest = target.path[len(prefix):]
        key = self.server.policy.key(self.command, rest)
        lifecycle = (self.command, rest) in {("GET", "_episode"), ("POST", "_episode/finish")}
        if not key and not lifecycle:
            self.send_error(403)
            return
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length) if length else None
        req = urllib.request.Request(BRIDGE + f"/s/{self.server.worker_token}/" + rest + ("?" + target.query if target.query else ""), data=body, method=self.command)
        if body is not None:
            req.add_header("Content-Type", self.headers.get("Content-Type", "application/json"))
        try:
            with urllib.request.urlopen(req, timeout=300) as response:
                payload = response.read()
                code, content = response.status, response.headers.get("Content-Type", "application/octet-stream")
        except urllib.error.HTTPError as exc:
            payload, code = exc.read(), exc.code
            content = exc.headers.get("Content-Type", "application/json")
        trace_file = getattr(self.server, "sdk_trace", None)
        if trace_file is not None:
            from rc10_amp.security.redact import redact, secrets_from_env

            def decoded(data):
                if data is None or len(data) > 2_000_000:
                    return None
                try:
                    return json.loads(data)
                except (UnicodeError, ValueError):
                    return None

            secrets_to_remove = [*secrets_from_env(), self.server.worker_token, self.server.episode_token]
            row = {"t": time.time(), "method": self.command, "route": rest, "status": code,
                   "request": decoded(body), "response": decoded(payload),
                   "response_type": content, "response_bytes": len(payload)}
            try:
                with self.server.sdk_trace_lock, trace_file.open("a") as log:
                    log.write(redact(json.dumps(row), secrets_to_remove) + "\n")
            except OSError:
                pass
        self.send_response(code)
        self.send_header("Content-Type", content)
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    do_GET = do_POST = do_HEAD = _forward


def bridge_call(method, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BRIDGE + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data else {})
    req.add_header("Authorization", "Bearer " + Path(os.environ.get("RC10_CONTROL_KEY_FILE", "/run/rc10-control/key")).read_text().strip())
    with urllib.request.urlopen(req, timeout=60) as response:
        return json.load(response)


def follow(directory):
    seen = {}
    interesting = ("python", "code", "instruction", "finish", "error", "plan", "execute")
    while True:
        for path in sorted((directory / "trace").glob("*.jsonl")):
            try:
                text = path.read_text(errors="replace")
            except OSError:
                continue
            if len(text) <= seen.get(path, 0):
                continue
            chunk = text[seen.get(path, 0):]
            seen[path] = len(text)
            for line in chunk.splitlines():
                if path.suffix == ".log" or any(word in line.lower() for word in interesting):
                    print(line[:2000], flush=True)
        time.sleep(1.0)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(prog="python -m rc10_amp")
    parser.add_argument("--task", required=True)
    parser.add_argument("--artifacts", default=os.environ.get("AMP_ARTIFACTS", "/artifacts"))
    args = parser.parse_args(argv)
    from rc10_amp.readiness import require_preflight

    try:
        require_preflight(Path(args.artifacts), BRIDGE)
    except RuntimeError as error:
        raise SystemExit(str(error)) from error
    key = load_key()
    base = os.environ.get("OPENROUTER_BASE_URL", "https://openrouter.ai/api/v1")
    requested = os.environ.get("AMP_MODEL", DEFAULT_MODEL)
    name, spec = choose_model(requested)
    print(f"task: {args.task}", flush=True)
    print(f"model: {name} -> {spec['served']}", flush=True)
    print(f"paper: {spec['paper']}", flush=True)
    print("other AMP_MODEL values: " + ", ".join(item for item in CHOICES if item != name), flush=True)
    ids = probe(key, base)
    if spec["served"] not in ids:
        raise SystemExit(f"{spec['served']} is not in this OpenRouter model list")
    print("model list contains", spec["served"], flush=True)

    from amp.gateway.policy import load_policy
    from amp.harnesses import amp1_basic
    policy = load_policy(Path(amp1_basic.__file__).with_name("routes.json"))
    server = ThreadingHTTPServer(("127.0.0.1", 0), Proxy)
    server.policy = policy
    server.episode_token = secrets.token_urlsafe(32)
    gateway = f"http://127.0.0.1:{server.server_port}"
    begun = bridge_call("POST", "/_episode/begin", {"instruction": args.task,
                        "episode_timeout_s": float(os.environ.get("AMP_MAX_TASK_SECONDS", "600"))})
    server.worker_token = begun["token"]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    episode = Path(args.artifacts) / "episodes" / stamp
    episode.mkdir(parents=True)
    server.sdk_trace = episode / "sdk.jsonl"
    server.sdk_trace_lock = threading.Lock()
    (episode / "episode.json").write_text(json.dumps({
        "gateway": gateway, "token": server.episode_token, "base": f"s/{server.episode_token}/",
        "instruction": args.task, "episode_id": stamp,
    }, indent=2) + "\n")
    print(f"episode: {episode}", flush=True)
    models = episode / "models.yaml"
    models.write_text(
        "servers:\n"
        "  openrouter:\n"
        "    wire: openai-chat\n"
        f"    base_url: {base}\n"
        "    api_key_env: OPENROUTER_API_KEY\n"
        "models:\n"
        "  rc10-openrouter:\n"
        "    server: openrouter\n"
        f"    served_model: {spec['served']}\n"
        f"    context_tokens: {spec['context']}\n"
        "    price_per_mtok:\n"
        f"      input: {spec['input']}\n"
        f"      output: {spec['output']}\n")
    os.environ["AMP_MODELS_FILE"] = str(models)
    os.environ["AMP_TRACE_DIR"] = str(episode / "trace")
    os.environ["AMP_TRACE"] = f"{stamp}/root"
    from amp.agents.models import get_model
    from amp.contracts.eval import AgentRunConfig, EvalProtocol
    from amp.contracts.model import AgentProfile
    install_effort(spec["served"], spec["effort"])
    profile = AgentProfile(
        model=get_model("rc10-openrouter"),
        reasoning="on",
        max_turns=int(os.environ.get("AMP_MAX_ITERATIONS", "30")),
        wall_s=float(os.environ.get("AMP_MAX_TASK_SECONDS", "600")),
        max_cost_usd=float(os.environ.get("AMP_MAX_COST_USD", "3")),
    )
    AgentRunConfig(
        agent=profile, harness="amp1_basic", kernel_python=sys.executable,
        protocol=EvalProtocol(sandbox="bwrap",
                              episode_timeout_s=float(os.environ.get("AMP_MAX_TASK_SECONDS", "600")),
                              idle_timeout_s=180.0)).write(episode)
    watcher = threading.Thread(target=follow, args=(episode,), daemon=True)
    watcher.start()
    print("stage: agent loop", flush=True)
    from amp.agents.run import main as agent_main
    try:
        code = agent_main([str(episode)])
    finally:
        server.shutdown()
        server.server_close()
        bridge_call("POST", f"/s/{server.worker_token}/_episode/finish", {})
    print(f"status: exit {code}", flush=True)
    print(f"episode: {episode}", flush=True)
    return code


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except urllib.error.URLError as exc:
        raise SystemExit(f"bridge unreachable at {BRIDGE}: {exc.reason}") from None
