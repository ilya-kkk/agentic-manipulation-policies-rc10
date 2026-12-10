"""One-task supervisor for the dashboard.

The browser never reaches this process. It accepts a single instruction, starts the
existing `python -m rc10_amp` entry with an argument list (not a shell string), and
tails the AMP trace that entry already writes. Cancel stops the process and asks the
bridge to cancel the active FollowJointTrajectory goal.
"""
import json
import math
import os
import signal
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from rc10_amp.readiness import require_preflight
from rc10_amp.security.redact import redact
from rc10_amp.__main__ import CHOICES, COMPARABLE, DEFAULT_MODEL, LEVELS, default_reasoning, run_configuration

BRIDGE = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710").rstrip("/")
ART = Path(os.environ.get("AMP_ARTIFACTS", "/artifacts"))
SESSIONS = ART / "sessions"
PORT = int(os.environ.get("AGENT_PORT", "8720"))

LOCK = threading.Lock()
TASKS = {}
ACTIVE = None
SEQ = 0


def clip(value, limit):
    if isinstance(value, str):
        value = redact(value)
        return value if len(value) <= limit else value[:limit] + "…"
    if isinstance(value, dict):
        return {str(k)[:80]: clip(v, limit) for k, v in list(value.items())[:40]}
    if isinstance(value, list):
        return [clip(v, limit) for v in value[:30]]
    if isinstance(value, float):
        return round(value, 6)
    return value


def bridge_json(path, body, timeout=8):
    req = urllib.request.Request(BRIDGE + path, data=json.dumps(body).encode(), method="POST")
    req.add_header("Content-Type", "application/json")
    try:
        req.add_header("Authorization", "Bearer " + Path(os.environ.get("RC10_CONTROL_KEY_FILE", "/run/rc10-control/key")).read_text().strip())
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return json.load(response)
    except Exception as exc:
        return {"ok": False, "message": str(exc)}


def bridge_stop():
    return bridge_json("/_episode/cancel", {}, timeout=15)


def session_dir(task):
    return SESSIONS / task.id


def session_status(task):
    if task.ended is None:
        return "running"
    if task.status in {"completed", "failed", "cancelled"}:
        return task.status
    return "failed"


def write_session(task):
    try:
        root = session_dir(task)
        root.mkdir(parents=True, exist_ok=True)
        (root / "prompt.txt").write_text(task.instruction)
        meta = task.public()
        meta["prompt"] = task.instruction
        meta["session_status"] = session_status(task)
        meta["episode_id"] = Path(task.episode).name if task.episode else None
        (root / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n")
    except OSError:
        pass


def persist_event(task, event):
    try:
        root = session_dir(task)
        root.mkdir(parents=True, exist_ok=True)
        with (root / "agent_events.jsonl").open("a") as handle:
            handle.write(json.dumps(event) + "\n")
        clock = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(event["t"]))
        with (root / "agent.log").open("a") as handle:
            handle.write(f"{clock} [{event['source']}] {event['type']} {event['status']} {event['summary']}\n")
    except OSError:
        pass


def arm_record(task_id, action):
    def run():
        bridge_json(f"/api/dashboard/record/{action}", {"id": task_id}, timeout=8)
    threading.Thread(target=run, daemon=True).start()


def kill_tree(pid, sig):
    children = []
    proc = Path("/proc")
    if proc.is_dir():
        for entry in proc.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                text = (entry / "status").read_text()
            except OSError:
                continue
            for line in text.splitlines():
                if line.startswith("PPid:") and int(line.split()[1]) == pid:
                    children.append(int(entry.name))
    for child in children:
        kill_tree(child, sig)
    try:
        os.kill(pid, sig)
    except OSError:
        pass


class Task:
    def __init__(self, task_id, instruction, model):
        self.id = task_id
        self.instruction = instruction
        self.model = model
        self.status = "starting"
        self.started = time.time()
        self.ended = None
        self.episode = None
        self.proc = None
        self.events = []
        self.seen = {}
        self.llm_requests = 0
        self.tool_calls = 0
        self.input_tokens = 0
        self.output_tokens = 0
        self.thinking_tokens = 0
        self.cache_read_tokens = 0
        self.cost = None
        self.motions = 0
        self.cancel = False
        self.error = None
        self._files = set()
        self.termination_reason = "unknown"
        self.limit = None
        self.report = None
        self.final_episode = None
        self.totals = {}
        self.configuration = None
        self.trial = {}

    def add(self, kind, source, status, summary, detail=None, stamp=None):
        global SEQ
        SEQ += 1
        when = stamp if isinstance(stamp, (int, float)) and math.isfinite(stamp) else time.time()
        event = {
            "id": SEQ, "t": when, "task": self.id, "type": kind,
            "source": source, "status": status, "summary": clip(summary, 400),
            "detail": clip(detail or {}, 16000),
        }
        self.events.append(event)
        if len(self.events) > 4000:
            self.events = self.events[-3000:]
        persist_event(self, event)
        return event

    def public(self):
        return {
            "id": self.id, "instruction": self.instruction, "model": self.model or os.environ.get("AMP_MODEL", "qwen3.8-flash"),
            "status": self.status, "started": self.started, "ended": self.ended,
            "elapsed_s": round((self.ended or time.time()) - self.started, 3),
            "episode": self.episode, "error": redact(self.error) if isinstance(self.error, str) else self.error,
            "llm_requests": self.llm_requests, "tool_calls": self.tool_calls,
            "input_tokens": self.input_tokens, "output_tokens": self.output_tokens,
            "thinking_tokens": self.thinking_tokens, "cache_read_tokens": self.cache_read_tokens,
            "cost_usd": self.cost, "motions": self.motions,
            "event_count": len(self.events), "configuration": self.configuration,
            "runtime_status": self.status if self.ended else "running",
            "termination_reason": self.termination_reason, "evaluation_result": "not_evaluated",
            "agent_report": redact(self.report) if isinstance(self.report, str) else self.report, "limit": self.limit,
            "final_episode": self.final_episode, "runtime_totals": self.totals,
            **self.trial,
        }


def apply_trace(task, obj):
    kind = obj.get("kind") or "trace"
    data = obj.get("data") or {}
    source = obj.get("src") or "trace"
    status = obj.get("lvl") or "info"
    detail = {}
    summary = kind
    if kind == "agent.run.begin":
        model = ((data.get("profile") or {}).get("model") or {}).get("model_id")
        if model:
            task.model = model
        summary = "task started"
        detail = {"model": task.model, "instruction": clip(data.get("instruction") or task.instruction, 500)}
        task.status = "observing"
    elif kind == "agent.llm.request":
        task.llm_requests += 1
        task.status = "thinking"
        params = data.get("params") or {}
        summary = f"LLM request, turn {data.get('turn')}"
        detail = {"turn": data.get("turn"), "model": params.get("model")}
    elif kind == "agent.llm.usage":
        task.input_tokens += int(data.get("input_tokens") or 0)
        task.output_tokens += int(data.get("output_tokens") or 0)
        task.thinking_tokens += int(data.get("thinking_tokens") or 0)
        task.cache_read_tokens += int(data.get("cache_read_tokens") or 0)
        if data.get("cost_usd") is not None:
            task.cost = round((task.cost or 0) + float(data["cost_usd"]), 6)
        summary = f"LLM usage, turn {data.get('turn')}"
        detail = {key: data.get(key) for key in ("turn", "input_tokens", "output_tokens", "thinking_tokens",
                                                  "cache_read_tokens", "cost_usd", "latency_s")}
    elif kind == "agent.llm.response":
        tools = []
        texts = []
        thinkings = []
        for block in data.get("content") or []:
            if not isinstance(block, dict):
                continue
            btype = block.get("type")
            if btype == "tool_use":
                tools.append(block.get("name"))
            elif btype == "text":
                txt = (block.get("text") or "").strip()
                if txt:
                    texts.append(txt)
            elif btype == "thinking":
                th = (block.get("thinking") or "").strip()
                if th and th != "[reasoning elided]":
                    thinkings.append(th)
        summary = "model response" + (f": {', '.join(tools)}" if tools else "")
        detail = {
            "stop_reason": data.get("stop_reason"),
            "tools": tools,
            "turn": data.get("turn"),
            "text": clip("\n\n".join(texts), 12000) if texts else "",
            "thinking": clip("\n\n".join(thinkings), 16000) if thinkings else "",
        }
    elif kind == "agent.llm.retry":
        if data.get("cost_usd") is not None:
            task.cost = round((task.cost or 0) + float(data["cost_usd"]), 6)
        summary = f"LLM attempt {data.get('attempt')} failed"
        detail = {key: data.get(key) for key in
                  ("turn", "attempt", "status", "error", "retry_kind", "retry_in_s", "cost_usd")}
    elif kind == "agent.llm.error":
        task.status = "failed"
        summary = "LLM error"
        detail = {"error": clip(str(data.get("error") or ""), 500)}
    elif kind == "agent.tool.call":
        task.tool_calls += 1
        inp = data.get("input") if isinstance(data.get("input"), dict) else {}
        code = inp.get("code") or ""
        summary = f"tool {data.get('name')}"
        detail = {
            "turn": data.get("turn"),
            "call_id": data.get("id"),
            "name": data.get("name"),
            "code": clip(code, 12000),
            "input": clip({k: v for k, v in inp.items() if k != "code"}, 4000) if not code else {},
        }
        if any(token in code for token in ("ep.observe", "ep.rgb", "ep.objects", "ep.cloud", "ep.annotate", "ep.views")):
            task.status = "observing"
    elif kind == "agent.tool.result":
        images = []
        shown_list = []
        for shown in data.get("shown") or []:
            if isinstance(shown, dict) and shown.get("path"):
                images.append(shown["path"])
                shown_list.append({
                    "path": shown["path"],
                    "caption": shown.get("caption"),
                    "w": shown.get("w"),
                    "h": shown.get("h"),
                })
        summary = f"tool result {data.get('name')}"
        if data.get("is_error"):
            summary += " failed"
            status = "error"
        detail = {
            "turn": data.get("turn"),
            "call_id": data.get("id"),
            "name": data.get("name"),
            "is_error": bool(data.get("is_error")),
            "error": data.get("error"),
            "stdout": clip(data.get("stdout") or "", 8000),
            "stderr": clip(data.get("stderr") or "", 4000),
            "images": images,
            "shown": shown_list,
            "duration_s": data.get("duration_s"),
        }
    elif kind == "kernel.exec.begin":
        code = data.get("code") or ""
        summary = "python"
        detail = {"code": clip(code, 8000)}
        if any(token in code for token in ("ep.observe", "ep.rgb", "ep.objects", "ep.cloud")):
            task.status = "observing"
    elif kind == "kernel.exec.result":
        summary = "python finished" if not data.get("error") else "python error"
        status = "error" if data.get("error") else status
        detail = {
            "error": clip(data.get("error") or "", 2000),
            "stdout": clip(data.get("stdout") or "", 4000),
            "stderr": clip(data.get("stderr") or "", 2000),
            "images": data.get("images") or [],
            "duration_s": data.get("duration_s"),
        }
    elif kind == "sdk.call":
        path = str(data.get("path") or "")
        summary = f"{data.get('method')} {path} -> {data.get('status')}"
        detail = {key: data.get(key) for key in ("method", "path", "status", "latency_s", "blocked")}
        if path in ("api/plan/execute", "api/home", "api/gripper"):
            task.motions += 1
            task.status = "executing"
        elif path == "api/plan/preview":
            task.status = "planning"
        elif path == "api/stop":
            summary = "bridge stop"
        elif path in ("_episode", "api/agent/observation", "api/agent/wait") or path.startswith("api/frame"):
            if path.startswith("api/frame"):
                summary = f"camera {path.rsplit('/', 1)[-1]}"
            else:
                return
    elif kind == "harness.amp1_basic.plan":
        task.status = "planning"
        summary = f"plan {data.get('call')} {'ok' if data.get('ok') else 'rejected'}"
        detail = {
            "call": data.get("call"), "message": data.get("message"),
            "ok": data.get("ok"), "errors": data.get("errors"),
            "duration": data.get("duration"), "dur_s": data.get("dur_s"),
        }
        if data.get("ok") is False:
            status = "error"
    elif kind == "harness.amp1_basic.execute":
        task.status = "executing" if data.get("ok") else task.status
        summary = f"motion {data.get('call')}: {data.get('message')}"
        detail = {
            "ok": data.get("ok"), "message": data.get("message"),
            "call": data.get("call"), "duration": data.get("duration"),
            "dur_s": data.get("dur_s"), "args": clip(data.get("args") or {}, 1000),
        }
        if data.get("ok") is False:
            status = "error"
    elif kind in ("harness.amp1_basic.look", "harness.amp1_basic.perceive", "agent.storyboard"):
        summary = kind.rsplit(".", 1)[-1]
        detail = {
            "call": data.get("call"), "args": clip(data.get("args") or {}, 500),
            "objects": data.get("objects"), "shape": data.get("shape"),
            "cams": data.get("cams"), "step": data.get("step"), "dur_s": data.get("dur_s"),
        }
        task.status = "observing"
    elif kind == "agent.limit":
        task.limit = detail = clip(data, 8000)
        prefix = str(data.get("limit", "")).split(" ")[0]
        task.termination_reason = {"turn": "turn_limit", "wall-clock": "timeout",
                                   "cost": "cost_limit", "token": "token_limit"}.get(prefix, "unknown")
    elif kind == "agent.report":
        task.report = data.get("report")
        detail = {"report": task.report}
    elif kind == "agent.episode.over":
        task.final_episode = detail = data
    elif kind == "agent.run.end":
        task.totals = data.get("totals", {})
        detail = data
        if task.limit is None and data.get("end_reason") == "report":
            task.termination_reason = "model_report"
        summary = "agent loop finished"
    elif kind == "kernel.ready":
        task.status = "observing"
        summary = "sandbox ready"
        detail = {"startup_s": data.get("startup_s")}
    else:
        if kind.startswith("agent.llm"):
            return
        summary = kind
        detail = {}
    task.add(kind, source, status, summary, detail, stamp=obj.get("t"))


def watch(task):
    while task.proc is None:
        time.sleep(0.05)
    while True:
        if task.episode:
            base = Path(task.episode)
            for path in [base / "trace" / "agent.jsonl", base / "trace" / "kernel.jsonl", base / "kernel_cwd" / "trace.jsonl"]:
                if not path.is_file():
                    continue
                try:
                    text = path.read_text(errors="replace")
                except OSError:
                    continue
                offset = task.seen.get(str(path), 0)
                if len(text) <= offset:
                    continue
                chunk = text[offset:]
                chunk = chunk[:chunk.rfind("\n") + 1]
                task.seen[str(path)] = offset + len(chunk)
                for line in chunk.splitlines():
                    try:
                        apply_trace(task, json.loads(line))
                    except json.JSONDecodeError:
                        continue
        code = task.proc.poll()
        if code is not None and task.proc.stdout is not None:
            # stdout is drained by the reader thread
            pass
        if code is not None and task.ended is None:
            if not task._files:
                task._files.add("flush")
                time.sleep(0.4)
                continue
            if task.cancel:
                task.status = "cancelled"
                task.termination_reason = "cancelled_by_user"
            elif code == 0:
                task.status = "completed"
            else:
                task.status = "failed"
                task.error = task.error or f"exit {code}"
            if task.configuration.get("run_mode") == "benchmark":
                runtime_status, task.status = task.status, "evaluating"
                try:
                    finish_benchmark(task, runtime_status)
                finally:
                    task.status = runtime_status
            bridge_json("/api/dashboard/record/stop", {"id": task.id}, timeout=8)
            task.ended = time.time()
            task.add("supervisor.exit", "supervisor", task.status, f"process exit {code}")
            write_session(task)
            return
        time.sleep(0.2)


def read_stdout(task):
    stream = task.proc.stdout
    traceback_lines = []

    def flush_traceback():
        nonlocal traceback_lines
        if not traceback_lines:
            return
        text = "\n".join(traceback_lines)
        task.add("supervisor.log", "supervisor", "error", traceback_lines[-1][:500],
                 {"traceback": text[:4000]})
        traceback_lines = []

    for raw in iter(stream.readline, b""):
        line = redact(raw.decode(errors="replace").rstrip())
        if traceback_lines:
            traceback_lines.append(line)
            if line and not line.startswith((" ", "\t")):
                flush_traceback()
            continue
        if line.startswith("episode:"):
            task.episode = line.split(":", 1)[1].strip()
            write_session(task)
        if line.startswith("model:"):
            task.add("supervisor.model", "supervisor", "info", line[:240])
        elif line.startswith("status:"):
            task.add("supervisor.status", "supervisor", "info", line[:240])
        elif line.startswith("Traceback"):
            traceback_lines = [line]
        elif line.startswith("Error") or "refused" in line.lower():
            task.add("supervisor.log", "supervisor", "error", line[:500])
    flush_traceback()
    stream.close()


def finish_benchmark(task, runtime_status=None):
    config = task.configuration
    args = {"session_id": task.id, "seed": config["benchmark"]["seed"],
            "runtime_status": runtime_status or task.status, "termination_reason": task.termination_reason,
            "model_configuration": f"{config['model']['served']} / {config['reasoning_level']}"}
    for _ in range(2):  # Idempotent by session; a lost acknowledgement is safe.
        reply = bridge_json("/_benchmark/finish", args, timeout=30)
        if "trial" in reply:
            row = reply["trial"]
            task.trial = {key: row[key] for key in ("trial_id", "scene_id", "seed", "evaluation_result",
                          "model_configuration", "measurements", "failure_categories", "artifact_references")}
            if task.termination_reason == "unknown":
                task.termination_reason = row["termination_reason"]
            return
    task.trial.update(evaluation_result="not_evaluated", failure_categories=["evaluator_unavailable"])
    task.add("benchmark.error", "supervisor", "error", "Independent evaluator did not return a verdict")


LIMIT_ENV = {"turn_limit": "AMP_MAX_ITERATIONS", "wall_s": "AMP_MAX_TASK_SECONDS", "budget_usd": "AMP_MAX_COST_USD"}


def select_limits(config, limits):
    if limits is None:
        return
    if not isinstance(limits, dict) or set(limits) != set(LIMIT_ENV):
        raise ValueError("specify turn_limit, wall_s and budget_usd together")
    for k, value in limits.items():
        cap = float(os.environ.get(LIMIT_ENV[k], max(config[k], COMPARABLE["limits"][k])))
        if (type(value) not in (int, float) or not 0 < value <= cap or not math.isfinite(value)
                or (k == "turn_limit" and type(value) is not int)):
            raise ValueError(f"{k} must be positive and within server limit {cap:g}")
    config.update(limits)


def start_task(instruction, model, reasoning=None, benchmark=None, limits=None):
    global ACTIVE
    requested = os.environ.get("AMP_MODEL", DEFAULT_MODEL) if model is None else model
    level = os.environ.get("AMP_REASONING") if reasoning is None and model is None else reasoning
    config = run_configuration(requested, level, instruction)
    if benchmark and benchmark.get("experiment"):
        if (benchmark["experiment"] != COMPARABLE["id"] or requested != COMPARABLE["model"]
                or config["reasoning_level"] != COMPARABLE["reasoning"] or instruction != COMPARABLE["instruction"]
                or benchmark["seed"] != COMPARABLE["seed"] or limits not in (None, COMPARABLE["limits"])):
            raise ValueError("settings do not match the saved comparable experiment")
        limits = COMPARABLE["limits"]
        config.update(experiment=COMPARABLE["id"], provider=COMPARABLE["provider"], stream=COMPARABLE["stream"])
    select_limits(config, limits)
    with LOCK:
        if ACTIVE is not None and ACTIVE.ended is None:
            return None, "a task is already running"
        try:
            readiness = require_preflight(ART, BRIDGE)
        except RuntimeError as error:
            return None, str(error)
        stamp = int(time.time())
        while True:
            task_id = time.strftime("%Y%m%d-%H%M%S", time.localtime(stamp))
            if task_id not in TASKS and not (SESSIONS / task_id).exists():
                break
            stamp += 1
        task = Task(task_id, instruction, requested)
        task.configuration = {**readiness, **config}
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        env["AMP_MODEL"] = requested
        env["AMP_REASONING"] = config["reasoning_level"]
        env.update({v: str(config[k]) for k, v in LIMIT_ENV.items()})
        env["OPENROUTER_STREAM"] = "1" if config["stream"] else "0"
        env.pop("RC10_BENCHMARK_TICKET", None)
        if benchmark:
            ticket = {k: benchmark[k] for k in ("trial_id", "scene_id", "seed", "policy", "evaluator_sha256")}
            ticket["session_id"] = task_id
            if config.get("experiment"):
                ticket["experiment"] = config["experiment"]
            task.configuration.update(run_mode="benchmark", benchmark=ticket)
            task.trial.update({k: ticket[k] for k in ("trial_id", "scene_id", "seed")})
            env["RC10_BENCHMARK_TICKET"] = json.dumps(ticket)
        task.add("supervisor.start", "supervisor", "info", "starting agent", {"model": model or env.get("AMP_MODEL")})
        write_session(task)
        try:
            if benchmark:
                ack = bridge_json("/api/dashboard/record/start", {"id": task.id}, timeout=10)
                if not ack.get("ok"):
                    raise RuntimeError("benchmark recorder unavailable")
            else:
                arm_record(task.id, "start")
            proc = __import__("subprocess").Popen(
                [os.environ.get("AMP_PYTHON", "python"), "-m", "rc10_amp", "--task", instruction],
                stdout=__import__("subprocess").PIPE, stderr=__import__("subprocess").STDOUT,
                env=env, start_new_session=True)
        except (OSError, RuntimeError) as exc:
            task.status, task.ended, task.error = "failed", time.time(), str(exc)
            task.termination_reason = "launch_failed"
            if benchmark:
                finish_benchmark(task)
            bridge_json("/api/dashboard/record/stop", {"id": task.id})
            write_session(task)
            return None, str(exc)
        task.proc = proc
        TASKS[task_id] = task
        ACTIVE = task
    threading.Thread(target=read_stdout, args=(task,), daemon=True).start()
    threading.Thread(target=watch, args=(task,), daemon=True).start()
    return task, None


def cancel_task(task_id):
    task = TASKS.get(task_id)
    if task is None:
        return None
    if task.ended is not None or (task.proc is not None and task.proc.poll() is not None):
        return task
    task.cancel = True
    task.status = "cancelling"
    task.add("supervisor.cancel", "supervisor", "warn", "cancel requested")
    motion = bridge_stop()
    task.add("supervisor.stop", "supervisor", "info" if motion.get("cancelled") or motion.get("ok") else "warn",
             "trajectory cancel: " + str(motion.get("message") or motion), motion)
    if task.proc is not None and task.proc.poll() is None:
        kill_tree(task.proc.pid, signal.SIGTERM)
        deadline = time.time() + 3
        while task.proc.poll() is None and time.time() < deadline:
            time.sleep(0.1)
        if task.proc.poll() is None:
            kill_tree(task.proc.pid, signal.SIGKILL)
    return task


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print(f"[control] {fmt % args}", flush=True)

    def _json(self, code, payload):
        body = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n) or b"{}")

    def do_GET(self):
        parsed = urlparse(self.path)
        parts = [p for p in parsed.path.split("/") if p]
        query = parse_qs(parsed.query)
        if parts == ["health"]:
            self._json(200, {"ok": True})
        elif parts == ["run-options"]:
            defaults = run_configuration(DEFAULT_MODEL, None, "")
            self._json(200, {
                "limits": {k: defaults[k] for k in LIMIT_ENV}, "comparable": COMPARABLE,
                "benchmark": bridge_json("/_benchmark/catalog", {}, timeout=2),
                "default_model": os.environ.get("AMP_MODEL", DEFAULT_MODEL),
                "default_reasoning": os.environ.get("AMP_REASONING"),
                "models": {key: {"levels": LEVELS[key], "served": spec["served"],
                                 "default": default_reasoning(key)}
                           for key, spec in CHOICES.items()},
            })
        elif parts == ["tasks", "active"]:
            task = ACTIVE if ACTIVE is not None and ACTIVE.ended is None else None
            self._json(200, {"task": None if task is None else task.public()})
        elif len(parts) == 2 and parts[0] == "tasks":
            task = TASKS.get(parts[1])
            if task is None:
                self._json(404, {"message": "not found"})
            else:
                self._json(200, task.public())
        elif len(parts) == 3 and parts[0] == "tasks" and parts[2] == "events":
            task = TASKS.get(parts[1])
            if task is None:
                self._json(404, {"message": "not found"})
                return
            after = int((query.get("after") or ["0"])[0])
            self._json(200, {"events": [ev for ev in task.events if ev["id"] > after]})
        elif len(parts) == 3 and parts[0] == "tasks" and parts[2] == "file":
            task = TASKS.get(parts[1])
            rel = (query.get("path") or [""])[0]
            if task is None or task.episode is None or not rel:
                self._json(404, {"message": "not found"})
                return
            root = Path(task.episode).resolve()
            path = (root / rel).resolve()
            if path.suffix.lower() not in {".png", ".jpg", ".jpeg", ".webp"} or not str(path).startswith(str(root) + os.sep):
                self._json(404, {"message": "not found"})
                return
            if not path.is_file():
                self._json(404, {"message": "not found"})
                return
            data = path.read_bytes()
            kind = "image/png" if path.suffix.lower() == ".png" else "image/jpeg"
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            self._json(404, {"message": "not found"})

    def do_POST(self):
        parts = [p for p in urlparse(self.path).path.split("/") if p]
        body = self._read()
        if parts == ["tasks"]:
            instruction = str(body.get("instruction") or "").strip()
            model = body.get("model")
            benchmark = None
            mode = body.get("run_mode", "free_prompt")
            experiment = body.get("experiment")
            if experiment is not None and (mode != "benchmark" or experiment != COMPARABLE["id"]):
                self._json(400, {"message": "unknown experiment for this mode"})
                return
            if mode == "benchmark":
                catalog = bridge_json("/_benchmark/catalog", {}, timeout=2)
                if not catalog.get("available"):
                    self._json(409, {"message": "benchmark simulator/evaluator unavailable"})
                    return
                seed = body.get("seed")
                benchmark = next((s for s in catalog["slots"] if type(seed) is int and s["seed"] == seed), None)
                if not benchmark:
                    self._json(400, {"message": "unknown benchmark seed"})
                    return
                instruction = benchmark["instruction"]  # Never take benchmark text from the browser.
                if experiment:
                    if seed != COMPARABLE["seed"]:
                        self._json(400, {"message": "comparable experiment uses the nominal red-cube slot"})
                        return
                    benchmark = {**benchmark, "experiment": experiment}
                    instruction = COMPARABLE["instruction"]
            elif mode != "free_prompt":
                self._json(400, {"message": "unknown run mode"})
                return
            if not instruction:
                self._json(400, {"message": "instruction is empty"})
                return
            if len(instruction) > 4000:
                self._json(400, {"message": "instruction is too long"})
                return
            try:
                task, err = start_task(instruction, model, body.get("reasoning"), benchmark,
                                       **({"limits": body["limits"]} if "limits" in body else {}))
            except ValueError as exc:
                self._json(400, {"message": str(exc)})
                return
            if err:
                self._json(409, {"message": err, "task": ACTIVE.public() if ACTIVE else None})
                return
            self._json(200, task.public())
        elif len(parts) == 3 and parts[0] == "tasks" and parts[2] == "cancel":
            task = cancel_task(parts[1])
            if task is None:
                self._json(404, {"message": "not found"})
            else:
                self._json(200, task.public())
        else:
            self._json(404, {"message": "not found"})


def main():
    from rc10_amp.sdk_patch import verify

    verify()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"[control] listening on {PORT}, bridge {BRIDGE}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
