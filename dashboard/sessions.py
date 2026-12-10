"""Read recorded lab sessions and older episode traces.

Replay data stays on disk. Callers ask for one timestamp at a time. Nothing here
publishes to ROS or starts a task.
"""
import io
import json
import re
import time
import zipfile
from pathlib import Path

SESSION_ID = re.compile(r"[0-9]{8}-[0-9]{6}")
FRAME_FILE = re.compile(r"(wrist|j1_mount|scene)/\d{6}\.jpg")
EPISODE_IMAGE = re.compile(r"images/[A-Za-z0-9_.-]+\.(png|jpg|jpeg|webp)")
SECRET_WORD = ("key", "token", "secret", "authorization", "password", "credential")


def scrub_text(text):
    if not isinstance(text, str):
        return text
    # Keep meaningful whitespace in recorded prompts and Python snippets.
    text = re.sub(r"\bbearer\s+\S+", "[redacted]", text, flags=re.IGNORECASE)
    return re.sub(r"\S+", lambda m: "[redacted]" if
                  m[0].lower().startswith(("sk-", "bearer")) or "api_key" in m[0].lower()
                  else m[0], text)


def scrub(value, limit=4000, *, all_rows=False):
    if isinstance(value, str):
        value = scrub_text(value)
        return value if len(value) <= limit else value[:limit] + "…"
    if isinstance(value, dict):
        out = {}
        for key, item in list(value.items())[:40]:
            if (key in {"input_tokens", "output_tokens", "thinking_tokens", "cache_read_tokens", "max_tokens"}
                    and type(item) is int):
                out[key] = item
                continue
            if any(word in str(key).lower() for word in SECRET_WORD):
                continue
            if key in {"blobs", "image", "images_b64"}:
                continue
            out[str(key)[:80]] = scrub(item, limit, all_rows=all_rows)
        return out
    if isinstance(value, list):
        return [scrub(item, limit, all_rows=all_rows) for item in (value if all_rows else value[:30])]
    if isinstance(value, float):
        return round(value, 6)
    return value


_JSONL = {}


def load_jsonl(path):
    if not path.is_file():
        return []
    stat = path.stat()
    key = (stat.st_mtime_ns, stat.st_size)
    cached = _JSONL.get(str(path))
    if cached and cached[0] == key:
        return cached[1]
    rows = []
    for line in path.read_text(errors="replace").splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    _JSONL[str(path)] = (key, rows)
    return rows


def motion_spans(path):
    """Intervals where the arm or gripper actually moved, from the recorded joints."""
    rows = load_jsonl(path / "state.jsonl")
    spans = []
    start = None
    end = None
    previous = None
    previous_t = None

    def close():
        nonlocal start, end
        if start is not None and end is not None and end - start >= 0.2:
            spans.append([round(start, 3), round(end, 3)])
        start = None
        end = None

    for row in rows:
        joints = row.get("joints") or {}
        stamp = row.get("t")
        if stamp is None or not joints:
            continue
        moving = row.get("activity") == "executing"
        if previous and not moving:
            delta = max(abs(float(joints.get(name, 0)) - float(previous.get(name, 0))) for name in joints)
            moving = delta > 0.012
        if moving:
            if start is None:
                start = previous_t if previous_t is not None else stamp
            end = stamp
        elif start is not None and end is not None and stamp - end > 0.45:
            close()
        previous = joints
        previous_t = stamp
    close()
    return spans


def first_observations(path, started):
    """First positive measured sample, in seconds since session start (not command times)."""
    times = dict.fromkeys(("recorder_offset_s", "first_motion_s", "first_contact_s", "first_holding_s"))
    try:
        offset = json.loads((path / "record.json").read_text())["started"] - started
    except (OSError, KeyError, TypeError, ValueError):
        return times
    times["recorder_offset_s"] = round(offset, 3)
    phases = load_jsonl(path / "phases.jsonl")
    begin = next((p["t"] for p in phases if p.get("event") == "episode_begin"
                  and isinstance(p.get("t"), (int, float))), 0)
    baseline = {}
    thresholds = {**{f"joint_{i}": .012 for i in range(1, 7)},
                  "pgc_finger": .001, "pgc_finger_mimic": .001}
    def observe_held(stamp, held):
        if not isinstance(held, dict):
            return
        key = None
        if held.get("state") in {"CONTACT", "GRASP_CANDIDATE"}:
            key = "first_contact_s"
        elif held.get("state") == "HOLDING_CONFIRMED" and held.get("object"):
            key = "first_holding_s"
        if key and (times[key] is None or stamp < times[key]):
            times[key] = stamp

    for row in load_jsonl(path / "state.jsonl"):
        if not isinstance(row.get("t"), (int, float)):
            continue
        stamp = round(row["t"] + offset, 3)
        if stamp < 0 or row["t"] < begin:
            continue
        joints = row.get("joints") or {}
        for name, threshold in thresholds.items():
            val = joints.get(name)
            if isinstance(val, (int, float)) and abs(val - baseline.setdefault(name, val)) > threshold:
                if times["first_motion_s"] is None:
                    times["first_motion_s"] = stamp
        observe_held(stamp, row.get("held"))
        if all(value is not None for value in times.values()):
            break
    for row in phases:
        if isinstance(row.get("t"), (int, float)) and row["t"] >= begin and row["t"] + offset >= 0:
            observe_held(round(row["t"] + offset, 3), row.get("held"))
    return times


def nearest(rows, stamp):
    lo, hi = 0, len(rows)
    while lo < hi:
        mid = (lo + hi) // 2
        moment = rows[mid].get("t")
        if moment is not None and moment <= stamp + 1e-3:
            lo = mid + 1
        else:
            hi = mid
    if lo == 0:
        return rows[0] if rows else None
    return rows[lo - 1]


def _extract_response_content(data):
    tools, texts, thinkings = [], [], []
    for block in (data.get("content") or []) if isinstance(data, dict) else []:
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
    return tools, "\n\n".join(texts), "\n\n".join(thinkings)


def _extract_shown(data):
    images, shown_list = [], []
    for shown in (data.get("shown") or []) if isinstance(data, dict) else []:
        if isinstance(shown, dict) and shown.get("path"):
            images.append(shown["path"])
            shown_list.append({
                "path": shown["path"],
                "caption": scrub(shown.get("caption"), 300),
                "w": shown.get("w"),
                "h": shown.get("h"),
            })
    return images, shown_list


def trace_events(episode):
    rows = []
    for rel in ("trace/agent.jsonl", "trace/kernel.jsonl", "kernel_cwd/trace.jsonl"):
        for obj in load_jsonl(episode / rel):
            data = obj.get("data") if isinstance(obj.get("data"), dict) else {}
            kind = obj.get("kind") or "trace"
            if kind in {"agent.llm.thinking"}:
                continue
            summary = kind
            detail = scrub(data, 12000)
            if kind == "agent.run.begin":
                summary = "task started"
            elif kind == "agent.llm.response":
                tools, text, thinking = _extract_response_content(data)
                summary = "model response" + (f": {', '.join(str(t) for t in tools if t)}" if tools else "")
                detail = {
                    "turn": data.get("turn"),
                    "stop_reason": scrub(data.get("stop_reason"), 200),
                    "tools": scrub(tools, 400),
                    "text": scrub(text, 12000) if text else "",
                    "thinking": scrub(thinking, 16000) if thinking else "",
                }
            elif kind == "agent.tool.call":
                inp = data.get("input") if isinstance(data.get("input"), dict) else {}
                code = inp.get("code") or ""
                summary = f"tool {data.get('name') or ''}".strip()
                detail = {
                    "turn": data.get("turn"),
                    "call_id": scrub(data.get("id"), 120),
                    "name": scrub(data.get("name"), 120),
                    "code": scrub(code, 12000),
                    "input": scrub({k: v for k, v in inp.items() if k != "code"}, 4000) if not code else {},
                }
            elif kind == "agent.tool.result":
                images, shown_list = _extract_shown(data)
                summary = f"tool result {data.get('name') or ''}".strip()
                if data.get("is_error"):
                    summary += " failed"
                detail = {
                    "turn": data.get("turn"),
                    "call_id": scrub(data.get("id"), 120),
                    "name": scrub(data.get("name"), 120),
                    "is_error": bool(data.get("is_error")),
                    "error": scrub(data.get("error"), 4000),
                    "stdout": scrub(data.get("stdout") or "", 8000),
                    "stderr": scrub(data.get("stderr") or "", 4000),
                    "images": scrub(images, 500),
                    "shown": shown_list,
                    "duration_s": data.get("duration_s"),
                }
            elif kind == "kernel.exec.begin":
                summary = "python"
            elif kind == "kernel.exec.result":
                summary = "python error" if data.get("error") else "python finished"
            elif kind == "sdk.call":
                path = str(data.get("path") or "")
                if path in {"_episode", "api/agent/observation", "api/agent/wait"}:
                    continue
                summary = f"{data.get('method')} {path} -> {data.get('status')}"
            elif kind == "agent.run.end":
                summary = "agent loop finished"
            rows.append({
                "id": f"{episode.name}-{obj.get('seq')}-{len(rows)}",
                "t": obj.get("t"),
                "type": kind,
                "source": obj.get("src") or "trace",
                "status": "error" if data.get("is_error") or data.get("error") else (obj.get("lvl") or "info"),
                "summary": scrub(summary, 400),
                "detail": detail,
            })
    rows.sort(key=lambda item: (item.get("t") is None, item.get("t") or 0))
    return rows


def _enrich_from_episode(rows, episode_dir):
    """Backfill recorded LLM text/thinking and tool shown-image captions from the linked episode trace."""
    agent_trace = episode_dir / "trace" / "agent.jsonl"
    if not agent_trace.is_file():
        return rows
    responses_by_turn = {}
    calls_queue = []
    results_queue = []
    for obj in load_jsonl(agent_trace):
        kind = obj.get("kind")
        data = obj.get("data") if isinstance(obj.get("data"), dict) else {}
        if kind == "agent.llm.response":
            turn = data.get("turn")
            tools, text, thinking = _extract_response_content(data)
            if turn is not None:
                responses_by_turn[turn] = {
                    "tools": scrub(tools, 400),
                    "text": scrub(text, 12000) if text else "",
                    "thinking": scrub(thinking, 16000) if thinking else "",
                }
        elif kind == "agent.tool.call":
            inp = data.get("input") if isinstance(data.get("input"), dict) else {}
            code = inp.get("code") or ""
            calls_queue.append({
                "turn": data.get("turn"),
                "call_id": scrub(data.get("id"), 120),
                "code": scrub(code, 12000),
                "input": scrub({k: v for k, v in inp.items() if k != "code"}, 4000) if not code else {},
            })
        elif kind == "agent.tool.result":
            images, shown_list = _extract_shown(data)
            results_queue.append({
                "turn": data.get("turn"),
                "call_id": scrub(data.get("id"), 120),
                "is_error": bool(data.get("is_error")),
                "images": scrub(images, 500),
                "shown": shown_list,
            })
    call_idx = 0
    res_idx = 0
    enriched = []
    for raw_row in rows:
        row = dict(raw_row)
        detail = dict(row.get("detail") or {})
        rtype = row.get("type")
        if rtype == "agent.llm.response":
            extra = responses_by_turn.get(detail.get("turn"))
            if extra:
                if not detail.get("text") and extra["text"]:
                    detail["text"] = extra["text"]
                if not detail.get("thinking") and extra["thinking"]:
                    detail["thinking"] = extra["thinking"]
                if not detail.get("tools") and extra["tools"]:
                    detail["tools"] = extra["tools"]
        elif rtype == "agent.tool.call" and call_idx < len(calls_queue):
            extra = calls_queue[call_idx]
            call_idx += 1
            for k in ("turn", "call_id", "code", "input"):
                if not detail.get(k) and extra.get(k):
                    detail[k] = extra[k]
        elif rtype == "agent.tool.result" and res_idx < len(results_queue):
            extra = results_queue[res_idx]
            res_idx += 1
            for k in ("turn", "call_id", "shown", "images"):
                if not detail.get(k) and extra.get(k):
                    detail[k] = extra[k]
            if "is_error" not in detail:
                detail["is_error"] = extra["is_error"]
        row["detail"] = detail
        enriched.append(row)
    return enriched


def trial_view(meta, runtime_status, session_id):
    """TrialResult fields already stored on a session.

    Runtime completion is not an evaluation result. A missing verdict stays
    ``not_evaluated``.
    """
    meta = meta if isinstance(meta, dict) else {}
    evaluation = meta.get("evaluation_result") or "not_evaluated"
    if "model_configuration" in meta:
        model_configuration = meta.get("model_configuration")
    else:
        model_configuration = meta.get("model")
    if "agent_report" in meta:
        report = meta.get("agent_report")
    else:
        report = meta.get("report")

    def clean(value):
        if isinstance(value, (str, dict, list)):
            return scrub(value)
        return value

    return {
        "trial_id": meta.get("trial_id") or session_id,
        "scene_id": clean(meta.get("scene_id")),
        "seed": meta.get("seed"),
        "model_configuration": clean(model_configuration),
        "runtime_status": meta.get("runtime_status") or runtime_status,
        "termination_reason": meta.get("termination_reason") or "unknown",
        "agent_report": clean(report),
        "evaluation_result": evaluation,
        "measurements": clean(meta.get("measurements")),
        "failure_categories": clean(meta.get("failure_categories")),
        "artifact_refs": clean(meta.get("artifact_refs") or meta.get("artifact_references")),
    }


def episode_meta(path):
    raw = {}
    episode_file = path / "episode.json"
    if episode_file.is_file():
        try:
            raw = json.loads(episode_file.read_text())
        except json.JSONDecodeError:
            raw = {}
    events = trace_events(path)
    started = next((ev["t"] for ev in events if ev.get("t")), None)
    ended = events[-1]["t"] if events and events[-1].get("t") else None
    finished = any(ev["type"] == "agent.run.end" for ev in events)
    failed = any(ev["status"] == "error" for ev in events[-5:]) if events else False
    status = "completed" if finished and not failed else "failed" if events else "failed"
    if finished and not failed:
        status = "completed"
    return {
        "id": path.name,
        "source": "episode",
        "prompt": scrub(raw.get("instruction") or "", 2000),
        "configuration": raw.get("configuration"),
        "model": (raw.get("configuration") or {}).get("model_choice"),
        "status": status,
        "session_status": status,
        "started": started,
        "ended": ended,
        "elapsed_s": None if started is None or ended is None else round(ended - started, 3),
        "replay": "log",
        "error": None if events else "trace is missing",
        "episode_id": path.name,
        "termination_reason": "unknown",
        "evaluation_result": "not_evaluated",
    }


class Library:
    def __init__(self, root):
        self.root = Path(root)
        self.sessions = self.root / "sessions"
        self.episodes = self.root / "episodes"

    def benchmark(self):
        """Read the offline evaluator's individual attempts, including failed repeats.

        The manifest's model_configuration describes its last batch, which need
        not match earlier attempts. Never infer a score from process completion.
        """
        root = self.root / "evaluation" / "trials"
        attempts, unreadable = [], 0
        for path in sorted(root.glob("*/attempt-*.json")):
            try:
                row = json.loads(path.read_text())
                if not isinstance(row, dict):
                    raise ValueError("invalid trial")
                fields = ("trial_id", "session_id", "scene_id", "seed", "experiment", "model_configuration", "runtime_status",
                          "termination_reason", "evaluation_result", "failure_categories")
                attempt = {k: scrub(row.get(k)) for k in fields}
                attempt["evaluation_result"] = attempt["evaluation_result"] or "not_evaluated"
                attempts.append({**attempt, "attempt": path.stem})
            except (OSError, ValueError):
                unreadable += 1
        return {"attempts": attempts, "unreadable": unreadable}

    def _check(self, session_id):
        if not SESSION_ID.fullmatch(session_id or ""):
            raise KeyError(session_id)

    def session_path(self, session_id):
        self._check(session_id)
        path = self.sessions / session_id
        if (path / "metadata.json").is_file():
            return path
        legacy = self.episodes / session_id
        if legacy.is_dir():
            return legacy
        raise KeyError(session_id)

    def _read_meta(self, path):
        try:
            return json.loads((path / "metadata.json").read_text())
        except (OSError, json.JSONDecodeError):
            return {}

    def _preview_url(self, session_id, session_dir=None, episode_dir=None):
        if session_dir is not None:
            cams_root = session_dir / "cameras"
            if cams_root.is_dir():
                for cam in ("scene", "j1_mount", "wrist"):
                    cam_dir = cams_root / cam
                    if not cam_dir.is_dir():
                        continue
                    files = sorted(cam_dir.glob("*.jpg"))
                    if files:
                        mid = files[len(files) // 2].name
                        return f"/api/history/{session_id}/frame?file={cam}/{mid}"
        if episode_dir is not None:
            img_dir = episode_dir / "images"
            if img_dir.is_dir():
                imgs = sorted(p for p in img_dir.iterdir() if p.suffix.lower() in {".png", ".jpg", ".jpeg", ".webp"})
                if imgs:
                    return f"/api/history/{session_id}/image?path=images/{imgs[0].name}"
        return None

    def list_sessions(self, active_id=None):
        found = []
        linked = set()
        if self.sessions.is_dir():
            for path in self.sessions.iterdir():
                if not path.is_dir() or not SESSION_ID.fullmatch(path.name):
                    continue
                meta = self._read_meta(path)
                if not meta:
                    continue
                ep_id = meta.get("episode_id")
                ep_dir = None
                if isinstance(ep_id, str) and SESSION_ID.fullmatch(ep_id):
                    linked.add(ep_id)
                    if (self.episodes / ep_id).is_dir():
                        ep_dir = self.episodes / ep_id
                status = meta.get("session_status") or "running"
                error = meta.get("error")
                elapsed = meta.get("elapsed_s")
                if status == "running" and path.name != active_id:
                    status = "failed"
                    error = error or "session was still marked running"
                elif status == "running" and meta.get("started"):
                    elapsed = round(time.time() - float(meta["started"]), 3)
                record = {}
                record_path = path / "record.json"
                if record_path.is_file():
                    try:
                        record = json.loads(record_path.read_text())
                    except json.JSONDecodeError:
                        record = {}
                trial = trial_view(meta, status, path.name)
                cfg = meta.get("configuration") if isinstance(meta.get("configuration"), dict) else {}
                found.append({
                    "id": path.name,
                    "source": "session",
                    "termination_reason": trial["termination_reason"],
                    "evaluation_result": trial["evaluation_result"],
                    "trial": trial,
                    "prompt": meta.get("prompt") or meta.get("instruction") or "",
                    "model": meta.get("model"),
                    "reasoning_level": cfg.get("reasoning_level"),
                    "run_mode": cfg.get("run_mode"),
                    "status": status,
                    "started": meta.get("started"),
                    "ended": meta.get("ended"),
                    "elapsed_s": elapsed,
                    "replay": "full" if (path / "state.jsonl").is_file() or (path / "frames.jsonl").is_file() else "log",
                    "frames": record.get("frames") or {},
                    "preview": self._preview_url(path.name, session_dir=path, episode_dir=ep_dir),
                    "llm_requests": meta.get("llm_requests"),
                    "tool_calls": meta.get("tool_calls"),
                    "motions": meta.get("motions"),
                    "cost_usd": meta.get("cost_usd"),
                    "input_tokens": meta.get("input_tokens"),
                    "output_tokens": meta.get("output_tokens"),
                    "thinking_tokens": meta.get("thinking_tokens"),
                    "error": error,
                })
        if self.episodes.is_dir():
            for path in self.episodes.iterdir():
                if not path.is_dir() or path.name in linked or not SESSION_ID.fullmatch(path.name):
                    continue
                if not (path / "trace" / "agent.jsonl").is_file() and not (path / "episode.json").is_file():
                    continue
                item = episode_meta(path)
                cfg = item.get("configuration") if isinstance(item.get("configuration"), dict) else {}
                item["reasoning_level"] = cfg.get("reasoning_level")
                item["run_mode"] = cfg.get("run_mode")
                item["preview"] = self._preview_url(path.name, episode_dir=path)
                item["trial"] = trial_view(item, item["status"], path.name)
                item["evaluation_result"] = item["trial"]["evaluation_result"]
                found.append(item)
        found.sort(key=lambda item: item.get("started") or 0, reverse=True)
        return found

    def detail(self, session_id, active_id=None):
        path = self.session_path(session_id)
        if (path / "metadata.json").is_file():
            meta = self._read_meta(path)
            status = meta.get("session_status") or "running"
            prompt = meta.get("prompt") or meta.get("instruction") or ""
            started = meta.get("started")
            source = "session"
            replay = "full" if (path / "state.jsonl").is_file() or (path / "frames.jsonl").is_file() else "log"
            error = meta.get("error")
            model = meta.get("model")
            ended = meta.get("ended")
            elapsed = meta.get("elapsed_s")
            if status == "running" and session_id != active_id:
                status = "failed"
                error = error or "session was still marked running"
            elif status == "running" and started:
                elapsed = round(time.time() - float(started), 3)
        else:
            meta = episode_meta(path)
            status = meta["status"]
            prompt = meta["prompt"]
            started = meta["started"]
            source = "episode"
            replay = "log"
            error = meta["error"]
            model = meta.get("model")
            ended = meta["ended"]
            elapsed = meta["elapsed_s"]
        duration = self._duration(path, started)
        trial = trial_view(meta, status, session_id)
        configuration = meta.get("configuration")
        # A linked child records what it actually ran after its own preflight.
        # Never export episode.json wholesale: it also holds gateway credentials.
        episode_id = meta.get("episode_id")
        if source == "session" and isinstance(episode_id, str) and SESSION_ID.fullmatch(episode_id):
            try:
                child = json.loads((self.episodes / episode_id / "episode.json").read_text())
                if isinstance(child.get("configuration"), dict):
                    configuration = child["configuration"]
            except (OSError, ValueError):
                pass
        return {
            "id": session_id, "source": source, "prompt": prompt, "model": model,
            "status": status, "started": started, "ended": ended, "elapsed_s": elapsed,
            "duration_s": duration, "replay": replay, "error": error,
            "termination_reason": trial["termination_reason"],
            "evaluation_result": trial["evaluation_result"],
            "trial": trial,
            "agent_report": trial["agent_report"], "runtime_totals": meta.get("runtime_totals"),
            "configuration": scrub(configuration),
            "first_observations": first_observations(path, started),
            "usage": {k: meta.get(k) for k in ("input_tokens", "output_tokens", "thinking_tokens",
                                                "cache_read_tokens", "cost_usd")},
            "final_episode": meta.get("final_episode"), "limit": meta.get("limit"),
            "motion": motion_spans(path) if replay == "full" else [],
        }

    def _duration(self, path, started):
        last = 0.0
        for name in ("state.jsonl", "frames.jsonl", "traj.jsonl"):
            rows = load_jsonl(path / name)
            if rows and rows[-1].get("t") is not None:
                last = max(last, float(rows[-1]["t"]))
        events = self.events(path, started)
        for ev in events:
            if ev.get("rel") is not None:
                last = max(last, float(ev["rel"]))
        return round(last, 3)

    def events(self, path, started=None):
        if (path / "agent_events.jsonl").is_file():
            rows = [dict(r) for r in load_jsonl(path / "agent_events.jsonl")]
            meta = self._read_meta(path)
            base = started if started is not None else meta.get("started")
            ep_id = meta.get("episode_id")
            if isinstance(ep_id, str) and SESSION_ID.fullmatch(ep_id) and (self.episodes / ep_id).is_dir():
                rows = _enrich_from_episode(rows, self.episodes / ep_id)
            for row in rows:
                row["rel"] = None if base is None or row.get("t") is None else round(row["t"] - base, 3)
            return rows
        rows = trace_events(path)
        base = started if started is not None else next((row.get("t") for row in rows if row.get("t")), None)
        for row in rows:
            row["rel"] = None if base is None or row.get("t") is None else round(row["t"] - base, 3)
        return rows

    def events_for(self, session_id):
        path = self.session_path(session_id)
        info = self.detail(session_id)
        return self.events(path, info.get("started"))

    def sample(self, session_id, stamp):
        path = self.session_path(session_id)
        states = load_jsonl(path / "state.jsonl")
        trajs = load_jsonl(path / "traj.jsonl")
        frames = load_jsonl(path / "frames.jsonl")
        state = nearest(states, stamp) or {}
        traj = nearest(trajs, stamp)
        chosen = {}
        first = {}
        for row in frames:
            cam = row.get("cam")
            if not cam or not row.get("file"):
                continue
            first.setdefault(cam, row["file"])
            if row.get("t") is None or row["t"] > stamp + 1e-3:
                continue
            chosen[cam] = row["file"]
        for cam, file in first.items():
            chosen.setdefault(cam, file)
        return {
            "t": None if state.get("t") is None else state.get("t"),
            "joints": state.get("joints"),
            "tcp": state.get("tcp"),
            "objects": state.get("objects") or {},
            "activity": state.get("activity"),
            "trajectory": None if traj is None else {
                "id": traj.get("id"), "names": traj.get("names"),
                "joints": traj.get("joints"), "goal_q": traj.get("goal_q"),
                "tcp": traj.get("tcp") or [],
            },
            "frames": chosen,
            "partial": not states and not frames,
        }

    def frame_path(self, session_id, rel):
        if not FRAME_FILE.fullmatch(rel or ""):
            raise KeyError(rel)
        path = self.session_path(session_id)
        file_path = (path / "cameras" / rel).resolve()
        root = (path / "cameras").resolve()
        if not str(file_path).startswith(str(root) + "/") or not file_path.is_file():
            raise KeyError(rel)
        return file_path

    def episode_image_path(self, session_id, rel):
        if not EPISODE_IMAGE.fullmatch(rel or ""):
            raise KeyError(rel)
        path = self.session_path(session_id)
        ep_dir = path
        if path.parent == self.sessions:
            ep_id = self._read_meta(path).get("episode_id")
            if not isinstance(ep_id, str) or not SESSION_ID.fullmatch(ep_id):
                raise KeyError(rel)
            ep_dir = self.episodes / ep_id
        root = (ep_dir / "images").resolve()
        file_path = (ep_dir / rel).resolve()
        if not str(file_path).startswith(str(root) + "/") or not file_path.is_file():
            raise KeyError(rel)
        return file_path

    def logs_zip(self, session_id):
        path = self.session_path(session_id)
        info = self.detail(session_id)
        info["prompt"] = scrub(info.get("prompt") or "", 4000)
        events = self.events(path, info.get("started"))
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            episode_id = self._read_meta(path).get("episode_id") if path.parent == self.sessions else session_id
            if isinstance(episode_id, str) and SESSION_ID.fullmatch(episode_id):
                # Written and redacted by the supervisor outside the model sandbox.
                for name in ("openrouter_responses.jsonl", "sdk.jsonl"):
                    trace = self.episodes / episode_id / name
                    if trace.is_file():
                        archive.write(trace, name)
                        if name == "openrouter_responses.jsonl":
                            with trace.open(errors="replace") as records, archive.open("context.jsonl", "w") as out:
                                for line in records:
                                    try:
                                        record = json.loads(line)
                                    except ValueError:
                                        continue
                                    if not isinstance(record, dict):
                                        continue
                                    entry = {k: scrub(record.get(k)) for k in (
                                        "time", "attempt", "model", "served_model", "effort", "streaming",
                                        "message_count", "request_bytes", "tool_text", "generation")}
                                    usage = record.get("usage")
                                    count = usage.get("prompt_tokens") if isinstance(usage, dict) else None
                                    entry["prompt_tokens"] = count if type(count) is int else None
                                    out.write((json.dumps(entry) + "\n").encode())
            if path.parent == self.sessions:
                for name in ("planning", "phases"):
                    trace = path / (name + ".jsonl")
                    if trace.is_file():
                        archive.writestr(trace.name, "".join(
                            json.dumps(scrub(row, all_rows=True)) + "\n" for row in load_jsonl(trace)))
                measured = ("t", "joints", "tcp", "activity", "perception_revision", "gripper_command", "held")
                rows = load_jsonl(path / "state.jsonl")
                if rows:
                    archive.writestr("measured_motion.jsonl", "".join(
                        json.dumps(scrub({key: row.get(key) for key in measured})) + "\n" for row in rows))
                trajectories = load_jsonl(path / "traj.jsonl")
                if trajectories:
                    archive.writestr("trajectories.jsonl", "".join(
                        json.dumps(row) + "\n" for row in trajectories))
            archive.writestr("metadata.json", json.dumps(scrub(info), indent=2) + "\n")
            archive.writestr("prompt.txt", (info.get("prompt") or "") + "\n")
            body = "".join(json.dumps(scrub(ev)) + "\n" for ev in events)
            archive.writestr("agent_events.jsonl", body)
            log_path = path / "agent.log"
            if log_path.is_file():
                archive.writestr("agent.log", scrub_text(log_path.read_text(errors="replace")))
            else:
                lines = []
                for ev in events:
                    clock = ev.get("t")
                    lines.append(f"{clock} [{ev.get('source')}] {ev.get('type')} {ev.get('status')} {ev.get('summary')}")
                archive.writestr("agent.log", "\n".join(lines) + "\n")
        return buf.getvalue()
