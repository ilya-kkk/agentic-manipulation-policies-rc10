#!/usr/bin/env python3
"""Reusable diagnostic analyzer for RC10 AMP agent sessions."""
import json
import sys
from collections import Counter
from pathlib import Path


def analyze(session_dir: Path):
    meta = json.loads((session_dir / "metadata.json").read_text()) if (session_dir / "metadata.json").is_file() else {}
    events_path = session_dir / "agent_events.jsonl"
    events = [json.loads(line) for line in events_path.read_text().splitlines() if line.strip()] if events_path.is_file() else []

    t0 = events[0]["t"] if events else None
    t1 = events[-1]["t"] if events else None
    wall_s = (t1 - t0) if (t0 is not None and t1 is not None) else None

    types = Counter(e.get("type") for e in events)
    llm_turns = 0
    llm_latency_s = 0.0
    in_tok = out_tok = reason_tok = cache_tok = 0
    cost_usd = 0.0
    tool_calls = 0
    tool_errors = 0
    retries = 0

    timeline = []
    for e in events:
        etype = e.get("type", "")
        dt = (e["t"] - t0) if t0 is not None else 0.0
        detail = e.get("detail") or {}
        if etype == "agent.llm.usage":
            llm_turns += 1
            llm_latency_s += float(detail.get("latency_s") or 0.0)
            in_tok += int(detail.get("input_tokens") or detail.get("prompt_tokens") or 0)
            out_tok += int(detail.get("output_tokens") or detail.get("completion_tokens") or 0)
            reason_tok += int(detail.get("reasoning_tokens") or 0)
            cache_tok += int(detail.get("cache_read_tokens") or 0)
            cost_usd += float(detail.get("cost_usd") or 0.0)
            timeline.append(f"t={dt:6.1f}s LLM turn={detail.get('turn')} lat={detail.get('latency_s')}s in={detail.get('input_tokens')} out={detail.get('output_tokens')} reason={detail.get('reasoning_tokens')} cost=${detail.get('cost_usd')}")
        elif etype == "agent.llm.retry":
            retries += 1
            cost_usd += float(detail.get("cost_usd") or 0.0)
            timeline.append(f"t={dt:6.1f}s RETRY turn={detail.get('turn')} err={str(detail.get('error'))[:120]}")
        elif etype == "agent.tool.call":
            tool_calls += 1
            code = str(detail.get("code") or detail.get("input") or "")
            first_lines = " | ".join(line.strip() for line in code.splitlines()[:3] if line.strip())[:140]
            timeline.append(f"t={dt:6.1f}s TOOL_CALL #{tool_calls}: {first_lines}")
        elif etype == "agent.tool.result":
            is_err = bool(detail.get("is_error") or e.get("status") == "error")
            if is_err:
                tool_errors += 1
            txt = str(detail.get("preview") or detail.get("text") or e.get("summary") or "")[:180].replace("\n", " ")
            timeline.append(f"t={dt:6.1f}s TOOL_RES err={is_err}: {txt}")
        elif etype in ("bridge.preview", "bridge.execute", "bridge.gripper", "bridge.home", "benchmark.result", "benchmark.error", "supervisor.done", "supervisor.error"):
            timeline.append(f"t={dt:6.1f}s {etype}: {e.get('summary','')[:160]}")

    # Also inspect planning.jsonl if present
    planning_path = session_dir / "planning.jsonl"
    preview_ok = preview_fail = 0
    preview_errors = Counter()
    if planning_path.is_file():
        for line in planning_path.read_text().splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("ok") is True:
                preview_ok += 1
            elif row.get("ok") is False:
                preview_fail += 1
                for iss in row.get("issues") or []:
                    preview_errors[f"{iss.get('kind')}: {str(iss.get('message',''))[:80]}"] += 1

    print(f"=== Session {session_dir.name} ===")
    print(f"Instruction: {meta.get('instruction')}")
    print(f"Model: {meta.get('model')} | Status: {meta.get('status')} | Error: {meta.get('error')}")
    print(f"Wall: {wall_s:.1f}s | LLM latency sum: {llm_latency_s:.1f}s | Non-LLM: {(wall_s - llm_latency_s) if wall_s else 0:.1f}s")
    print(f"Turns: {llm_turns} | Tool calls: {tool_calls} (errors: {tool_errors}) | Retries: {retries} | Motions: {meta.get('motions')}")
    print(f"Tokens: in={in_tok} (cache={cache_tok}) out={out_tok} reason={reason_tok} | Cost: ${cost_usd:.5f} (meta: {meta.get('cost_usd')})")
    print(f"Previews: ok={preview_ok} fail={preview_fail} | Top preview errors: {dict(preview_errors.most_common(5))}")
    print("\n--- Timeline (first 40 / last 20 if >60) ---")
    if len(timeline) > 60:
        for line in timeline[:40]:
            print(line)
        print(f"... ({len(timeline)-60} omitted) ...")
        for line in timeline[-20:]:
            print(line)
    else:
        for line in timeline:
            print(line)


if __name__ == "__main__":
    analyze(Path(sys.argv[1]))
