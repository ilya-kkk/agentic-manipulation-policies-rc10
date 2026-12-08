"""Reproduce the measured wire tool-result text delta (no model, ROS or network).

--extract rebuilds the compact fixture from the matching full Apple trace.
Only tool text is saved: no image payloads, assistant thoughts or credentials.
"""
import argparse
import gzip
import hashlib
import json
import subprocess
from functools import lru_cache
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rc10_amp.tool_context import bounded_messages

HERE = Path(__file__).resolve().parent
TRACE_SHA = "2327031594ea94f9c5867ed55e8470fd446905e9b77507e8bdf812a66d83a96f"
TOKENIZER_SHA = "0997f410c57a1f4e53b09e4be8f4a172d90edd9564368fb0847030937229b9f3"


def extract(path, encode):
    from amp.agents.llm.openai_chat import to_openai
    root = HERE.parents[1]
    def notes(revision):
        return subprocess.check_output(["git", "show", f"{revision}:agent/rc10_amp/bridge_prompt.md"],
                                       cwd=root, text=True).strip()
    versions = [notes("539d947"), notes("f7f25df")]
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != TRACE_SHA:
        raise ValueError("not the archived 26-call trace")
    turns = []
    other_history = []
    for line in raw.splitlines():
        event = json.loads(line)
        if event["kind"] != "agent.llm.request":
            continue
        data = event["data"]
        if "system" in data:
            system = json.loads((path.parent / data["system"]["ref"]).read_bytes())
        other_history = other_history[:data["base"]]
        added = []
        for msg in data["messages"]:
            blocks = []
            # Convert non-tool messages with the pinned Apple converter. Images
            # and tool text are measured separately; don't store assistant history.
            filtered = {**msg, "content": [b for b in msg["content"] if b["type"] not in ("image", "tool_result")]}
            converted, _ = to_openai([], [filtered], [])
            count = 0
            for m in converted:
                body = m["content"]
                count += encode(body) if isinstance(body, str) else sum(encode(p["text"]) for p in body if p["type"] == "text")
                count += encode(m.get("reasoning_content", ""))
                for call in m.get("tool_calls", []):
                    count += encode(call["function"]["arguments"]) + encode(call["function"]["name"])
            other_history.append(count)
            for block in msg.get("content", []):
                if block.get("type") == "tool_result":
                    text = [p for p in block["content"] if p["type"] == "text"]
                    blocks.append({"type": "tool_result", "content": text, "is_error": block["is_error"]})
            added.append({"role": "user", "content": blocks})
        system_msg = to_openai(system, [], [])[0][0]["content"].rstrip()
        system_tokens = [encode(system_msg + "\n\n" + note + "\n") for note in versions]
        turns.append({"base": data["base"], "new": added, "other_text_tokens": sum(other_history),
                      "system_tokens": system_tokens})
    assert len(turns) == 26
    return turns


def measure(turns, encode):
    history, counts = [], []
    for row in turns:
        history = history[:row["base"]] + row["new"]
        limited, sizes = bounded_messages(history)
        def tokens(messages):
            return sum(encode(("[the tool call failed]\n" if not i and result["is_error"] else "") + part["text"])
                       for msg in messages for result in msg["content"] for i, part in enumerate(result["content"]))
        counts.append([tokens(history), tokens(limited), sizes["before_chars"], sizes["sent_chars"]])
    totals = list(map(sum, zip(*counts)))
    return {"columns": ["before_tokens", "after_tokens", "before_chars", "after_chars"],
            "calls": counts, "totals": totals, "conversational_text_tokens": [
                totals[i] + sum(t["other_text_tokens"] + t["system_tokens"][i] for t in turns) for i in (0, 1)]}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--extract", type=Path)
    p.add_argument("--fixture", type=Path, default=HERE / "tool-text-26.json.gz")
    p.add_argument("--tokenizer", type=Path, required=True)
    args = p.parse_args()
    if hashlib.sha256(args.tokenizer.read_bytes()).hexdigest() != TOKENIZER_SHA:
        p.error("tokenizer.json does not match the pinned Qwen3.8-Flash-Next revision")
    from tokenizers import Tokenizer
    tok = Tokenizer.from_file(str(args.tokenizer))
    @lru_cache(maxsize=2048)
    def encode(text):
        return len(tok.encode(text, add_special_tokens=False).ids)
    if args.extract:
        payload = json.dumps(extract(args.extract, encode), ensure_ascii=False, separators=(",", ":")).encode()
        args.fixture.write_bytes(gzip.compress(payload, mtime=0))
    print(json.dumps(measure(json.loads(gzip.decompress(args.fixture.read_bytes())), encode)))
