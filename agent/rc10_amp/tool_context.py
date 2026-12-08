"""RC10 request-only text limit, in addition to Apple's ContextWindow.fit.

The pinned window fitter protects the newest six messages and only runs above
70% of the context window. A 20k-character preview can thus be billed on many
turns. Bound each tool result *before* Apple converts/estimates the wire body.
Never mutate a kernel reply, conversation, trace, image or signed assistant turn.
"""

TOOL_TEXT_CHARS = 2400
POLICY = "tool-head-tail-v1"


def shorten(text, budget):
    if len(text) <= budget:
        return text
    note = f"\n…[excerpt of {len(text)} chars; inspect variables in kernel]…\n"
    if budget <= len(note):
        return note[:budget]
    head = (budget - len(note)) // 2
    tail = budget - len(note) - head
    return text[:head] + note + text[-tail:]


def bounded_messages(messages):
    counts = {"before_chars": 0, "sent_chars": 0, "shortened_results": 0}
    out = []
    for msg in messages:
        if msg.get("role") != "user" or not isinstance(msg.get("content"), list):
            out.append(msg)
            continue
        blocks = []
        for result in msg["content"]:
            value = result.get("content")
            if result.get("type") == "tool_result" and isinstance(value, (str, list)):
                string = isinstance(value, str)
                parts = [{"type": "text", "text": value}] if string else list(value)
                texts = [(i, p["text"]) for i, p in enumerate(parts)
                         if p.get("type") == "text" and isinstance(p.get("text"), str)]
                size = sum(len(t) for _, t in texts)
                counts["before_chars"] += size
                counts["sent_chars"] += min(size, TOOL_TEXT_CHARS)
                if size > TOOL_TEXT_CHARS:
                    counts["shortened_results"] += 1
                    remaining = TOOL_TEXT_CHARS
                    # Preserve short image labels before sharing the rest of the
                    # budget between long text blocks, without reordering them.
                    for n, (i, text) in enumerate(sorted(texts, key=lambda pair: len(pair[1]))):
                        excerpt = shorten(text, remaining // (len(texts) - n))
                        parts[i] = {**parts[i], "text": excerpt}
                        remaining -= len(excerpt)
                    result = {**result, "content": parts[0]["text"] if string else parts}
            blocks.append(result)
        out.append({**msg, "content": blocks})
    return out, counts
