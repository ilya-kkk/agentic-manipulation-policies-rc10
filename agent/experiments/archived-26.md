# Archived Qwen run: offline replay, not an A/B model trial

Source: `logs/20261208-115758-agent-logs.zip` (SHA-256
`97e6c1ef82facd4fb645d3ffdb4ac5ea37e7af81dbc35cc16fcfcecff5b5559e`) and the
matching raw request deltas, episode `20261208-115759`, Apple `d887c5f`.
The ZIP has billing, per-attempt diagnostics and dashboard excerpts, **not**
the complete request histories needed for this comparison.

## Measured text
Holding the recorded actions and all 26 calls fixed:
- Tool-result text across all request histories: **486,105 → 139,646 tokens**
  (346,459 fewer; 71.3%). Count includes Apple's error prefix; raw tool text
  before that prefix was 639,767 → 230,113 characters.
- Conversational text subtotal: **1,031,053 → 686,908 tokens** (33.4% less).
  This includes the system text, user/assistant text, replayed reasoning text,
  tool names/arguments and results. The after case includes the longer RC10
  system notes. The extra notes cost 2,314 tokens across the 26 calls.

Tokenizer: Hugging Face **Qwen/Qwen3.8-Flash-Next**, revision
`812d96e10a0dd82b69d749e68693698cf6c36daa`, `tokenizers==0.22.2`. The
OpenRouter model endpoint identified the tokenizer family as Qwen but listed
no Hugging Face model ID. This is a pinned related tokenizer, **not** verified
as Alibaba's billing tokenizer. Counts are per text field without special
tokens, not a reconstruction of provider chat templates. Tool schemas, IDs,
images, opaque/native reasoning metadata, and provider framing are excluded.
The real before-run counter was 1,206,124 input tokens, including 1,087,232
cache reads. There is no measured after-run billing, latency or success rate.

Reproduce without a credential, model call, or simulator:

```bash
curl -fL https://huggingface.co/Qwen/Qwen3.8-Flash-Next/resolve/812d96e10a0dd82b69d749e68693698cf6c36daa/tokenizer.json -o /tmp/qwen-tokenizer.json
uv run --with tokenizers==0.22.2 python agent/experiments/measure_tool_text.py --tokenizer /tmp/qwen-tokenizer.json
```

The script validates the tokenizer digest and prints per-call and cumulative
counts. The checked-in compressed fixture stores just tool text and counts
of other fields (no assistant reasoning or images). To regenerate it, add
the pinned Apple source to `PYTHONPATH`, install its Python dependencies and
pass `--extract /path/to/20261208-115759/trace/agent.jsonl`; the original
adjacent `blobs/` directory and this repo's Git history are required.

## What happened on turn 10
The raw `agent.llm.usage` records **149.180 s latency and 139.981 s until the
first non-empty response read** (~94% of the call; not necessarily the first
visible token). One attempt, no retry. Alibaba reported 43,004 prompt tokens,
zero cache-read tokens on this turn, 871 completion tokens, 1,065 reasoning
tokens and $0.005192. The last two token counters do not form a consistent
subset: preserve them as reported rather than subtracting them. The stream
completed normally with `stop`, reasoning, no visible answer and no tool call.
The observer recorded no robot operation on this turn. Queueing, network and
provider prefill cannot be separated from these timings. This is not evidence
that the robot stalled or that reducing stdout would eliminate the delay.

The pinned Apple loop accepted the empty-of-tools turn and sent its standard
continue-with-tools nudge. Turn 11 resumed with a tool. `NUDGES=3` means
the fourth consecutive tool-less work reply ends work; an intervening tool
resets the streak. No forced retry or new no-tool cutoff was added.

## What the budgets mean
Work checks turns, monotonic wall time and accumulated cost. The client also
arms an in-flight work deadline at `t0 + wall_s`; the cost check uses *known*
usage, not a provider-side hard per-request billing ceiling. Motion steps and
Python cell timeouts are different budgets. The 64,000 `max_tokens` in the
archived request was a completion ceiling, not a timeout or target. The wire
asked for `reasoning.effort: xhigh`, not a fixed reasoning-token count or a
dollar/wall-time budget. The route's internal allocation is not observable.

The run ended work with `finish_episode` on turn 25 (step 50 of 2,400 motion
steps), then reported on turn 26. No `agent.limit` was logged. Apple allows
up to three report calls with a **separate 900 s deadline per call**.
The final report call took 23.163 s. The recorded 607.694 s total thus does
not mean the 600 s work cap failed. Offline tests exercise the pinned work
deadline and report grace. They do not prove upstream provider cancellation,
performance or payment behavior on a future run.

## Comparable draft, not an exact replay
Select **Comparable · archived Qwen run** in Live. This prepares
`положи красный куб в зеленый ящик`, `qwen/qwen3.8-flash`, xhigh, Alibaba-only
with fallbacks disabled, `amp1_basic`, streaming, 50 turns / 600 s / $3.
The original records show Alibaba served the requests, **not** that the old
request pinned Alibaba. The draft uses verified nominal red-cube seed 1; the
archive had no verified seed. Tool context and runtime also differ. Ordinary
benchmark slots keep the fixed English task. Nothing auto-runs.

Read-only inspection of the deployed dashboard on Dec 8, before this patch:
Qwen defaulted to xhigh; five benchmark seeds were available; seed 1 displayed
the English task. Agent environment limits were 50 / 600 / $3, but the browser
API omitted them and repeat drafts did not transmit saved limits. The patched
browser shows the effective limits and resubmits the saved values. A smaller
current server cap is a refusal, not a silent substitution. Browser tests
verified draft selection, no autorun, exact request bodies, and a 17 / 300 /
$1 repeat against different defaults. No live task was launched or deployed.
