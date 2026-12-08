# RC10 free-prompt run settings

The supervisor accepts `POST /tasks` with `instruction`, optional model alias
and optional `reasoning` string. `GET /run-options` lists the RC10 allowlist.
The CLI accepts `AMP_MODEL` and `--reasoning` (or `AMP_REASONING`). Invalid
pairs fail before preflight, network access or episode creation.

- Qwen: `low` or `xhigh` (default), sent as `reasoning.effort`.
- Gemini: `low`, `medium`, `high` (default), sent as `reasoning_effort`.
- Opus: `low`, `medium`, `high` (default), `xhigh`, sent as `reasoning_effort`.

These are requested wire settings, not proof of provider behavior. The native
Apple model profiles at `d887c5f` inform this conservative subset. The RC10
OpenRouter client keeps Apple's sandbox, tool set and ordinary history; its
request builder bounds tool-result **text** to 2,400 characters per result.
Images, tool IDs, error flags and native assistant reasoning are unchanged.
The raw SDK, kernel and tool-result trace records stay unchanged on disk.
The compact dashboard event preview is not the raw trace. The per-request
`tool_text` diagnostics count input/excerpt characters, not tokens or savings.

The session configuration records requested model, wire effort, prompt digest,
streaming, context policy, limits, and identity from technical preflight.
History → Reproducibility shows these settings and recorded usage. Reuse
prepares an editable free-prompt draft; it does not call a model until Run.
It does not restore the simulator, freeze a provider route, reuse a seed or
copy server limits. Older records can still supply the displayed prompt.

History → Benchmark reads the offline evaluator's individual
`artifacts/evaluation/trials/*/attempt-*.json` files, including unscored and
repeated attempts. No evaluator, reset or benchmark executor runs in the
dashboard. A free prompt has no independent verdict.

Offline replay of the archived `20261208-115758` session's 26 recorded request
histories (episode `20261208-115759`) reduced repeated tool-result text from
639,767 to 230,113 characters. This comparison holds model actions constant;
it does not predict actual cost, latency or manipulation success.
