# RC10 run settings

The supervisor accepts `POST /tasks` with `instruction`, optional model alias
and optional `reasoning` string. `GET /run-options` lists the RC10 allowlist.
The CLI accepts `AMP_MODEL` and `--reasoning` (or `AMP_REASONING`). Invalid
pairs fail before preflight, provider access or episode creation.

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

Live → Benchmark selects one of the five fixed bin-transfer seeds. **Reset &
run** launches one model episode after technical preflight and verified reset.
The supervisor obtains the fixed instruction from the evaluator; custom text is
never accepted as a benchmark task. This launch can incur model charges.

The bridge-side evaluator requires Gazebo sim mode and the simulator lock. In a
separate setup episode it opens both jaws, homes the arm if needed, uses the
seeded cube-reset procedure, and seals further pose commands. It remeasures
ready joints (12 mrad), both open fingers (1 mm), and all three seeded cube
poses before the first model turn. Reset operations do not consume the scored
episode's motion budget. The episode token cannot access evaluator routes.

The independent evaluator uses timestamp-aligned object, jaw and TCP samples,
not the model report or a guessed grasp flag. It looks for a pinched cube near
its start, a lift of 30 mm, continued carrying over the bin, then an open jaw,
withdrawn TCP and 0.6 s of stable placement. All corners must also meet the
existing bin-containment rule. Unconfirmed starts and inconclusive telemetry
remain `not_evaluated`. Insufficient observed stages on a complete recording
fail. Thresholds define this benchmark; they are not a physical certification.

History → Benchmark shows individual `artifacts/evaluation/trials/*/attempt-*.json`
files, including failures, unscored attempts and repeats. Review / repeat prepares
the saved seed, model and reasoning; it does not run until **Reset & run**.
Runtime versions and limits can change between attempts. A free prompt does not
reset the simulator and has no independent verdict.

Offline replay of the archived `20261208-115758` session's 26 recorded request
histories (episode `20261208-115759`) reduced repeated tool-result text from
639,767 to 230,113 characters. This comparison holds model actions constant;
it does not predict actual cost, latency or manipulation success.
