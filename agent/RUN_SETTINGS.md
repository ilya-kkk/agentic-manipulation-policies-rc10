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
It does not restore the simulator or freeze a provider route. Saved turn,
wall-time and USD limits are copied when recorded; higher limits than the
current deployment allows are refused rather than silently lowered. Older
records can still supply the displayed prompt.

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
the saved seed, model, reasoning and recorded limits; it does not run until
**Reset & run**. Runtime versions can change between attempts. A free prompt does not
reset the simulator and has no independent verdict.

The explicit **Comparable · archived Qwen run** draft pins the Russian prompt,
Alibaba route, xhigh and 50 / 600 / $3 settings. See
[archived replay measurements and budget diagnosis](experiments/archived-26.md).

Offline replay of the archived `20261208-115758` session's 26 recorded request
histories (episode `20261208-115759`) reduced repeated tool-result text from
639,767 to 230,113 characters. This comparison holds model actions constant;
it does not predict actual cost, latency or manipulation success.

## Deploy and verify

Deploy from the **checkout already mounted into the `rc10_amp` simulator**, not
from a temporary worktree. Integrate the commit there first. With the existing
`rc10_amp-rc10-1` simulation running, run `bash scripts/technical-preflight.sh`.
It rebuilds/recreates the agent and dashboard as needed, reloads the bridge
without recreating the simulator, inspects the running deployment, and then
runs the technical trials (including physical motion and scene resets).
If there is no simulator, the script normally starts one; do not invoke it
when a new simulation or a live preflight is unwanted.

For manual Compose deployments, export `RC10_BUILD_SHA=$(git rev-parse HEAD)`
before building. Create `.runtime/deployment/` before `compose up`. After
deploy/recreate, run `python3 scripts/record-deployment.py rc10_amp` from the
mounted checkout, then `PYTHONPATH=. python3 tests/amp_contract/preflight.py`
for new evidence. The collector does not start anything; it checks bind mounts,
inspects running image IDs and OCI revision labels, and publishes only identity
fields. Neither the Docker socket nor `.git` is mounted into the agent.

`configuration.runtime.baked_sha` identifies the build of each image (`null`
for unlabeled images). `mounted_git_sha_at_deployment` identifies the host
checkout at inspection, not proof it was clean. `commit_sha` is the bridge's
startup Git lookup and can be null for linked worktrees. Admission compares
source and verified SDK digests, pins, images, bridge settings and isolation
inputs. A revision label or Git HEAD alone neither admits nor rejects a run.
Modified mounts after startup and stale agent/bridge deployment records are
rejected. Legacy preflight records without the executable evidence cannot
admit paid runs. Historical session exports remain readable.

## Session ZIP

- `metadata.json`: child configuration when available (supervisor configuration
  otherwise). `first_observations` gives seconds from session start to the
  first *observed* movement, measured contact/candidate, and confirmed held
  object. Movement means an arm joint differs from its first sample by more
  than 0.012 rad or a PGC finger by more than 1 mm. A command, preview, or
  `executing` status alone is not evidence. Missing measurements stay null.
- `planning.jsonl`: preview outcomes with kinematics, timing, stage diagnostics
  and issues, including refusals. `phases.jsonl`: episode start, execution
  phase entry, completion, failure/cancellation, and measured grasp state.
  Their `t` is seconds since recorder start; add `recorder_offset_s` in
  `first_observations` to align with session time. Phase entry is not dispatch.
- `context.jsonl`: one entry per recorded OpenRouter attempt; wire payload
  bytes, message count, tool-text size, provider prompt tokens when reported,
  requested/served model and effort. Payload bytes include tool schemas and
  images; they are not a token estimate. Unrecorded historical fields remain
  null. The full redacted SDK/response traces are still included.
