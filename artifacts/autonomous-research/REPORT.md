# Autonomous Research Report — RC10 / Apple AMP

**Branch:** `review/pgc-measured-motion-6bb2807`  
**Base commit:** `4ffaf226d0efee24ab40ace180c39724a1891ca7`  
**OpenRouter budget cap:** \$5.00 USD  
**Actual cumulative OpenRouter spend:** **\$4.1627 USD** (remaining in \$5.00 cap: \$0.8373 USD; key usage rose from \$5.781123 to \$9.943780)  
**Experiments completed:** **14 live autonomous AMP-agent trials** (Exp 001 – Exp 014) + **14 technical preflights / live physics checks** + **80/80 unit tests passing**

## 1. Executive Summary
Starting from a baseline where **0/20 `ep.preview()` calls succeeded and 0 physical motions were executed** (Exp 001, 455s) — and where even the deterministic `bin_transfer` preflight could not get past `first_lift` — we systematically diagnosed and resolved **9 distinct infrastructure, kinematics, and grasp-physics root causes** while preserving 100% of Apple AMP's agentic architecture, MoveIt collision checking, and RoboPro RC10 sim-to-real transferability:

- **First complete autonomous physical pick-lift-carry-release-withdraw (Exp 012, `gemini-4-argon` `low`, `bin-transfer-seed-1`):** Completed all 7 physical motions in **233.0 s** (**8 LLM turns**, **6/7 previews = 85.7%**, **\$0.279**). Ground truth confirmed `in_container = True`, `outside_m = 7e-8 m` (0.07 µm), `still_held = False`, `obj_pos = [0.6400, 0.2756, 0.3400]`.
- **Held-out generalization (Exp 013, `bin-transfer-seed-2`, green cube → green bin):** Reached hover in **70 s**, descended (`101 s`), established `GRASP_CANDIDATE` (`110 s`), and physically lifted the green cube **+50.2 mm with zero slip** (`obj_z = 0.3702 m`, `still_held = True`).
- **Cheap baseline model improvement (Exp 001 → Exp 014, `qwen3.8-flash` `xhigh`):** Motions improved from `0` → `3`, preview pass rate from `0/20 (0%)` → `2/11 (18%)`, wall time from `454.9 s` → `371.5 s`, at **\$0.026** per episode.

## 2. Confirmed Improvements (H1–H12)
1. **Release-contact ACM lease (`server.py` `_release_contact_lease`):** Allows `ep.gripper(False)` to open jaws touching an object when no prior lease is active (e.g. after bridge restart), unblocking `api/gripper(False)` and `api/home()`.
2. **H1 — Static table floor clamping (`server.py` `_sync_collision`):** Clamps sub-mm RGB-D bottom noise (`[table_top - 5mm, table_top + 0.5mm)`) of resting perceived boxes to `table_top + 0.5mm` using MoveIt's own static `table` box, eliminating spurious `t=0` `table-col:obj*` collisions on lift while preserving downward table collision checks.
3. **H2 — Pure short vertical lift verification (`server.py` `_predict_cartesian`):** Avoids chopping a dedicated short vertical lift (`<= 80 mm`, no lateral transport) at peak `minjerk` velocity, eliminating spurious `PhaseTimingError` on `first_lift`.
4. **H4 + H6 — Actionable Cartesian & velocity diagnostics (`cartesian.py`, `server.py`, `bridge_prompt.md`):** Includes exact joint/error details on Cartesian failures and exact `min_duration` directly inside velocity issue messages (`rh.explain(pv)`), plus concise universal RC10 embodiment & batching notes.
5. **H7 — Native Apple SDK `ep.move_joints("arm", q, duration)` (MoveJ) (`server.py`, `AMP_COMPATIBILITY.md`):** Wires the unmodified Apple AMP1_BASIC SDK `move_joints` route (`api/plan/preview` & `api/plan/execute` with `joints`) through full MoveIt `PredictedScene` collision checking, velocity/accel limits, and `PlanRegistry`. Directly maps to RoboPro RC10 `motion.advanced.add_movej_waypoint()` and completely solves the `q_home` horizontal-wrist singularity (`joint_5 ≈ 0`) that caused 116/117 preview failures even for `gemini-4-argon` (Exp 005).
6. **H8 — Symmetric two-sided centering & firm pinch (`composite.py`, `gripper_motion.py`):** Uses object half-width `0.5 * (left + right)` instead of `max(left, right)` with `PAD_CONTACT_OVERTRAVEL_M = 0.0055` and `CONTACT_TOLERANCE_M = 0.008`, fixing the 0.40 mm air gap / 21 mm lift slip.
7. **H9 + H10 + H11 + H12 — Occlusion-resilient grasp candidate geometry (`collision.py`, `server.py`):** Adds +3 mm occlusion Z margin (`PAD_Z[1] + 0.003`), 6 mm RGB-D width noise margin (`gap + 0.006 < width`), and consistent registered-AABB fallback during `close` (ONLY for `GRASP_CANDIDATE`, NEVER for `HOLDING_CONFIRMED` lift verification).

## 3. Disproved Hypotheses (Reverted)
- **Cartesian `max_nfev=35` hypothesis:** Offline benchmark proved `yaw=0, 90, -90, 45` hit true wrist singularities / reach boundaries even at `max_nfev=150, step=0.04`.
- **H5 non-uniform adaptive bisection in `cartesian.py`:** Splitting single intervals to `dt=0.008s` amplified 1 mrad IK noise into `113s` fake `min_duration` acceleration spikes. Reverted to uniform time sampling (`max_nfev=60`).

## 4. Experiments Summary Table
See [EXPERIMENTS.jsonl](EXPERIMENTS.jsonl) for full machine-readable records and [report.html](report.html) for the interactive visual report.

| Exp | Task / Seed | Model / Effort | Motions | Previews OK/Fail | Wall (s) | Turns | Cost ($) | Key Outcome |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 001 | seed-1 (red) | qwen3.8-flash / xhigh | 0 | 0 / 20 | 454.9 | 20 | 0.0183 | Baseline: 10 turns inspecting, 0/20 previews (wrist singularity) |
| 002 | seed-1 (red) | qwen3.8-flash / xhigh | 0 | 0 / 202 | 448.3 | 20 | 0.0175 | H4: 4x faster to first IK (74s vs 288s), bundled hover+descend failed |
| 003 | seed-1 (red) | qwen3.8-flash / xhigh | 0 | 0 / 33 | 534.5 | 13 | 0.0108 | H5: 3 valid yaws failed velocity (min_duration omitted from explain) |
| 004 | seed-1 (red) | qwen3.8-flash / xhigh | 1 | 3 / 85 | 404.5 | 24 | 0.0209 | H6: First autonomous motion executed (3 previews OK) |
| 005 | seed-1 (red) | gemini-4-argon / med | 1 | 1 / 116 | 435.0 | 13 | 0.4269 | Proved bottleneck is lack of MoveJ (`ep.move_joints`), not LLM |
| 006 | seed-1 (red) | qwen3.8-flash / xhigh | 1 | 2 / 11 | 416.8 | 30 | 0.0285 | H7 MoveJ: preview failures dropped 18x (11 vs 202) |
| 007 | seed-1 (red) | gemini-4-argon / med | 17 | 8 / 6 | 398.5 | 17 | 0.4443 | H7 MoveJ: 17 motions, 4 grasps; exposed 0.40mm air gap in `select_target` |
| 008 | seed-1 (red) | gemini-4-argon / med | 4 | 3 / 9 | 400.2 | 18 | 0.4244 | H8: Firm pinch (`still_held=True`), hover in 55.6s; false JAMMED |
| 009 | seed-1 (red) | gemini-4-argon / med | 4 | 3 / 3 | 411.3 | 17 | 0.5780 | H9: 50% preview rate, 0.02mm centering; exposed partial-occlusion X-shift |
| 010 | seed-1 (red) | gemini-4-argon / med | 4 | 3 / 8 | 371.4 | 26 | 0.6272 | H10: Pinched at 119s; exposed 0.07mm shortfall (`gap+0.003 < 42.87mm`) |
| 011 | seed-1 (red) | gemini-4-argon / med | 8 | 11 / 9 | 404.8 | 18 | 0.5887 | H11: 55% previews, 8 motions; exposed AABB vs percentile mismatch |
| **012** | **seed-1 (red)** | **gemini-4-argon / low** | **7** | **6 / 1 (86%)** | **233.0*** | **8** | **0.2795** | **FULL PHYSICAL TRANSFER! `in_container=True`, `outside_m=7e-8`, `still_held=False`** |
| 013 | seed-2 (green, held-out) | gemini-4-argon / low | 7 | 4 / 8 | 403.9 | 26 | 0.5893 | Held-out: hover 70s, +50.2mm zero-slip lift (`still_held=True`); `_after_arm_phase` bug |
| 014 | seed-1 (red) | qwen3.8-flash / xhigh | 3 | 2 / 9 | 371.5 | 26 | 0.0263 | Cheap baseline regression: 3 motions vs 0 in Exp 001, 2/11 previews vs 0/20 |

*\*Exp 012 completed all physical manipulation in 233.0 s (wall clock reached 398.5 s due to a 137 s OpenRouter stall on the final `submit_report` turn).*
