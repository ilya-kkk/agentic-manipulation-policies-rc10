"""Host-side A-G fixture; no LLM, simulator launch, or service restart."""
import argparse
from contextlib import contextmanager
import datetime as dt
import json
import math
import shlex
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
# The pinned bwrap sandbox shares named subdirectories, not newly created
# top-level entries in its synthetic episode cwd.
EVENT_PATH = "tmp/composite-events.jsonl"
sys.path.insert(0, str(ROOT))
from rc10_evals.metrics import container_deviation
from rc10_evals.reset import confirm_pose_samples
from rc10_evals.thresholds import geometry
from rc10_evals.types import ObjectPose, OutcomeMeasurement
from fixture_json import read_record

COMPOSE = ["docker", "compose", "-p", "rc10_amp"]
ROS = ("source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && "
       "export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && ")
RESET = """
import inspect
for method, args in [('gripper',(False,)), ('home',()), ('hold',(.5,))]:
    fn = getattr(ep, method, None)
    if not callable(fn): raise RuntimeError(f"installed SDK lacks ep.{method}")
    inspect.signature(fn).bind(*args)
ep.observe()
for kind, cmd, args in [('gripper', ep.gripper, (False,)), ('home', ep.home, ()), ('execute', ep.hold, (.5,))]:
    result = cmd(*args)
    chunk = result.get('last_chunk') or {}
    if result.get('ok') is not True or chunk.get('kind') != kind or chunk.get('status') != 'done':
        raise RuntimeError(f"unsuccessful reset {kind}: {chunk} / {result.get('message')}")
"""
VARIANTS = {"D": ("table", "housing", "neighbor", "carried-wall", "forget", "invalid-closed"),
            "F": ("approach", "close", "postgrasp", "transfer")}
GOAL_WATCH = """
import json, os, select, sys, time
from pathlib import Path
p = Path('/tmp/rc10-controller-goals.jsonl')
offset = int(sys.argv[1])
print(json.dumps({'ready': True}), flush=True)
while True:
    if p.exists():
        with p.open('rb') as f:
            f.seek(offset)
            for line in f:
                if not line.endswith(b'\\n'): break
                print(json.dumps({'wall_ns':time.time_ns(), 'names':json.loads(line)['names']}), flush=True)
                offset += len(line)
    if select.select([sys.stdin], [], [], .01)[0]: break
"""


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


class Attempt:
    def __init__(self, path):
        self.path = path
        path.mkdir()

    def command(self, label, args, source=None, timeout=100):
        args = [*COMPOSE, "exec", "-T", *args]
        stdin = self.path / (label + ".stdin.py")
        if source is not None:
            stdin.write_text(source)
        with (self.path / "commands.sh").open("a") as commands:
            print(shlex.join(args) + (" < " + shlex.quote(str(stdin.resolve())) if source is not None else ""),
                  file=commands)
        log = self.path / (label + ".log")
        with log.open("w") as out:
            subprocess.run(args, cwd=ROOT, input=source, text=True, stdout=out,
                           stderr=subprocess.STDOUT, timeout=timeout, check=True)
        return log

    def ros(self, label, seed, target):
        cmd = "python3 tests/amp_contract/physical_trials.py --ros \"$1\" \"$2\""
        log = self.command(label, ["rc10", "bash", "-c", ROS + cmd, "_", str(seed), target])
        return read_record(log.read_text(), ("reset", "poses") if seed else ("outcome", "settled_s"))

    def robot(self, label):
        log = self.command(label, ["rc10", "bash", "-c", ROS + "python3 -"],
                           (HERE / "composite_measure.py").read_text())
        return read_record(log.read_text(), ("q", "ready_q", "fingers", "tcp", "ready_open"))

    def goals(self, label, offset=None):
        code = ("from pathlib import Path\np=Path('/tmp/rc10-controller-goals.jsonl')\n"
                + ("print(p.stat().st_size if p.exists() else 0)" if offset is None else
                   f"if p.exists():\n with p.open('rb') as f:\n  assert f.seek(0,2)>={offset}\n"
                   f"  f.seek({offset}); print(f.read().decode(),end='')\nelse: assert {offset}==0"))
        log = self.command(label, ["amp-bridge", "python3", "-"], code)
        return (int(log.read_text()) if offset is None else
                [json.loads(line) for line in log.read_text().splitlines() if line])

    def sdk(self, label, program, *, live=True):
        base = (ROOT / "tests/test_sdk_patch.py").read_text().split('if __name__ == "__main__":')[0]
        source = (base + f"\nprint('SDK sha256', verify(), flush=True)\nwith episode_kernel({live!r}) as (kernel, version):\n"
                  + "    print('amp1_basic', version, flush=True)\n"
                  + f"    try:\n        run(kernel, {label!r}, {program!r}, timeout_s=450)\n"
                  + f"    finally:\n        events = kernel.episode_dir / {EVENT_PATH!r}\n"
                  + "        if events.is_file():\n            for line in events.read_text().splitlines():\n"
                  + "                print('FIXTURE_JSON '+line, flush=True)\n"
                  + ("    if not events.is_file() or not events.stat().st_size:\n"
                     "        raise RuntimeError('missing sandbox event journal')\n" if label == "sdk" else ""))
        self.command(label, ["amp-agent", "python", "-"], source, timeout=525)

    @contextmanager
    def watch(self, target, offset):
        source = (HERE / "composite_measure.py").read_text()
        args = [*COMPOSE, "exec", "-T", "rc10", "bash", "-c",
                ROS + 'python3 -u -c "$1" "$2"', "_", source, target]
        with (self.path / "commands.sh").open("a") as commands:
            print("# Concurrent observer: keep stdin open until SDK exits", file=commands)
            print(shlex.join(args), file=commands)
            goal_args = [*COMPOSE, "exec", "-T", "amp-bridge", "python3", "-u", "-c", GOAL_WATCH, str(offset)]
            print(shlex.join(goal_args), file=commands)
        path = self.path / "truth.jsonl"
        goal_path = self.path / "goal-times.jsonl"
        with path.open("w") as out, goal_path.open("w") as gl, (self.path / "observer.log").open("w") as err:
            process = subprocess.Popen(args, cwd=ROOT, stdin=subprocess.PIPE, stdout=out, stderr=err)
            processes = [process]
            try:
                processes.append(subprocess.Popen(goal_args, cwd=ROOT, stdin=subprocess.PIPE, stdout=gl, stderr=err))
                deadline = time.monotonic() + 35
                while not path.stat().st_size or not goal_path.stat().st_size:
                    if any(p.poll() is not None for p in processes) or time.monotonic() >= deadline:
                        raise RuntimeError("no independent truth sample; see observer.log")
                    time.sleep(.1)
                yield
            finally:
                for p in processes:
                    p.stdin.close()
                statuses = []
                for p in processes:
                    try:
                        statuses.append(p.wait(15))
                    except subprocess.TimeoutExpired:
                        p.kill()
                        statuses.append(p.wait())
                if any(statuses):
                    raise RuntimeError(f"observer exited {statuses}")


def score(row):
    if any(key not in row for key in ("final", "robot_after", "goals", "samples")):
        return "not_evaluated"
    initial = row["initial"]["poses"][row["target"]]["position"]
    outcome = OutcomeMeasurement(**row["final"]["outcome"])
    samples = row["samples"]
    if len(samples) < 2:
        return "not_evaluated"
    success = row["runtime"] == "completed" and not row["errors"]
    case = row["case"]
    measured = row["measurements"] = {}
    unchanged = all(math.dist(s["object"], initial) <= .01 for s in samples)
    events = row.get("events", [])
    goal_times = row.get("goal_times", [])
    goals = row["goals"]
    if [g["names"] for g in goals] != [g["names"] for g in goal_times]:
        return "not_evaluated"
    if case == "D":
        start = row["robot_before"]["tcp"]
        stationary = all(math.dist(s["tcp"], start) <= .005 for s in samples)
        proper = not goals and row["robot_after"]["ready_open"] and any(
            e["stage"] == "negative_verified" and e["variant"] == row["variant"] for e in events)
        measured.update(target_unchanged=unchanged, stationary_tcp=stationary, goal_count=len(goals))
        return "pass" if success and unchanged and stationary and proper else "fail"
    if case == "E":
        fingers = [i for i, g in enumerate(goals) if "pgc_finger" in g["names"]]
        proper = bool(fingers) and fingers[-1] == len(goals)-1 and outcome.finger_gap_m < .008
        measured.update(target_unchanged=unchanged, no_dispatch_after_miss=proper)
        return "pass" if success and unchanged and proper else "fail"
    if case == "B":
        ends = [e["wall_ns"] for e in events if e["stage"] == "preview_finished"]
        if not ends:
            return "fail"
        before = [s for s in samples if s["wall_ns"] <= ends[0]]
        unchanged_preview = (len(before) >= 2 and not any(g["wall_ns"] <= ends[0] for g in goal_times)
            and all(math.dist(s["object"], initial) <= .01 and math.dist(s["tcp"], row["robot_before"]["tcp"]) < .005
                    and abs(s["gap"]-.0517) < .002 for s in before))
        measured["preview_preserved_state"] = unchanged_preview
        success = success and unchanged_preview
    if case == "F":
        requests = [e for e in events if e["stage"] == "stop_requested" and e["phase"] == row["variant"]]
        replies = [e for e in events if e["stage"] == "stop_reply"]
        if len(requests) != 1 or len(replies) != 1:
            return "fail"
        request, reply = requests[0], replies[0]
        after = [s for s in samples if s["wall_ns"] > reply["wall_ns"]]
        fresh = (len({s["joint_ns"] for s in after}) >= 5 and
                 max(s["joint_ns"] for s in after)-min(s["joint_ns"] for s in after) >= 200_000_000)
        still = fresh and all(max(abs(a-b) for a,b in zip(s["q"], after[0]["q"])) <= .002
                              and math.dist(s["fingers"], after[0]["fingers"]) <= .001 for s in after)
        no_later = bool(goals) and all(g["wall_ns"] <= request["wall_ns"] for g in goal_times)
        shapes = ["jaw" if "pgc_finger" in g["names"] else "arm" for g in goals]
        pre = [s for s in samples if s["wall_ns"] <= request["wall_ns"]]
        phase = row["variant"]
        phase_seen = False
        if pre and shapes:
            s = pre[-1]
            close = s["gap"] < .049 and math.dist(s["object"], s["tcp"]) <= .055
            moved = math.dist(s["tcp"], row["robot_before"]["tcp"]) > .003
            phase_seen = {"approach": moved and "jaw" not in shapes,
                          "close": shapes[-1] == "jaw" and moved,
                          "postgrasp": "jaw" in shapes and shapes[-1] == "arm" and close and
                                       math.dist(s["object"][:2], initial[:2]) < .03,
                          "transfer": "jaw" in shapes and shapes[-1] == "arm" and close and
                                      math.dist(s["object"][:2], initial[:2]) >= .015}[phase]
        measured.update(fresh_post_stop=fresh, stationary=still, no_later_dispatch=no_later,
                        observed_phase=phase_seen)
        return "pass" if success and still and no_later and phase_seen else "fail"
    held = [(i, s) for i, s in enumerate(samples) if s["object"][2] - initial[2] >= .025
            and math.dist(s["object"], s["tcp"]) <= .055 and .015 < s["gap"] < .049]
    approach = next((i for i,s in enumerate(samples) if s["gap"] > .049 and
                     math.dist(s["tcp"][:2], initial[:2]) < .045 and s["tcp"][2]-initial[2] >= .055), None)
    descent = next((i for i,s in enumerate(samples) if approach is not None and i > approach and
                    s["gap"] > .049 and math.dist(s["tcp"], initial) < .045), None)
    pinch = next((i for i,s in enumerate(samples) if descent is not None and i > descent and
                  .015 < s["gap"] < .049 and math.dist(s["tcp"], s["object"]) < .055 and
                  math.dist(s["object"], initial) < .02), None)
    lifted = [i for i, s in held if pinch is not None and i > pinch and math.dist(s["object"][:2], initial[:2]) <= .03]
    carried = any(lifted and i > lifted[0] and math.dist(s["object"][:2], initial[:2]) >= .08
                  for i, s in held)
    measured.update(approach=approach is not None, descent=descent is not None, close=pinch is not None,
                    lift_samples=len(lifted), carried=carried)
    if case in ("A", "B"):
        held = (.015 < outcome.finger_gap_m < .049
                and math.dist(outcome.object_position_m, outcome.tcp_position_m) <= .055
                and outcome.object_position_m[2] - initial[2] >= .025)
        return "pass" if success and lifted and held else "fail"
    outside, inside = container_deviation(outcome)
    scene = geometry()
    over_bin = [i for i,s in held if all(scene.container_lo[k] <= s["object"][k] <= scene.container_hi[k]
                                          for k in (0, 1))]
    opened = all(abs(f-.025) <= .001 for f in row["robot_after"]["fingers"])
    stable = row["final"].get("settled_s", 0) >= .6 and row["final"].get("settled_samples", 0) >= 2
    releases = [i for i,g in enumerate(goals) if "pgc_finger" in g["names"] and
                g["positions"][-1][g["names"].index("pgc_finger")] >= .024]
    retreat = bool(releases and any("joint_1" in g["names"] for g in goals[releases[-1]+1:]) and
                   any(s["gap"] > .049 and s["wall_ns"] >= goal_times[releases[-1]]["wall_ns"] and
                       outcome.tcp_position_m[2]-s["tcp"][2] >= .02 for s in samples))
    measured.update(outside_m=outside, in_bin=inside, carried_over_bin=bool(over_bin), released=opened,
                    stable_release=stable, retreat=retreat)
    return "pass" if success and lifted and carried and over_bin and inside and opened and stable and retreat else "fail"


def attempt(directory, case, seed, variant=None):
    fixture = Attempt(directory)
    target = "cube_red"
    row = {"case": case, "variant": variant, "seed": seed, "target": target, "runtime": "not_started",
           "verdict": "not_evaluated", "errors": []}
    started = time.monotonic()
    offset = None
    try:
        fixture.sdk("reset-robot", RESET)
        initial = row["initial"] = fixture.ros("reset-scene", seed, target)
        check = confirm_pose_samples(seed, {k: ObjectPose(**v) for k, v in initial["poses"].items()})
        robot = row["robot_before"] = fixture.robot("robot-before")
        if not (initial["reset"]["confirmed"] and check.confirmed and robot["ready_open"]):
            raise RuntimeError("robot, gripper, or scene did not match the controlled start")
        offset = fixture.goals("goal-offset")
        row["runtime"] = "failed"
        program = (HERE / "composite_program.py").read_text()
        with fixture.watch(target, offset):
            fixture.sdk("sdk", program + f"\nEVENT_FILE = {EVENT_PATH!r}\nexercise(ep, {case!r}, {variant!r})\n")
        row["runtime"] = "completed"
    except Exception:
        row["errors"].append(traceback.format_exc())
    finally:
        for key, collect in [
                ("final", lambda: fixture.ros("final-scene", 0, target)),
                ("robot_after", lambda: fixture.robot("robot-after")),
                ("goals", lambda: fixture.goals("goals", offset) if offset is not None else None)]:
            try:
                row[key] = collect()
            except Exception:
                row["errors"].append(traceback.format_exc())
        try:
            if row["runtime"] != "not_started":
                sdk_log = directory / "sdk.log"
                row["events"] = [json.loads(line[len("FIXTURE_JSON "):]) for line in
                                 (sdk_log.read_text().splitlines() if sdk_log.exists() else [])
                                 if line.startswith("FIXTURE_JSON ")]
                row["goal_times"] = [g for line in (directory / "goal-times.jsonl").read_text().splitlines()
                                     if "wall_ns" in (g := json.loads(line))]
                row["samples"] = [json.loads(line) for line in (directory / "truth.jsonl").read_text().splitlines()
                                  if line.startswith("{")]
                row["verdict"] = score(row)
                row["sample_count"] = len(row.pop("samples"))
        except Exception:
            row["errors"].append(traceback.format_exc())
        row["elapsed_seconds"] = round(time.monotonic() - started, 3)
        save(directory / "result.json", row)
    print(case, seed, row["runtime"], row["verdict"], directory, flush=True)
    return row


def schedule(cases, seeds, variant=None):
    for case in cases:
        for seed in ((1, 4, 5) if case == "G" else seeds):
            for name in ((variant,) if variant else VARIANTS.get(case, (None,))):
                yield case, seed, name


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cases", default="ABCDEFG")
    p.add_argument("--seeds", nargs="+", type=int, choices=(1, 4, 5), default=[1])
    p.add_argument("--variant", help="run one D contact or F stop phase (requires --cases D or F)")
    p.add_argument("--output", type=Path, default=ROOT / "artifacts/amp-fidelity/composite")
    args = p.parse_args(argv)
    if not args.cases or any(c not in "ABCDEFG" for c in args.cases):
        p.error("--cases expects letters from ABCDEFG")
    if args.variant and args.variant not in VARIANTS.get(args.cases, ()):
        p.error("--variant must name a subcase of the single selected D or F")
    args.output.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=dt.datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=args.output))
    save(run / "invocation.json", {"argv": [sys.executable, str(HERE / "composite_trials.py"),
                                           "--cases", args.cases, "--seeds", *map(str, args.seeds),
                                           "--output", str(args.output.resolve()),
                                           *(["--variant", args.variant] if args.variant else [])],
                                   "fixture_commit": subprocess.check_output(
                                       ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                                   "compose_project": "rc10_amp"})
    print(f"Evidence: {run}", flush=True)
    rows = []
    for case, seed, variant in schedule(args.cases, args.seeds, args.variant):
        rows.append(attempt(run / f"{len(rows)+1:02d}-{case}-{variant or 'main'}-seed{seed}", case, seed, variant))
        save(run / "summary.json", [{k: row[k] for k in ("case", "variant", "seed", "runtime", "verdict")}
                                    for row in rows])
    return int(any(row["verdict"] != "pass" for row in rows))


if __name__ == "__main__":
    sys.exit(main())
