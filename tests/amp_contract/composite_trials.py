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
sys.path.insert(0, str(ROOT))
from rc10_evals.metrics import container_deviation
from rc10_evals.reset import confirm_pose_samples
from rc10_evals.types import ObjectPose, OutcomeMeasurement

COMPOSE = ["docker", "compose", "-p", "rc10_amp"]
ROS = ("source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && "
       "export RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:/ws/src/amp_ros_bridge:$PYTHONPATH && ")
RESET = "ep.observe()\nep.gripper(False)\nep.home()\nep.hold(0.5)"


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
        return json.loads(log.read_text().splitlines()[-1])

    def robot(self, label):
        log = self.command(label, ["rc10", "bash", "-c", ROS + "python3 -"],
                           (HERE / "composite_measure.py").read_text())
        return json.loads(log.read_text().splitlines()[-1])

    def goals(self, label, offset=None):
        code = ("from pathlib import Path\np=Path('/tmp/rc10-controller-goals.jsonl')\n"
                + ("print(p.stat().st_size if p.exists() else 0)" if offset is None else
                   f"if p.exists():\n with p.open('rb') as f:\n  assert f.seek(0,2)>={offset}\n"
                   f"  f.seek({offset}); print(f.read().decode(),end='')\nelse: assert {offset}==0"))
        log = self.command(label, ["amp-bridge", "python3", "-"], code)
        return (int(log.read_text()) if offset is None else
                [json.loads(line) for line in log.read_text().splitlines() if line])

    def sdk(self, label, program):
        base = (ROOT / "tests/test_sdk_patch.py").read_text().split('if __name__ == "__main__":')[0]
        source = (base + "\nwith episode_kernel(True) as (kernel, version):\n"
                  + "    print('amp1_basic', version, flush=True)\n"
                  + f"    run(kernel, {label!r}, {program!r}, timeout_s=450)\n")
        self.command(label, ["amp-agent", "python", "-"], source, timeout=525)

    @contextmanager
    def watch(self, target):
        source = (HERE / "composite_measure.py").read_text()
        args = [*COMPOSE, "exec", "-T", "rc10", "bash", "-c",
                ROS + 'python3 -u -c "$1" "$2"', "_", source, target]
        with (self.path / "commands.sh").open("a") as commands:
            print("# Concurrent observer: keep stdin open until SDK exits", file=commands)
            print(shlex.join(args), file=commands)
        path = self.path / "truth.jsonl"
        with path.open("w") as out, (self.path / "observer.log").open("w") as err:
            process = subprocess.Popen(args, cwd=ROOT, stdin=subprocess.PIPE, stdout=out, stderr=err)
            try:
                deadline = time.monotonic() + 35
                while not path.stat().st_size:
                    if process.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError("no independent truth sample; see observer.log")
                    time.sleep(.1)
                yield
            finally:
                process.stdin.close()
                try:
                    status = process.wait(15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    raise
                if status:
                    raise RuntimeError(f"observer exited {status}")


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
    if case in ("E", "F", "G", "D"):
        start = row["robot_before"]["tcp"]
        stationary = all(math.dist(s["tcp"], start) <= .005 for s in samples)
        goals = row["goals"]
        if case == "D":
            # A stationary arm goal may precede the gripper phase.
            proper = any("pgc_finger" in g["names"] for g in goals) and outcome.finger_gap_m < .008
        else:
            proper = not goals and row["robot_after"]["ready_open"]
        measured.update(target_unchanged=unchanged, stationary_tcp=stationary, goal_count=len(goals))
        return "pass" if success and unchanged and stationary and proper else "fail"
    held = [(i, s) for i, s in enumerate(samples) if s["object"][2] - initial[2] >= .025
            and math.dist(s["object"], s["tcp"]) <= .055 and .015 < s["gap"] < .049]
    lifted = [i for i, s in held if math.dist(s["object"][:2], initial[:2]) <= .03]
    carried = any(lifted and i > lifted[0] and math.dist(s["object"][:2], initial[:2]) >= .08
                  for i, s in held)
    measured.update(lift_samples=len(lifted), carried=carried)
    if case == "C":
        held = (.015 < outcome.finger_gap_m < .049
                and math.dist(outcome.object_position_m, outcome.tcp_position_m) <= .055
                and outcome.object_position_m[2] - initial[2] >= .025)
        return "pass" if success and lifted and held else "fail"
    outside, inside = container_deviation(outcome)
    opened = all(abs(f-.025) <= .001 for f in row["robot_after"]["fingers"])
    measured.update(outside_m=outside, in_bin=inside, open=opened)
    return "pass" if success and lifted and carried and inside and opened else "fail"


def attempt(directory, case, seed):
    fixture = Attempt(directory)
    target = "cube_red"
    row = {"case": case, "seed": seed, "target": target, "runtime": "not_started",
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
        with fixture.watch(target):
            fixture.sdk("sdk", program + f"\nexercise(ep, {case!r})\n")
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


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cases", default="ABCDEFG")
    p.add_argument("--seeds", nargs="+", type=int, choices=(1, 4, 5), default=[1])
    p.add_argument("--output", type=Path, default=ROOT / "artifacts/amp-fidelity/composite")
    args = p.parse_args(argv)
    if not args.cases or any(c not in "ABCDEFG" for c in args.cases):
        p.error("--cases expects letters from ABCDEFG")
    args.output.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=dt.datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=args.output))
    save(run / "invocation.json", {"argv": [sys.executable, str(HERE / "composite_trials.py"),
                                           "--cases", args.cases, "--seeds", *map(str, args.seeds),
                                           "--output", str(args.output.resolve())],
                                   "fixture_commit": subprocess.check_output(
                                       ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                                   "compose_project": "rc10_amp"})
    print(f"Evidence: {run}", flush=True)
    rows = []
    for seed in args.seeds:
        for case in args.cases:
            rows.append(attempt(run / f"{len(rows)+1:02d}-{case}-seed{seed}", case, seed))
            save(run / "summary.json", [{k: row[k] for k in ("case", "seed", "runtime", "verdict")}
                                        for row in rows])
    return int(any(row["verdict"] != "pass" for row in rows))


if __name__ == "__main__":
    sys.exit(main())
