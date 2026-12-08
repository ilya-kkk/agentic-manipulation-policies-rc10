"""Run three fixed RC10 bin-transfer starts against the separate Gazebo project.

The Docker host runs the SDK program in the agent image. Only the evaluator
process in the ROS container can see/reset the Gazebo truth topics.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

from rc10_evals.evaluate import evaluate_trial
from rc10_evals.gazebo import GazeboCommander, domain_problem
from rc10_evals.lock import SimLock
from rc10_evals.reset import SceneReset
from rc10_evals.scene import trials
from rc10_evals.scene_poses import CUBES
from rc10_evals.types import ObjectPose, OutcomeMeasurement, to_jsonable
from fixture_json import read_record

SEEDS = (1, 4, 5)
PROJECT = "rc10_amp"
ROOT = Path(__file__).resolve().parents[2]


def measure_ros(seed, target):
    sys.path.insert(0, str(ROOT / "src" / "amp_ros_bridge"))
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rc10_examples.client import FINGERS, RC10

    if problem := domain_problem():
        raise RuntimeError(problem)
    rclpy.init()
    robot = RC10(use_sim_time=True)
    truth = {}

    def record(name, msg):
        position, orientation = msg.pose.position, msg.pose.orientation
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        pose = ObjectPose((position.x, position.y, position.z),
                          (orientation.x, orientation.y, orientation.z, orientation.w))
        truth[name] = (stamp, time.monotonic(), pose)

    for name in CUBES:
        robot.create_subscription(PoseStamped, f"/truth/{name}",
                                  lambda msg, name=name: record(name, msg), 10)

    def fresh(name):
        baseline = truth.get(name, (0, 0, None))[0]
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            value = truth.get(name)
            if value and value[0] > baseline and time.monotonic() - value[1] < .40:
                return value[2]
            time.sleep(.025)
        raise TimeoutError(f"no fresh measurement on /truth/{name}")

    try:
        if seed:
            lock = SimLock(Path("/ws/.runtime/rc10-eval-reset.lock"), PROJECT)
            held, reason = lock.acquire()
            if not held:
                raise RuntimeError(reason)
            try:
                commander = GazeboCommander(lock=lock)
                def command(name, pose):
                    commander.command_pose(name, pose)
                    time.sleep(.35)
                report = SceneReset(fresh, command).prepare(seed)
                commander.seal()
                return {"reset": to_jsonable(report),
                        "poses": {name: to_jsonable(fresh(name)) for name in CUBES}}
            finally:
                lock.release()
        poses = []
        stamps = []
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            poses.append(fresh(target))
            stamps.append(truth[target][0])
            first = next((i for i in range(len(stamps) - 1, -1, -1)
                          if stamps[-1] - stamps[i] >= 600_000_000), None)
            if first is not None and max(math.dist(poses[first].position, pose.position)
                                         for pose in poses[first:]) <= .0015:
                final = poses[-1]
                break
        else:
            raise TimeoutError(f"{target} did not stabilize")
        pose = robot.get_tcp_pose().pose.position
        state = robot.get_robot_state().joint_state
        finger = dict(zip(state.name, state.position))
        from amp_ros_bridge.gripper_model import jaw_gap
        outcome = OutcomeMeasurement(final.position, final.orientation, (pose.x, pose.y, pose.z),
                                     jaw_gap(tuple(finger[name] for name in FINGERS))[0])
        return {"outcome": to_jsonable(outcome), "settled_samples": len(poses) - first,
                "settled_s": (stamps[-1] - stamps[first]) / 1e9}
    finally:
        robot.close()
        rclpy.shutdown()


def compose(*args, **kwargs):
    return subprocess.run(["docker", "compose", "-p", PROJECT, *args], cwd=ROOT, **kwargs)


def evaluator(seed=0, target="cube_red"):
    command = ("source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
               "cd /ws && RC10_EVAL_SHARED_SIM=1 PYTHONPATH=/ws:$PYTHONPATH python3 "
               'tests/amp_contract/physical_trials.py --ros "$1" "$2"')
    result = compose("exec", "-T", "rc10", "bash", "-c", command, "_", str(seed), target,
                     capture_output=True, text=True, timeout=100, check=True)
    return read_record(result.stdout, ("reset", "poses") if seed else ("outcome", "settled_s"))


def attempt(slot, program, output):
    from rc10_evals.reset import confirm_pose_samples
    from rc10_evals.types import ResetVerification, unconfirmed_reset
    from composite_trials import Attempt, RESET

    stamp = time.strftime("%Y%m%d-%H%M%S")
    directory = output / f"{slot.trial_id}-{stamp}"
    directory.parent.mkdir(parents=True, exist_ok=True)
    fixture = Attempt(directory)
    runtime, reason = "not_started", "reset could not be verified"
    reset = None
    outcome = None
    evidence = {}
    try:
        # A previous failed grasp may leave the robot near or touching a cube.
        # All checked open/home/hold operations belong to preparation, BEFORE
        # the evaluator establishes the scene's scored initial state.
        fixture.sdk("reset-robot", RESET)
        evidence["robot_before_scene_reset"] = fixture.robot("robot-before-scene-reset")
        if not evidence["robot_before_scene_reset"]["ready_open"]:
            raise RuntimeError("robot is not independently measured ready/open before scene reset")
        evidence["initial"] = fixture.ros("reset-scene", slot.seed, slot.object_id)
        declared = ResetVerification(**evidence["initial"]["reset"])
        measured = confirm_pose_samples(
            slot.seed, {k: ObjectPose(**v) for k, v in evidence["initial"]["poses"].items()})
        evidence["reset_rechecked"] = to_jsonable(measured)
        evidence["robot_before_trial"] = fixture.robot("robot-before-trial")
        if not (declared.confirmed and measured.confirmed and
                evidence["robot_before_trial"]["ready_open"]):
            reset = unconfirmed_reset("robot or independently measured scene did not match controlled start")
            raise RuntimeError(reset.reason)
        reset = declared
        if reset.confirmed:
            source = (ROOT / "tests/test_sdk_patch.py").read_text().split('if __name__ == "__main__":')[0]
            source += ("\nwith episode_kernel(True) as (kernel, version):\n"
                       f"    run(kernel, 'sensor-driven transfer', {program.read_text()!r}, timeout_s=360)\n")
            offset = fixture.goals("goal-offset")
            evidence["controller_goal_offset"] = offset
            runtime, reason = "failed", "trial interrupted during SDK execution or observation"
            # Capture evaluator-only time series from before the first task
            # command; the SDK receives no truth pose or evaluator coordinates.
            with fixture.watch(slot.object_id, offset):
                result = compose("exec", "-T", "amp-agent", "python", "-", input=source, text=True,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=420, check=False)
                (directory / "sdk.log").write_text(result.stdout)
            evidence["trace_files"] = ["truth.jsonl", "goal-times.jsonl", "observer.log"]
            runtime = "completed" if result.returncode == 0 else "failed"
            reason = "script ended" if result.returncode == 0 else "SDK transfer raised or timed out"
            evidence["final"] = evaluator(target=slot.object_id)
            outcome = OutcomeMeasurement(**evidence["final"]["outcome"])
            evidence["object_displacement_m"] = math.dist(
                evidence["initial"]["poses"][slot.object_id]["position"], outcome.object_position_m)
    except subprocess.TimeoutExpired as exc:
        runtime = "failed" if reset and reset.confirmed else runtime
        reason = f"deadline expired during {exc.cmd[0]}"
        if exc.stdout:
            (directory / "timeout.log").write_bytes(
                exc.stdout if isinstance(exc.stdout, bytes) else exc.stdout.encode())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        reason = f"{reason}: {exc}"
    report = evaluate_trial(trial_id=slot.trial_id, scene_id=slot.scene_id, seed=slot.seed,
                            model_configuration="amp1_basic / AMP-compatible / test-only SDK",
                            runtime_status=runtime, termination_reason=reason,
                            reset=reset or unconfirmed_reset(reason), outcome=outcome, agent_report=None)
    payload = {**report.to_dict(), "evidence": evidence}
    (directory / "result.json").write_text(json.dumps(payload, indent=2) + "\n")
    print(f"{slot.trial_id} {runtime} {report.evaluation_result} {directory}", flush=True)
    return report.evaluation_result == "pass"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros", nargs=2, metavar=("SEED", "CUBE"), help=argparse.SUPPRESS)
    parser.add_argument("--seed", action="append", type=int, choices=SEEDS)
    parser.add_argument("--program", type=Path, default=ROOT / "tests/amp_contract/bin_transfer_program.py")
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts/amp-fidelity/transfers")
    args = parser.parse_args()
    if args.ros:
        print(json.dumps(measure_ros(int(args.ros[0]), args.ros[1])))
        return 0
    selected = args.seed or SEEDS
    code = [attempt(slot, args.program, args.output) for slot in trials() if slot.seed in selected]
    return 0 if all(code) else 1


if __name__ == "__main__":
    sys.exit(main())
