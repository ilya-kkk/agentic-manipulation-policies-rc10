"""Control-credential-only benchmark endpoints on the ROS bridge.

The worker receives only the public slot instruction and acknowledgements.
Object measurements, reset targets and the independent verdict stay outside
the episode gateway and the model's sandbox.
"""
import hashlib
import json
import os
import re
import threading
import time
from pathlib import Path

from .evaluate import evaluate_trial
from .gazebo import GazeboCommander, domain_problem
from .lock import SimLock
from .reset import SceneReset, confirm_pose_samples
from .scene import trials
from .scene_poses import CUBES
from .transfer_phases import finite_vec, pose7, score_phases
from .types import empty_outcome, to_jsonable, unconfirmed_reset

GUARD = threading.RLock()
POLICY = "observed-lift-transfer-release-v1"
RECIPE = Path(__file__).resolve().parents[1] / "agent/rc10_amp/comparable.json"


def public_slot(slot):
    color = slot.object_id.removeprefix("cube_")
    return {"seed": slot.seed, "scene_id": slot.scene_id, "trial_id": slot.trial_id,
            "evaluator_sha256": evaluator_digest(),
            "policy": POLICY, "instruction": f"Lift the {color} cube, carry it over the green bin, "
            "then release it inside the bin, open the jaws and withdraw the gripper."}


def evaluator_digest():
    digest = hashlib.sha256()
    for path in sorted(Path(__file__).parent.glob("*.py")):
        digest.update(path.name.encode() + b"\0" + path.read_bytes())
    return digest.hexdigest()


def available():
    return os.environ.get("RC10_MODE") == "sim" and not domain_problem()


class Observation:
    def __init__(self, bridge):
        self.b = bridge

    def fresh_pose(self, name):
        previous = self.b.recorder.pose_samples.get(name)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            row = self.b.recorder.pose_samples.get(name)
            if row and (not previous or row[0] > previous[0]) and time.monotonic() - row[1] < .4:
                return pose7(row[2])
            time.sleep(.025)
        raise RuntimeError(f"no advancing measured pose for {name}")

    def measure_robot(self):
        from rc10_examples.client import ARM, FINGERS, FINGER_OPEN
        baseline = self.b.joints
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            msg = self.b.joints
            if msg is not None and msg is not baseline and (baseline is None or
                    (msg.header.stamp.sec, msg.header.stamp.nanosec) >
                    (baseline.header.stamp.sec, baseline.header.stamp.nanosec)):
                q = dict(zip(msg.name, msg.position))
                arm = [q[n] for n in ARM]
                fingers = [q[n] for n in FINGERS]
                if finite_vec(arm, 6) and finite_vec(fingers, 2):
                    return {"ready_q": self.b.ready, "measured_q": arm, "fingers_m": fingers,
                            "arm_ready": max(abs(a - b) for a, b in zip(arm, self.b.ready)) <= .012,
                            "jaws_open": max(abs(v - FINGER_OPEN) for v in fingers) <= .001}
            time.sleep(.025)
        raise RuntimeError("fresh arm / jaw measurements unavailable")

    def confirm_robot(self):
        state = self.measure_robot()
        if not (state["arm_ready"] and state["jaws_open"]):
            raise RuntimeError("arm ready / both jaws open not confirmed")
        return state

    def await_final(self, target):
        samples = self.b.recorder.pose_samples
        start = samples[target][0]
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            stamp, arrival, _ = samples[target]
            if stamp >= start + .7 and time.monotonic() - arrival < .4:
                # The recorder samples on a separate thread every 100 ms.
                time.sleep(.15)
                return
            time.sleep(.04)
        raise RuntimeError("no advancing final measurement window")


class Attempt:
    def __init__(self, b, slot, session, root):
        self.b, self.slot, self.session, self.root = b, slot, session, root
        self.lock = SimLock(root.parent / ".runtime/rc10-eval-reset.lock", "dashboard:" + session)
        self.commander = GazeboCommander(lock=self.lock)
        self.obs = Observation(b)
        self.reset = unconfirmed_reset("not prepared")
        self.problem = None
        self.result = None
        self.experiment = None
        self.lifecycle_token = None
        self.robot_start = self.initial = self.start_t = self.owner = self.timer = None

    def close(self):
        if self.timer:
            self.timer.cancel()
        self.commander.seal()
        self.lock.release()

    def reserve(self):
        if not available():
            raise RuntimeError("benchmark requires the selected Gazebo simulation")
        if self.b.episodes.snapshot()["status"] in {"RUNNING", "CANCELLING", "STOP_UNCONFIRMED"}:
            raise RuntimeError("another episode is active or its stop is unconfirmed")
        if self.b.recorder.active() != self.session:
            raise RuntimeError("benchmark recorder not active")
        held, _ = self.lock.acquire()
        if not held:
            raise RuntimeError("simulator evaluator lock is held")

    def prepare(self):
        if self.commander.sealed or not self.lock.held:
            raise RuntimeError("reset phase closed")
        op = self.b.episodes.operation("benchmark_reset")

        def check():
            if not self.b.episodes.current(op):
                raise RuntimeError("reset episode changed")

        def command(name, pose):
            check()
            self.commander.command_pose(name, pose)
            time.sleep(.25)

        # Use the same collision-checked and cancellable motion backends used
        # in a normal episode; command success alone never confirms the reset.
        check()
        if not self.obs.measure_robot()["jaws_open"] and not self.b.gripper(False).get("ok"):
            raise RuntimeError("open jaw reset command failed")
        check()
        if not self.obs.measure_robot()["arm_ready"] and not self.b.home().get("ok"):
            raise RuntimeError("arm home reset command failed")
        check()
        self.obs.confirm_robot()
        reset = SceneReset(self.obs.fresh_pose, command).prepare(self.slot.seed)
        self.commander.seal()
        if not reset.confirmed:
            raise RuntimeError("cube reset unconfirmed: " + reset.reason)
        self.reset = reset

    def start(self):
        if self.start_t is not None or not self.reset.confirmed:
            raise RuntimeError("benchmark not ready for a scored episode")
        expected = self.experiment["instruction"] if self.experiment else public_slot(self.slot)["instruction"]
        if self.b.instruction != expected or self.b.recorder.active() != self.session:
            raise RuntimeError("fixed instruction or session recorder mismatch")
        self.robot_start = self.obs.confirm_robot()
        poses = {name: self.obs.fresh_pose(name) for name in CUBES}
        if not confirm_pose_samples(self.slot.seed, poses).confirmed:
            raise RuntimeError("cube reset changed before scored episode")
        self.b.episodes.operation("benchmark_measure_start")
        self.owner = self.b.episode_token
        self.initial = poses
        self.start_t = time.time() - self.b.recorder.t0

    def finish(self, body):
        from amp_ros_bridge.gripper_model import FINGER_JOINTS, jaw_gap

        reset, end, phases, result = self.reset, empty_outcome(), {}, "not_evaluated"
        if self.start_t is None:
            reset = unconfirmed_reset(self.problem or "scored episode did not start")
        elif self.b.episode_token != self.owner or self.b.recorder.active() != self.session:
            phases["error"] = "scored episode or recorder changed"
        else:
            def rows():
                with (self.root / "sessions" / self.session / "state.jsonl").open() as stream:
                    for line in stream:
                        if line.endswith("\n"):
                            yield json.loads(line)
            try:
                self.obs.await_final(self.slot.object_id)
                result, phases, end = score_phases(
                    rows(), self.slot.object_id, self.initial[self.slot.object_id].position,
                    time.time() - self.b.recorder.t0, FINGER_JOINTS, lambda q: jaw_gap(q)[0], self.start_t)
            except (OSError, RuntimeError, KeyError, ValueError) as exc:
                phases["error"] = str(exc)
        record = evaluate_trial(
            trial_id=self.slot.trial_id, scene_id=self.slot.scene_id, seed=self.slot.seed,
            model_configuration=body["model_configuration"], runtime_status=body["runtime_status"],
            termination_reason=body["termination_reason"] if self.start_t is not None else "benchmark_not_started",
            agent_report=None, reset=reset,
            outcome=end, artifact_references=(f"sessions/{self.session}/state.jsonl",)).to_dict()
        if result == "pass":  # Also require the existing independent bin verdict.
            result = record["evaluation_result"]
        record.update(evaluation_result=result, policy=POLICY, evaluator_sha256=evaluator_digest(), session_id=self.session)
        if self.experiment:
            record["experiment"] = self.experiment["id"]
        if result != "pass" and result not in record["failure_categories"]:
            record["failure_categories"] += (("not_evaluated" if result == "not_evaluated"
                                               else "transfer_phases_not_observed"),)
        record["measurements"].update(phases, robot_start=self.robot_start, initial_poses=to_jsonable(self.initial))
        return record


def dispatch(b, action, body, root=Path("/ws/artifacts")):
    slots = {s.seed: s for s in trials()}
    if action == "catalog":
        return {"available": available(), "slots": [public_slot(s) for s in slots.values()]}
    session, seed = body.get("session_id"), body.get("seed")
    if not isinstance(session, str) or not re.fullmatch(r"[0-9]{8}-[0-9]{6}", session):
        raise ValueError("invalid benchmark session")
    if type(seed) is not int or seed not in slots:
        raise ValueError("invalid benchmark seed")
    slot = slots[seed]
    path = root / "evaluation/trials" / slot.trial_id / f"attempt-ui-{session}.json"
    with GUARD:
        if action in ("prepare", "start") and (not b.episode_token or body.get("episode_token") != b.episode_token):
            raise RuntimeError("benchmark episode changed")
        active = getattr(b, "_benchmark_attempt", None)
        if action == "finish" and path.is_file():
            return {"trial": json.loads(path.read_text())}
        if active and (active.session, active.slot.seed) != (session, seed):
            raise RuntimeError("another scored attempt is active")
        if action == "reserve":
            if active or path.exists():
                raise RuntimeError("attempt already prepared or finalized")
            active = Attempt(b, slot, session, root)
            if body.get("experiment") is not None:
                recipe = json.loads(RECIPE.read_text())
                if body["experiment"] != recipe["id"] or seed != recipe["seed"] or slot.object_id != "cube_red":
                    raise ValueError("invalid experiment/slot")
                active.experiment = recipe
            try:
                active.reserve()
                b._benchmark_attempt = active
                def expire():
                    with GUARD:
                        if b._benchmark_attempt is active:
                            active.close()
                            b._benchmark_attempt = None
                active.timer = threading.Timer(float(body["wall_s"]) + 180, expire)
                active.timer.daemon = True
                active.timer.start()
            except Exception:
                active.close()
                b._benchmark_attempt = None
                raise
        elif action in ("prepare", "start") and active:
            try:
                active.prepare() if action == "prepare" else active.start()
            except Exception as exc:
                active.problem = f"{action}: {exc}"
                active.commander.seal()
                raise
        elif action == "finish":
            attempt = active or Attempt(b, slot, session, root)
            try:
                # The child may have died between beginning the setup/scored
                # episode and installing its own shutdown handler.
                if (active and active.lifecycle_token and active.lifecycle_token == b.episode_token
                        and b.episodes.snapshot()["status"] == "RUNNING"):
                    b.cancel_episode()
                if attempt.result is None:
                    attempt.result = attempt.finish(body)
                trial = attempt.result
                path.parent.mkdir(parents=True, exist_ok=True)
                temp = path.with_suffix(".tmp")
                temp.write_text(json.dumps(trial, allow_nan=False, indent=2) + "\n")
                temp.replace(path)
            except Exception:
                # Preserve an active measured verdict for an idempotent retry
                # after a temporary write failure. The lease also has a TTL.
                if active is None:
                    attempt.close()
                raise
            else:
                attempt.close()
                b._benchmark_attempt = None
                return {"trial": trial}
        else:
            raise ValueError("unknown or unprepared benchmark operation")
        return {"ok": True}  # No target poses or scorer evidence sent to the worker.
