"""Fake robot, clock, recorder, and pose commander; never contact ROS or Gazebo."""
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from rc10_evals import live_benchmark as live
from rc10_evals.scene_poses import for_seed
from rc10_evals.transfer_phases import score_phases
from rc10_evals.types import ObjectPose

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/amp_ros_bridge"))
FINGERS = ("pgc_finger", "pgc_finger_mimic")
START = for_seed(4).poses["cube_red"].position
BIN = (.64, .28, .345)


def samples():
    rows = []
    for i in range(24):
        t = i * .12
        x, y, z = START
        p = (x, y, z + (.08 if i > 0 else 0))
        if i >= 4:
            f = min((i - 3) / 8, 1)
            p = (x + (BIN[0] - x) * f, y + (BIN[1] - y) * f, z + .08)
        released = i >= 14
        p = BIN if released else p
        gap = .0517 if released else .04
        rows.append({"t": t, "objects": {"cube_red": [*p, 0, 0, 0, 1]},
                     "object_stamps": {"cube_red": t}, "object_ages_s": {"cube_red": .02},
                     "joint_stamp": t, "tcp_stamp": t, "tcp": [p[0], p[1], p[2] + (.10 if released else 0)],
                     "joints": dict.fromkeys(FINGERS, (gap - .0017) / 2)})
    return rows


def score(rows, now=2.8):
    return score_phases(rows, "cube_red", START, now, FINGERS, lambda q: .0017 + sum(q), 0)


class PhaseTest(unittest.TestCase):
    def test_requires_observed_carry_and_stable_release(self):
        result, measurements, _ = score(samples())
        self.assertEqual(result, "pass")
        self.assertEqual(sorted(measurements["phase_times_s"].values()), list(measurements["phase_times_s"].values()))
        rows = samples()
        for r in rows:
            r["objects"]["cube_red"] = [*BIN, 0, 0, 0, 1]
        self.assertEqual(score(rows)[0], "fail", "being in the bin is not a lift")
        rows = samples()
        for r in rows[14:]:
            r["tcp"] = BIN
        self.assertEqual(score(rows)[0], "fail", "withdrawal is measured")
        self.assertEqual(score(samples()[:16], 1.84)[0], "fail", "release has not settled")

    def test_missing_stale_and_unsynchronized_measurements_are_not_a_verdict(self):
        for key in ("objects", "joint_stamp", "tcp", "object_stamps"):
            rows = samples()
            for r in rows:
                del r[key]
            self.assertEqual(score(rows)[0], "not_evaluated", key)
        self.assertEqual(score(samples(), now=100)[0], "not_evaluated")
        rows = samples()
        for r in rows:
            r["tcp_stamp"] += 1
        self.assertEqual(score(rows)[0], "not_evaluated")
        rows = samples()
        for r in rows:
            r["objects"]["cube_red"][0] = float("nan")
        self.assertEqual(score(rows)[0], "not_evaluated")


class LifecycleTest(unittest.TestCase):
    def test_only_explicit_nominal_comparable_slot_uses_archived_instruction(self):
        recipe = json.loads(live.RECIPE.read_text())
        with tempfile.TemporaryDirectory() as tmp, patch.object(live.Attempt, "reserve"), \
                patch.object(live.threading, "Timer"):
            b = SimpleNamespace(episode_token="fixture", instruction="different prompt",
                                recorder=SimpleNamespace(active=lambda: "20261208-120001"))
            args = {"seed": recipe["seed"], "session_id": "20261208-120001",
                    "experiment": recipe["id"], "wall_s": 600}
            live.dispatch(b, "reserve", args, Path(tmp))
            attempt = b._benchmark_attempt
            attempt.reset = SimpleNamespace(confirmed=True)
            self.assertNotEqual(recipe["instruction"], live.public_slot(attempt.slot)["instruction"])
            with self.assertRaisesRegex(RuntimeError, "instruction"):
                attempt.start()
            b.instruction = "положи красный куб в зеленый ящик"
            with patch.object(attempt.obs, "confirm_robot", side_effect=RuntimeError("measurement requested")), \
                    self.assertRaisesRegex(RuntimeError, "measurement requested"):
                attempt.start()
            attempt.close()
            b._benchmark_attempt = None
            with self.assertRaisesRegex(ValueError, "experiment/slot"):
                live.dispatch(b, "reserve", {**args, "seed": 2}, Path(tmp))

    def test_reset_seal_score_persist_retry_repeat(self):
        session = "20261208-120001"
        target = for_seed(4)
        b = SimpleNamespace(episode_token="setup", poses={}, ready=[0] * 6, opened=False, homed=False,
                            episodes=SimpleNamespace(operation=lambda _: 1, current=lambda _: True,
                                                     snapshot=lambda: {"status": "FINISHED"}),
                            recorder=SimpleNamespace(active=lambda: session, t0=time.time()))
        b.gripper = lambda closed: setattr(b, "opened", not closed) or {"ok": True}
        b.home = lambda: setattr(b, "homed", True) or {"ok": True}
        class FakeObs:
            def __init__(self, _): pass
            def measure_robot(self): return {"arm_ready": b.homed, "jaws_open": b.opened}
            def confirm_robot(self):
                if not b.homed or not b.opened:
                    raise RuntimeError("robot not ready")
                return self.measure_robot()
            def fresh_pose(self, name): return b.poses[name]
            def await_final(self, target): pass

        calls = []
        class FakeCommander:
            def __init__(self, lock):
                self.lock, self.sealed = lock, False
            def command_pose(self, name, pose):
                assert self.lock.held and not self.sealed
                calls.append(name)
                b.poses[name] = pose
            def seal(self): self.sealed = True
        with tempfile.TemporaryDirectory() as tmp, patch.object(live, "available", return_value=True), \
                patch.object(live, "Observation", FakeObs), patch.object(live, "GazeboCommander", FakeCommander), \
                patch.object(live.time, "sleep"):
            root = Path(tmp) / "artifacts"
            for run in range(2):
                session = f"20261208-12000{run + 1}"
                b.episode_token = "setup"
                b.opened = b.homed = False
                b.poses = dict.fromkeys(target.poses, ObjectPose((0, 0, 0), (0, 0, 0, 1)))
                args = {"seed": 4, "session_id": session, "episode_token": "setup", "wall_s": 600}
                def route(action): return live.dispatch(b, action, args, root)
                self.assertEqual(route("reserve"), {"ok": True})
                self.assertEqual(route("prepare"), {"ok": True})
                self.assertTrue(b.homed and b.opened)
                self.assertEqual(b.poses, target.poses)
                self.assertTrue(b._benchmark_attempt.commander.sealed)
                b.episode_token = "new"
                with self.assertRaisesRegex(RuntimeError, "episode changed"):
                    route("start")
                args["episode_token"] = "new"
                b.instruction = "unrelated free prompt"
                with self.assertRaisesRegex(RuntimeError, "instruction"):
                    route("start")
                b.instruction = live.public_slot(b._benchmark_attempt.slot)["instruction"]
                self.assertEqual(route("start"), {"ok": True})
                directory = root / "sessions" / session
                directory.mkdir(parents=True)
                rows = samples()
                for row in rows:
                    row["t"] += b._benchmark_attempt.start_t + .01
                (directory / "state.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
                b.recorder.t0 = time.time() - rows[-1]["t"] - .1
                args.update(runtime_status="completed", model_configuration="fixture / low", termination_reason="report")
                result = route("finish")["trial"]
                self.assertEqual(result["evaluation_result"], "pass")
                self.assertEqual(route("finish")["trial"]["session_id"], session)
                self.assertIsNone(b._benchmark_attempt)
            self.assertEqual(len(calls), 6)
            self.assertEqual(len(list(root.glob("evaluation/trials/*/attempt-*.json"))), 2)
