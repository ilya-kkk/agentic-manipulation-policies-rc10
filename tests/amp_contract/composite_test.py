"""Offline contract checks: no Docker/ROS, no simulator actions."""
import json
import contextlib
import io
import runpy
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import composite_trials as trials


class FixtureTests(unittest.TestCase):
    def test_schedule(self):
        slots = list(trials.schedule("ABCDEFG", [1]))
        self.assertEqual(len(slots), 17)
        self.assertEqual([s for c,s,_ in slots if c == "G"], [1,4,5])
        self.assertEqual(list(trials.schedule("F", [1], "close")), [("F", 1, "close")])

    def test_ab_submit_same_observed_waypoints(self):
        helpers = types.ModuleType("robolab_harness.geometry")
        helpers.top_down = lambda pt, yaw: [*pt, 1, 0, 0, 0]
        helpers.waypoint = lambda t, pose, gripper: {"t": t, "pose": list(pose), "gripper": gripper}
        with patch.dict(sys.modules, {"robolab_harness.geometry": helpers}):
            exercise = runpy.run_path(str(trials.HERE / "composite_program.py"))["exercise"]

        class Episode:
            def __init__(self):
                self.executed = []

            def observe(self):
                return {"robot": {"tcp_pose": [0, 0, 1, 1, 0, 0, 0], "q": [0]*6,
                                  "gripper_fingers_m": [.025]*2, "gripper_gap_m": .0517}, "objects": [
                    {"aabb": [[.4, .4, .2], [.44, .44, .24]], "id": "test1",
                     "color": [255, 0, 0], "label": "red"},
                    {"aabb": [[.7, .3, .15], [.85, .45, .22]], "id": "test2",
                     "color": [0, 255, 0], "label": "green"}]}

            def ik(self, *args, **kwargs):
                return {"reachable": True, "solutions": [{"pos_err_mm": 1., "rot_err_deg": .1}]}

            def preview(self, waypoints, **kwargs):
                return {"ok": True, "plan_id": "fake", "rows": waypoints}

            def execute(self, plan):
                self.executed.append(plan["rows"])
                return {"ok": True, "last_chunk": {"kind": "execute", "status": "done"},
                        "observation": {**self.observe(), "held": {"state": "HOLDING_CONFIRMED"}}}

            def gripper(self, closed):
                prior = self.executed[-1][-1] if self.executed else {"pose": self.observe()["robot"]["tcp_pose"]}
                self.executed.append([{**prior, "t": 1., "gripper": int(closed)}])
                return {"ok": True, "last_chunk": {"kind": "gripper", "status": "done"},
                        "observation": {**self.observe(), "held": {"state": "GRASP_CANDIDATE"}}}

        a, b = Episode(), Episode()
        with contextlib.redirect_stdout(io.StringIO()):
            exercise(a, "A")
            exercise(b, "B")
        self.assertEqual(len(b.executed), 1)
        t = 0.
        flattened = []
        for rows in a.executed:
            self.assertEqual(len(rows), 1)
            t += rows[0]["t"]
            flattened.append({**rows[0], "t": t})
        self.assertEqual(flattened, b.executed[0])

    def row(self, case):
        return {"case": case, "runtime": "completed", "errors": [], "target": "cube_red",
                "initial": {"poses": {"cube_red": {"position": [0., 0., 0.]}}},
                "robot_before": {"tcp": [0, 0, 1]}, "robot_after": {"ready_open": True},
                "goals": [], "final": {"outcome": {"object_position_m": [0., 0., 0.],
                    "object_orientation_xyzw": [0, 0, 0, 1], "tcp_position_m": [0, 0, 1],
                    "finger_gap_m": .0517}},
                "samples": [{"object": [0, 0, 0], "tcp": [0, 0, 1], "gap": .0517, "wall_ns": t}
                            for t in (0, 1)]}

    def test_preview_requires_no_dispatch_or_motion(self):
        for variant in trials.VARIANTS["D"]:
            row = self.row("D")
            row["variant"] = variant
            row["events"] = []
            self.assertEqual(trials.score(row), "fail")
            row["events"] = [{"stage": "negative_verified", "variant": variant}]
            self.assertEqual(trials.score(row), "pass")
            row["goals"] = [{"names": ["joint_1"]}]
            row["goal_times"] = [{"names": ["joint_1"], "wall_ns": 10}]
            self.assertEqual(trials.score(row), "fail")
            row["goals"] = []
            row["goal_times"] = []
            row["samples"][0]["tcp"][2] -= .1
            self.assertEqual(trials.score(row), "fail")

    def test_final_bin_pose_is_not_proof_of_transfer(self):
        from rc10_evals.thresholds import geometry
        scene = geometry()
        p = [(a+b)/2 for a, b in zip(scene.container_lo, scene.container_hi)]
        for case in "CG":
            row = self.row(case)
            row["robot_after"]["fingers"] = [.025, .025]
            row["final"]["outcome"]["object_position_m"] = p
            self.assertEqual(trials.score(row), "fail")
            row["samples"].extend([{"object": [0,0,0], "tcp": [0,0,0], "gap": gap, "wall_ns": 2}
                                   for gap in (.0517, .04)])
            row["samples"].append({"object": [0, 0, .05], "tcp": [0, 0, .05], "gap": .04, "wall_ns": 2})
            row["samples"].append({"object": p, "tcp": p, "gap": .04, "wall_ns": 3})
            row["samples"].append({"object": p, "tcp": p, "gap": .0517, "wall_ns": 5})
            row["goals"] = [{"names": ["pgc_finger"], "positions": [[.025]]}, {"names": ["joint_1"]}]
            row["goal_times"] = [{"names": g["names"], "wall_ns": i+4} for i,g in enumerate(row["goals"])]
            self.assertEqual(trials.score(row), "fail")
            row["final"].update(settled_s=.6, settled_samples=8)
            self.assertEqual(trials.score(row), "pass")
            row["runtime"] = "failed"
            self.assertEqual(trials.score(row), "fail")

    def test_stop_at_unreached_phase_cannot_pass(self):
        for variant in trials.VARIANTS["F"]:
            row = self.row("F")
            row.update(variant=variant, events=[{"stage": "stop_reply"}])
            self.assertEqual(trials.score(row), "fail")

    def test_reset_rejects_unsuccessful_sdk_command(self):
        from unittest.mock import Mock
        ep = Mock()
        ep.gripper.return_value = {"ok": False, "last_chunk": {"kind": "gripper", "status": "done"}}
        with self.assertRaisesRegex(RuntimeError, "unsuccessful"):
            exec(trials.RESET, {"ep": ep})
        ep.home.assert_not_called()

    def test_missing_evidence_cannot_pass(self):
        row = self.row("C")
        del row["samples"]
        self.assertEqual(trials.score(row), "not_evaluated")

    def test_failed_reset_keeps_evidence_and_never_starts_test(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "attempt"
            with patch.object(trials.Attempt, "sdk", side_effect=RuntimeError("reset failure")) as sdk, \
                    patch.object(trials.Attempt, "ros", return_value={"outcome": {}}), \
                    patch.object(trials.Attempt, "robot", return_value={}):
                trials.attempt(path, "A", 1)
            self.assertEqual(sdk.call_count, 1)
            result = json.loads((path / "result.json").read_text())
            self.assertIn("reset failure", result["errors"][0])
            self.assertEqual(result["verdict"], "not_evaluated")
            self.assertIn("final", result)


if __name__ == "__main__":
    unittest.main()
