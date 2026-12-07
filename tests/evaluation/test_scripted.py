"""Scripted motion stays inside the evaluation package and uses sensors."""

import ast
import inspect
import unittest
from pathlib import Path

from rc10_evals.scripted import run_scripted_transfer
from rc10_evals.thresholds import geometry


ROOT = Path(__file__).resolve().parents[2]


class Client:
    def __init__(self):
        self.moves = []
        self.closed = False

    def move_tcp(self, xyz, quat):
        self.moves.append(xyz)

    def open_gripper(self):
        self.closed = False

    def close_gripper(self):
        self.closed = True


class ScriptedTest(unittest.TestCase):
    def test_without_a_detection_it_does_not_invent_a_pose(self):
        client = Client()
        result = run_scripted_transfer("cube_red", [], client)
        self.assertEqual(result["runtime_status"], "failed")
        self.assertEqual(result["termination_reason"], "no sensor detection")
        self.assertEqual(client.moves, [])
        self.assertNotIn("evaluation_result", result)

    def test_motion_starts_at_the_sensor_position(self):
        client = Client()
        result = run_scripted_transfer(
            "cube_red",
            [{"object_id": "cube_red", "position_m": (0.51, -0.27, 0.32)}],
            client,
        )
        self.assertEqual(result["runtime_status"], "completed")
        self.assertAlmostEqual(client.moves[0][0], 0.51)
        self.assertAlmostEqual(client.moves[0][1], -0.27)
        scene = geometry()
        drop = client.moves[-1]
        self.assertAlmostEqual(drop[0], (scene.container_lo[0] + scene.container_hi[0]) / 2)
        self.assertAlmostEqual(drop[1], (scene.container_lo[1] + scene.container_hi[1]) / 2)
        self.assertGreater(drop[2], scene.container_hi[2])

    def test_signature_has_no_ground_truth_pose(self):
        self.assertEqual(
            list(inspect.signature(run_scripted_transfer).parameters),
            ["object_id", "detections", "client"],
        )

    def test_module_does_not_import_truth_or_reset_poses(self):
        source = (ROOT / "rc10_evals/scripted.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        imported = []
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module:
                imported.append(node.module)
            if isinstance(node, ast.Import):
                imported.extend(alias.name for alias in node.names)
        self.assertEqual([name for name in imported if name != "__future__"], ["rc10_evals.thresholds"])
        self.assertNotIn("/truth/", source)
        self.assertNotIn("scene_poses", source)
        self.assertNotIn("set_pose", source)


if __name__ == "__main__":
    unittest.main()
