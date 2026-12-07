"""Ground truth and the evaluator stay out of the agent-facing trees."""

import ast
import re
import subprocess
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
AGENT_TREES = (
    ROOT / "agent",
    ROOT / "dashboard",
    ROOT / "src/amp_ros_bridge/amp_ros_bridge/perception.py",
    ROOT / "src/rc10_perception/scripts",
)
BANNED = ("openrouter", "api.openai", "urllib", "requests", "httpx", "compose down", "docker compose")


def _python_files(path: Path):
    if path.is_file():
        yield path
        return
    yield from path.rglob("*.py")


class IsolationTest(unittest.TestCase):
    def test_agent_facing_trees_do_not_import_the_evaluator(self):
        for path in AGENT_TREES:
            for file in _python_files(path):
                text = file.read_text(encoding="utf-8")
                self.assertNotIn("rc10_evals", text, file)
                self.assertNotIn("/truth/", text, file)

    def test_package_import_does_not_load_ground_truth(self):
        code = (
            "import rc10_evals, sys; "
            "assert 'rc10_evals.gazebo' not in sys.modules; "
            "assert 'rc10_evals.scene_poses' not in sys.modules"
        )
        subprocess.check_call([sys.executable, "-c", code], cwd=ROOT)

    def test_truth_topics_and_set_pose_live_only_in_the_gazebo_adapter(self):
        package = ROOT / "rc10_evals"
        truth = []
        set_pose = []
        for file in package.rglob("*.py"):
            text = file.read_text(encoding="utf-8")
            if "/truth/" in text:
                truth.append(file.name)
            if re.search(r"\bset_pose\b", text):
                set_pose.append(file.name)
        self.assertEqual(truth, ["gazebo.py"])
        self.assertEqual(set_pose, ["gazebo.py"])

    def test_no_paid_client_or_compose_down(self):
        for file in (ROOT / "rc10_evals").rglob("*.py"):
            text = file.read_text(encoding="utf-8").lower()
            for banned in BANNED:
                self.assertNotIn(banned, text, f"{file.name} contains {banned}")

    def test_scripted_motion_is_only_in_the_evaluation_package(self):
        found = []
        needle = "def " + "run_scripted_transfer"
        for file in ROOT.rglob("*.py"):
            if any(part in {".git", "node_modules", "__pycache__"} for part in file.parts):
                continue
            if needle in file.read_text(encoding="utf-8"):
                found.append(file.relative_to(ROOT).as_posix())
        self.assertEqual(
            sorted(found),
            ["rc10_evals/scripted.py"],
        )

    def test_evaluator_modules_do_not_import_gazebo(self):
        for name in ("evaluate.py", "metrics.py", "scene.py", "scripted.py", "runner.py"):
            tree = ast.parse((ROOT / "rc10_evals" / name).read_text(encoding="utf-8"))
            modules = []
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module:
                    modules.append(node.module)
            self.assertFalse(any("gazebo" in module or "scene_poses" in module for module in modules), name)


if __name__ == "__main__":
    unittest.main()
