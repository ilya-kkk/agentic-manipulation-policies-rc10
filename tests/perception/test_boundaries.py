"""The perception path must not import the calibration evaluator or Gazebo truth."""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OWNED = [
    ROOT / "src/amp_ros_bridge/amp_ros_bridge/sensors.py",
    ROOT / "src/amp_ros_bridge/amp_ros_bridge/perception.py",
    ROOT / "src/amp_ros_bridge/amp_ros_bridge/apple_perception",
]
FORBIDDEN = ("calibration_eval", "live_cameras", "gz.msgs", "gz.transport", "/truth")


def sources():
    for path in OWNED:
        if path.is_dir():
            yield from path.rglob("*.py")
        else:
            yield path


def test_perception_does_not_read_truth():
    for path in sources():
        text = path.read_text()
        for token in FORBIDDEN:
            assert token not in text, f"{path} contains {token}"
        tree = ast.parse(text)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            else:
                continue
            for name in names:
                assert "truth" not in name
                assert not name.startswith("gz")
        if path.name != "runtime.py":
            assert "Embodiment.droid" not in text
            assert ".droid(" not in text


if __name__ == "__main__":
    test_perception_does_not_read_truth()
    print("boundaries ok")
