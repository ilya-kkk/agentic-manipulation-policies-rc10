"""Shared paths for the motion unit tests."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "amp_ros_bridge"))
sys.path.insert(0, str(ROOT / "src" / "rc10_examples"))

ARTIFACTS = ROOT / "artifacts" / "motion-lifecycle"
TRAJECTORIES = ARTIFACTS / "trajectories"
CANCELLATION = ARTIFACTS / "cancellation"
MEASUREMENTS = []


def record(name, payload):
    MEASUREMENTS.append({"name": name, "payload": payload})
