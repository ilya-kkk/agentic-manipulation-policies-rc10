"""validate_path copies the state it checks. No planning scene service is contacted."""
import json
import unittest
from types import SimpleNamespace

try:
    import support
except ImportError:
    from tests.motion import support

try:
    from rc10_examples.client import RC10
except Exception as exc:
    RC10 = None
    CLIENT_IMPORT_ERROR = exc
else:
    CLIENT_IMPORT_ERROR = None


class ValidatePathTest(unittest.TestCase):
    def test_the_caller_state_and_trajectory_are_not_mutated(self):
        if RC10 is None:
            self.skipTest(f"RC10 client unavailable: {CLIENT_IMPORT_ERROR}")
        try:
            from builtin_interfaces.msg import Duration
            from moveit_msgs.msg import RobotState, RobotTrajectory
            from rclpy.serialization import serialize_message
            from sensor_msgs.msg import JointState
            from trajectory_msgs.msg import JointTrajectoryPoint
        except Exception as exc:
            self.skipTest(f"ROS message packages unavailable: {exc}")

        state = RobotState()
        state.joint_state = JointState(name=["joint_1", "joint_2"], position=[0.1, -0.2])
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = ["joint_1", "joint_2"]
        trajectory.joint_trajectory.points.append(JointTrajectoryPoint(
            positions=[0.2, -0.2], time_from_start=Duration(sec=1, nanosec=0)))
        before_state = bytes(serialize_message(state))
        before_path = bytes(serialize_message(trajectory))

        class Checker:
            def validity(self, seen):
                seen.joint_state.position[0] = 123.0
                seen.joint_state.name.append("mutated")
                return SimpleNamespace(valid=True)

        count = RC10.validate_path(Checker(), trajectory, state, step=0.05)
        self.assertGreater(count, 0)
        self.assertEqual(bytes(serialize_message(state)), before_state)
        self.assertEqual(bytes(serialize_message(trajectory)), before_path)
        payload = {"samples": count, "caller_state_unchanged": True, "caller_trajectory_unchanged": True}
        support.record("validate-path", payload)
        support.ARTIFACTS.mkdir(parents=True, exist_ok=True)
        (support.ARTIFACTS / "validate-path.json").write_text(json.dumps(payload, indent=2) + "\n")


if __name__ == "__main__":
    unittest.main()
