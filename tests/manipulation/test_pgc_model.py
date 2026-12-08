"""PGC joint names and the jaw-gap contract. No Gazebo and no rclpy."""
import ast
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "amp_ros_bridge"))

from amp_ros_bridge.gripper_backend import SimGripperBackend
from amp_ros_bridge.gripper_model import (
    CLOSED_EMPTY_READING, COMMAND_JOINTS, FINGER_JOINTS, FINGER_OPEN, GAP_CLOSED,
    HELD_BELOW, MAX_JAW_GAP, STROKE_M, jaw_gap, normalized_reading,
)


def _client_constants():
    tree = ast.parse((ROOT / "src/rc10_examples/rc10_examples/client.py").read_text())
    env = {}
    wanted = {"MASTER_JOINT", "MIMIC_JOINT", "FINGERS", "COMMAND_JOINTS", "FINGER_OPEN"}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in wanted:
                env[name] = eval(compile(ast.Expression(node.value), "<client>", "eval"), {}, env)
    return env


class ModelTest(unittest.TestCase):
    def test_client_names_match_the_jaw_model(self):
        client = _client_constants()
        self.assertEqual(client["FINGERS"], FINGER_JOINTS)
        self.assertEqual(client["COMMAND_JOINTS"], COMMAND_JOINTS)
        self.assertEqual(client["FINGER_OPEN"], FINGER_OPEN)

    def test_open_gap_is_fifty_millimetres_of_travel_plus_the_closed_residual(self):
        gap, total = jaw_gap((FINGER_OPEN, FINGER_OPEN))
        self.assertAlmostEqual(total, 0.050)
        self.assertAlmostEqual(gap, MAX_JAW_GAP)
        self.assertAlmostEqual(MAX_JAW_GAP - GAP_CLOSED, 0.050)

    def test_both_physical_joints_are_commanded_and_planned(self):
        names = list(FINGER_JOINTS)
        tool = ET.parse(ROOT / "src/rc10_description/urdf/tools/pgc_140_50.xacro")
        for name in names:
            physical = next(joint for joint in tool.findall(f".//joint[@name='{name}']")
                            if joint.find("limit") is not None)
            self.assertEqual(float(physical.find("limit").attrib["effort"]), 140.0)
            controlled = next(joint for joint in tool.findall(f".//joint[@name='{name}']")
                              if joint.find("command_interface") is not None)
            self.assertEqual(controlled.find("command_interface").attrib["name"], "position")
        self.assertNotIn("libpgc_coupling", (ROOT / "src/rc10_description/urdf/tools/pgc_140_50.xacro").read_text())

        srdf = ET.parse(ROOT / "src/rc10_moveit_config/config/rc10.srdf")
        gripper = next(group for group in srdf.findall(".//group") if group.attrib["name"] == "gripper")
        self.assertEqual([joint.attrib["name"] for joint in gripper.findall("joint")], names)
        self.assertFalse(srdf.findall(".//passive_joint"))

        controllers = yaml.safe_load(
            (ROOT / "src/rc10_moveit_config/config/controllers.yaml").read_text())
        self.assertEqual(controllers["gripper_controller"]["ros__parameters"]["joints"], names)
        moveit = yaml.safe_load(
            (ROOT / "src/rc10_moveit_config/config/moveit_controllers.yaml").read_text())
        self.assertEqual(
            moveit["moveit_simple_controller_manager"]["gripper_controller"]["joints"], names)

        disabled = {
            frozenset((item.attrib["link1"], item.attrib["link2"]))
            for item in srdf.findall(".//disable_collisions")
        }
        self.assertIn(frozenset(("left_finger_pad", "right_finger_pad")), disabled)

    def test_linear_apple_gap_reconstructs_both_physical_stops(self):
        gap, _ = jaw_gap((0., 0.))
        self.assertAlmostEqual(STROKE_M * (1 - CLOSED_EMPTY_READING), gap)
        self.assertGreater(CLOSED_EMPTY_READING, HELD_BELOW)
        self.assertAlmostEqual(normalized_reading(MAX_JAW_GAP), 0.)

    def test_backend_rejects_an_independent_force_outside_the_catalog(self):
        backend = SimGripperBackend()
        backend.initialize()
        self.assertEqual(backend.set_position(0.0), 0.0)
        self.assertEqual(backend.set_force(80), 80.0)
        with self.assertRaises(RuntimeError):
            backend.set_force(200)
        with self.assertRaises(RuntimeError):
            backend.set_position(0.04)
        backend.cancel()
        self.assertTrue(backend.view()["cancelled"])
        self.assertIsNone(backend.read_fault_state())


if __name__ == "__main__":
    unittest.main()
