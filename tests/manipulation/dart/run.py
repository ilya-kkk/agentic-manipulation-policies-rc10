"""Use the actual gripper and workcell parameters; exercise DART without a Gazebo instance."""
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

root = Path(__file__).resolve().parents[3]
description = ET.parse(root / "src/rc10_description/urdf/tools/pgc_140_50.xacro")
world = ET.parse(root / "src/rc10_simulation/worlds/workcell.sdf")
dt = world.findtext(".//physics/max_step_size")
mass = description.find(".//link[@name='${link}']/inertial/mass").attrib["value"]
joint = description.find(".//joint[@name='pgc_finger_mimic']")
leader = description.find(".//joint[@name='pgc_finger']")
dyn = joint.find("dynamics").attrib
limits = joint.find("limit").attrib
if leader.find("dynamics").attrib["damping"] != dyn["damping"]:
    raise RuntimeError("dual-jaw controller requires symmetric joint damping")
leader_limits = leader.find("limit").attrib
if any(leader_limits[key] != limits[key] for key in ("lower", "upper", "effort", "velocity")):
    raise RuntimeError("physical jaw limits must match")
if float(limits["effort"]) != 140.0:
    raise RuntimeError("jaw effort no longer matches the 140 N catalog limit")

# The previous zero-gap assertion was stale after the 1.7 mm model change.
sys.path.insert(0, str(root / "tests" / "manipulation"))
from test_pgc_geometry import GeometryTest
import unittest
suite = unittest.TestSuite([GeometryTest("test_pad_and_carriage_clearance_for_both_jaws")])
if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
    raise RuntimeError("PGC collision geometry does not match the jaw-gap model")

subprocess.run([sys.argv[1], dt, mass, dyn["damping"], dyn["friction"], limits["upper"],
                limits["velocity"], limits["effort"]], check=True)
