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

# The mirrored +/-90 degree joint rotations map the pad's local x thickness
# onto tool y. Both inner faces are at tool y=0 when q=0.
pad_link = description.find(".//link[@name='${link}_pad']")
pad = pad_link.find("collision")
center_x = float(pad.find("origin").attrib["xyz"].split()[0])
size_x = float(pad.find("geometry/box").attrib["size"].split()[0])
joint_y = float(leader.find("origin").attrib["xyz"].split()[1])
inner_tool_y = joint_y - center_x - size_x / 2
if abs(inner_tool_y) > 1e-12:
    raise RuntimeError(f"unexpected closed pad inner face: {inner_tool_y}")

subprocess.run([sys.argv[1], dt, mass, dyn["damping"], dyn["friction"], limits["upper"],
                limits["velocity"], limits["effort"]], check=True)
