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
dyn = joint.find("dynamics").attrib
limits = joint.find("limit").attrib
for label, damping, legacy in [("previous", "5", "1"), ("current", dyn["damping"], "0")]:
    print(label, flush=True)
    subprocess.run([sys.argv[1], dt, mass, damping, dyn["friction"], limits["upper"],
                    limits["velocity"], limits["effort"], legacy], check=True)
