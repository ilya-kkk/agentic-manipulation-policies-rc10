"""Feed the actual PGC limits, mass and timestep to the servo-mode fixture."""
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

root = Path(__file__).resolve().parents[3]
tool = ET.parse(root / "src/rc10_description/urdf/tools/pgc_140_50.xacro")
world = ET.parse(root / "src/rc10_simulation/worlds/workcell.sdf")
joint = next(j for j in tool.findall(".//joint[@name='pgc_finger_mimic']")
             if j.find("limit") is not None)
limits = joint.find("limit").attrib
dyn = joint.find("dynamics").attrib
assert float(limits["lower"]) == 0.0
dt = world.findtext(".//physics/max_step_size")
mass = tool.find(".//link[@name='${link}']/inertial/mass").attrib["value"]
if len(sys.argv) not in (2, 3) or (len(sys.argv) == 3 and
        sys.argv[2] != "--diagnostic-roundoff"):
    raise SystemExit("usage: run_servo_recovery.py EXECUTABLE [--diagnostic-roundoff]")
subprocess.run([sys.argv[1], dt, mass, dyn["damping"], dyn["friction"],
                limits["upper"], limits["velocity"], limits["effort"], *sys.argv[2:]],
               check=True)
