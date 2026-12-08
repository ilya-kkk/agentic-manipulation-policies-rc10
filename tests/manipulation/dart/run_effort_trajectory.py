"""Read the actual candidate YAML and physical model; no independent gain tuning."""
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET
import yaml

root = Path(__file__).resolve().parents[3]
tool = ET.parse(root / "src/rc10_description/urdf/tools/pgc_140_50.xacro")
world = ET.parse(root / "src/rc10_simulation/worlds/workcell.sdf")
joint = next(j for j in tool.findall(".//joint[@name='pgc_finger_mimic']")
             if j.find("limit") is not None)
limits = joint.find("limit").attrib
dyn = joint.find("dynamics").attrib
mass = tool.find(".//link[@name='${link}']/inertial/mass").attrib["value"]
cfg = yaml.safe_load((root / "src/rc10_moveit_config/config/controllers_pgc_effort.yaml").read_text())
params = cfg["gripper_controller"]["ros__parameters"]
assert params["command_interfaces"] == ["effort"]
gains = params["gains"]["pgc_finger"]
assert gains == params["gains"]["pgc_finger_mimic"]
assert gains["i"] == gains["ff_velocity_scale"] == 0
assert gains["u_clamp_min"] == -gains["u_clamp_max"]
assert float(limits["lower"]) == 0
rate = cfg["controller_manager"]["ros__parameters"]["update_rate"]
subprocess.run([sys.argv[1], world.findtext(".//physics/max_step_size"), mass,
                dyn["damping"], dyn["friction"], limits["upper"], limits["velocity"],
                limits["effort"], str(rate), str(gains["p"]), str(gains["d"]),
                str(gains["u_clamp_max"])], check=True)
