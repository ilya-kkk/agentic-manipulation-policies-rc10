"""PGC collision boxes in the actual joint frames, without ROS/Gazebo."""
import itertools
import math
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "amp_ros_bridge"))
from amp_ros_bridge.gripper_model import FINGER_JOINTS, FINGER_OPEN, GAP_CLOSED

TOOL = ROOT / "src/rc10_description/urdf/tools/pgc_140_50.xacro"
LINKS = ("${link}", "${link}_pad")


def numbers(element, name):
    return tuple(map(float, element.attrib[name].split()))


def jaw_box(description, joint_name, link_name, q):
    """All box corners in tool0 coordinates from the production xacro."""
    joint = next(j for j in description.findall(f".//joint[@name='{joint_name}']")
                 if j.find("limit") is not None)
    link = description.find(f".//link[@name='{link_name}']")
    collision = link.find("collision")
    center = numbers(collision.find("origin"), "xyz")
    size = numbers(collision.find("geometry/box"), "size")
    jorigin = joint.find("origin")
    origin = numbers(jorigin, "xyz")
    roll, pitch, yaw = numbers(jorigin, "rpy")
    assert abs(roll) < 1e-12 and abs(pitch) < 1e-12
    axis = numbers(joint.find("axis"), "xyz")
    assert axis == (-1.0, 0.0, 0.0)
    assert collision.find("origin").get("rpy", "0 0 0") == "0 0 0"
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for signs in itertools.product((-1, 1), repeat=3):
        x, y, z = (center[i] + signs[i]*size[i]/2 + axis[i]*q for i in range(3))
        corners.append((origin[0]+c*x-s*y, origin[1]+s*x+c*y, origin[2]+z))
    lo = tuple(min(v[i] for v in corners) for i in range(3))
    hi = tuple(max(v[i] for v in corners) for i in range(3))
    return lo, hi


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.description = ET.parse(TOOL)

    def test_pad_and_carriage_clearance_for_both_jaws(self):
        for link in LINKS:
            for ql, qr in itertools.product((0.0, .005, .0125, FINGER_OPEN), repeat=2):
                with self.subTest(link=link, ql=ql, qr=qr):
                    left_lo, _ = jaw_box(self.description, FINGER_JOINTS[0], link, ql)
                    _, right_hi = jaw_box(self.description, FINGER_JOINTS[1], link, qr)
                    self.assertAlmostEqual(left_lo[1], GAP_CLOSED/2+ql, delta=2e-7)
                    self.assertAlmostEqual(right_hi[1], -GAP_CLOSED/2-qr, delta=2e-7)
                    self.assertAlmostEqual(left_lo[1]-right_hi[1], GAP_CLOSED+ql+qr,
                                           delta=4e-7)

    def test_approximate_collision_boxes_match_urdf(self):
        from amp_ros_bridge.collision import rc10_gripper_links
        from amp_ros_bridge.gripper_model import TCP_IN_TOOL_Z
        for ql, qr in ((0., 0.), (.025, .025), (.005, .021)):
            boxes = {b.name: b for b in rc10_gripper_links(
                (0., 0., TCP_IN_TOOL_Z, 1., 0., 0., 0.), (ql, qr))}
            for name, joint, q in zip(("left_finger", "right_finger"),
                                      FINGER_JOINTS, (ql, qr)):
                for suffix, link in zip(("", "_pad"), LINKS):
                    lo, hi = jaw_box(self.description, joint, link, q)
                    box = boxes[name+suffix]
                    for i in range(3):
                        self.assertAlmostEqual(float(box.center[i]-box.half[i]), lo[i], delta=2e-7)
                        self.assertAlmostEqual(float(box.center[i]+box.half[i]), hi[i], delta=2e-7)


if __name__ == "__main__":
    unittest.main()
