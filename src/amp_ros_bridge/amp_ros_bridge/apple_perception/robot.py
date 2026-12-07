"""RC10 embodiment for Apple perception. Built from the RC10 URDF, not from DROID."""
from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

from .runtime import ensure_apple

PACKAGE_PREFIX = "package://rc10_description/"
READY = {
    "joint_1": 0.0,
    "joint_2": -0.45,
    "joint_3": 0.75,
    "joint_4": 0.0,
    "joint_5": 0.4,
    "joint_6": 0.0,
}
WORKSPACE_BOX = (0.38, 1.05, -0.48, 0.48, 0.15, 0.90)
# x0, x1, y_abs, z window, clamp. Wide enough for the 0.30 m table and a higher one.
TABLE_REGION = (0.38, 1.05, 0.48, 0.20, 0.55, 0.20, 0.55)
ARM_BASE = "base_link"
ARM_FLANGE = "flange"
FINGER_JOINTS = ("left_slide", "right_slide")


def _local(tag):
    return tag.rsplit("}", 1)[-1]


def _vector(text, n=3):
    values = [float(item) for item in (text or "0 0 0").split()]
    if len(values) != n:
        raise ValueError(f"expected {n} floats, got {text!r}")
    return np.asarray(values, np.float64)


def _origin(node):
    out = np.eye(4)
    if node is not None:
        out[:3, 3] = _vector(node.get("xyz", "0 0 0"))
        out[:3, :3] = Rotation.from_euler("xyz", _vector(node.get("rpy", "0 0 0"))).as_matrix()
    return out


def _flat(pose):
    return tuple(float(value) for value in np.asarray(pose, np.float64).reshape(16))


def _box_mesh(size):
    x, y, z = (np.asarray(size, np.float64) / 2.0).tolist()
    verts = np.array([
        [-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z],
        [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z],
    ], np.float64)
    faces = np.array([
        [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6],
        [0, 4, 5], [0, 5, 1], [1, 5, 6], [1, 6, 2],
        [2, 6, 7], [2, 7, 3], [3, 7, 4], [3, 4, 0],
    ], np.uint32)
    return verts, faces


def _stl_mesh(path, scale):
    data = Path(path).read_bytes()
    count = int.from_bytes(data[80:84], "little")
    dtype = np.dtype([("normal", "<f4", 3), ("vertex", "<f4", (3, 3)), ("attribute", "<u2")])
    triangles = np.frombuffer(data, dtype, offset=84, count=count)
    if len(triangles) != count:
        raise ValueError(f"invalid STL {path}")
    verts = triangles["vertex"].reshape(-1, 3).astype(np.float64) * scale
    faces = np.arange(len(verts), dtype=np.uint32).reshape(-1, 3)
    return verts, faces


def _apply(pose, verts):
    return verts @ pose[:3, :3].T + pose[:3, 3]


def _children(node, name):
    return [child for child in list(node) if _local(child.tag) == name]


def embodiment_from_urdf(xml, package):
    """Chain embodiment whose collision spheres come from this URDF's meshes."""
    apple = ensure_apple()
    contracts = apple["modules"]["amp.contracts.embodiment"]
    embodiment_mod = apple["modules"]["amp.geometry.embodiment"]
    description_mod = apple["modules"]["amp.geometry.embodiment.description"]
    package = Path(package)
    root = ElementTree.fromstring(xml)
    links = []
    blobs = {}
    for link in _children(root, "link"):
        name = link.get("name")
        meshes = []
        for index, collision in enumerate(_children(link, "collision")):
            geometry = _children(collision, "geometry")
            if not geometry:
                continue
            pose = _origin(next(iter(_children(collision, "origin")), None))
            verts, faces = _geometry_mesh(geometry[0], package)
            verts = _apply(pose, verts)
            mesh_name = f"{name}_{index}"
            blobs[f"verts/{mesh_name}"] = np.ascontiguousarray(verts, np.float32)
            blobs[f"faces/{mesh_name}"] = np.ascontiguousarray(faces, np.uint32)
            meshes.append(mesh_name)
        links.append(contracts.LinkSpec(name, tuple(meshes)))
    joints = []
    for joint in _children(root, "joint"):
        kind = joint.get("type")
        origin = _flat(_origin(next(iter(_children(joint, "origin")), None)))
        axis_node = next(iter(_children(joint, "axis")), None)
        axis = tuple(_vector(axis_node.get("xyz") if axis_node is not None else "0 0 1").tolist())
        limit = next(iter(_children(joint, "limit")), None)
        if limit is None:
            limits = (0.0, 0.0)
            velocity = 1.0
        else:
            limits = (float(limit.get("lower", "0")), float(limit.get("upper", "0")))
            velocity = float(limit.get("velocity", "1"))
        joints.append({
            "spec": contracts.JointSpec(
                joint.get("name"), kind, _child_attr(joint, "parent"), _child_attr(joint, "child"),
                origin, axis, limits),
            "velocity": velocity,
        })
    description = contracts.RobotDescription("world", tuple(links), tuple(item["spec"] for item in joints))
    digest = description_mod.description_sha256(description, blobs)
    by_child = {item["spec"].child: item for item in joints}
    path = []
    link = ARM_FLANGE
    while link != ARM_BASE:
        item = by_child.get(link)
        if item is None:
            raise ValueError(f"{ARM_BASE} is not an ancestor of {ARM_FLANGE}")
        path.append(item)
        link = item["spec"].parent
    path.reverse()
    movable = [item for item in path if item["spec"].type != "fixed"]
    names = tuple(item["spec"].name for item in movable)
    if names != ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"):
        raise ValueError(f"RC10 arm joints are {names}")
    q_min = tuple(item["spec"].limits[0] for item in movable)
    q_max = tuple(item["spec"].limits[1] for item in movable)
    qd = tuple(max(item["velocity"], 1e-3) for item in movable)
    q_home = tuple(float(np.clip(READY[name], lo, hi)) for name, lo, hi in zip(names, q_min, q_max))
    fingers = [item for item in joints if item["spec"].name in FINGER_JOINTS]
    if len(fingers) != 2:
        raise ValueError("RC10 description is missing left_slide and right_slide")
    fingers.sort(key=lambda item: FINGER_JOINTS.index(item["spec"].name))
    arm = contracts.ArmSpec(
        "arm", names, q_min, q_max, qd, q_home, ARM_BASE, ARM_FLANGE,
        contracts.Kinematics("chain", digest))
    # Empty close is a normalized reading past 1 - 8 mm / 72 mm. 0.85 is the DROID cutoff.
    held_below = 1.0 - 0.008 / 0.072
    gripper = contracts.GripperSpec(
        kind="parallel_jaw", model="linear", stroke_m=0.072, max_width_m=0.072,
        closed_empty=1.0, held_below=held_below,
        finger_joints=tuple(item["spec"].name for item in fingers),
        finger_open=tuple(item["spec"].limits[1] for item in fingers),
        finger_closed=tuple(item["spec"].limits[0] for item in fingers))
    tool = contracts.EndEffectorSpec(
        "gripper", "arm", "tool0", _flange_to_tool(joints), _tool_to_tcp(joints), gripper,
        closing_axis="y", approach_axis="z")
    cameras = (
        contracts.CameraSpec("wrist", 1280, 720, mount="wrist", depth=True, role="wrist"),
        contracts.CameraSpec("j1_mount", 1280, 720, mount="link_1", depth=True, role="scene"),
        contracts.CameraSpec("scene", 1280, 720, mount="root", depth=True, role="scene"),
    )
    action = (
        contracts.ActionSegment("joint_pos_abs", "arm", len(names)),
        contracts.ActionSegment("gripper01", "gripper", 1),
    )
    spec = contracts.EmbodimentSpec(
        name="rc10", arms=(arm,), end_effectors=(tool,), cameras=cameras, action=action,
        control_dt=0.05, workspace=contracts.WorkspaceSpec("table", WORKSPACE_BOX, TABLE_REGION))
    robot = embodiment_mod.Embodiment(spec, description, blobs)
    if robot.name == "droid_panda_robotiq":
        raise RuntimeError("RC10 embodiment resolved to DROID")
    return robot


def _child_attr(joint, role):
    node = next(child for child in list(joint) if _local(child.tag) == role)
    return node.get("link")


def _geometry_mesh(geometry, package):
    box = next(iter(_children(geometry, "box")), None)
    if box is not None:
        return _box_mesh(_vector(box.get("size")))
    mesh = next(iter(_children(geometry, "mesh")), None)
    if mesh is None:
        raise ValueError("unsupported collision geometry")
    uri = mesh.get("filename")
    if not uri.startswith(PACKAGE_PREFIX):
        raise ValueError(f"unsupported collision mesh {uri}")
    scale = _vector(mesh.get("scale", "1 1 1"))
    return _stl_mesh(package / uri[len(PACKAGE_PREFIX):], scale)


def _joint_origin(joints, name):
    for item in joints:
        if item["spec"].name == name:
            return np.asarray(item["spec"].origin, np.float64).reshape(4, 4)
    raise KeyError(name)


def _flange_to_tool(joints):
    return _flat(_joint_origin(joints, "tool_mount"))


def _tool_to_tcp(joints):
    return _flat(_joint_origin(joints, "tool_center"))
