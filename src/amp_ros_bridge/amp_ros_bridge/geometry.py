"""RC10 collision envelopes and forward kinematics in the MoveIt world frame."""
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def vector(value):
    return np.array([float(v) for v in value.split()])


def origin(node):
    out = np.eye(4)
    if node is not None:
        out[:3, 3] = vector(node.get("xyz", "0 0 0"))
        out[:3, :3] = Rotation.from_euler("xyz", vector(node.get("rpy", "0 0 0"))).as_matrix()
    return out


def envelope(geometry, package):
    box = geometry.find("box")
    planes = None
    if box is not None:
        hi = vector(box.attrib["size"]) / 2
        lo = -hi
    else:
        mesh = geometry.find("mesh")
        uri = mesh.attrib["filename"]
        prefix = "package://rc10_description/"
        if not uri.startswith(prefix):
            raise ValueError(f"unsupported collision mesh {uri}")
        data = (Path(package) / uri[len(prefix):]).read_bytes()
        dtype = np.dtype([("normal", "<f4", 3), ("vertex", "<f4", (3, 3)), ("attribute", "<u2")])
        triangles = np.frombuffer(data, dtype, offset=84)
        if len(triangles) != int.from_bytes(data[80:84], "little"):
            raise ValueError(f"invalid STL {uri}")
        pts = triangles["vertex"].reshape(-1, 3) * vector(mesh.get("scale", "1 1 1"))
        lo, hi = pts.min(0), pts.max(0)
        planes = ConvexHull(pts).equations
    # Cover each cell of the local collision AABB with its circumscribed sphere.
    counts = np.maximum(1, np.ceil((hi - lo) / 0.045).astype(int))
    size = (hi - lo) / counts
    centers = lo + (np.indices(counts).reshape(3, -1).T + 0.5) * size
    return centers, float(np.linalg.norm(size) / 2), (lo, hi, planes)


class Geometry:
    def __init__(self, xml, package):
        root = ElementTree.fromstring(xml)
        self.children = {}
        self.limits = {}
        self.shapes = []
        self.solids = []
        for j in root.findall("joint"):
            name, kind = j.attrib["name"], j.attrib["type"]
            child = j.find("child").attrib["link"]
            axis = vector(j.find("axis").attrib["xyz"]) if kind != "fixed" else None
            self.children.setdefault(j.find("parent").attrib["link"], []).append(
                (name, kind, child, origin(j.find("origin")), axis))
            limit = j.find("limit")
            if limit is not None:
                self.limits[name] = tuple(float(limit.attrib[k]) for k in ("lower", "upper", "velocity"))
        for link in root.findall("link"):
            for collision in link.findall("collision"):
                centers, radius, solid = envelope(collision.find("geometry"), package)
                tf = origin(collision.find("origin"))
                self.solids.append((link.attrib["name"], tf, solid))
                self.shapes.append((link.attrib["name"], centers @ tf[:3, :3].T + tf[:3, 3], radius))

    def transforms(self, joints):
        transforms = {"world": np.eye(4)}
        pending = ["world"]
        while pending:
            parent = pending.pop()
            for name, kind, child, fixed, axis in self.children.get(parent, ()):
                move = np.eye(4)
                if kind == "revolute":
                    move[:3, :3] = Rotation.from_rotvec(axis * joints[name]).as_matrix()
                elif kind == "prismatic":
                    move[:3, 3] = axis * joints[name]
                elif kind != "fixed":
                    raise ValueError(f"unsupported joint {name}")
                transforms[child] = transforms[parent] @ fixed @ move
                pending.append(child)
        return transforms

    def outside_robot(self, xyz, joints):
        tf = self.transforms(joints)
        keep = np.ones(len(xyz), dtype=bool)
        for link, origin_tf, (lo, hi, planes) in self.solids:
            pose = tf[link] @ origin_tf
            local = (xyz - pose[:3, 3]) @ pose[:3, :3]
            candidates = np.flatnonzero(keep & ((local >= lo-.001) & (local <= hi+.001)).all(1))
            if planes is None:
                keep[candidates] = False
            else:
                for start in range(0, len(candidates), 256):
                    idx = candidates[start:start+256]
                    inside = (local[idx] @ planes[:, :3].T + planes[:, 3] <= .001).all(1)
                    keep[idx[inside]] = False
        return keep

    def query(self, joints, arm, spheres=False):
        transforms = self.transforms(joints)
        poses = {}
        for name, tf in transforms.items():
            xyzw = Rotation.from_matrix(tf[:3, :3]).as_quat()
            poses[name] = [*tf[:3, 3], *xyzw[[3, 0, 1, 2]]]
        chain = ["base_link", *(f"link_{n}" for n in range(1, 7)), "flange", "tool0", "tcp"]
        out = dict(ok=True, q=[joints[n] for n in arm], links=[poses[n][:3] for n in chain],
                   link_poses=poses, ee_pose=poses["tool0"], tcp_pose=poses["tcp"])
        if spheres:
            out.update(spheres=[], sphere_links=[], approximate=True)
            for name, centers, radius in self.shapes:
                tf = transforms[name]
                world = centers @ tf[:3, :3].T + tf[:3, 3]
                out["spheres"].extend(np.column_stack((world, np.full(len(world), radius))).tolist())
                out["sphere_links"].extend([name] * len(world))
        return out
