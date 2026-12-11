"""Collision queries against a planning-scene snapshot.

`check` and `check_batch` copy the snapshot, apply `held` / `ignore` to that
copy, and do not write the live allowed-collision matrix. `ignore` is not
accepted by execution validation. Clearance stays null: GetStateValidity does
not return a distance, and this geometric query does not invent one.

The grid planner is a checker-backed fallback for tests. It is not MoveIt OMPL.
"""

from __future__ import annotations

import heapq
import math

import numpy as np

from .gripper_model import (
    FINGER_JOINTS, FINGER_LIMITS, FINGER_OPEN, GAP_CLOSED, PAD_LINKS, TCP_IN_TOOL_Z,
)
from .planning_scene import MotionBlocked, SceneError, UNSET, apply_hypothesis

ARM = tuple(f"joint_{i}" for i in range(1, 7))
ARM_LIMITS = {name: (-3.1416, 3.1415) for name in ARM}

# Housing boxes from the PGC STL, expressed in the TCP frame.
# The snout ends before the fingertip contact patch.
REAR_CENTER_IN_TCP = (0.0, -0.01032, 0.01677 - TCP_IN_TOOL_Z)
REAR_HALF = (0.03755, 0.048715, 0.02515)
SNOUT_CENTER_IN_TCP = (0.0, 0.0, 0.08025 - TCP_IN_TOOL_Z)
SNOUT_HALF = (0.0265, 0.036, 0.01125)
# Tip box at joint 0. Its inner face is GAP_CLOSED/2 off the center plane.
TIP_CENTER_Z = 0.12229 - TCP_IN_TOOL_Z
TIP_HALF = (0.0088, 0.00575, 0.011215)
TIP_CENTER_Y = GAP_CLOSED / 2.0 + TIP_HALF[1]
PAD_HALF_X = TIP_HALF[0]
PAD_Z = (TIP_CENTER_Z - TIP_HALF[2], TIP_CENTER_Z + TIP_HALF[2])


def quat_matrix(qw, qx, qy, qz):
    matrix = np.empty((3, 3), float)
    matrix[0, 0] = 1 - 2 * (qy * qy + qz * qz)
    matrix[0, 1] = 2 * (qx * qy - qz * qw)
    matrix[0, 2] = 2 * (qx * qz + qy * qw)
    matrix[1, 0] = 2 * (qx * qy + qz * qw)
    matrix[1, 1] = 1 - 2 * (qx * qx + qz * qz)
    matrix[1, 2] = 2 * (qy * qz - qx * qw)
    matrix[2, 0] = 2 * (qx * qz - qy * qw)
    matrix[2, 1] = 2 * (qy * qz + qx * qw)
    matrix[2, 2] = 1 - 2 * (qx * qx + qy * qy)
    return matrix


def pose_parts(pose):
    x, y, z, qw, qx, qy, qz = (float(v) for v in pose)
    return np.array([x, y, z], float), quat_matrix(qw, qx, qy, qz)


def world_from_tcp(local, tcp_pose):
    origin, rotation = pose_parts(tcp_pose)
    return origin + rotation @ np.asarray(local, float), rotation


class LinkVolume:
    def __init__(self, name, center, rotation, half):
        self.name = name
        self.center = np.asarray(center, float)
        self.rotation = np.asarray(rotation, float).reshape(3, 3)
        self.half = np.asarray(half, float)


def rc10_gripper_links(tcp_pose, fingers):
    """Housing and fingertip boxes. `fingers` is (pgc_finger, pgc_finger_mimic) metres."""
    left, right = (float(fingers[0]), float(fingers[1]))
    tcp_rotation = pose_parts(tcp_pose)[1]
    links = []
    for name, local, half in (
        ("tool0", REAR_CENTER_IN_TCP, REAR_HALF),
        ("tool0_snout", SNOUT_CENTER_IN_TCP, SNOUT_HALF),
    ):
        center, _rotation = world_from_tcp(local, tcp_pose)
        links.append(LinkVolume(name, center, tcp_rotation, half))
    for name, joint, sign in (("left_finger", left, 1.0), ("right_finger", right, -1.0)):
        local = (0.0, sign * (TIP_CENTER_Y + joint), TIP_CENTER_Z)
        center, _rotation = world_from_tcp(local, tcp_pose)
        links.append(LinkVolume(name + "_pad", center, tcp_rotation, TIP_HALF))
        # Same carriage as the URDF, independent of the contactable distal pad.
        center, _ = world_from_tcp((sign*.0059, sign*(TIP_CENTER_Y+joint),
                                    .093+.00089-TCP_IN_TOOL_Z), tcp_pose)
        links.append(LinkVolume(name, center, tcp_rotation, (.0147, .00575, .01689)))
    return links


def finger_opening(fingers):
    """Fingertip gap and the sum of the two measured joint positions."""
    left, right = float(fingers[0]), float(fingers[1])
    return GAP_CLOSED + left + right, left + right


def between_fingers(tcp_pose, fingers, centroid, size):
    """True when the object center lies between the fingertip faces and the gap can admit it."""
    origin, rotation = pose_parts(tcp_pose)
    local = rotation.T @ (np.asarray(centroid, float) - origin)
    left_inner = GAP_CLOSED / 2.0 + float(fingers[0])
    right_inner = -(GAP_CLOSED / 2.0 + float(fingers[1]))
    gap = left_inner - right_inner
    if not (right_inner - 0.002 <= float(local[1]) <= left_inner + 0.002):
        return False
    extent = np.asarray(size, float).reshape(3)
    width = float(np.abs(rotation[:, 1]) @ extent)
    # Allow 6 mm margin for RGB-D depth-noise width inflation on pinched objects.
    if gap + 0.006 < width:
        return False
    if abs(float(local[0])) > PAD_HALF_X:
        return False
    # Allow 3 mm downward centroid shift when the gripper occludes the top of a pinched object.
    if not (PAD_Z[0] <= float(local[2]) <= PAD_Z[1] + 0.003):
        return False
    return True


def _obb_overlap(first, second, eps=1e-8):
    axes = [first.rotation[:, i] for i in range(3)]
    axes.extend(second.rotation[:, i] for i in range(3))
    for i in range(3):
        for j in range(3):
            cross = np.cross(first.rotation[:, i], second.rotation[:, j])
            if np.linalg.norm(cross) > 1e-8:
                axes.append(cross)
    delta = second.center - first.center
    for axis in axes:
        norm = np.linalg.norm(axis)
        if norm <= 1e-12:
            continue
        axis = axis / norm
        distance = abs(float(np.dot(delta, axis)))
        radius_a = sum(float(first.half[i]) * abs(float(np.dot(first.rotation[:, i], axis))) for i in range(3))
        radius_b = sum(float(second.half[i]) * abs(float(np.dot(second.rotation[:, i], axis))) for i in range(3))
        if distance > radius_a + radius_b + eps:
            return False
    return True


def _object_volume(obj, tcp_pose):
    center, rotation = pose_parts(obj.box.pose)
    if obj.box.frame == "tcp":
        if tcp_pose is None:
            raise SceneError(f"{obj.collision_id} is parented to tcp but no tcp pose was given")
        origin, tcp_rotation = pose_parts(tcp_pose)
        center = origin + tcp_rotation @ center
        rotation = tcp_rotation @ rotation
    half = np.asarray(obj.box.size, float) / 2
    return LinkVolume(obj.collision_id, center, rotation, half)


def _scene_volumes(snapshot, tcp_pose):
    volumes = []
    for obj in (*snapshot.static_geometry, *snapshot.observed_dynamic_geometry,
                *snapshot.attached_objects, *snapshot.candidate_objects):
        volumes.append(_object_volume(obj, tcp_pose))
    return volumes


def _allowed(acm, a, b):
    left, right = (a, b) if a <= b else (b, a)
    for name_a, name_b, allowed in acm:
        if name_a == left and name_b == right:
            return bool(allowed)
    return False


def geometric_contacts(links, snapshot, tcp_pose):
    """Overlapping pairs. clearance_m is null because this is not a distance query.

    An attached or candidate body is checked against the world. A second copy of
    the same collision id is not a contact with itself.
    """
    contacts = []
    carried_ids = {obj.collision_id for obj in (*snapshot.attached_objects, *snapshot.candidate_objects)}
    confirmed_ids = {obj.collision_id for obj in snapshot.attached_objects}
    scene = _scene_volumes(snapshot, tcp_pose)
    carried = [obj for obj in scene if obj.name in carried_ids]
    world = [obj for obj in scene if obj.name not in carried_ids]
    for i, link in enumerate(links):
        for other in links[i + 1:]:
            if _allowed(snapshot.acm, link.name, other.name):
                continue
            if _obb_overlap(link, other):
                contacts.append({"link": link.name, "obstacle": other.name, "clearance_m": None})
        for obj in scene:
            if (obj.name == link.name or _allowed(snapshot.acm, link.name, obj.name)
                    or (link.name in PAD_LINKS and obj.name in confirmed_ids)):
                continue
            if _obb_overlap(link, obj):
                contacts.append({"link": link.name, "obstacle": obj.name, "clearance_m": None})
    for item in carried:
        for obj in world:
            if _allowed(snapshot.acm, item.name, obj.name):
                continue
            if _obb_overlap(item, obj):
                contacts.append({"link": item.name, "obstacle": obj.name, "clearance_m": None})
    return contacts


def in_joint_limits(arm, fingers=None):
    if arm is not None:
        values = [float(v) for v in arm]
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            raise SceneError("q must contain six finite joint angles")
        for name, value in zip(ARM, values):
            lower, upper = ARM_LIMITS[name]
            if not lower <= value <= upper:
                return False
    if fingers is not None:
        for name, value in zip(FINGER_JOINTS, fingers):
            number = float(value)
            if not math.isfinite(number):
                raise SceneError("finger position is not finite")
            lower, upper = FINGER_LIMITS[name]
            if not lower <= number <= upper:
                return False
    return True


class CollisionChecker:
    def __init__(self, scene):
        self.scene = scene

    def check(self, q=None, tcp=None, held=UNSET, ignore=(), tcp_pose=None, fingers=None,
              links=None, ik=None):
        if q is not None and tcp is not None:
            raise SceneError("check takes q or tcp")
        before_revision = self.scene.revision
        before_mutations = self.scene.mutations
        before_acm = self.scene.acm_tuple()
        reachable = True
        message = None
        if tcp is not None:
            if ik is None:
                reachable = False
                message = "ik was not available"
                q = None
            else:
                solved = ik(tcp)
                if not solved:
                    reachable = False
                    message = "ik found no solution"
                    q = None
                else:
                    q = list(solved)
            if tcp_pose is None:
                tcp_pose = tuple(float(v) for v in tcp)
        limits_ok = False
        if q is not None:
            limits_ok = in_joint_limits(q, fingers)
        elif fingers is not None:
            limits_ok = in_joint_limits(None, fingers)
        else:
            limits_ok = reachable
        snapshot = apply_hypothesis(self.scene.snapshot(), held=held, ignore=ignore, tcp_pose=tcp_pose)
        contacts = []
        if reachable:
            volumes = list(links) if links is not None else None
            if volumes is None and tcp_pose is not None:
                volumes = rc10_gripper_links(tcp_pose, fingers or (FINGER_OPEN, FINGER_OPEN))
            if not volumes:
                raise SceneError("no robot volume for this configuration")
            contacts = geometric_contacts(volumes, snapshot, tcp_pose)
        if self.scene.revision != before_revision or self.scene.mutations != before_mutations:
            raise RuntimeError("hypothetical check mutated the live scene")
        if self.scene.acm_tuple() != before_acm:
            raise RuntimeError("hypothetical check changed the live ACM")
        collision_free = bool(reachable and limits_ok and not contacts)
        return {
            "ok": True,
            "q": None if q is None else [float(v) for v in q],
            "reachable": bool(reachable),
            "in_limits": bool(limits_ok) if reachable else False,
            "collision_free": collision_free,
            "contacts": contacts,
            "min_clearance_m": None,
            "message": message,
        }

    def check_batch(self, qs, held=UNSET, ignore=(), **kwargs):
        return [self.check(q=q, held=held, ignore=ignore, **kwargs) for q in qs]

    def validate_execution(self, samples):
        """Check a path on the live snapshot. ignore and held overrides are refused."""
        if not self.scene.motion_allowed:
            raise MotionBlocked(self.scene.motion_block_reason or "ACM restore was not confirmed")
        results = []
        for sample in samples:
            if "ignore" in sample or "held" in sample:
                raise SceneError("execution checks cannot ignore collisions or swap the held object")
            results.append(self.check(**sample))
        return {
            "collision_free": all(row["collision_free"] for row in results),
            "samples": results,
            "min_clearance_m": None,
        }


def cartesian_poses(start, goal, quat, step):
    start = np.asarray(start, float)
    goal = np.asarray(goal, float)
    distance = float(np.linalg.norm(goal - start))
    count = max(1, int(math.ceil(distance / step)))
    poses = []
    for index in range(count + 1):
        point = start + (goal - start) * (index / count)
        poses.append((*point.tolist(), *quat))
    return poses


def plan_free_space(free, start, goal, bounds, step=0.04):
    """Grid search on `free(point)`. This is not a MoveIt planner."""
    start = tuple(float(v) for v in start)
    goal = tuple(float(v) for v in goal)
    if not free(start) or not free(goal):
        return None

    def index_of(point):
        return tuple(int(math.floor((float(point[i]) - bounds[i][0]) / step)) for i in range(3))

    def center_of(index):
        return tuple(bounds[i][0] + (index[i] + 0.5) * step for i in range(3))

    def inside(index):
        point = center_of(index)
        return all(bounds[i][0] - 1e-9 <= point[i] <= bounds[i][1] + 1e-9 for i in range(3))

    start_key = index_of(start)
    goal_key = index_of(goal)
    open_set = [(math.dist(start, goal), start_key)]
    came = {start_key: None}
    cost = {start_key: 0.0}
    while open_set:
        _score, current = heapq.heappop(open_set)
        if current == goal_key:
            path = []
            node = current
            while node is not None:
                if node == start_key:
                    path.append(start)
                elif node == goal_key:
                    path.append(goal)
                else:
                    path.append(center_of(node))
                node = came[node]
            path.reverse()
            return path
        current_point = start if current == start_key else center_of(current)
        for offset in _NEIGHBORS:
            nxt = tuple(current[i] + offset[i] for i in range(3))
            if not inside(nxt):
                continue
            point = goal if nxt == goal_key else center_of(nxt)
            if not free(point):
                continue
            if not _segment_free(free, current_point, point, step * 0.5):
                continue
            new_cost = cost[current] + math.dist(current_point, point)
            if new_cost + 1e-9 < cost.get(nxt, math.inf):
                cost[nxt] = new_cost
                came[nxt] = current
                heapq.heappush(open_set, (new_cost + math.dist(point, goal), nxt))
    return None


_NEIGHBORS = (
    (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1),
)


def _segment_free(free, start, goal, step):
    start = np.asarray(start, float)
    goal = np.asarray(goal, float)
    distance = float(np.linalg.norm(goal - start))
    count = max(1, int(math.ceil(distance / max(step, 1e-6))))
    for index in range(count + 1):
        point = start + (goal - start) * (index / count)
        if not free(tuple(point.tolist())):
            return False
    return True


def moveit_validity_view(result):
    """Map a GetStateValidity result. The service has contact depth and no clearance."""
    contacts = []
    for contact in result.contacts:
        contacts.append({
            "link": str(contact.contact_body_1),
            "obstacle": str(contact.contact_body_2),
            "clearance_m": None,
            "moveit_depth_m": float(contact.depth),
        })
    return {"valid": bool(result.valid), "contacts": contacts, "min_clearance_m": None}
