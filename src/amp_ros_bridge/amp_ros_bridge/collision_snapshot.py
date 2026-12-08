"""Map Apple hypothetical collision queries to a private MoveIt scene copy."""
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, AttachedCollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import JointState

from rc10_collision_snapshot.srv import CheckSnapshot
from rc10_examples.client import ARM, FINGERS, box

from .planning_scene import UNSET
from .gripper_model import PAD_LINKS


def _object_id(name, snapshot, scene):
    if not isinstance(name, str) or not name:
        raise ValueError("expected a nonempty object ID")
    if name == "table":
        return name, None
    for obj in (*snapshot.observed_dynamic_geometry, *snapshot.attached_objects,
                *snapshot.candidate_objects):
        if name == obj.semantic_id and not obj.forgotten:
            return obj.collision_id, obj
    if any(item.id == f"col:{name}" for item in scene.world.collision_objects):
        return f"col:{name}", None
    if any(item.object.id == f"col:{name}" for item in scene.robot_state.attached_collision_objects):
        return f"col:{name}", None
    raise ValueError(f"unknown object {name!r}")


def read_scene(robot):
    components = PlanningSceneComponents(components=(
        PlanningSceneComponents.SCENE_SETTINGS | PlanningSceneComponents.ROBOT_STATE |
        PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
        PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OCTOMAP |
        PlanningSceneComponents.TRANSFORMS | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
        PlanningSceneComponents.LINK_PADDING_AND_SCALING))
    return deepcopy(robot.call(GetPlanningScene, "/get_planning_scene",
                               GetPlanningScene.Request(components=components)).scene)


def check_configurations(robot, snapshot, configurations, held, ignore, pose_from_values):
    if not isinstance(ignore, (list, tuple)) or not all(isinstance(item, str) for item in ignore):
        raise ValueError("ignore must be a list of object IDs")
    if held is not UNSET and held is not None and (not isinstance(held, str) or held == "table"):
        raise ValueError("held must be a perceived object ID or null")
    scene = read_scene(robot)
    ignored = [_object_id(name, snapshot, scene)[0] for name in ignore]
    held_id = ""
    if isinstance(held, str):
        held_id, semantic = _object_id(held, snapshot, scene)
        known = any(item.id == held_id for item in scene.world.collision_objects) or any(
            item.object.id == held_id for item in scene.robot_state.attached_collision_objects)
        if not known and held_id not in ignored:
            if semantic is None or semantic.box.frame != "world":
                raise ValueError("held object has no observed world geometry")
            scene.world.collision_objects.append(
                box(held_id, list(semantic.box.size), pose_from_values(semantic.box.pose)))

    names = [*ARM, *FINGERS]
    base = dict(zip(scene.robot_state.joint_state.name, scene.robot_state.joint_state.position))
    if any(name not in base for name in names):
        raise RuntimeError("collision snapshot is missing measured arm or gripper joints")
    states = []
    for q in configurations:
        positions = [base[name] for name in names]
        if q is not None:
            positions[:len(ARM)] = q
        states.append(JointState(name=names, position=positions))
    reply = robot.call(CheckSnapshot, "/rc10/check_snapshot", CheckSnapshot.Request(
        scene=scene, configurations=states, override_held=held is not UNSET,
        held_id=held_id, ignore_ids=ignored))
    if reply.error:
        raise ValueError(reply.error)
    if len(reply.collision_free) != len(states) or len(reply.contact_counts) != len(states):
        raise RuntimeError("incomplete collision snapshot response")

    offset = 0
    results = []
    for state, free, count in zip(states, reply.collision_free, reply.contact_counts):
        contacts = [
            {"link": contact.contact_body_1.removeprefix("col:"),
             "obstacle": contact.contact_body_2.removeprefix("col:"),
             "clearance_m": None, "moveit_depth_m": contact.depth}
            for contact in reply.contacts[offset:offset + count]
        ]
        offset += count
        results.append((list(state.position[:len(ARM)]), free, contacts))
    return results


def _pose_transform(pose):
    result = np.eye(4)
    quat = np.array([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
    # MoveIt accepts the default (all zero) object pose as identity rotation.
    if np.any(quat):
        result[:3, :3] = Rotation.from_quat(quat).as_matrix()
    result[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return result


def _reframe(obj, transform, frame):
    result = deepcopy(obj)
    matrix = transform @ _pose_transform(obj.pose)
    result.header.frame_id = frame
    result.pose.position.x, result.pose.position.y, result.pose.position.z = matrix[:3, 3]
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    result.pose.orientation.x, result.pose.orientation.y, result.pose.orientation.z, result.pose.orientation.w = q
    return result


class CollisionAt(ValueError):
    def __init__(self, stamp, contacts, configuration):
        self.stamp, self.contacts, self.configuration = stamp, contacts, tuple(configuration)
        pairs = ", ".join(f"{a['link']}-{a['obstacle']}" for a in contacts)
        super().__init__("Collision on planned trajectory" + (": " + pairs if pairs else ""))


class PredictedScene:
    """Private full MoveIt scene. The only permitted new contacts are two finger/target pairs."""

    def __init__(self, robot, *, captured=None):
        self.robot = robot
        self.scene = read_scene(robot) if captured is None else deepcopy(captured)
        self.held = None
        items = self.scene.robot_state.attached_collision_objects
        if items:
            if len(items) != 1 or items[0].link_name != "tcp":
                raise ValueError("unsupported attachment state for composite prediction")
            self.held = items[0].object.id
            if set(items[0].touch_links) - {"tcp", *PAD_LINKS}:
                raise ValueError("live attachment permits contacts outside the pads")
            self._require_scoped_acm(self.held)

    def world_ids(self):
        return {o.id for o in self.scene.world.collision_objects}

    def fork(self):
        copy = object.__new__(type(self))
        copy.robot, copy.scene, copy.held = self.robot, deepcopy(self.scene), self.held
        return copy

    def finger_contact(self, oid, enabled):
        if not oid.startswith("col:") or oid not in self.world_ids() | {self.held}:
            raise ValueError("finger contact requires an observed collision body")
        acm = self.scene.allowed_collision_matrix
        for link in PAD_LINKS:
            for name in (oid, link):
                if name not in acm.entry_names:
                    acm.entry_names.append(name)
                    for row in acm.entry_values:
                        row.enabled.append(False)
                    acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
            i, j = acm.entry_names.index(oid), acm.entry_names.index(link)
            acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = enabled

    def _require_scoped_acm(self, oid):
        acm = self.scene.allowed_collision_matrix
        defaults = dict(zip(acm.default_entry_names, acm.default_entry_values))
        if defaults.get(oid):
            raise ValueError("target has a default collision exemption")
        if oid in acm.entry_names:
            i = acm.entry_names.index(oid)
            for j, name in enumerate(acm.entry_names):
                if name != oid and name not in PAD_LINKS and (
                        acm.entry_values[i].enabled[j] or acm.entry_values[j].enabled[i]):
                    raise ValueError(f"target has an unexpected collision exemption with {name}")

    def require_measured_box(self, oid, centroid):
        self._require_scoped_acm(oid)
        body = next((o for o in self.scene.world.collision_objects if o.id == oid), None)
        if (body is None or body.header.frame_id != "world" or len(body.primitives) != 1
                or body.meshes or body.planes or len(body.primitive_poses) != 1
                or body.primitives[0].type != body.primitives[0].BOX):
            raise ValueError("target has no matching observed world box")
        center = _pose_transform(body.pose) @ _pose_transform(body.primitive_poses[0])
        local = center[:3, :3].T @ (np.asarray(centroid) - center[:3, 3])
        if np.any(np.abs(local) > np.asarray(body.primitives[0].dimensions)/2 + .001):
            raise ValueError("measured target and collision body disagree at close")

    def attach(self, oid, world_tcp):
        if self.held or not oid.startswith("col:"):
            raise ValueError("cannot predict this attachment")
        objects = self.scene.world.collision_objects
        obj = next((o for o in objects if o.id == oid), None)
        if obj is None or obj.header.frame_id != "world" or not (obj.primitives or obj.meshes):
            raise ValueError("missing observed world geometry at close")
        local = _reframe(obj, np.linalg.inv(world_tcp), "tcp")
        self.scene.robot_state.attached_collision_objects.append(
            AttachedCollisionObject(link_name="tcp", object=local, touch_links=list(PAD_LINKS)))
        objects.remove(obj)
        self.held = oid

    def release(self, world_tcp):
        items = self.scene.robot_state.attached_collision_objects
        item = next((i for i in items if i.object.id == self.held), None)
        if item is None or item.object.header.frame_id != "tcp":
            raise ValueError("missing TCP geometry at release")
        self.scene.world.collision_objects.append(_reframe(item.object, world_tcp, "world"))
        items.remove(item)
        self.finger_contact(self.held, False)
        self.held = None

    def add_release_envelope(self, oid):
        """Bound a vertical drop above the observed table, without claiming a rest pose.

        Includes intermediate heights and any earlier support (e.g. bin floor).
        A settled pose, bouncing or sliding cannot be inferred by a rigid transform.
        Runtime still requires fresh observations before checking the saved retreat.
        """
        def world_box(name):
            obj = next((o for o in self.scene.world.collision_objects if o.id == name), None)
            if (obj is None or obj.header.frame_id != "world" or obj.meshes or obj.planes or
                    len(obj.primitives) != 1 or len(obj.primitive_poses) != 1 or
                    obj.primitives[0].type != obj.primitives[0].BOX):
                raise ValueError(f"release has no bounded world box for {name}")
            tf = _pose_transform(obj.pose) @ _pose_transform(obj.primitive_poses[0])
            return tf, np.asarray(obj.primitives[0].dimensions) / 2
        tf, half = world_box(oid)
        table, top_half = world_box("table")
        # A horizontal support must underlie the *entire* footprint. A tilted
        # or distant surface is not evidence that the object will land there.
        if abs(abs(table[2, 2])-1) > 1e-6:
            raise ValueError("unbounded release over a tilted support")
        center = table[:3, :3].T @ (tf[:3, 3]-table[:3, 3])
        extent = np.abs(table[:3, :3].T @ tf[:3, :3]) @ half
        if np.any(np.abs(center[:2]) + extent[:2] > top_half[:2]):
            raise ValueError("unbounded release outside the observed support")
        height = np.abs(tf[:3, :3]) @ half
        floor = table[2, 3] + top_half[2]
        lo = tf[:3, 3] - height
        hi = tf[:3, 3] + height
        if lo[2] < floor - .001:
            raise ValueError("release body overlaps its support")
        drop = max(0., float(lo[2] - floor))
        lo[2] = min(lo[2], floor)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (lo + hi) / 2
        pose.orientation.w = 1.
        self.scene.world.collision_objects.append(box("__fall__:" + oid, hi-lo, pose))
        return drop

    def validate(self, stamps, rows, step=.01):
        """Validate complete arm + jaw states including the initial sample and interpolants."""
        names = [*ARM, *FINGERS]
        batch, times = [], []

        def flush():
            r = self.robot.call(CheckSnapshot, "/rc10/check_snapshot",
                                CheckSnapshot.Request(scene=self.scene, configurations=batch))
            if r.error:
                raise ValueError(r.error)
            if (len(r.collision_free) != len(batch) or len(r.contact_counts) != len(batch)
                    or sum(r.contact_counts) != len(r.contacts)):
                raise RuntimeError("incomplete collision snapshot response")
            offset = 0
            for stamp, free, count, js in zip(times, r.collision_free, r.contact_counts, batch):
                if not free:
                    raise CollisionAt(float(stamp), [
                        {"link": c.contact_body_1, "obstacle": c.contact_body_2,
                         "moveit_depth_m": c.depth} for c in r.contacts[offset:offset+count]], js.position)
                offset += count
            batch.clear()
            times.clear()

        if len(stamps) != len(rows) or not len(rows):
            raise ValueError("missing predicted configurations")
        previous, start = np.asarray(rows[0], float), stamps[0]
        for end, row in zip(stamps, rows):
            row = np.asarray(row, float)
            count = max(1, int(np.ceil(np.max(np.abs(row - previous)) / step)))
            for i in range(1, count+1):
                f = i / count
                batch.append(JointState(name=names, position=(previous + (row - previous)*f).tolist()))
                times.append(start + (end - start)*f)
                if len(batch) == 256:
                    flush()
            previous, start = row, end
        if batch:
            flush()
